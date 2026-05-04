/**
 * @file    signal_generator.h
 * @brief   Tablas de onda base, pre-cálculo de alta precisión y metrónomo PWM.
 *
 * @details LAB5 – Full-IRQ Architecture:
 *
 *          CAMBIOS RESPECTO A LAB4 (PWM Metrónomo con polling)
 *          ───────────────────────────────────────────────────
 *          1. Core 1 ya NO hace polling activo sobre pwm_hw->intr en un tight-loop.
 *             El loop de Core 1 es ahora un `while(1){ __wfi(); }` puro.
 *
 *          2. La cadencia de muestras DAC la dispara una INTERRUPCIÓN EXCLUSIVA:
 *                irq_set_exclusive_handler(PWM_IRQ_WRAP, dac_pwm_irq_handler)
 *             Registrada y habilitada en Core 1 antes de arrancar el PWM.
 *
 *          3. __not_in_flash_func en dac_pwm_irq_handler:
 *             El handler reside en SRAM (.time_critical), igual que core1_dac_task
 *             en LAB4. Elimina la variabilidad por cache-miss XIP (±14-20 ciclos /
 *             ±112-160 ns) durante la entrada al handler.
 *
 *          4. dac_sample_idx declarado como extern volatile:
 *             El índice de muestra es global para que pueda ser reseteado desde
 *             signal_precalculate() sin introducir un parámetro de estado oculto.
 *             Solo debe escribirse desde Core 1 (dac_pwm_irq_handler) o durante
 *             la ventana en que wave_precalc_done == false.
 *
 * @par Comparativa de jitter: Polling vs IRQ Exclusivo
 *
 * @code
 *   Métrica               │  LAB4 Polling        │  LAB5 Full-IRQ
 *   ──────────────────────┼──────────────────────┼──────────────────────────
 *   Latencia mín          │  ~8  ns  (1 ciclo)   │  ~80  ns (10 ciclos)
 *   Latencia máx          │  ~16 ns  (2 ciclos)  │  ~112 ns (14 ciclos)
 *   Jitter pico a pico    │  ±8  ns              │  ±16  ns
 *   Consumo Core 1        │  100 % CPU           │  ~1-2 % CPU  (__wfi)
 *   Código DAC en SRAM    │  Sí (__not_in_flash) │  Sí (__not_in_flash)
 *   Riesgo bus Flash      │  Eliminado           │  Eliminado
 *   Handler overhead      │  0  (sin NVIC stack) │  ~8 ciclos (M0+ stacking)
 *   ──────────────────────┴──────────────────────┴──────────────────────────
 *   Ambos jitters << período de muestreo mínimo (~39 µs @ 100 kHz).
 *   La ganancia es energética y arquitectural, no de jitter.
 * @endcode
 *
 * @par Sincronización entre cores (sin cambios respecto a LAB4)
 * @code
 *   Core 0 (productor)                Core 1 (consumidor vía IRQ)
 *   ──────────────────────────────    ───────────────────────────────────────
 *   wave_precalc_done = false;   →    dac_pwm_irq_handler() detecta FALSE
 *   [escribe onda_lista_para_dac[]]     → resetea dac_sample_idx = 0, retorna
 *   wave_precalc_done = true;    →    dac_pwm_irq_handler() detecta TRUE
 *                                       → reanuda escritura al DAC desde idx=0
 * @endcode
 *
 * @author  Firmware Engineering Lab
 * @version 4.0.0 - LAB5 Full-IRQ
 * @date    2025
 */
 
#ifndef SIGNAL_GENERATOR_H
#define SIGNAL_GENERATOR_H
 
#include <stdint.h>
#include <stdbool.h>
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Parámetros de la tabla de ondas
 * ══════════════════════════════════════════════════════════════════════════*/
 
/** @brief Número de muestras por período completo de onda. */
#define WAVE_SAMPLES    256U
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  DAC R-2R – 8 bits en GPIO 0-7 (contiguos)
 * ══════════════════════════════════════════════════════════════════════════*/
 
/**
 * @brief Máscara de GPIOs del DAC.
 *
 * GPIO 0 (LSB) .. GPIO 7 (MSB). Se usa como:
 *   • gpio_init_mask(DAC_GPIO_MASK)          → configurar pines al inicio
 *   • gpio_set_dir_out_masked(DAC_GPIO_MASK) → pines como salida
 *   • gpio_put_masked(DAC_GPIO_MASK, val)    → escritura protegida en Core 1
 *
 * La máscara 0xFF protege los pines del LCD (GPIO 10-15) y del teclado
 * (GPIO 16-26) de ser afectados por las escrituras del DAC.
 */
#define DAC_GPIO_MASK   0x000000FFu
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Metrónomo PWM – Configuración del slice temporizador
 * ══════════════════════════════════════════════════════════════════════════*/
 
/**
 * @brief Slice PWM usado exclusivamente como generador de tick de cadencia DAC.
 *
 * @details Slice 4 corresponde a GPIO 8/9 (no usados por DAC, LCD ni teclado).
 *          En LAB5 este slice sigue siendo el metrónomo, pero ahora su flag de
 *          wrap dispara una INTERRUPCIÓN en Core 1 en lugar de ser sondeado
 *          (polling) por un tight-loop.
 *
 *          El flag pwm_hw->intr bit 4 se genera en el ciclo exacto del wrap:
 *          el NVIC de Core 1 lo captura y llama a dac_pwm_irq_handler().
 *
 * Slices ocupados por otros periféricos (sin conflicto con Slice 4):
 *   Slices 0-3 → GPIO 0-7   (DAC, sin salida PWM activa)
 *   Slice 5    → GPIO 10-11 (LCD RS/E)
 *   Slice 6    → GPIO 12-13 (LCD D4-D5)
 *   Slice 7    → GPIO 14-15 (LCD D6-D7)
 */
#define DAC_PWM_SLICE   4U
 
/** @brief Frecuencia del sistema RP2040. Ajustar si se usa set_sys_clock_*(). */
#define SYS_CLOCK_HZ    125000000UL
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Tipo de onda
 * ══════════════════════════════════════════════════════════════════════════*/
 
typedef enum {
    WAVE_SINE     = 0,   /**< Onda senoidal.    */
    WAVE_SQUARE   = 1,   /**< Onda cuadrada.    */
    WAVE_TRIANGLE = 2    /**< Onda triangular.  */
} wave_type_t;
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Tablas de onda base (rango ±127, generadas en RAM una sola vez)
 * ══════════════════════════════════════════════════════════════════════════*/
 
extern int8_t sine_wave[WAVE_SAMPLES];
extern int8_t square_wave[WAVE_SAMPLES];
extern int8_t triangle_wave[WAVE_SAMPLES];
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Buffer pre-calculado y bandera de sincronización productor/consumidor
 * ══════════════════════════════════════════════════════════════════════════*/
 
/**
 * @brief Buffer pre-calculado de 256 × 32 bits.
 *
 * Cada entrada almacena el valor final del DAC [0..255] en los bits 0-7.
 * Los bits 31-8 son siempre 0. Se pasa directamente a:
 *   gpio_put_masked(DAC_GPIO_MASK, onda_lista_para_dac[i])
 *
 * Ciclo de vida:
 *   1. Core 0 pone wave_precalc_done = false.
 *   2. Core 0 escribe las 256 entradas (amplitude + DC + saturación aplicadas).
 *   3. Core 0 pone wave_precalc_done = true.
 *   4. Core 1 lee el buffer SOLO cuando wave_precalc_done == true
 *      (verificado al inicio de cada invocación de dac_pwm_irq_handler).
 */
extern volatile uint32_t onda_lista_para_dac[WAVE_SAMPLES];
 
/**
 * @brief Bandera de sincronización productor (Core 0) / consumidor (Core 1).
 *
 * - FALSE: buffer en construcción o no válido → dac_pwm_irq_handler retorna sin
 *          escribir al DAC y resetea dac_sample_idx a 0 para rearranque limpio.
 * - TRUE : buffer completo y válido → handler escribe onda_lista_para_dac[idx].
 *
 * @note  volatile garantiza que el compilador ARM no cache el valor en registro
 *        entre accesos, forzando re-lectura desde memoria en cada verificación.
 *        En Cortex-M0+ (sin reordenamiento de stores), este patrón
 *        false-→-escribe-→-true es suficiente para la visibilidad entre cores
 *        sobre el bus AHB compartido.
 */
extern volatile bool wave_precalc_done;
 
/**
 * @brief Índice de la muestra actual dentro de onda_lista_para_dac[].
 *
 * @details Incrementado cíclicamente (AND 0xFF) en cada invocación de
 *          dac_pwm_irq_handler(). Reseteado a 0 cuando wave_precalc_done == false,
 *          garantizando que al reanudarse con un nuevo buffer la onda arranque
 *          desde la muestra 0 (sin artefacto de fase).
 *
 * @note  ESCRITORES: solo dac_pwm_irq_handler() en Core 1, mientras
 *                    wave_precalc_done == true.
 *        EXCEPCIÓN:  signal_precalculate() puede poner wave_precalc_done = false
 *                    ANTES de que dac_pwm_irq_handler lo resetee; el handler
 *                    lo detecta y lo resetea él mismo en la siguiente IRQ.
 */
extern volatile uint32_t dac_sample_idx;
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  API pública
 * ══════════════════════════════════════════════════════════════════════════*/
 
/**
 * @brief  Genera las tablas base de onda senoidal, cuadrada y triangular en RAM.
 * @note   Usa punto flotante (libm). Llamar UNA SOLA VEZ durante la
 *         inicialización en Core 0, antes de lanzar Core 1.
 */
void signal_generator_int(void);
 
/**
 * @brief  Pre-calcula onda_lista_para_dac[] con amplitud, DC y saturación.
 *
 * @details Operaciones realizadas por muestra (×256, solo al cambiar parámetros):
 *   1. Selecciona la muestra base de la tabla correspondiente.
 *   2. Aplica amplitud con aritmética de punto flotante:
 *         output_f = dc_level + sample × (amplitude / 100.0f)
 *   3. Satura estrictamente al rango [0.0, 255.0].
 *   4. Almacena como uint32_t (bits 7-0 = valor DAC, bits 31-8 = 0).
 *
 *   La función gestiona internamente wave_precalc_done (false → ... → true)
 *   para que Core 1 nunca lea un buffer parcialmente actualizado.
 *
 * @param[in] wave       Tipo de onda a generar.
 * @param[in] amplitude  Amplitud [0..100] %.
 * @param[in] dc_level   Nivel DC [0..255] (128 = punto medio del DAC).
 *
 * @note  Ejecutar SOLO desde Core 0. No llamar desde Core 1.
 */
void signal_precalculate(wave_type_t wave, uint8_t amplitude, uint8_t dc_level);
 
/**
 * @brief  Configura el PWM metrónomo para la frecuencia de salida deseada.
 *
 * @details Calcula dinámicamente WRAP (16 bits) y divisor fraccional Q8.4.
 *          La función deshabilita el PWM durante la reconfiguración y limpia el
 *          flag de interrupción pendiente para que Core 1 no reciba un tick falso.
 *
 *   Algoritmo de selección WRAP / DIV_INT / DIV_FRAC:
 *     f_sample = freq_hz × WAVE_SAMPLES
 *     T = f_sys / f_sample   [clocks por muestra]
 *     1. div_int = ⌊T / 65536⌋ + 1
 *     2. wrap+1  = ⌊T / div_int⌋
 *     3. div_exact = T / (wrap+1)
 *     4. div_frac  = round((div_exact − div_int) × 16)
 *
 * @param[in] freq_hz  Frecuencia de la onda de salida en Hz [1..100000].
 *
 * @pre   El slice DAC_PWM_SLICE debe haber sido inicializado con pwm_init()
 *        antes de la primera llamada.
 * @pre   El IRQ handler de Core 1 debe estar registrado y habilitado antes de
 *        llamar a esta función por primera vez (usar FIFO para sincronizar).
 * @note  Ejecutar SOLO desde Core 0. No llamar desde Core 1.
 */
void dac_set_frequency(uint32_t freq_hz);
 
/**
 * @brief  Handler de interrupción PWM – cadencia del DAC (Core 1, SRAM).
 *
 * @details Se registra con irq_set_exclusive_handler(PWM_IRQ_WRAP, ...) en Core 1.
 *          __not_in_flash_func ubica esta función en la sección .time_critical
 *          (SRAM), garantizando latencia de entrada constante sin acceso a XIP.
 *
 *          Secuencia por cada interrupción de wrap PWM:
 *            1. Limpiar el flag de interrupción (write-1-to-clear en pwm_hw->intr).
 *            2. Verificar wave_precalc_done:
 *               - FALSE → resetear dac_sample_idx = 0 y retornar (no escribe DAC).
 *               - TRUE  → continuar.
 *            3. gpio_put_masked(DAC_GPIO_MASK, onda_lista_para_dac[dac_sample_idx]).
 *            4. dac_sample_idx = (dac_sample_idx + 1) & 0xFF.
 *
 * @note  Esta función es llamada por hardware vía vector de interrupción.
 *        No debe ser llamada directamente desde código de usuario.
 *        El atributo __not_in_flash_func garantiza residencia en SRAM.
 */
void dac_pwm_irq_handler(void);
 
#endif /* SIGNAL_GENERATOR_H */