/**
 * @file    signal_generator.c
 * @brief   Tablas de onda, pre-cálculo flotante, metrónomo PWM y handler DAC IRQ.
 *
 * @details LAB5 – Full-IRQ Architecture:
 *
 *  ┌─────────────────────────────────────────────────────────────────────┐
 *  │  Qué hace este módulo                                               │
 *  │                                                                     │
 *  │  signal_generator_int()  → tablas base en RAM, una sola vez        │
 *  │  signal_precalculate()   → aplica amp/DC con float, satura, guarda │
 *  │                            256 valores listos para gpio_put_masked  │
 *  │  dac_set_frequency()     → calcula WRAP + DIV Q8.4, reconfigura    │
 *  │                            el slice PWM como metrónomo de muestreo │
 *  │  dac_pwm_irq_handler()   → NUEVO: handler exclusivo de Core 1,     │
 *  │   [__not_in_flash_func]    ejecutado desde SRAM. Escribe una       │
 *  │                            muestra al DAC por cada wrap del PWM.   │
 *  └─────────────────────────────────────────────────────────────────────┘
 *
 *  ¿Por qué dac_pwm_irq_handler está en este archivo?
 *  ─────────────────────────────────────────────────────
 *  El handler accede directamente a onda_lista_para_dac[], wave_precalc_done
 *  y dac_sample_idx, todos definidos en este translation unit. Mantenerlo aquí
 *  evita dependencias circulares y permite que el compilador verifique los tipos
 *  en tiempo de compilación sin necesidad de casts ni accesos a variables externas.
 *
 *  ¿Por qué irq_set_exclusive_handler mejora el determinismo?
 *  ──────────────────────────────────────────────────────────
 *  irq_set_handler (compartido): La rutina de despacho del SDK recorre una
 *  tabla de callbacks habilitados. Overhead adicional: 5-10 instrucciones.
 *
 *  irq_set_exclusive_handler: El vector de interrupción del NVIC de Core 1
 *  apunta DIRECTAMENTE a dac_pwm_irq_handler. No hay tabla de despacho,
 *  no hay overhead de búsqueda. El NVIC hace el push de contexto (8 words)
 *  y salta a la función en ~10-14 ciclos desde el evento de wrap.
 *
 *  Comparativa de latencia total (desde wrap PWM hasta escritura GPIO):
 *  ┌────────────────────────┬───────────────┬───────────────────────────┐
 *  │ Arquitectura           │ Latencia mín  │ Latencia máx / Jitter P-P │
 *  ├────────────────────────┼───────────────┼───────────────────────────┤
 *  │ LAB4 – Polling         │  ~8  ns       │  ~16  ns  /  ±8  ns       │
 *  │ LAB5 – IRQ Exclusivo   │  ~80 ns       │  ~112 ns  /  ±16 ns       │
 *  └────────────────────────┴───────────────┴───────────────────────────┘
 *  Ambos << período de muestreo mínimo (~39 µs @ 100 kHz × 256 muestras).
 *  La IRQ añade ~100 ns de latencia pero libera Core 1 del busy-wait (100% CPU
 *  en LAB4) reduciéndolo a ~1-2% con __wfi() entre interrupciones.
 *
 * @author  Firmware Engineering Lab
 * @version 4.0.0 - LAB5 Full-IRQ
 * @date    2025
 */
 
#include "signal_generator.h"
 
#include "hardware/pwm.h"     /* pwm_set_wrap, pwm_set_clkdiv_int_frac, etc. */
#include "hardware/gpio.h"    /* gpio_put_masked()                            */
#include <math.h>             /* sin(), round() — solo en signal_generator_int */
#include <stdint.h>
 
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Variables globales (declaradas extern en signal_generator.h)
 * ══════════════════════════════════════════════════════════════════════════*/
 
int8_t sine_wave[WAVE_SAMPLES];
int8_t square_wave[WAVE_SAMPLES];
int8_t triangle_wave[WAVE_SAMPLES];
 
/**
 * Buffer pre-calculado. Cada entrada = valor DAC final [0..255] en bits 0-7.
 * Inicializado a false: Core 1 debe esperar el primer signal_precalculate().
 */
volatile uint32_t onda_lista_para_dac[WAVE_SAMPLES];
volatile bool     wave_precalc_done = false;
 
/**
 * Índice de muestra actual. Solo escrito por dac_pwm_irq_handler (Core 1)
 * o mientras wave_precalc_done == false (ventana segura de reseteo).
 */
volatile uint32_t dac_sample_idx = 0U;
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  signal_generator_int
 * ══════════════════════════════════════════════════════════════════════════*/
 
void signal_generator_int(void)
{
    for (uint16_t i = 0U; i < WAVE_SAMPLES; i++) {
 
        /* ── Senoidal ─────────────────────────────────────────────────────── */
        sine_wave[i] = (int8_t)round(
            sin((2.0 * M_PI * (double)i) / (double)WAVE_SAMPLES) * 127.0);
 
        /* ── Cuadrada ─────────────────────────────────────────────────────── */
        square_wave[i] = (i < (WAVE_SAMPLES / 2U)) ? 127 : -127;
 
        /* ── Triangular ───────────────────────────────────────────────────── */
        if (i < (WAVE_SAMPLES / 2U)) {
            triangle_wave[i] = (int8_t)(-127 + (int16_t)(i * 2U));
        } else {
            triangle_wave[i] = (int8_t)(127 - (int16_t)((i - 128U) * 2U));
        }
    }
}
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  signal_precalculate
 * ══════════════════════════════════════════════════════════════════════════*/
 
void signal_precalculate(wave_type_t wave, uint8_t amplitude, uint8_t dc_level)
{
    /* ── Paso 1: Señalizar a Core 1 que el buffer NO es válido ───────────── */
    /*
     * Este write a FALSE debe ocurrir antes de cualquier modificación del
     * buffer. Al ser volatile, el compilador no reordenará las escrituras
     * posteriores por encima de ésta.
     * Core 1 detecta FALSE en dac_pwm_irq_handler y hace dac_sample_idx=0,
     * retornando sin escribir al DAC hasta que se restituya TRUE.
     */
    wave_precalc_done = false;
 
    /* ── Paso 2: Pre-computar el factor de escala (una sola división) ─────── */
    const float amp_scale = (float)amplitude / 100.0f;
    const float dc_f      = (float)dc_level;
 
    /* ── Paso 3: Calcular y almacenar las 256 muestras ────────────────────── */
    for (uint16_t i = 0U; i < WAVE_SAMPLES; i++) {
 
        /* 3a. Muestra base según tipo de onda */
        int8_t sample;
        switch (wave) {
            case WAVE_SINE:     sample = sine_wave[i];     break;
            case WAVE_SQUARE:   sample = square_wave[i];   break;
            case WAVE_TRIANGLE: sample = triangle_wave[i]; break;
            default:            sample = 0;                break;
        }
 
        /*
         * 3b. Aplicar amplitud y nivel DC con aritmética flotante.
         *
         *   output = DC + sample × (amplitude / 100)
         *
         * Usar float evita el error de truncamiento con amplitudes bajas.
         * Ej: amplitude=1 → amp_scale=0.01; sample=99 → 0.99 (vs 0 con enteros).
         */
        float output_f = dc_f + ((float)sample * amp_scale);
 
        /* 3c. Saturación estricta al rango del DAC [0..255] */
        if (output_f > 255.0f) { output_f = 255.0f; }
        if (output_f <   0.0f) { output_f =   0.0f; }
 
        /*
         * 3d. Almacenar como uint32_t para gpio_put_masked().
         * DAC en GPIO 0-7 → valor de 8 bits en bits 0-7. Bits 31-8 = 0.
         */
        onda_lista_para_dac[i] = (uint32_t)(uint8_t)output_f;
    }
 
    /* ── Paso 4: Publicar el buffer ──────────────────────────────────────── */
    /*
     * Este write a TRUE debe ocurrir después de que todas las entradas del
     * buffer hayan sido escritas. volatile + Cortex-M0+ (sin reordenamiento
     * de stores en la arquitectura) garantiza visibilidad correcta en Core 1.
     */
    wave_precalc_done = true;
}
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  dac_set_frequency – Metrónomo PWM con WRAP y divisor Q8.4 dinámicos
 * ══════════════════════════════════════════════════════════════════════════*/
 
void dac_set_frequency(uint32_t freq_hz)
{
    /*
     * ── Fundamento matemático ───────────────────────────────────────────────
     *
     * f_sample  = freq_hz × WAVE_SAMPLES    [muestras/segundo]
     * T_sample  = f_sys / f_sample          [ciclos de reloj por muestra]
     *
     * El PWM genera el flag de interrupción (intr) cada:
     *   (WRAP + 1) × (DIV_INT + DIV_FRAC / 16)  ciclos
     *
     * Algoritmo sin búsqueda iterativa:
     *   Paso 1: div_int  = ⌊T / 65536⌋ + 1
     *   Paso 2: wrap+1   = ⌊T / div_int⌋      (floor garantiza div_exact ≥ div_int)
     *   Paso 3: div_exact = T / (wrap+1)
     *   Paso 4: div_frac  = round((div_exact − div_int) × 16) → [0..15]
     */
 
    const float f_sys           = (float)SYS_CLOCK_HZ;
    const float f_sample        = (float)freq_hz * (float)WAVE_SAMPLES;
    const float clocks_per_samp = f_sys / f_sample;
 
    /* ── Paso 1: DIV_INT mínimo ──────────────────────────────────────────── */
    uint32_t div_int = (uint32_t)(clocks_per_samp / 65536.0f) + 1U;
    if (div_int < 1U)   { div_int = 1U;   }
    if (div_int > 255U) { div_int = 255U; }
 
    /* ── Paso 2: WRAP+1 con floor ─────────────────────────────────────────── */
    uint32_t wrap_plus_one = (uint32_t)(clocks_per_samp / (float)div_int);
    if (wrap_plus_one > 65536U) { wrap_plus_one = 65536U; }
    if (wrap_plus_one < 2U)     { wrap_plus_one = 2U;     }
 
    /* ── Paso 3: Divisor fraccional Q8.4 ─────────────────────────────────── */
    const float div_exact = clocks_per_samp / (float)wrap_plus_one;
    const float frac_part = div_exact - (float)div_int;
 
    uint32_t div_frac = (uint32_t)(frac_part * 16.0f + 0.5f);
    if (div_frac > 15U) {
        div_frac = 0U;
        if (div_int < 255U) { div_int++; }
    }
 
    const uint16_t wrap = (uint16_t)(wrap_plus_one - 1U);
 
    /* ── Paso 4: Aplicar al hardware PWM ─────────────────────────────────── */
    /*
     * Secuencia de escritura segura con la nueva arquitectura IRQ:
     *
     *   1. Deshabilitar el PWM: el contador se detiene, no genera más wraps
     *      → Core 1 no recibe más IRQs de este slice hasta re-habilitarlo.
     *   2. Limpiar flag pendiente en el slice (pwm_hw->intr, write-1-to-clear).
     *      Si Core 1 tiene pendiente una IRQ que aún no procesó, se descarta
     *      aquí de forma limpia.
     *   3. Actualizar WRAP y DIVISOR mientras el PWM está detenido.
     *   4. Re-habilitar: el contador reinicia desde 0 con los nuevos parámetros.
     *      Core 1 recibirá la primera IRQ después del primer wrap con la nueva
     *      cadencia.
     *
     * NOTA: wave_precalc_done puede ser FALSE durante esta ventana (si Core 0
     * llamó a signal_precalculate() justo antes). En ese caso, Core 1 ya no
     * recibe IRQs del PWM (está detenido) hasta que se re-habilite. Al
     * re-habilitarse y llegar la primera IRQ, el handler verifica
     * wave_precalc_done y si sigue en FALSE retorna sin escribir al DAC.
     */
    pwm_set_enabled(DAC_PWM_SLICE, false);
    pwm_hw->intr = (1u << DAC_PWM_SLICE);                            /* Clear */
    pwm_set_wrap(DAC_PWM_SLICE, wrap);
    pwm_set_clkdiv_int_frac(DAC_PWM_SLICE, (uint8_t)div_int, (uint8_t)div_frac);
    pwm_set_enabled(DAC_PWM_SLICE, true);
}
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  dac_pwm_irq_handler – Handler exclusivo DAC (Core 1, SRAM)
 *
 *  NUEVO en LAB5: Reemplaza el tight-loop de polling sobre pwm_hw->intr.
 *  Registrado con irq_set_exclusive_handler(PWM_IRQ_WRAP, dac_pwm_irq_handler)
 *  en Core 1 ANTES de habilitar el PWM. Habilitado con:
 *    irq_set_priority(PWM_IRQ_WRAP, 0xC0)   ← prioridad hardware del NVIC
 *    irq_set_enabled(PWM_IRQ_WRAP, true)    ← habilitar en NVIC de Core 1
 *    pwm_set_irq_enabled(DAC_PWM_SLICE, true) ← habilitar fuente en PWM INTE
 *
 *  __not_in_flash_func: el linker ubica esta función en la sección
 *  .time_critical (SRAM). Ninguna instrucción de esta función accede
 *  al XIP, eliminando la variabilidad por cache-miss de Flash
 *  (±14-20 ciclos / ±112-160 ns). Las llamadas inline (gpio_put_masked,
 *  pwm_hw->intr write) se compilan dentro de la función → también en SRAM.
 *
 *  Timing estimado @ 125 MHz:
 *    Push de contexto NVIC (M0+): ~10 ciclos
 *    Limpiar intr register:        1 ciclo
 *    Verificar wave_precalc_done:  1-2 ciclos
 *    gpio_put_masked (inline SIO): 1-2 ciclos
 *    Avanzar índice (ANDS):        1 ciclo
 *    Pop + retorno del handler:   ~10 ciclos
 *    ─────────────────────────────────────────
 *    Total activo:               ~26-27 ciclos ≈ 210 ns @ 125 MHz
 *    Jitter pico a pico:         ±1-2 ciclos (sincronización NVIC/pipeline)
 * ══════════════════════════════════════════════════════════════════════════*/
 
void __not_in_flash_func(dac_pwm_irq_handler)(void)
{
    /* ── 1. Limpiar flag de wrap (write-1-to-clear en pwm_hw->intr) ──────── */
    /*
     * Se limpia ANTES de escribir al DAC para minimizar la ventana de latencia
     * entre el evento hardware y la actualización de los GPIOs.
     * Si un nuevo wrap ocurriera mientras se ejecuta el handler, el flag
     * quedará seteado y el NVIC volverá a entrar al handler al retornar
     * (tail-chaining en Cortex-M0+), lo cual es el comportamiento correcto:
     * indica que la cadencia de muestreo está al límite del tiempo de ejecución
     * del handler (situación indeseable pero detectada y manejada).
     */
    pwm_hw->intr = (1u << DAC_PWM_SLICE);
 
    /* ── 2. Verificar validez del buffer ─────────────────────────────────── */
    /*
     * Core 0 pone wave_precalc_done = FALSE al inicio de signal_precalculate().
     * Si esto ocurre entre dos wrap events:
     *   - El handler detecta FALSE aquí.
     *   - Resetea dac_sample_idx = 0 para que al reanudarse la onda empiece
     *     desde la muestra 0 (evita artefacto de fase al cambiar parámetros).
     *   - Retorna sin escribir al DAC (el pin queda en su último valor).
     * Cuando Core 0 termine y ponga TRUE, el siguiente wrap disparará el
     * handler nuevamente y continuará normalmente desde idx=0.
     */
    if (!wave_precalc_done) {
        dac_sample_idx = 0U;
        return;
    }
 
    /* ── 3. Escribir muestra al DAC ──────────────────────────────────────── */
    /*
     * gpio_put_masked es una función inline del SDK que compila a:
     *   sio_hw->gpio_out = (sio_hw->gpio_out & ~mask) | (value & mask)
     * → Una sola escritura al SIO (Single-Cycle IO), latencia 1 ciclo.
     *
     * DAC_GPIO_MASK (0xFF) garantiza que SOLO se modifican GPIO 0-7.
     * Los pines del LCD (GPIO 10-15) y teclado (GPIO 16-26) no se alteran.
     * onda_lista_para_dac[i] almacena el valor de 8 bits en los bits 0-7;
     * los bits 31-8 son siempre 0 (establecido en signal_precalculate).
     */
    gpio_put_masked(DAC_GPIO_MASK, onda_lista_para_dac[dac_sample_idx]);
 
    /* ── 4. Avanzar índice cíclico (AND bit a bit, sin UDIV) ─────────────── */
    /*
     * (idx + 1) & 0xFF ≡ (idx + 1) % 256  para idx ∈ [0..255].
     * Genera un ANDS de un ciclo en Thumb-2, sin instrucción de división.
     * Funciona porque WAVE_SAMPLES = 256 = 2^8 (potencia de 2 exacta).
     */
    dac_sample_idx = (dac_sample_idx + 1U) & 0xFFU;
}