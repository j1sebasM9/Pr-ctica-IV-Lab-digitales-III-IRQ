/**
 * @file    main_multicore.c
 * @brief   LAB5 – Generador de Señales: Arquitectura Full-IRQ.
 *
 * @details Arquitectura Full-IRQ: Core 0 gestiona la UI y el pre-cálculo de la onda, Core 1
 *         se dedica exclusivamente a escribir al DAC en tiempo real, disparado por la IRQ del
 *        wrap del PWM. El pre-cálculo se dispara SOLO cuando el usuario cambia un parámetro, y
 *       el handler de Core 1 protege la integridad del buffer de onda usando wave_precalc_done.
 *       El resultado es un generador de señales con una interfaz de usuario responsiva y un DAC
 *     actualizado con latencia constante y mínima jitter, incluso a frecuencias altas.
 *      
 *
 *  ┌──────────────────────────────────────────────────────────────────────┐
 *  │  CORE 0 – UI + Gestor de Parámetros (IRQ-driven)                   │
 *  │                                                                      │
 *  │  ① kp_alarm_callback()  ← Hardware Alarm 0 (cada 500 µs)           │
 *  │     kp_scan()           FSM asíncrona del teclado                  │
 *  │     menu_process_key()  Actualiza estado del menú                  │
 *  │     g_params_changed    Flag: trigger pre-cálculo diferido          │
 *  │     g_lcd_update_needed Flag: trigger actualización LCD diferida    │
 *  │                                                                      │
 *  │  ② while(1){ __wfi(); } ← Core 0 duerme esperando IRQs             │
 *  │     signal_precalculate()  (solo cuando g_params_changed == true)  │
 *  │     dac_set_frequency()    (solo cuando g_params_changed == true)  │
 *  │     menu_update_display()  (solo cuando g_lcd_update_needed == true)│
 *  └──────────────────────────────┬───────────────────────────────────────┘
 *                                 │  wave_precalc_done (volatile bool)
 *                                 │  onda_lista_para_dac[] (volatile u32[256])
 *                                 │  PWM WRAP event (hardware)
 *                                 ▼
 *  ┌──────────────────────────────────────────────────────────────────────┐
 *  │  CORE 1 – DAC Tiempo-Real (IRQ exclusivo, SRAM)                     │
 *  │                                                                      │
 *  │  irq_set_exclusive_handler(PWM_IRQ_WRAP, dac_pwm_irq_handler)       │
 *  │  irq_set_priority(PWM_IRQ_WRAP, 0xC0)                               │
 *  │  irq_set_enabled(PWM_IRQ_WRAP, true)                                │
 *  │  pwm_set_irq_enabled(DAC_PWM_SLICE, true)                           │
 *  │                                                                      │
 *  │  dac_pwm_irq_handler() [__not_in_flash_func, SRAM]:                 │
 *  │    pwm_hw->intr = BIT;               ← clear flag                  │
 *  │    if (!wave_precalc_done) return;   ← buffer protegido             │
 *  │    gpio_put_masked(MASK, buf[idx]);  ← escritura GPIO, 1 ciclo SIO  │
 *  │    idx = (idx + 1) & 0xFF;          ← avance sin módulo             │
 *  │                                                                      │
 *  │  while(1){ __wfi(); }  ← Core 1 duerme; hardware lo despierta      │
 *  └──────────────────────────────────────────────────────────────────────┘
 *
 * @par ¿Por qué irq_set_exclusive_handler mejora el determinismo?
 *
 *  a) irq_set_handler (compartido):
 *     El SDK registra el callback en una tabla de handlers compartida.
 *     Al dispararse la IRQ, la rutina de despacho recorre la tabla buscando
 *     handlers habilitados. Overhead: 5-10 instrucciones adicionales.
 *     Si otros periféricos comparten PWM_IRQ_WRAP, la cadena se alarga.
 *
 *  b) irq_set_exclusive_handler:
 *     El vector de interrupción del NVIC de Core 1 apunta DIRECTAMENTE a
 *     dac_pwm_irq_handler. No hay tabla de despacho ni búsqueda.
 *     Garantía en tiempo de compilación: no puede haber otro handler
 *     registrado (el SDK hace un assert() en caso de conflicto).
 *     Overhead adicional = 0 instrucciones.
 *
 *  c) __not_in_flash_func:
 *     El handler reside en SRAM (.time_critical). Ningún acceso a XIP.
 *     Elimina la variabilidad de ±14-20 ciclos (±112-160 ns) por cache-miss
 *     de Flash. Resultado: latencia de handler constante y predecible.
 *
 *  d) __wfi() en Core 1:
 *     Entre interrupciones, Core 1 ejecuta WFI (Wait For Interrupt).
 *     El core queda en estado de bajo consumo; el NVIC lo despierta en
 *     ~2-3 ciclos cuando llega el wrap del PWM. Reducción de consumo ≈ 80 %.
 *
 * @par Asignación de pines (sin cambios respecto a LAB4)
 * @code
 *  DAC R-2R 8 bits          : GPIO 0-7
 *  LCD 16x2 (modo 4 bits)   : RS=GPIO10, E=GPIO11, D4=GPIO12..D7=GPIO15
 *  Keypad 4×4 – Filas (out) : GPIO 16, 17, 18, 19
 *  Keypad 4×4 – Cols  (in)  : GPIO 20, 21, 22, 26
 *  PWM metrónomo DAC        : Slice 4 (GPIO 8-9 no conectados)
 *  Hardware Alarm           : Alarm 0 (keypad scan, 500 µs)
 * @endcode
 *
 * @par CMakeLists.txt mínimo
 * @code
 *  target_link_libraries(signal_fullirq
 *      pico_stdlib pico_multicore hardware_pwm hardware_irq m)
 * @endcode
 *
 * @author  Firmware Engineering Lab
 * @version 4.0.0 - LAB5 Full-IRQ
 * @date    2025
 */
 
#include <stdio.h>
#include <stdbool.h>
 
#include "pico/stdlib.h"
#include "pico/multicore.h"         /* multicore_launch_core1(), FIFO          */
#include "hardware/gpio.h"          /* gpio_init_mask(), gpio_put_masked()     */
#include "hardware/pwm.h"           /* pwm_config, pwm_init(), pwm_hw          */
#include "hardware/irq.h"           /* irq_set_exclusive_handler(), irq_set_*  */
#include "hardware/timer.h"         /* hardware_alarm_*, timer_hw              */
#include "pico/time.h"              /* make_timeout_time_us()                  */
 
#include "signal_generator.h"
#include "LCD_16x2_H.h"
#include "keypad.h"
#include "menu.h"
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Asignación de pines
 * ══════════════════════════════════════════════════════════════════════════*/
 
#define LCD_RS_PIN   10U
#define LCD_E_PIN    11U
#define LCD_D4_PIN   12U
#define LCD_D5_PIN   13U
#define LCD_D6_PIN   14U
#define LCD_D7_PIN   15U
 
static const uint8_t KP_ROW_PINS[KP_ROWS] = {16U, 17U, 18U, 19U};
static const uint8_t KP_COL_PINS[KP_COLS] = {20U, 21U, 22U, 26U};
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Temporizador de escaneo de teclado (Hardware Alarm 0 – Core 0)
 * ══════════════════════════════════════════════════════════════════════════*/
 
/**
 * @brief Número de alarma hardware usada para el escaneo del teclado.
 * @note  Alarma 0 disponible
 */
#define KP_ALARM_NUM        0U
 
/**
 * @brief Período de escaneo del teclado en microsegundos.
 *
 * @details 500 µs = 2 kHz de tasa de llamada a kp_scan().
 *          Un ciclo completo de la FSM del teclado (4 filas × 3 fases) toma
 *          múltiples llamadas; 500 µs por llamada es suficiente para completar
 *          el ciclo completo en << 50 ms (ventana de debounce).
 *
 *          Overhead de la callback en la alarma: < 5 µs en caso normal,
 *          < 50 µs cuando hay cambio de parámetros (signal_precalculate llama
 *          a float×256, pero solo en eventos de usuario, ~1 vez por segundo).
 */
#define KP_SCAN_PERIOD_US   500U
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  Estado global compartido entre alarma (IRQ) y main loop (Core 0)
 * ══════════════════════════════════════════════════════════════════════════*/
 
/** @brief Instancia global del teclado (accedida en kp_alarm_callback). */
static keypad_t g_keypad;
 
/** @brief Instancia global del menú (accedida en kp_alarm_callback y main). */
static menu_t   g_menu;
 
/** @brief Instancia global del LCD (accedida en menu_update_display desde main). */
static lcd_t    g_lcd;
 
/**
 * @brief Flag: Core 0 debe llamar a signal_precalculate() + dac_set_frequency().
 *
 * @details Seteado por kp_alarm_callback() cuando menu.params_changed == true.
 *          Leído y limpiado en el main loop (deferred processing).
 *          volatile: impide que el compilador cache el valor en registro entre
 *          la escritura en la ISR y la lectura en el main loop.
 */
static volatile bool g_params_changed    = false;
 
/**
 * @brief Flag: Core 0 debe llamar a menu_update_display() (operación bloqueante).
 *
 * @details Seteado por kp_alarm_callback() cuando menu.needs_display_update == true.
 *          Leído y limpiado en el main loop.
 *          La actualización del LCD (protocolo HD44780, ~5-10 ms) se hace en el
 *          main loop, NO en la ISR, para no bloquear la alarma del teclado.
 */
static volatile bool g_lcd_update_needed = false;
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  CORE 0 – Callback de la alarma hardware (escaneo del teclado)
 *
 *  Esta función se ejecuta en el contexto de la IRQ del temporizador hardware.
 *  Realiza SOLO operaciones rápidas y no-bloqueantes:
 *    • kp_scan():        < 500 ns por llamada (FSM asíncrona).
 *    • menu_process_key(): < 1 µs (lógica de switch/case pura).
 *    • flag assignments:   1 ciclo cada una.
 *
 *  Las operaciones bloqueantes (signal_precalculate ~40 µs,
 *  menu_update_display ~10 ms) se difieren al main loop mediante flags.
 * ══════════════════════════════════════════════════════════════════════════*/
 
static void kp_alarm_callback(uint alarm_num)
{
    /* ── 1. Re-armar la alarma para el siguiente período ─────────────────── */
    /*
     * hardware_alarm_set_target() recalcula el tiempo objetivo relativo al
     * instante actual (make_timeout_time_us). Esto asegura que la tasa de
     * escaneo sea constante incluso si la callback tardó más de lo esperado
     * (por ejemplo, por un cambio de parámetros inusual).
     *
     * Equivalente al patrón de access_sys.c:
     *   timer_hw->alarm[n] = (uint32_t)(time_us_64() + periodo);
     *   timer_hw->intr     = (1u << n);
     */
    hardware_alarm_set_target(alarm_num,
                              make_timeout_time_us(KP_SCAN_PERIOD_US));
 
    /* ── 2. Ejecutar una transición de la FSM del teclado ────────────────── */
    /*
     * kp_scan() realiza exactamente una transición de estado (ACTIVATE / WAIT /
     * READ). Llamarla desde la alarma convierte el super-loop de polling en un
     * esquema dirigido por hardware, sin ningún sleep_us().
     */
    kp_scan(&g_keypad);
 
    /* ── 3. Procesar tecla si está disponible ────────────────────────────── */
    if (kp_has_key(&g_keypad)) {
        char key = kp_get_key(&g_keypad);
        menu_process_key(&g_menu, key);
    }
 
    /* ── 4. Elevar flags para trabajo diferido ───────────────────────────── */
    /*
     * menu.params_changed es TRUE si el usuario confirmó un cambio de
     * frecuencia, amplitud, DC o tipo de onda. Se limpia aquí para evitar
     * que una segunda pulsación rápida lo sobre-escriba antes de que el
     * main loop lo procese.
     */
    if (g_menu.params_changed) {
        g_menu.params_changed = false;
        g_params_changed      = true;
    }
 
    /*
     * menu.needs_display_update es TRUE cuando la pantalla debe refrescarse.
     * La actualización del LCD NO se hace aquí (es bloqueante ~10 ms).
     * El main loop la procesa después de __wfi().
     */
    if (g_menu.needs_display_update) {
        g_lcd_update_needed = true;
    }
}
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  CORE 1 – Punto de entrada (configura IRQ DAC y entra en WFI)
 *
 *  Esta función es lanzada por multicore_launch_core1() desde Core 0.
 *  Configura el handler de interrupción PWM en el NVIC de Core 1 y luego
 *  entra en un bucle de bajo consumo. Todo el trabajo real lo hace el handler.
 *
 *  Orden CRÍTICO de inicialización (garantizado por sincronización FIFO):
 *    1. irq_set_exclusive_handler → handler registrado en vector de Core 1
 *    2. irq_set_priority          → nivel de prioridad NVIC de Core 1
 *    3. irq_set_enabled           → NVIC de Core 1 acepta esta IRQ
 *    4. pwm_set_irq_enabled       → PWM INTE bit habilitado (global hw)
 *    5. FIFO push                 → señal a Core 0: "listo, puedes iniciar PWM"
 *    6. while(1){ __wfi(); }      → Core 1 duerme, despertado por cada wrap
 * ══════════════════════════════════════════════════════════════════════════*/
 
static void core1_entry(void)
{
    /* ── 1. Registrar handler exclusivo en el NVIC de Core 1 ─────────────── */
    /*
     * irq_set_exclusive_handler() hace dos cosas:
     *   a) Escribe la dirección de dac_pwm_irq_handler en la tabla de vectores
     *      de interrupción de Core 1 (RAM, dirección apuntada por VTOR).
     *   b) Verifica que no haya un handler previo (assert() en caso de conflicto).
     *
     * Al ser "exclusivo", el NVIC salta directamente a dac_pwm_irq_handler
     * sin overhead de despacho. La función está en SRAM (__not_in_flash_func),
     * por lo que el acceso al vector y la ejecución son 100 % desde RAM.
     *
     * COMPARATIVA con irq_set_handler (compartido):
     *   Compartido: NVIC → dispatch_table_walk() → handler()  (~10 ciclos extra)
     *   Exclusivo:  NVIC → handler()                          (0 ciclos extra)
     */
    irq_set_exclusive_handler(PWM_IRQ_WRAP, dac_pwm_irq_handler);
 
    /* ── 2. Configurar prioridad de la IRQ en Core 1 ─────────────────────── */
    /*
     * El RP2040 implementa 2 bits de prioridad NVIC (4 niveles: 0x00, 0x40,
     * 0x80, 0xC0). En Cortex-M0+, un MENOR número = MAYOR prioridad hardware.
     * 0xC0 = nivel 3 = prioridad más baja del hardware.
     *
     * Esto es correcto aquí porque Core 1 tiene ÚNICAMENTE esta IRQ.
     * No existe ninguna otra fuente de interrupción compitiendo en Core 1,
     * por lo que el nivel de prioridad es irrelevante para la exclusividad
     * pero se establece explícitamente para documentar la intención y seguir
     * la convención de access_sys.c (coherencia arquitectural del proyecto).
     */
    irq_set_priority(PWM_IRQ_WRAP, 0xC0);
 
    /* ── 3. Habilitar la IRQ en el NVIC de Core 1 ────────────────────────── */
    /*
     * irq_set_enabled() escribe en el registro NVIC_ISER (Interrupt Set-Enable
     * Register) del Core 1. A diferencia de Core 0, este registro es
     * per-core: habilitarlo aquí solo afecta a Core 1.
     */
    irq_set_enabled(PWM_IRQ_WRAP, true);
 
    /* ── 4. Habilitar la fuente de interrupción en el periférico PWM ──────── */
    /*
     * pwm_set_irq_enabled() escribe en el registro PWM->INTE (global, compartido
     * por ambos cores). Habilitar el bit del slice 4 permite que el hardware
     * genere el evento de interrupción en cada wrap del contador.
     *
     * NOTA: Este registro global solo controla si el periférico GENERA el
     * evento. Que el evento llegue al Core 1 (y no al Core 0) depende de que
     * irq_set_enabled() haya sido llamado en Core 1 (paso 3) y NO en Core 0.
     */
    pwm_set_irq_enabled(DAC_PWM_SLICE, true);
 
    /* ── 5. Señalizar a Core 0 que Core 1 está listo ─────────────────────── */
    /*
     * Core 0 espera bloqueado en multicore_fifo_pop_blocking() hasta recibir
     * este token. Solo después de recibirlo Core 0 llama a dac_set_frequency()
     * para habilitar el PWM. Esto garantiza que el handler esté registrado
     * ANTES de que llegue el primer wrap event.
     *
     * El FIFO del multicore actúa como barrera de memoria: todas las escrituras
     * de Core 1 anteriores a push_blocking() son visibles a Core 0 después de
     * pop_blocking().
     */
    multicore_fifo_push_blocking(0xDAC1DEADUL);
 
    /* ── 6. Bucle de bajo consumo ────────────────────────────────────────── */
    /*
     * __wfi() (Wait For Interrupt) coloca el core en estado de bajo consumo.
     * El NVIC lo despierta en ~2-3 ciclos al detectar el flag de wrap del PWM.
     * Después de ejecutar dac_pwm_irq_handler(), Core 1 retorna aquí y vuelve
     * a dormirse hasta el próximo tick de muestreo.
     *
     * Consumo estimado vs LAB4 (tight-loop continuo):
     *   LAB4 Polling: Core 1 al 100 % de CPU, ~50-80 mA (estimado)
     *   LAB5 Full-IRQ: Core 1 al ~1-2 % de CPU activa, ~10-15 mA (estimado)
     */
    while (true) {
        __wfi();
    }
}
 
/* ═══════════════════════════════════════════════════════════════════════════
 *  MAIN – Core 0 (Punto de entrada del programa)
 * ══════════════════════════════════════════════════════════════════════════*/
 
int main(void)
{
    /* ── 0. Inicialización del sistema ──────────────────────────────────── */
    stdio_init_all();
 
    /* ── 1. Generar tablas base de onda en RAM (libm, una sola vez) ─────── */
    signal_generator_int();
 
    /* ── 2. Configurar GPIO 0-7 como salidas del DAC R-2R ───────────────── */
    gpio_init_mask(DAC_GPIO_MASK);
    gpio_set_dir_out_masked(DAC_GPIO_MASK);
    gpio_put_masked(DAC_GPIO_MASK, 0U);
 
    /* ── 3. Inicializar el slice PWM como temporizador puro ─────────────── */
    /*
     * Modo free-running, sin salida GPIO activa. WRAP y DIVISOR serán
     * configurados por dac_set_frequency() DESPUÉS de que Core 1 esté listo.
     * pwm_init con enable=false: el PWM queda configurado pero detenido.
     */
    pwm_config pwm_cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_mode(&pwm_cfg, PWM_DIV_FREE_RUNNING);
    pwm_config_set_phase_correct(&pwm_cfg, false);
    pwm_init(DAC_PWM_SLICE, &pwm_cfg, false);
 
    /* ── 4. Inicializar LCD 16×2 ────────────────────────────────────────── */
    lcd_init(&g_lcd,
             LCD_RS_PIN, LCD_E_PIN,
             LCD_D4_PIN, LCD_D5_PIN, LCD_D6_PIN, LCD_D7_PIN);
 
    /* ── 5. Inicializar teclado matricial (FSM asíncrona) ───────────────── */
    kp_init(&g_keypad, KP_ROW_PINS, KP_COL_PINS, KP_DEBOUNCE_US);
 
    /* ── 6. Inicializar FSM del menú (params_changed = true por defecto) ── */
    menu_init(&g_menu);
 
    /* ── 7. Pre-cálculo inicial ─────────────────────────────────────────── */
    /*
     * Llena onda_lista_para_dac[] y pone wave_precalc_done = true.
     * DEBE hacerse antes de lanzar Core 1 para que el primer handler
     * encuentre un buffer válido.
     */
    signal_precalculate(g_menu.params.wave,
                        g_menu.params.amplitude,
                        g_menu.params.dc_level);
 
    g_menu.params_changed       = false;
    g_menu.needs_display_update = true;
 
    /* ── 8. Lanzar Core 1 y esperar confirmación de listo ───────────────── */
    /*
     * Secuencia de arranque sincronizada:
     *   Core 0 lanza Core 1 → Core 1 registra IRQ + habilita → Core 1 push FIFO
     *   Core 0 espera FIFO  → Core 0 recibe token → Core 0 inicia PWM
     *
     * Este orden garantiza que el handler de interrupción esté registrado
     * en Core 1 ANTES de que el PWM empiece a generar wrap events.
     * Sin esta sincronización, los primeros ticks del PWM no tendrían handler
     * (la tabla de vectores de Core 1 apuntaría al handler por defecto del SDK).
     */
    multicore_launch_core1(core1_entry);
    (void)multicore_fifo_pop_blocking();    /* Esperar: Core 1 listo */
 
    /* ── 9. Configurar frecuencia e iniciar el PWM ──────────────────────── */
    /*
     * dac_set_frequency() recalcula WRAP/DIV y habilita el PWM.
     * A partir de aquí, Core 1 empieza a recibir IRQs del PWM metrónomo
     * y a escribir muestras al DAC en cada interrupción de wrap.
     */
    dac_set_frequency(g_menu.params.freq_hz);
 
    /* ── 10. Mostrar pantalla inicial en el LCD ─────────────────────────── */
    menu_update_display(&g_menu, &g_lcd);
    g_lcd_update_needed = false;
 
    /* ── 11. Configurar la alarma hardware para el escaneo del teclado ──── */
    /*
     * Alarma 0 del timer hardware del RP2040.
     * La callback kp_alarm_callback() se registra mediante el SDK y se llama
     * automáticamente cada KP_SCAN_PERIOD_US (500 µs).
     *
     * Dentro de kp_alarm_callback() se re-arma la alarma (repeating-like),
     * igual al patrón de access_sys.c con timer_hw->alarm[n].
     *
     * Prioridad: la IRQ del timer tiene prioridad por defecto (0x80 en SDK).
     * Coexiste sin problemas con el PWM_IRQ_WRAP de Core 1, que está en un
     * NVIC diferente.
     */
    hardware_alarm_claim(KP_ALARM_NUM);
    hardware_alarm_set_callback(KP_ALARM_NUM, kp_alarm_callback);
    hardware_alarm_set_target(KP_ALARM_NUM,
                              make_timeout_time_us(KP_SCAN_PERIOD_US));
 
    /* ══════════════════════════════════════════════════════════════════════
     *  MAIN LOOP – CORE 0 (bajo consumo + trabajo diferido no-bloqueante)
     *
     *  __wfi() coloca Core 0 en estado de espera de interrupción.
     *  Es despertado por la alarma del teclado (cada 500 µs) u otras IRQs.
     *  Después de wakeup, verifica los flags y procesa las tareas diferidas:
     *
     *    g_params_changed = true:
     *      → signal_precalculate(): ~40 µs (float×256, solo en cambios)
     *      → dac_set_frequency():  < 5 µs (solo escrituras de registros PWM)
     *
     *    g_lcd_update_needed = true:
     *      → menu_update_display(): ~5-10 ms (protocolo HD44780 bloqueante)
     *        Core 1 sigue generando la señal sin interrupciones durante este tiempo.
     *
     *  Este bucle NO es un super-loop de polling: el trabajo real lo inician
     *  las interrupciones. __wfi() garantiza que Core 0 solo consuma CPU
     *  cuando tiene trabajo pendiente.
     * ═════════════════════════════════════════════════════════════════════ */
    while (true) {
 
        /* ── A. Dormir hasta la próxima interrupción ────────────────────── */
        __wfi();
 
        /* ── B. Pre-cálculo diferido (solo cuando el usuario cambió params) */
        /*
         * signal_precalculate() y dac_set_frequency() usan float y toman
         * ~45 µs en total. Hacerlo fuera de la ISR evita bloquear la alarma
         * del teclado durante ese tiempo.
         *
         * Durante signal_precalculate():
         *   wave_precalc_done cae a FALSE → Core 1 recibe IRQs pero retorna
         *   sin escribir al DAC (el pin mantiene su último valor).
         * Al finalizar:
         *   wave_precalc_done sube a TRUE → Core 1 reanuda desde idx=0.
         */
        if (g_params_changed) {
            g_params_changed = false;
 
            signal_precalculate(g_menu.params.wave,
                                g_menu.params.amplitude,
                                g_menu.params.dc_level);
 
            dac_set_frequency(g_menu.params.freq_hz);
        }
 
        /* ── C. Actualización diferida del LCD ──────────────────────────── */
        /*
         * menu_update_display() tarda ~5-10 ms (sleep_us/sleep_ms internos del
         * protocolo HD44780). Hacerla aquí, en el main loop, garantiza que la
         * alarma del teclado siga disparándose normalmente (no la bloquea).
         *
         * En LAB5, la señal DAC es completamente independiente de Core 0:
         * aunque este bloque tome 10 ms, Core 1 sigue ejecutando
         * dac_pwm_irq_handler() sin ningún jitter adicional.
         */
        if (g_lcd_update_needed) {
            g_lcd_update_needed = false;
            menu_update_display(&g_menu, &g_lcd);
        }
 
    } /* fin while(true) – Core 0 */
 
    return 0;   /* Inalcanzable */
}