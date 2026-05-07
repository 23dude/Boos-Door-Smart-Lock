/*
 * ws2812.c — WS2812B serial LED C-side helpers (48 MHz integration build)
 *
 * Pairs with ASM: ws2812_lowlevel.s (set_led)
 *
 * Notes:
 *   - set_led is an atomic bit-bang (~1.48 µs/bit × 24 bits ≈ 35 µs total).
 *     Any ISR preempting it will glitch the timing. Wrap with
 *     __disable_irq() / __enable_irq() if strict timing is required.
 *   - WS2812B needs >= 50 µs LOW to latch. The for-loop gap inside
 *     set_leds() is only a few µs, so daisy-chain isn't mis-latched mid-frame;
 *     after the last LED, the line idles LOW and data latches ~50 µs later.
 */

#include "fsl_common.h"
#include "ws2812.h"

/* PTE3 (matches PTE_PSOR / PTE_PCOR used in ASM) */
#define WS2812_PIN  3U

void ws2812_init(void)
{
    /* PortE clock gate (usually opened by BOARD_InitPins; defensive re-open) */
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;

    /* PTE3 -> ALT1 (GPIO); clear other fields (no pull, standard drive) */
    PORTE->PCR[WS2812_PIN] = PORT_PCR_MUX(1);

    /* GPIO direction: output */
    PTE->PDDR |= (1U << WS2812_PIN);

    /* Idle LOW at boot (required by WS2812B latch logic) */
    PTE->PCOR = (1U << WS2812_PIN);

    /* Latch reset delay
     * WS2812B spec: DIN must be LOW > 50 µs before the first bit (some
     * clones need > 280 µs). Without this, power-on noise on the floating
     * line leaves the chain mid-frame, and the first set_led's 24 bits get
     * interpreted as the tail of a previous frame -> LED1 color mismatch
     * (typical symptom: LED1 green / LED2 red, because R-byte bits land in
     * the G-byte slot). Waiting ~1 ms here resets the whole chain cleanly.
     * Calibration: single-threaded (System_Init_All) volatile loop ~5 cycles/iter
     *   -> 5000 iter × 5 / 48 MHz ≈ 520 µs. Plenty of margin. */
    for (volatile uint32_t i = 0; i < 5000U; i++) { }
}

void set_leds(grb32_t *vals, uint32_t num_led)
{
    /* Daisy-chain: the first LED consumes the first 24 bits, then forwards
     * subsequent bits to the next via its own D-out. As long as the C-loop
     * gap between set_led calls stays < 50 µs, no mid-frame latch happens. */
    for (uint32_t i = 0; i < num_led; i++) {
        set_led(vals[i]);
    }
}

void leds_off(uint32_t num_led)
{
    grb32_t off = { 0, 0, 0, 0 };
    for (uint32_t i = 0; i < num_led; i++) {
        set_led(off);
    }
}
