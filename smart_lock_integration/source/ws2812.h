/*
 * ws2812.h — WS2812B serial LED interface (48 MHz integration build)
 *
 * Trimmed port of Lab 2 Part 4 led.h. Only the WS2812B serial LED parts are
 * kept; lab2's external RGB LED (PTE2/PTE6/PTE16) and PWM ISR are dropped.
 *
 * Hardware:
 *   PTE3 (ALT1 = GPIO output) -> WS2812B Data In
 *   ws2812_init() muxes PTE3 itself; no BOARD_InitPins() change needed.
 *
 * Usage:
 *     grb32_t color = { .red=64, .green=0, .blue=0, .pad=0 };
 *     ws2812_init();
 *     set_led(color);              // light the first LED
 *     grb32_t two[2] = { ... };
 *     set_leds(two, 2);            // daisy-chain two LEDs
 *     leds_off(2);                 // turn all off
 */

#ifndef _WS2812_H_
#define _WS2812_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GRB 24-bit color, passed by 32-bit struct (M0+ R0 carries one full register).
 * Memory layout (little-endian):
 *   byte0 = blue   (LSB)
 *   byte1 = red
 *   byte2 = green
 *   byte3 = pad    (shifted out by LSLS #8 in ASM)
 * ASM does LSLS #8 to align G7 to bit 31, then sends 24 bits MSB-first.
 */
typedef struct {
    uint8_t blue;
    uint8_t red;
    uint8_t green;
    uint8_t pad;
} grb32_t;

/* Init PTE3 as GPIO output, idle low. Must be called once before set_led. */
void ws2812_init(void);

/* Write one LED. Implemented in ASM (ws2812_lowlevel.s), timing hard-coded to 48 MHz. */
extern void set_led(grb32_t rgb_val);

/* Daisy-chain multiple LEDs, sent from the first onwards. */
void set_leds(grb32_t *vals, uint32_t num_led);

/* Send black to every LED (turn all off). */
void leds_off(uint32_t num_led);

#ifdef __cplusplus
}
#endif

#endif /* _WS2812_H_ */
