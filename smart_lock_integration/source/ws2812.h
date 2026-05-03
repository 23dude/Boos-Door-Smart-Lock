/*
 * ws2812.h — WS2812B 序列 LED 介面(48 MHz integration 版)
 *
 * 從 Lab 2 Part 4 的 led.h 移植精簡。只保留 WS2812B 序列 LED 必要部分,
 * 不包含 lab2 的外接 RGB LED (PTE2/PTE6/PTE16) 與 PWM ISR。
 *
 * 硬體:
 *   PTE3 (ALT1 = GPIO output) → WS2812B Data In
 *   ws2812_init() 會自行 mux PTE3,不需在 BOARD_InitPins() 加東西
 *
 * 用法:
 *     grb32_t color = { .red=64, .green=0, .blue=0, .pad=0 };
 *     ws2812_init();
 *     set_led(color);              // 點亮第一顆
 *     grb32_t two[2] = { ... };
 *     set_leds(two, 2);            // daisy-chain 兩顆
 *     leds_off(2);                 // 全部關掉
 */

#ifndef _WS2812_H_
#define _WS2812_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GRB 24-bit 顏色,以 32-bit 結構傳值(M0+ R0 一次帶完整個 register)
 * Memory layout (little-endian):
 *   byte0 = blue   (LSB)
 *   byte1 = red
 *   byte2 = green
 *   byte3 = pad    (ASM 用 LSLS #8 推掉)
 * ASM 內 LSLS #8 後 G7 對齊到 bit 31,然後 MSB-first 送 24 bits。
 */
typedef struct {
    uint8_t blue;
    uint8_t red;
    uint8_t green;
    uint8_t pad;
} grb32_t;

/* 初始化 PTE3 為 GPIO output、idle low。
 * 必須在第一次呼叫 set_led 之前呼叫一次。
 */
void ws2812_init(void);

/* 寫一顆 LED。在 ASM 內實作(ws2812_lowlevel.s),時序硬編碼到 48 MHz。 */
extern void set_led(grb32_t rgb_val);

/* daisy-chain 多顆 LED,從第一顆開始依序送。 */
void set_leds(grb32_t *vals, uint32_t num_led);

/* 把多顆 LED 全部送黑色(關燈)。 */
void leds_off(uint32_t num_led);

#ifdef __cplusplus
}
#endif

#endif /* _WS2812_H_ */
