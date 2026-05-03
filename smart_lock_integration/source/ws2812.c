/*
 * ws2812.c — WS2812B 序列 LED C 端輔助(48 MHz integration 版)
 *
 * 對應 ASM:ws2812_lowlevel.s (set_led)
 *
 * 注意:
 *   - 整個 set_led 是 atomic bit-bang(每 bit ~1.48 µs × 24 bits ≈ 35 µs),
 *     期間任何 ISR 搶走 CPU 都會打亂時序 → 呼叫前若需要嚴謹時序,自行
 *     __disable_irq() / __enable_irq() 包起來
 *   - WS2812B 需要 ≥ 50 µs LOW 才會 latch,set_leds() 內 for 迴圈間隔
 *     極短(幾微秒),所以 daisy-chain 不會被誤判;最後一顆送完之後
 *     自然進入 idle LOW,~50µs 後資料 latch 顯示
 */

#include "fsl_common.h"
#include "ws2812.h"

/* PTE3 定義(與 ASM 內 PTE_PSOR / PTE_PCOR 一致) */
#define WS2812_PIN  3U

void ws2812_init(void)
{
    /* PortE clock gate (BOARD_InitPins 通常已開,defensive 再開一次) */
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;

    /* PTE3 → ALT1 (GPIO),其他屬性清掉(無 pull,普通 drive) */
    PORTE->PCR[WS2812_PIN] = PORT_PCR_MUX(1);

    /* GPIO 方向:output */
    PTE->PDDR |= (1U << WS2812_PIN);

    /* 開機 idle LOW(WS2812B latch 用) */
    PTE->PCOR = (1U << WS2812_PIN);

    /* ⭐ Latch reset delay
     * WS2812B 規格:第一次送 bit 前 DIN 必須 LOW > 50 µs (有些 clone 需 > 280 µs),
     * 否則上電浮空時拾取的雜訊會讓鏈路在「frame 中段」狀態,第一個 set_led
     * 送 24 bits 進去會被當成 frame 後段,造成 LED1 顏色錯亂(典型症狀:
     * LED1 綠 / LED2 紅,因為錯位剛好把 R byte 的 bit 跑到 G byte 位置)。
     * 在 init 末段等 ~1 ms 確保整條鏈乾淨重置。
     * 校正:單執行緒 (System_Init_All 階段) volatile loop 約 5 cycles/iter
     *       → 5000 iter × 5 / 48MHz ≈ 520 µs。安全邊際足夠。 */
    for (volatile uint32_t i = 0; i < 5000U; i++) { }
}

void set_leds(grb32_t *vals, uint32_t num_led)
{
    /* daisy-chain:第一顆吃前 24 bits,把後續 bits 透過自家 D-out 接力給下一顆。
     * 只要 set_led 之間的 C 迴圈延遲 < 50 µs,中間不會被 latch 截斷。 */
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
