/* servo_test.c
 *
 * Smart Lock System — Servo Motor 硬體功能測試
 *
 * 硬體接線：
 *   PTA5 (TPM0_CH2) ─────────── Servo Signal (橘/黃線，PWM 僅吃微安培)
 *   外部 5V 電池 / 電源 ──────── Servo VCC   (紅線)
 *   外部電源 GND ─┬──────────── Servo GND   (棕/黑線)
 *                 └────────────── 板子 GND   (共地，訊號參考點必須一致)
 *
 *   ⚠️ 嚴禁從 FRDM 板的 3.3V 供電 servo，啟動瞬間可達 1A，會燒 LDO。
 *
 * PWM 計算：
 *   TPM_clk = OSCERCLK / 4 = 8MHz / 4 = 2MHz    (PS = log2(4) = 2)
 *   週期    = 2MHz / 50Hz  = 40000 ticks
 *   MOD     = 39999                              → 對應 50Hz servo 標準頻率
 *
 *   脈波寬度 → 角度：
 *     1.0 ms = 2000 ticks  → 0°
 *     1.5 ms = 3000 ticks  → 90°  (中立位置)
 *     2.0 ms = 4000 ticks  → 180°
 */

#include <MKL46Z4.h>
#include "led.h"

#define SERVO_PIN            5          // PTA5
#define SERVO_CH             2          // TPM0_CH2
#define TPM_PRESCALER_LOG2   2          // PS = log2(4) = 2 → 除以 4
#define TPM_MOD_VAL          39999      // 2MHz / 50Hz - 1 = 39999

#define POS_0_DEG            2000       // 1.0 ms
#define POS_90_DEG           3000       // 1.5 ms (中立)
#define POS_180_DEG          4000       // 2.0 ms

void Servo_Init(void) {
    // 1. 開啟 Port A 與 TPM0 的時脈閘
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    // 2. 啟用 OSCERCLK 輸出 (前提是 set15MHz() 已啟動外部晶振)
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    // 3. 設定 PTA5 為 ALT3 (TPM0_CH2)
    PORTA->PCR[SERVO_PIN] = PORT_PCR_MUX(3);

    // 4. 選擇 TPM 時脈源：OSCERCLK (8MHz)
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    // 5. 暫停 TPM0 再改參數 (避免計數器寫入衝突)
    TPM0->SC = 0;

    // 6. 設定週期上限：MOD = 39999 → 對應 50Hz
    TPM0->MOD = TPM_MOD_VAL;

    // 7. Channel 2 設為邊緣對齊 PWM (Edge-aligned, High-true)
    TPM0->CONTROLS[SERVO_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;

    // 8. 初始位置：90° (1.5ms 脈波)
    TPM0->CONTROLS[SERVO_CH].CnV = POS_90_DEG;

    // 9. 啟動 TPM0：CMOD=01 (internal clock), PS=2 (除以 4)
    TPM0->SC = TPM_SC_CMOD(1) | TPM_SC_PS(TPM_PRESCALER_LOG2);
}

// 更新 servo 目標角度 (只改 CnV，不重設 TPM)
static inline void servo_set(uint16_t ticks) {
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

int main(void) {
    led_init();       // 啟動 15MHz 系統時脈 + 啟動外部 8MHz 晶振
    Servo_Init();     // PTA5 開始輸出 50Hz PWM，馬達轉到 90°
    delay(1000);      // 給 servo 1 秒到位

    // 來回擺動測試極限角度
    while (1) {
        servo_set(POS_0_DEG);     // 0°
        delay(1000);
        servo_set(POS_90_DEG);    // 90°
        delay(1000);
        servo_set(POS_180_DEG);   // 180°
        delay(1000);
        servo_set(POS_90_DEG);    // 90° 回中立
        delay(1000);
    }
    return 0;
}
