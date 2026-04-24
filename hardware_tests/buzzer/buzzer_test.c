/* buzzer_test.c
 *
 * Smart Lock System — Passive Buzzer 硬體功能測試
 *
 * 硬體接線：
 *   PTA12 (TPM1_CH0) ── NPN 電晶體 Base ── (電晶體開關蜂鳴器到 GND)
 *   PTA12 輸出 2kHz 方波 PWM 驅動 buzzer 發聲。
 *
 * 時脈策略：
 *   使用 OSCERCLK (外部 8MHz 晶振) 當 TPM 時脈源。
 *   優點：頻率固定、與 core clock 解耦、MOD 計算簡單，與 set15MHz/set48MHz 切換無關。
 *
 * PWM 計算：
 *   TPM_clk = 8 MHz，不分頻 (PS=0)
 *   目標頻率 2 kHz → 週期 = 8MHz / 2kHz = 4000 ticks
 *   MOD = 4000 - 1 = 3999
 *   CnV = 2000 (50% duty → 最大音量)
 */

#include <MKL46Z4.h>
#include "led.h"

#define BUZZER_PIN    12           // PTA12
#define PWM_FREQ_HZ   2000
#define OSCER_HZ      8000000
#define TPM_TICKS     (OSCER_HZ / PWM_FREQ_HZ)   // = 4000

void Buzzer_Init(void) {
    // 1. 開啟 Port A 與 TPM1 的時脈閘
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;

    // 2. 啟用 OSCERCLK 輸出 (外部 8MHz 晶振分支給 TPM/周邊使用)
    //    注意：set15MHz() 只啟動晶振給 PLL 用，沒打開 OSCERCLK 這個輸出分支
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    // 3. 設定 PTA12 為 ALT3 (TPM1_CH0) — 注意是 PCR[12] 不是 PCR
    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(3);

    // 4. 選擇 TPM 時脈源：OSCERCLK (外部 8MHz 晶振)
    //    TPMSRC(2) = OSCERCLK，與 core clock 無關，頻率最好預測
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    // 5. 暫停 TPM1 再改參數 (避免計數器寫入衝突)
    TPM1->SC = 0;

    // 6. 設定週期上限：MOD = 3999 → 對應 2kHz
    TPM1->MOD = TPM_TICKS - 1;

    // 7. Channel 0 設為邊緣對齊 PWM (Edge-aligned, High-true)
    //    MSB=1, MSA=0 → Edge-aligned PWM
    //    ELSB=1, ELSA=0 → High-true pulse (計數值 < CnV 時輸出高)
    TPM1->CONTROLS[0].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;

    // 8. Channel 0 比較值 = 50% duty cycle
    TPM1->CONTROLS[0].CnV = TPM_TICKS / 2;

    // 9. 啟動 TPM1：CMOD=01 (internal clock)，PS=0 (不分頻)
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);
}

int main(void) {
    led_init();        // 設定系統時脈 (15MHz) + enable 外部晶振路徑
    Buzzer_Init();     // PTA12 開始輸出 2kHz PWM

    // 蜂鳴器持續發聲，主迴圈進入低功耗
    while (1) {
        __asm volatile ("wfi");
    }
    return 0;
}
