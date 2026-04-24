/* pta12_pin_test.c
 *
 * PTA12 焊接驗證 (Pin Sanity Check)
 *
 * 目的：把 PTA12 當成最簡單的 GPIO 輸出，以 2Hz 緩慢切換 HIGH/LOW。
 *       如果外接 LED 會閃爍 → 焊接正常、pin 沒壞、MUX=1 GPIO 路徑可用。
 *       如果 LED 不閃 → 焊接問題、pin 損壞、或基板連接有誤。
 *
 * 這支程式完全不碰 TPM / PWM / MUX(3)，是最乾淨的硬體驗證。
 *
 * 接線：
 *   PTA12 ── 330Ω 電阻 ── LED 正極 ── LED 負極 ── GND
 *   (或直接用三用電表量 PTA12 對 GND 的電壓，應該每 0.25 秒切換 0V ↔ 3.3V)
 *
 * 測試成功後，再把檔案從專案移除，改回編譯 buzzer_test.c。
 */

#include <MKL46Z4.h>
#include "led.h"

#define BUZZER_PIN   12      // PTA12

void PTA12_GPIO_Init(void) {
    // 1. 開啟 Port A 時脈閘
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;

    // 2. 設定 PTA12 為 GPIO (MUX=1)
    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(1);

    // 3. 設為輸出方向
    PTA->PDDR |= (1 << BUZZER_PIN);

    // 4. 初始狀態為 LOW
    PTA->PCOR = (1 << BUZZER_PIN);
}

int main(void) {
    led_init();          // 設定 15MHz 系統時脈 (delay() 正確運作所需)
    PTA12_GPIO_Init();

    while (1) {
        PTA->PSOR = (1 << BUZZER_PIN);   // PTA12 = HIGH
        delay(250);                       // 250 ms
        PTA->PCOR = (1 << BUZZER_PIN);   // PTA12 = LOW
        delay(250);
        // 同時翻轉板載綠燈，確認程式真的在跑 (對照組)
        green_toggle_frdm();
    }
    return 0;
}
