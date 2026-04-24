/* reed_switch_test.c
 *
 * Smart Lock System — Reed Switch 硬體功能測試
 *
 * 硬體接線：
 *   PTC9  ── Reed Switch ── GND
 *   (啟用內部 pull-up，磁簧開關閉合時拉低 → Either Edge 觸發中斷)
 *
 * 架構：ISR 只通知，主迴圈做 debounce
 *   - ISR 不讀 PDIR，只設旗標 (避開 bounce 中途採樣的 race condition)
 *   - 主迴圈收到旗標後延遲 20ms 讓 bounce 完全穩定，再讀 PDIR 決定燈號
 *   - 低電位 (磁鐵靠近，門關)  → 綠燈亮
 *   - 高電位 (磁鐵離開，門開)  → 綠燈滅
 */

#include <MKL46Z4.h>
#include "led.h"

#define REED_PIN        9
#define DEBOUNCE_MS     20

// ISR 與主迴圈之間的通訊旗標 (volatile：禁止編譯器最佳化掉)
volatile uint8_t reed_event = 0;

void ReedSwitch_Init(void) {
    // 1. 開啟 Port C 的時脈
    SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;

    // 2. 設定 PTC9:
    //    - MUX(1): 設為 GPIO
    //    - PE & PS: 開啟內部上拉電阻 (Pull-up)
    //    - IRQC(11): 雙邊緣觸發中斷 (Either Edge)
    PORTC->PCR[REED_PIN] = PORT_PCR_MUX(1)
                         | PORT_PCR_PE_MASK
                         | PORT_PCR_PS_MASK
                         | PORT_PCR_IRQC(11);

    // 3. 將 PTC9 資料方向設為輸入 (PDDR 對應位元設為 0)
    PTC->PDDR &= ~(1 << REED_PIN);

    // 4. 清除可能殘留的中斷旗標
    PORTC->ISFR = (1 << REED_PIN);

    // 5. 在 NVIC 中啟用 Port C/D 共用中斷向量
    NVIC_EnableIRQ(PORTC_PORTD_IRQn);
}

// Port C 與 Port D 共用的中斷服務常式 (ISR)
// 只設旗標通知主迴圈，不在這裡讀 PDIR (避免 bounce 中途採樣)
void PORTC_PORTD_IRQHandler(void) {
    if (PORTC->ISFR & (1 << REED_PIN)) {
        reed_event = 1;
        PORTC->ISFR = (1 << REED_PIN);  // 寫 1 清除旗標
    }
}

int main(void) {
    led_init();          // 設定 15MHz 系統時脈 + 板載 LED GPIO
    ReedSwitch_Init();   // 設定 PTC9 為雙邊緣中斷輸入

    while (1) {
        if (reed_event) {
            reed_event = 0;
            delay(DEBOUNCE_MS);   // 等 bounce 完全穩定

            // 讀「穩定後」的真實電位
            if (PTC->PDIR & (1 << REED_PIN)) {
                green_off_frdm();   // 高電位 → 磁鐵離開 → 門開
            } else {
                green_on_frdm();    // 低電位 → 磁鐵靠近 → 門關
            }
        }
        // 沒事件時進入低功耗，等下一次中斷喚醒
        __asm volatile ("wfi");
    }

    return 0;
}
