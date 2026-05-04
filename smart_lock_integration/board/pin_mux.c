/*
 * pin_mux.c — Smart Lock Integration
 *
 * Target: FRDM-KL46Z (MKL46Z256VLL4)
 *
 * Pin assignments per Pin 分配筆記 (2026-04-22 + 2026-04-23 補入 IMU/LCD):
 *   - UART0 (Debug PRINTF):  PTA1(RX) PTA2(TX)             [ALT2]
 *   - SPI1 (MFRC522):        PTD4(CS-GPIO) PTD5(SCK) PTD6(MOSI) PTD7(MISO)
 *   - I2C0 (MMA8451Q):       PTE24(SCL) PTE25(SDA)         [ALT5]
 *   - GPIO IRQ inputs:       PTA13(RFID, falling)
 *                            PTC9 (Reed,  falling edge)
 *                            PTC5 (IMU INT1, falling) — 整合 IMU 時啟用
 *   - PWM:                   PTA5 (Servo  TPM0_CH2)        [ALT3]
 *                            PTE20(Buzzer TPM1_CH0)        [ALT3]   ※ 從 PTA12 搬離 PortA
 *   - Onboard LED:           PTE29 (Red,   active-low)     [ALT1 = GPIO]
 *   - WS2812B serial LED:    PTE3 (DIN, GPIO bit-bang)     [ALT1 = GPIO]
 *                            ※ mux 在 ws2812_init() 內處理,本檔不重設
 *   - SLCD pins:             由 BOARD_InitSLCDPins() 配置 (見檔案末尾)
 *
 * Notes:
 *   - 所有 IRQ 觸發配置 (IRQC) 直接寫入 PCR,不使用 fsl_port 的 struct API
 *     (避免 SDK 版本之間 port_pin_config_t 欄位差異造成的 bug)
 *   - SLCD pin mux 由 init_lcd() 內部的 SLCD_Init() 處理,本檔只開時脈閘
 *   - 整合 IMU 時若使用 PTC5 INT1,需把對應註解區塊取消註解
 */

#include "fsl_common.h"
#include "fsl_port.h"
#include "fsl_clock.h"
#include "pin_mux.h"

/* SOPT5_UART0TXSRC_UART_TX 與 SOPT5_UART0RXSRC_UART_RX 已在 pin_mux.h 定義,
 * 不需在此重複 #define */

void BOARD_InitPins(void)
{
    // =================================================================
    // 1. 開啟所有用到的 Port 時脈閘
    // =================================================================
    CLOCK_EnableClock(kCLOCK_PortA);
    CLOCK_EnableClock(kCLOCK_PortB);
    CLOCK_EnableClock(kCLOCK_PortC);
    CLOCK_EnableClock(kCLOCK_PortD);
    CLOCK_EnableClock(kCLOCK_PortE);

    // =================================================================
    // 2. UART0 — Debug PRINTF 用 (OpenSDA virtual COM)
    // =================================================================
    PORT_SetPinMux(PORTA, 1U, kPORT_MuxAlt2);   /* PTA1  → UART0_RX */
    PORT_SetPinMux(PORTA, 2U, kPORT_MuxAlt2);   /* PTA2  → UART0_TX */

    SIM->SOPT5 = ((SIM->SOPT5 & (~(SIM_SOPT5_UART0TXSRC_MASK | SIM_SOPT5_UART0RXSRC_MASK)))
                  | SIM_SOPT5_UART0TXSRC(SOPT5_UART0TXSRC_UART_TX)
                  | SIM_SOPT5_UART0RXSRC(SOPT5_UART0RXSRC_UART_RX));

    // =================================================================
    // 3. Servo (PTA5 = TPM0_CH2, ALT3) — 50Hz PWM
    // =================================================================
    PORT_SetPinMux(PORTA, 5U, kPORT_MuxAlt3);

    // =================================================================
    // 4. Buzzer (PTE20 = TPM1_CH0, ALT3) — 2kHz PWM
    //    從 PTA12 搬離,避開 PortA 已擁擠的區段;同 channel,程式碼不變
    // =================================================================
    PORT_SetPinMux(PORTE, 20U, kPORT_MuxAlt3);

    // =================================================================
    // 5. RFID IRQ (PTA13 = GPIO + pull-up + falling edge interrupt)
    //    MFRC522 IRQ 腳 active-low,卡片回應時拉低
    // =================================================================
    PORTA->PCR[13] = PORT_PCR_MUX(1)
                   | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                   | PORT_PCR_IRQC(0xA);   /* 1010 = falling edge only */

    // =================================================================
    // 6. SPI1 — MFRC522 通訊
    //    PTD4 故意設成 GPIO (不走 SPI1_PCS0),手動控 CS 確保整個 transaction
    //    CS 維持 LOW (避免 SDK SPI driver 在 multi-byte 之間 toggle CS)
    // =================================================================
    PORT_SetPinMux(PORTD, 4U, kPORT_MuxAsGpio);  /* PTD4 → GPIO (manual CS) */
    PORT_SetPinMux(PORTD, 5U, kPORT_MuxAlt2);    /* PTD5 → SPI1_SCK */
    PORT_SetPinMux(PORTD, 6U, kPORT_MuxAlt2);    /* PTD6 → SPI1_MOSI */
    PORT_SetPinMux(PORTD, 7U, kPORT_MuxAlt2);    /* PTD7 → SPI1_MISO */

    // =================================================================
    // 7. I2C0 — MMA8451Q 加速度計通訊
    //    KL46Z 的 I2C pin 自動走 open-drain,不需 PORT_PCR_ODE_MASK
    //    (KL46 reference manual page 108 footnote)
    // =================================================================
    PORT_SetPinMux(PORTE, 24U, kPORT_MuxAlt5);   /* PTE24 → I2C0_SCL */
    PORT_SetPinMux(PORTE, 25U, kPORT_MuxAlt5);   /* PTE25 → I2C0_SDA */

    // =================================================================
    // 8. Reed Switch (PTC9 = GPIO + pull-up + falling edge interrupt)
    //    Active-LOW: 磁鐵靠近 (門關) → pin 拉低 → falling edge 觸發
    //    20ms debounce 後讀 PDIR 確認電位,過濾假觸發
    // =================================================================
    PORTC->PCR[9] = PORT_PCR_MUX(1)
                  | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                  | PORT_PCR_IRQC(0xA);    /* 1010 = falling edge only */

    // =================================================================
    // 9. IMU INT1 (PTC5 = GPIO + pull-up + falling edge interrupt)
    //    MMA8451Q 的 motion-detect / free-fall 中斷腳
    //    與 Reed switch (PTC9) 共用 PORTC_PORTD_IRQHandler,
    //    ISR 內需分流 ISFR bit 5 vs bit 9
    //
    //    Step 3d 啟用:震動偵測接到 ALARM_VIBRATION
    // =================================================================
    PORTC->PCR[5] = PORT_PCR_MUX(1)
                  | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                  | PORT_PCR_IRQC(0xA);   /* 1010 = falling edge */

    // =================================================================
    // 10. 板載紅燈 (PTE29 = GPIO output, active-low)
    //     Smart Lock 視覺回饋 (解鎖時亮、上鎖時滅)
    // =================================================================
    PORT_SetPinMux(PORTE, 29U, kPORT_MuxAsGpio);

    // =================================================================
    // 11. SLCD pins — Step 2d 整合啟用
    //     LCD_Pxx → 實體 PTx 對應(從 frdmkl46z_slcd example pin_mux.c 抄):
    //       LCD_P7  → PTB7    LCD_P8  → PTB8
    //       LCD_P10 → PTB10   LCD_P11 → PTB11
    //       LCD_P17 → PTB21   LCD_P18 → PTB22   LCD_P19 → PTB23
    //       LCD_P37 → PTC17   LCD_P38 → PTC18
    //       LCD_P40 → PTD0
    //       LCD_P52 → PTE4    LCD_P53 → PTE5
    //     全部用 kPORT_PinDisabledOrAnalog (MUX=0),SLCD peripheral 自動接管
    // =================================================================
    PORT_SetPinMux(PORTB, 7U,  kPORT_PinDisabledOrAnalog);   /* LCD_P7  */
    PORT_SetPinMux(PORTB, 8U,  kPORT_PinDisabledOrAnalog);   /* LCD_P8  */
    PORT_SetPinMux(PORTB, 10U, kPORT_PinDisabledOrAnalog);   /* LCD_P10 */
    PORT_SetPinMux(PORTB, 11U, kPORT_PinDisabledOrAnalog);   /* LCD_P11 */
    PORT_SetPinMux(PORTB, 21U, kPORT_PinDisabledOrAnalog);   /* LCD_P17 */
    PORT_SetPinMux(PORTB, 22U, kPORT_PinDisabledOrAnalog);   /* LCD_P18 (COM4) */
    PORT_SetPinMux(PORTB, 23U, kPORT_PinDisabledOrAnalog);   /* LCD_P19 (COM3) */
    PORT_SetPinMux(PORTC, 17U, kPORT_PinDisabledOrAnalog);   /* LCD_P37 */
    PORT_SetPinMux(PORTC, 18U, kPORT_PinDisabledOrAnalog);   /* LCD_P38 */
    PORT_SetPinMux(PORTD, 0U,  kPORT_PinDisabledOrAnalog);   /* LCD_P40 (COM1) */
    PORT_SetPinMux(PORTE, 4U,  kPORT_PinDisabledOrAnalog);   /* LCD_P52 (COM2) */
    PORT_SetPinMux(PORTE, 5U,  kPORT_PinDisabledOrAnalog);   /* LCD_P53 */
}
