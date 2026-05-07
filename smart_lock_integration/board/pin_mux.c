/*
 * pin_mux.c — Smart Lock Integration
 *
 * Target: FRDM-KL46Z (MKL46Z256VLL4)
 *
 * Pin assignments per pin allocation notes (2026-04-22 + 2026-04-23 added IMU/LCD):
 *   - UART0 (Debug PRINTF):  PTA1(RX) PTA2(TX)             [ALT2]
 *   - SPI1 (MFRC522):        PTD4(CS-GPIO) PTD5(SCK) PTD6(MOSI) PTD7(MISO)
 *   - I2C0 (MMA8451Q):       PTE24(SCL) PTE25(SDA)         [ALT5]
 *   - GPIO IRQ inputs:       PTA13(RFID, falling)
 *                            PTC9 (Reed,  falling edge)
 *                            PTC5 (IMU INT1, falling) — enabled when IMU is integrated
 *   - PWM:                   PTA5 (Servo  TPM0_CH2)        [ALT3]
 *                            PTE20(Buzzer TPM1_CH0)        [ALT3]   * moved off PTA12 to free PortA
 *   - Onboard LED:           PTE29 (Red,   active-low)     [ALT1 = GPIO]
 *   - WS2812B serial LED:    PTE3 (DIN, GPIO bit-bang)     [ALT1 = GPIO]
 *                            * mux is handled inside ws2812_init(); not reset here
 *   - SLCD pins:             configured by BOARD_InitSLCDPins() (see end of file)
 *
 * Notes:
 *   - All IRQ trigger configurations (IRQC) are written directly to PCR; the
 *     fsl_port struct API is not used (avoids bugs from port_pin_config_t field
 *     differences across SDK versions).
 *   - SLCD pin mux is handled by SLCD_Init() inside init_lcd(); this file only
 *     enables the clock gates.
 *   - When integrating the IMU, uncomment the relevant block to use PTC5 INT1.
 */

#include "fsl_common.h"
#include "fsl_port.h"
#include "fsl_clock.h"
#include "pin_mux.h"

/* SOPT5_UART0TXSRC_UART_TX and SOPT5_UART0RXSRC_UART_RX are already defined in
 * pin_mux.h, so no need to redefine them here. */

void BOARD_InitPins(void)
{
    // =================================================================
    // 1. Enable clock gates for all Ports used
    // =================================================================
    CLOCK_EnableClock(kCLOCK_PortA);
    CLOCK_EnableClock(kCLOCK_PortB);
    CLOCK_EnableClock(kCLOCK_PortC);
    CLOCK_EnableClock(kCLOCK_PortD);
    CLOCK_EnableClock(kCLOCK_PortE);

    // =================================================================
    // 2. UART0 — for Debug PRINTF (OpenSDA virtual COM)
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
    //    Moved off PTA12 to avoid the crowded section of PortA;
    //    same channel, no code change needed.
    // =================================================================
    PORT_SetPinMux(PORTE, 20U, kPORT_MuxAlt3);

    // =================================================================
    // 5. RFID IRQ (PTA13 = GPIO + pull-up + falling edge interrupt)
    //    The MFRC522 IRQ pin is active-low; pulled low when a card responds.
    // =================================================================
    PORTA->PCR[13] = PORT_PCR_MUX(1)
                   | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                   | PORT_PCR_IRQC(0xA);   /* 1010 = falling edge only */

    // =================================================================
    // 6. SPI1 — MFRC522 communication
    //    PTD4 is intentionally configured as GPIO (not SPI1_PCS0) so CS is
    //    controlled manually, keeping CS LOW for the entire transaction
    //    (avoids the SDK SPI driver toggling CS between multi-byte transfers).
    // =================================================================
    PORT_SetPinMux(PORTD, 4U, kPORT_MuxAsGpio);  /* PTD4 → GPIO (manual CS) */
    PORT_SetPinMux(PORTD, 5U, kPORT_MuxAlt2);    /* PTD5 → SPI1_SCK */
    PORT_SetPinMux(PORTD, 6U, kPORT_MuxAlt2);    /* PTD6 → SPI1_MOSI */
    PORT_SetPinMux(PORTD, 7U, kPORT_MuxAlt2);    /* PTD7 → SPI1_MISO */

    // =================================================================
    // 7. I2C0 — MMA8451Q accelerometer communication
    //    KL46Z I2C pins are open-drain by default; PORT_PCR_ODE_MASK is not
    //    needed (see KL46 reference manual page 108 footnote).
    // =================================================================
    PORT_SetPinMux(PORTE, 24U, kPORT_MuxAlt5);   /* PTE24 → I2C0_SCL */
    PORT_SetPinMux(PORTE, 25U, kPORT_MuxAlt5);   /* PTE25 → I2C0_SDA */

    // =================================================================
    // 8. Reed Switch (PTC9 = GPIO + pull-up + falling edge interrupt)
    //    Active-LOW: magnet near (door closed) → pin pulled low → falling edge.
    //    After 20ms debounce, read PDIR to confirm level and filter false triggers.
    // =================================================================
    PORTC->PCR[9] = PORT_PCR_MUX(1)
                  | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                  | PORT_PCR_IRQC(0xA);    /* 1010 = falling edge only */

    // =================================================================
    // 9. IMU INT1 (PTC5 = GPIO + pull-up + falling edge interrupt)
    //    MMA8451Q motion-detect / free-fall interrupt pin.
    //    Shares PORTC_PORTD_IRQHandler with the Reed switch (PTC9);
    //    the ISR must demux ISFR bit 5 vs bit 9.
    //
    //    Enabled in Step 3d: vibration detection wired to ALARM_VIBRATION.
    // =================================================================
    PORTC->PCR[5] = PORT_PCR_MUX(1)
                  | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                  | PORT_PCR_IRQC(0xA);   /* 1010 = falling edge */

    // =================================================================
    // 10. Onboard red LED (PTE29 = GPIO output, active-low)
    //     Smart Lock visual feedback (on when unlocked, off when locked).
    // =================================================================
    PORT_SetPinMux(PORTE, 29U, kPORT_MuxAsGpio);

    // =================================================================
    // 11. SLCD pins — enabled in Step 2d integration
    //     LCD_Pxx → physical PTx mapping (taken from frdmkl46z_slcd example
    //     pin_mux.c):
    //       LCD_P7  → PTB7    LCD_P8  → PTB8
    //       LCD_P10 → PTB10   LCD_P11 → PTB11
    //       LCD_P17 → PTB21   LCD_P18 → PTB22   LCD_P19 → PTB23
    //       LCD_P37 → PTC17   LCD_P38 → PTC18
    //       LCD_P40 → PTD0
    //       LCD_P52 → PTE4    LCD_P53 → PTE5
    //     All use kPORT_PinDisabledOrAnalog (MUX=0); the SLCD peripheral
    //     takes over automatically.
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
