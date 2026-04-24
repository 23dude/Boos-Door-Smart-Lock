/* servo_test.c
 *
 * Smart Lock System — Servo Motor hardware functional test
 *
 * Wiring:
 *   PTA5 (TPM0_CH2) ─────────── Servo Signal (orange/yellow; PWM only draws microamps)
 *   External 5V battery/supply ── Servo VCC (red)
 *   External supply GND ─┬────── Servo GND (brown/black)
 *                        └────── Board GND  (common ground; the signal
 *                                            reference must match)
 *
 *   WARNING: Never power the servo from the FRDM board's 3.3V rail — the
 *   startup surge can hit 1A and will fry the LDO.
 *
 * PWM calculation:
 *   TPM_clk = OSCERCLK / 4 = 8MHz / 4 = 2MHz    (PS = log2(4) = 2)
 *   Period  = 2MHz / 50Hz  = 40000 ticks
 *   MOD     = 39999                              → 50Hz standard servo frequency
 *
 *   Pulse width → angle:
 *     1.0 ms = 2000 ticks  → 0°
 *     1.5 ms = 3000 ticks  → 90°  (neutral position)
 *     2.0 ms = 4000 ticks  → 180°
 */

#include <MKL46Z4.h>
#include "led.h"

#define SERVO_PIN            5          // PTA5
#define SERVO_CH             2          // TPM0_CH2
#define TPM_PRESCALER_LOG2   2          // PS = log2(4) = 2 → divide by 4
#define TPM_MOD_VAL          39999      // 2MHz / 50Hz - 1 = 39999

#define POS_0_DEG            2000       // 1.0 ms
#define POS_90_DEG           3000       // 1.5 ms (neutral)
#define POS_180_DEG          4000       // 2.0 ms

void Servo_Init(void) {
    // 1. Enable Port A and TPM0 clock gates
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    // 2. Enable OSCERCLK output (assumes set15MHz() has started the external crystal)
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    // 3. Set PTA5 to ALT3 (TPM0_CH2)
    PORTA->PCR[SERVO_PIN] = PORT_PCR_MUX(3);

    // 4. Select the TPM clock source: OSCERCLK (8 MHz)
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    // 5. Halt TPM0 before changing parameters (avoid counter-write conflicts)
    TPM0->SC = 0;

    // 6. Set the period: MOD = 39999 → 50 Hz
    TPM0->MOD = TPM_MOD_VAL;

    // 7. Channel 2: edge-aligned PWM, high-true
    TPM0->CONTROLS[SERVO_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;

    // 8. Initial position: 90° (1.5 ms pulse)
    TPM0->CONTROLS[SERVO_CH].CnV = POS_90_DEG;

    // 9. Start TPM0: CMOD=01 (internal clock), PS=2 (divide by 4)
    TPM0->SC = TPM_SC_CMOD(1) | TPM_SC_PS(TPM_PRESCALER_LOG2);
}

// Update the servo's target angle (only CnV changes, TPM is not reset)
static inline void servo_set(uint16_t ticks) {
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

int main(void) {
    led_init();       // 15 MHz system clock + external 8 MHz crystal
    Servo_Init();     // PTA5 begins outputting 50Hz PWM, motor moves to 90°
    delay(1000);      // Give the servo 1 s to reach position

    // Sweep across the angle limits
    while (1) {
        servo_set(POS_0_DEG);     // 0°
        delay(1000);
        servo_set(POS_90_DEG);    // 90°
        delay(1000);
        servo_set(POS_180_DEG);   // 180°
        delay(1000);
        servo_set(POS_90_DEG);    // back to 90° neutral
        delay(1000);
    }
    return 0;
}
