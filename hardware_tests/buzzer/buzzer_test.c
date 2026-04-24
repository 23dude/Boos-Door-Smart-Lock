/* buzzer_test.c
 *
 * Smart Lock System — Passive Buzzer hardware functional test
 *
 * Wiring:
 *   PTA12 (TPM1_CH0) ── NPN transistor base ── (transistor switches the
 *                                               buzzer to GND)
 *   PTA12 outputs a 2 kHz square-wave PWM to drive the buzzer.
 *
 * Clocking strategy:
 *   Use OSCERCLK (external 8 MHz crystal) as the TPM clock source.
 *   Benefits: fixed frequency, decoupled from the core clock, simple MOD
 *   math, and unaffected by switching between set15MHz / set48MHz.
 *
 * PWM calculation:
 *   TPM_clk = 8 MHz, no prescaler (PS=0)
 *   Target frequency 2 kHz → period = 8MHz / 2kHz = 4000 ticks
 *   MOD = 4000 - 1 = 3999
 *   CnV = 2000 (50% duty → maximum volume)
 */

#include <MKL46Z4.h>
#include "led.h"

#define BUZZER_PIN    12           // PTA12
#define PWM_FREQ_HZ   2000
#define OSCER_HZ      8000000
#define TPM_TICKS     (OSCER_HZ / PWM_FREQ_HZ)   // = 4000

void Buzzer_Init(void) {
    // 1. Enable Port A and TPM1 clock gates
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;

    // 2. Enable OSCERCLK output (external 8 MHz crystal branch for TPM/peripherals)
    //    Note: set15MHz() only starts the crystal for the PLL; it does not
    //    open this branch.
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    // 3. Configure PTA12 as ALT3 (TPM1_CH0) — note PCR[12], not PCR
    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(3);

    // 4. Select the TPM clock source: OSCERCLK (external 8 MHz crystal)
    //    TPMSRC(2) = OSCERCLK; independent of core clock, most predictable.
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    // 5. Halt TPM1 before changing parameters (avoid counter-write conflicts)
    TPM1->SC = 0;

    // 6. Set the period: MOD = 3999 → 2 kHz
    TPM1->MOD = TPM_TICKS - 1;

    // 7. Channel 0: edge-aligned PWM, high-true
    //    MSB=1, MSA=0 → edge-aligned PWM
    //    ELSB=1, ELSA=0 → high-true pulse (output is high while count < CnV)
    TPM1->CONTROLS[0].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;

    // 8. Channel 0 compare value = 50% duty cycle
    TPM1->CONTROLS[0].CnV = TPM_TICKS / 2;

    // 9. Start TPM1: CMOD=01 (internal clock), PS=0 (no prescaler)
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);
}

int main(void) {
    led_init();        // 15 MHz system clock + enable the external crystal path
    Buzzer_Init();     // PTA12 begins outputting 2 kHz PWM

    // Buzzer tones continuously; the main loop enters low-power
    while (1) {
        __asm volatile ("wfi");
    }
    return 0;
}
