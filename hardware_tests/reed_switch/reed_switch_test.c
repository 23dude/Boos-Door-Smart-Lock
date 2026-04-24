/* reed_switch_test.c
 *
 * Smart Lock System — Reed Switch hardware functional test
 *
 * Wiring:
 *   PTC9  ── Reed Switch ── GND
 *   (Enable internal pull-up; the reed switch closes and pulls the pin low
 *    → Either-Edge interrupt fires)
 *
 * Architecture: ISR only notifies, main loop performs debounce
 *   - ISR does not read PDIR, only sets a flag (avoids the race of sampling
 *     mid-bounce)
 *   - Main loop sees the flag, waits 20 ms for the bounce to settle, then
 *     reads PDIR to decide the LED state
 *   - Low level  (magnet close, door closed) → green LED on
 *   - High level (magnet away,  door open)   → green LED off
 */

#include <MKL46Z4.h>
#include "led.h"

#define REED_PIN        9
#define DEBOUNCE_MS     20

// Flag shared between ISR and main loop (volatile: prevent compiler optimizing it away)
volatile uint8_t reed_event = 0;

void ReedSwitch_Init(void) {
    // 1. Enable the Port C clock gate
    SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;

    // 2. Configure PTC9:
    //    - MUX(1): set as GPIO
    //    - PE & PS: enable the internal pull-up resistor
    //    - IRQC(11): either-edge interrupt trigger
    PORTC->PCR[REED_PIN] = PORT_PCR_MUX(1)
                         | PORT_PCR_PE_MASK
                         | PORT_PCR_PS_MASK
                         | PORT_PCR_IRQC(11);

    // 3. Set PTC9 as an input (clear the corresponding PDDR bit)
    PTC->PDDR &= ~(1 << REED_PIN);

    // 4. Clear any stale interrupt flag
    PORTC->ISFR = (1 << REED_PIN);

    // 5. Enable the shared Port C/D interrupt vector in the NVIC
    NVIC_EnableIRQ(PORTC_PORTD_IRQn);
}

// Shared ISR for Port C and Port D
// Only sets a flag for the main loop; never reads PDIR here (avoids sampling mid-bounce)
void PORTC_PORTD_IRQHandler(void) {
    if (PORTC->ISFR & (1 << REED_PIN)) {
        reed_event = 1;
        PORTC->ISFR = (1 << REED_PIN);  // Write 1 to clear the flag
    }
}

int main(void) {
    led_init();          // 15 MHz system clock + on-board LED GPIO
    ReedSwitch_Init();   // PTC9 as either-edge interrupt input

    while (1) {
        if (reed_event) {
            reed_event = 0;
            delay(DEBOUNCE_MS);   // Wait for the bounce to settle

            // Read the settled level
            if (PTC->PDIR & (1 << REED_PIN)) {
                green_off_frdm();   // High → magnet away  → door open
            } else {
                green_on_frdm();    // Low  → magnet close → door closed
            }
        }
        // No event: go low-power, wait for the next interrupt to wake us
        __asm volatile ("wfi");
    }

    return 0;
}
