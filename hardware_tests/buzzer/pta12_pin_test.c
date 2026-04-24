/* pta12_pin_test.c
 *
 * PTA12 solder / pin sanity check
 *
 * Purpose: drive PTA12 as a plain GPIO output, toggling HIGH/LOW at 2 Hz.
 *          If an external LED blinks → solder is fine, pin is healthy,
 *          MUX=1 GPIO path works.
 *          If the LED does not blink → bad solder, damaged pin, or
 *          incorrect board connection.
 *
 * This file does not touch TPM / PWM / MUX(3) at all — it is the cleanest
 * possible hardware-level check.
 *
 * Wiring:
 *   PTA12 ── 330Ω resistor ── LED anode ── LED cathode ── GND
 *   (Or probe PTA12 to GND with a multimeter: should toggle 0V ↔ 3.3V
 *    every 0.25 s.)
 *
 * Once this test passes, remove the file from the project and switch
 * back to compiling buzzer_test.c.
 */

#include <MKL46Z4.h>
#include "led.h"

#define BUZZER_PIN   12      // PTA12

void PTA12_GPIO_Init(void) {
    // 1. Enable Port A clock gate
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;

    // 2. Configure PTA12 as GPIO (MUX=1)
    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(1);

    // 3. Set direction to output
    PTA->PDDR |= (1 << BUZZER_PIN);

    // 4. Initial state LOW
    PTA->PCOR = (1 << BUZZER_PIN);
}

int main(void) {
    led_init();          // 15 MHz system clock (required for delay() to be accurate)
    PTA12_GPIO_Init();

    while (1) {
        PTA->PSOR = (1 << BUZZER_PIN);   // PTA12 = HIGH
        delay(250);                       // 250 ms
        PTA->PCOR = (1 << BUZZER_PIN);   // PTA12 = LOW
        delay(250);
        // Toggle the on-board green LED too, as a control that the program is running
        green_toggle_frdm();
    }
    return 0;
}
