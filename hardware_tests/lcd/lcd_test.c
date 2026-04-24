/* lcd_test.c
 *
 * Smart Lock System — Built-in Segment LCD hardware functional test
 *
 * =====================================================================
 *  Project build
 * =====================================================================
 *  This test uses the MCUXpresso SDK path (similar to the MFRC522 test):
 *
 *    1. MCUXpresso IDE → File → New → Import SDK Examples
 *    2. Pick the **frdmkl46z** board (make sure you pick the right one), click Next
 *    3. Expand **driver_examples** → check **slcd** → click Finish
 *    4. The imported project ships with fsl_slcd / board.c / pin_mux.c and other SDK files
 *    5. Delete the original example main.c content entirely and paste this lcd_test.c in its place
 *    6. Add lcd.h and lcd.c to the project's source folder
 *    7. Build & Flash
 *
 *  IMPORTANT: do not import spi_polling_b2b_transfer_master — that example
 *  does not ship with the fsl_slcd driver and would hit a link error.
 *
 *  When eventually integrating into the main smart-lock project, the
 *  following files from the slcd example must be carried over together:
 *  fsl_slcd.c/h, board.c/h (including SLCD pin configuration), pin_mux.c/h,
 *  and all related SDK support files — otherwise SLCD peripheral init will fail.
 *
 * =====================================================================
 *  Hardware
 * =====================================================================
 *  The FRDM-KL46Z has an **on-board 4-digit segment LCD** (LCD-S401M16KR),
 *  driven directly by the MCU's built-in SLCD peripheral — no external
 *  wiring required.
 *
 *  SLCD pins (configured automatically by init_lcd()):
 *    Back planes:  LCD_P40 / P52 / P19 / P18 (COM1~4)
 *    Front planes: LCD_P7 / P8 / P10 / P11 / P17 / P37 / P38 / P53
 *
 *  These pins do not conflict with any of the Smart Lock's other hardware
 *  (MFRC522 / Reed / Servo / Buzzer) and coexist safely.
 *
 * =====================================================================
 *  Test content
 * =====================================================================
 *  Phase 1: Display "3140" (verifies all 4 digits and the segment codes)
 *  Phase 2: Display "3.14" (verifies the decimal-point feature)
 *  Phase 3: Display "12:34" (verifies the colon, simulating a clock)
 *  Phase 4: Cycle digits 0000 → 1111 → ... → 9999 (verifies segment codes for 0-9)
 *  Phase 5: Countdown 0010 → 0001 (simulates the smart lock's 10-second timeout display)
 *
 * =====================================================================
 *  Notes for integration
 * =====================================================================
 *  init_lcd() internally calls BOARD_InitPins() and BOARD_BootClockRUN().
 *  That is fine in a standalone test, but at integration time those calls
 *  must be pulled out so main() invokes them exactly once for all peripherals.
 */

#include <stdint.h>
#include "lcd.h"

static void delay_ms(uint32_t ms) {
    // Each LCD_TimeDelay iteration is roughly 3-4 NOP cycles.
    // At a 48MHz core, 12000 NOPs ≈ 1ms (rough estimate — only aims for a visible delay).
    LCD_TimeDelay(ms * 12000);
}

int main(void)
{
    init_lcd();
    clearDisplay();

    while (1) {
        // ---------- Phase 1: display "3140" ----------
        displayDigit(1, 3);
        displayDigit(2, 1);
        displayDigit(3, 4);
        displayDigit(4, 0);
        delay_ms(2000);
        clearDisplay();

        // ---------- Phase 2: display "3.14" ----------
        clearDigit(1);
        displayDigit(2, 3);
        displayDigit(3, 1);
        displayDigit(4, 4);
        displayDecimalPoint(2);
        delay_ms(2000);
        clearDisplay();

        // ---------- Phase 3: display "12:34" (clock mode) ----------
        displayDigit(1, 1);
        displayDigit(2, 2);
        displayDigit(3, 3);
        displayDigit(4, 4);
        displayColon();
        delay_ms(2000);
        clearColon();
        clearDisplay();

        // ---------- Phase 4: digit cycle ----------
        for (int digit = 0; digit <= 9; digit++) {
            for (int pos = 1; pos <= 4; pos++) {
                displayDigit(pos, digit);
            }
            delay_ms(500);
        }
        clearDisplay();

        // ---------- Phase 5: countdown 0010 → 0001 ----------
        for (int count = 10; count >= 1; count--) {
            displayDigit(1, 0);
            displayDigit(2, 0);
            displayDigit(3, count / 10);
            displayDigit(4, count % 10);
            delay_ms(500);
        }
        clearDisplay();
        delay_ms(1000);

        // ---------- Phase 6: letter display (Smart Lock status messages) ----------
        const char* messages[] = {
            "OPEn",   // Unlocked
            "SHUt",   // Locked
            "rEAd",   // Reading card
            "PASS",   // Authorized
            "FAIL",   // Authorization failed
            "ALAr",   // Alarm
            "HELP",   // Help / distress
            "donE",   // Action complete
        };
        for (int i = 0; i < 8; i++) {
            displayString(messages[i]);
            delay_ms(1500);
        }
        clearDisplay();
        delay_ms(1000);
    }
}
