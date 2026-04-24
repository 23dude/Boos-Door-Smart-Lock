/* mfrc522_test.c
 *
 * Smart Lock System — MFRC522 RFID Reader hardware functional test
 *
 * =====================================================================
 *  Project build (different from the other standalone tests!)
 * =====================================================================
 *  The MFRC522 test is NOT pure bare-metal; it depends on the MCUXpresso
 *  SDK's SPI driver. Build the project as follows:
 *
 *    1. MCUXpresso IDE → Import SDK example →
 *       select frdmkl46z → find "spi_polling_b2b_transfer_master" → Import
 *    2. The imported project ships with fsl_spi / fsl_port / fsl_gpio /
 *       board.c and other SDK files.
 *    3. Delete the original main.c content entirely and paste this
 *       mfrc522_test.c in its place.
 *    4. Build & Flash.
 *
 *  No need to copy led.c / led.h / led_lowlevel.s — this test uses the
 *  SDK APIs, not the lab5 bare-metal LED / delay helpers.
 *
 * =====================================================================
 *  Hardware wiring (finalized per the vault's pin-allocation note)
 * =====================================================================
 *  MFRC522 pin  ─── KL46Z
 *    3.3V       ─── 3V3                      (power; NEVER connect 5V)
 *    GND        ─── GND
 *    SDA/CS     ─── PTD4  (SPI1_PCS0 / this program drives it manually as GPIO)
 *    SCK        ─── PTD5  (SPI1_SCK)
 *    MOSI       ─── PTD6  (SPI1_MOSI)
 *    MISO       ─── PTD7  (SPI1_MISO)
 *    IRQ        ─── PTA13 (GPIO external interrupt; Port A has its own vector)
 *    RST        ─── 3V3   (tied to power; held HIGH permanently, no GPIO required)
 *
 *  WARNING: Do NOT route RST to PTC9 — PTC9 is the reed-switch pin, and
 *  driving two signal sources into the same pin causes an electrical conflict.
 *
 * =====================================================================
 *  Test content
 * =====================================================================
 *  1. Read MFRC522 VersionReg (0x37); expected value is 0x91 or 0x92.
 *     → A successful read means SPI comms + address encoding + CS control
 *       are all correct.
 *  2. On a card swipe the MFRC522 IRQ pin pulls low, triggering the PTA13
 *     interrupt; a message is printed and the on-board red LED blinks.
 */

#include "fsl_spi.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "clock_config.h"

// ---------- SPI1 config ----------
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)
#define MFRC522_VERSION_REG    0x37        // Chip version register

// ---------- CS (PTD4) — driven manually as GPIO to avoid the SDK splitting multi-byte transfers ----------
#define MFRC522_CS_PORT        PORTD
#define MFRC522_CS_GPIO        GPIOD
#define MFRC522_CS_PIN         4U

// ---------- IRQ (PTA13) — card-detection interrupt ----------
#define MFRC522_IRQ_PORT       PORTA
#define MFRC522_IRQ_GPIO       GPIOA
#define MFRC522_IRQ_PIN        13U

// ---------- On-board red LED (PTE29) — visual feedback ----------
// Note: PTD5 is also the SPI1_SCK pin, so it can't double as an LED here.
// Using the on-board red LED on PTE29 for visual feedback instead.
#define ONBOARD_LED_GPIO       GPIOE
#define ONBOARD_LED_PIN        29U         // PTE29 on-board red LED (active low)

static volatile uint8_t card_event = 0;

// The SDK's slim PRINTF does not zero-pad %02X; provide our own hex helper.
static inline char hex_nibble(uint8_t n) {
    return (n < 10) ? ('0' + n) : ('A' + n - 10);
}
#define HEX_HI(b)  hex_nibble(((b) >> 4) & 0x0F)
#define HEX_LO(b)  hex_nibble((b) & 0x0F)

// =====================================================================
//  MFRC522 Register Read
//
//  MFRC522 SPI address format:
//    bit 7   : 1=read, 0=write
//    bits 6-1: 6-bit register address
//    bit 0   : 0
//
//  For example, reading VersionReg (0x37):
//    byte = (0x37 << 1) & 0x7E | 0x80 = 0xEE
//
//  CS must stay LOW for the whole transaction, so CS is driven manually
//  via GPIO; the SPI peripheral is not allowed to auto-toggle it.
// =====================================================================
uint8_t MFRC522_ReadReg(uint8_t reg)
{
    uint8_t txData[2] = { ((reg << 1) & 0x7E) | 0x80, 0x00 };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };

    xfer.txData   = txData;
    xfer.rxData   = rxData;
    xfer.dataSize = 2;

    GPIOD->PCOR = (1U << 4);                           // CS LOW
    SPI_MasterTransferBlocking(MFRC522_SPI, &xfer);
    GPIOD->PSOR = (1U << 4);                           // CS HIGH

    return rxData[1];   // First byte is an echo; the second is the register value.
}

void MFRC522_WriteReg(uint8_t reg, uint8_t val)
{
    // Write format: bit7=0, bits6-1=address, bit0=0
    uint8_t txData[2] = { (reg << 1) & 0x7E, val };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };

    xfer.txData   = txData;
    xfer.rxData   = rxData;
    xfer.dataSize = 2;

    GPIOD->PCOR = (1U << 4);
    SPI_MasterTransferBlocking(MFRC522_SPI, &xfer);
    GPIOD->PSOR = (1U << 4);
}

// =====================================================================
//  MFRC522 minimal init — just enough for the IRQ pin to pull low on a card read
// =====================================================================
void MFRC522_Init_Minimal(void)
{
    // --- 1. Soft reset: CommandReg (0x01) <- 0x0F ---
    MFRC522_WriteReg(0x01, 0x0F);

    // Wait for reset to complete (CommandReg bit 4 = PowerDown self-clears)
    uint32_t timeout = 1000000;
    while ((MFRC522_ReadReg(0x01) & 0x10) && --timeout) { }

    // --- 2. Timer setup (used for the timeout after sending REQA) ---
    MFRC522_WriteReg(0x2A, 0x80);   // TModeReg: TAuto=1 (auto-start after command)
    MFRC522_WriteReg(0x2B, 0xA9);   // TPrescalerReg: f_timer ≈ 40kHz
    MFRC522_WriteReg(0x2C, 0x03);   // TReloadRegH
    MFRC522_WriteReg(0x2D, 0xE8);   // TReloadRegL: 1000 ticks → 25ms

    // --- 3. Tx-related settings ---
    MFRC522_WriteReg(0x15, 0x40);   // TxASKReg: Force100ASK (standard ISO14443A)
    MFRC522_WriteReg(0x11, 0x3D);   // ModeReg: CRC preset 0x6363

    // --- 4. Turn the antenna on (TxControlReg bits 0 & 1 must both be 1) ---
    uint8_t txc = MFRC522_ReadReg(0x14);
    if ((txc & 0x03) != 0x03) {
        MFRC522_WriteReg(0x14, txc | 0x03);
    }

    // --- 5. Enable IRQ output + RX interrupt ---
    //    ComIEnReg bit 7 = IRqInv (1 → IRQ pin active low, matches PTA13 falling edge)
    //    ComIEnReg bit 5 = RxIEn  (fires IRQ when a card replies)
    MFRC522_WriteReg(0x02, 0xA0);

    // --- 6. Clear any residual IRQ flags (write 1 to clear; bit 7 = Set1 must be 0) ---
    MFRC522_WriteReg(0x04, 0x7F);
}

// =====================================================================
//  Send REQA (Request Type A) — a broadcast "any cards out there?" ping.
//  If an ISO14443A card is in the field, it replies with ATQA; MFRC522
//  receives the reply and pulls its IRQ pin low.
// =====================================================================
void MFRC522_SendREQA(void)
{
    // Clear IRQ flags (restart counting for this new REQA round)
    MFRC522_WriteReg(0x04, 0x7F);

    // Flush FIFO (FIFOLevelReg bit 7 = FlushBuffer)
    MFRC522_WriteReg(0x0A, 0x80);

    // Write the REQA opcode (0x26) into the FIFO
    MFRC522_WriteReg(0x09, 0x26);

    // BitFramingReg: TxLastBits=7 (REQA is a 7-bit short frame)
    MFRC522_WriteReg(0x0D, 0x07);

    // Issue the Transceive command (CommandReg <- 0x0C)
    MFRC522_WriteReg(0x01, 0x0C);

    // Trigger send (BitFramingReg bit 7 = StartSend = 1)
    MFRC522_WriteReg(0x0D, 0x87);
}

// =====================================================================
//  Anti-collision (SEL cascade level 1)
//  Precondition: the card has already replied to ATQA and is in READY state.
//  On success, uid[0..3] is filled with the 4-byte UID and 0 is returned.
//  On failure, a non-zero error code is returned.
// =====================================================================
uint8_t MFRC522_AntiColl(uint8_t *uid)
{
    // 1. Clear CollReg's ValuesAfterColl bit (standard step before anticoll)
    uint8_t coll = MFRC522_ReadReg(0x0E);
    MFRC522_WriteReg(0x0E, coll & ~0x80);

    // 2. Prep for Transceive: clear IRQs, flush FIFO
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);

    // 3. Push [SEL=0x93, NVB=0x20] into the FIFO
    //    NVB=0x20 means "I already know 2 valid UID bytes" → from the card's
    //    point of view this is a fresh query.
    MFRC522_WriteReg(0x09, 0x93);
    MFRC522_WriteReg(0x09, 0x20);

    // 4. BitFramingReg=0x00: send whole bytes, no bit-level framing
    MFRC522_WriteReg(0x0D, 0x00);

    // 5. Issue Transceive + StartSend
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x80);

    // 6. Wait for completion by polling ComIrqReg
    uint32_t timeout = 200000;
    while (--timeout) {
        uint8_t irq = MFRC522_ReadReg(0x04);
        if (irq & 0x20) break;     // RxIRq → got a reply
        if (irq & 0x01) return 1;  // TimerIRq → timed out, no reply
    }
    if (timeout == 0) return 2;

    // 7. Check the Error Register
    uint8_t err = MFRC522_ReadReg(0x06);
    if (err & 0x1B) return 3;      // Buffer ovf / parity / protocol / collision

    // 8. FIFO should now hold 5 bytes: UID[0..3] + BCC
    uint8_t fifo_len = MFRC522_ReadReg(0x0A) & 0x7F;
    if (fifo_len < 5) return 4;

    // 9. Read UID + verify BCC
    uint8_t bcc = 0;
    for (int i = 0; i < 4; i++) {
        uid[i] = MFRC522_ReadReg(0x09);
        bcc ^= uid[i];
    }
    uint8_t rx_bcc = MFRC522_ReadReg(0x09);
    if (bcc != rx_bcc) return 5;   // BCC mismatch

    return 0;
}

// =====================================================================
//  Port A ISR — handles only PTA13 (MFRC522 IRQ)
//  Uses an ISR-only-flag pattern; the actual work happens back in main.
// =====================================================================
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        card_event = 1;
        PORTA->ISFR = (1U << 13);     // Write 1 to clear the flag
    }
}

int main(void)
{
    // ---------- 1. Basic board init (pins / clock / debug UART) ----------
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();
    PRINTF("\r\n--- MFRC522 SPI & IRQ Test Start ---\r\n");
    PRINTF("[CP1] Boot OK\r\n");

    // ---------- 1.5 Enable extra port clock gates we need ----------
    //    BOARD_InitPins() does not guarantee every port we need is gated on,
    //    so we enable PORTA / PORTD / PORTE manually (idempotent).
    CLOCK_EnableClock(kCLOCK_PortA);
    PRINTF("[CP2] PortA clock enabled\r\n");
    CLOCK_EnableClock(kCLOCK_PortD);
    PRINTF("[CP2b] PortD clock enabled\r\n");
    CLOCK_EnableClock(kCLOCK_PortE);
    PRINTF("[CP3] PortE clock enabled\r\n");

    // ---------- 2. Configure CS (PTD4) as a GPIO output, default HIGH ----------
    //    Write the registers directly to avoid any SDK struct-field drift.
    PORTD->PCR[4] = PORT_PCR_MUX(1);                 // GPIO mode
    PRINTF("[CP4] CS PORT configured\r\n");
    GPIOD->PDDR |= (1U << 4);                        // Output direction
    GPIOD->PSOR = (1U << 4);                         // Default HIGH (CS deasserted)
    PRINTF("[CP5] CS GPIO init done\r\n");

    // ---------- 2.5 SPI1 three comms-line pin muxes (manual; don't trust BOARD_InitPins) ----------
    PORTD->PCR[5] = PORT_PCR_MUX(2);                 // PTD5 → SPI1_SCK
    PORTD->PCR[6] = PORT_PCR_MUX(2);                 // PTD6 → SPI1_MOSI
    PORTD->PCR[7] = PORT_PCR_MUX(2);                 // PTD7 → SPI1_MISO
    PRINTF("[CP5b] SPI1 pins muxed (PTD5/6/7)\r\n");

    // ---------- 3. IRQ (PTA13): GPIO input + pull-up + falling-edge interrupt ----------
    //    PORT_PCR_IRQC(10) = 0b1010 → falling-edge trigger
    PORTA->PCR[13] = PORT_PCR_MUX(1)
                   | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                   | PORT_PCR_IRQC(10);
    PRINTF("[CP6] IRQ PORT configured\r\n");
    GPIOA->PDDR &= ~(1U << 13);                      // Input direction
    PORTA->ISFR = (1U << 13);                        // Clear stale flag
    EnableIRQ(PORTA_IRQn);
    PRINTF("[CP7] IRQ configured & NVIC enabled\r\n");

    // ---------- 4. On-board red LED (PTE29) as output ----------
    PORTE->PCR[29] = PORT_PCR_MUX(1);
    GPIOE->PDDR |= (1U << 29);
    GPIOE->PSOR = (1U << 29);                        // Default off (active low)
    PRINTF("[CP8] LED init done\r\n");

    // ---------- 5. SPI1 master init ----------
    spi_master_config_t userConfig = { 0 };
    SPI_MasterGetDefaultConfig(&userConfig);
    userConfig.baudRate_Bps = 1000000U;
    userConfig.polarity     = kSPI_ClockPolarityActiveHigh;
    userConfig.phase        = kSPI_ClockPhaseFirstEdge;
    userConfig.direction    = kSPI_MsbFirst;
    userConfig.dataMode     = kSPI_8BitMode;
    PRINTF("[CP9] SPI config built, clk=%u Hz\r\n", (unsigned)MFRC522_SPI_CLK_FREQ);
    SPI_MasterInit(MFRC522_SPI, &userConfig, MFRC522_SPI_CLK_FREQ);
    PRINTF("[CP10] SPI_MasterInit returned\r\n");

    // ---------- 6. Smoke test: read VersionReg ----------
    PRINTF("[CP11] Calling MFRC522_ReadReg...\r\n");
    uint8_t version = MFRC522_ReadReg(MFRC522_VERSION_REG);
    PRINTF("[CP12] ReadReg returned 0x%02X\r\n", version);
    PRINTF("MFRC522 Version: 0x%02X\r\n", version);

    // ---------- 6.5 Diagnostic: read the same register multiple times to check SPI stability ----------
    uint8_t v1 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    uint8_t v2 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    uint8_t v3 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    PRINTF("[DIAG] VersionReg x3: 0x%02X 0x%02X 0x%02X (all three equal = SPI stable)\r\n", v1, v2, v3);

    // ---------- 6.6 Diagnostic: write-readback test ----------
    //    ModWidthReg (0x24) is a read/write register; its reset default is 0x26.
    //    Writing 0x55 and reading 0x55 back means SPI is fully bidirectional.
    uint8_t mw_orig = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] ModWidthReg (0x24) before write: 0x%02X (expected 0x26)\r\n", mw_orig);

    MFRC522_WriteReg(0x24, 0x55);
    uint8_t mw_after = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] After writing 0x55, read back: 0x%02X\r\n", mw_after);

    MFRC522_WriteReg(0x24, 0xAA);
    uint8_t mw_aa = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] After writing 0xAA, read back: 0x%02X\r\n", mw_aa);

    if (mw_after == 0x55 && mw_aa == 0xAA) {
        PRINTF("[DIAG] Write/Read both OK -> SPI 100%% good. 0x82 is just a clone's version byte; chip is usable.\r\n");
    } else {
        PRINTF("[DIAG] Write/Read mismatch -> SPI has a bit-level issue; check wiring or CPHA/CPOL.\r\n");
    }

    if (version == 0x91 || version == 0x92) {
        PRINTF("[PASS] SPI OK. Chip = %s\r\n",
               (version == 0x91) ? "MFRC522 v1.0" : "MFRC522 v2.0");
    } else if (version == 0x88) {
        PRINTF("[PASS] SPI OK. Chip = Clone (FM17522)\r\n");
    } else if (version == 0x82) {
        PRINTF("[PASS] SPI OK. Chip = Unknown clone (0x82), functional.\r\n");
    } else if (version == 0x00 || version == 0xFF) {
        PRINTF("[FAIL] All-0 or all-1 — check SPI wiring / power / CS.\r\n");
    } else {
        PRINTF("[WARN] Unexpected version 0x%02X. Check wiring if card read fails.\r\n", version);
    }

    // ---------- 7. MFRC522 minimal init (enable antenna + IRQ output) ----------
    PRINTF("[INIT] Initializing MFRC522...\r\n");
    MFRC522_Init_Minimal();
    uint8_t txc_check = MFRC522_ReadReg(0x14);
    PRINTF("[INIT] TxControlReg = 0x%02X (bits 0,1 should be 1 -> antenna ON)\r\n", txc_check);
    PRINTF("[INIT] MFRC522 ready.\r\n");

    // ---------- 8. Main loop: send REQA periodically; use TimerIRq to tell if a card is present ----------
    //    This clone asserts RxIRq every round (non-standard), but TimerIRq is reliable:
    //      TimerIRq = 1 → 25 ms timeout, no card
    //      TimerIRq = 0 → a card replied before the timeout, card present
    PRINTF("Polling for RFID card every ~300ms...\r\n");
    PRINTF("Expecting: no card -> silent; card present -> [CARD] ATQA output.\r\n");

    uint32_t poll_count = 0;
    uint8_t  last_uid[4] = {0, 0, 0, 0};
    uint8_t  last_uid_valid = 0;
    uint32_t polls_since_detection = 0;

    while (1) {
        if (card_event) {
            card_event = 0;
            uint8_t irq_flags   = MFRC522_ReadReg(0x04);
            uint8_t timer_fired = irq_flags & 0x01;
            uint8_t fifo_level  = MFRC522_ReadReg(0x0A) & 0x7F;
            uint8_t error_reg   = MFRC522_ReadReg(0x06);

            if (!timer_fired && fifo_level >= 2 && (error_reg & 0x13) == 0) {
                // Read ATQA (2 bytes)
                uint8_t atqa0 = MFRC522_ReadReg(0x09);
                uint8_t atqa1 = MFRC522_ReadReg(0x09);

                // Card is in READY state; immediately run anti-collision to fetch the UID
                uint8_t uid[4];
                uint8_t ac_err = MFRC522_AntiColl(uid);

                if (ac_err == 0) {
                    // Compare UID to suppress spam from the same card
                    uint8_t is_new = !last_uid_valid
                                   || uid[0] != last_uid[0]
                                   || uid[1] != last_uid[1]
                                   || uid[2] != last_uid[2]
                                   || uid[3] != last_uid[3];
                    if (is_new) {
                        PRINTF("[CARD] Detected! ATQA=%c%c %c%c "
                               "UID=%c%c %c%c %c%c %c%c\r\n",
                               HEX_HI(atqa0), HEX_LO(atqa0),
                               HEX_HI(atqa1), HEX_LO(atqa1),
                               HEX_HI(uid[0]), HEX_LO(uid[0]),
                               HEX_HI(uid[1]), HEX_LO(uid[1]),
                               HEX_HI(uid[2]), HEX_LO(uid[2]),
                               HEX_HI(uid[3]), HEX_LO(uid[3]));
                        last_uid[0] = uid[0]; last_uid[1] = uid[1];
                        last_uid[2] = uid[2]; last_uid[3] = uid[3];
                        last_uid_valid = 1;
                    }
                    polls_since_detection = 0;
                    GPIOE->PCOR = (1U << 29);   // Red LED solid (card present)
                }
                // AntiColl failure: silently ignore (may have caught mid-flap)
            }
        }

        // Send REQA on a regular cadence
        MFRC522_SendREQA();
        for (volatile uint32_t i = 0; i < 3000000; i++) { }

        // After N consecutive empty rounds, declare the card gone (handles flapping)
        if (last_uid_valid) {
            polls_since_detection++;
            if (polls_since_detection >= 5) {
                PRINTF("[CARD] Removed. (last UID=%c%c %c%c %c%c %c%c)\r\n",
                       HEX_HI(last_uid[0]), HEX_LO(last_uid[0]),
                       HEX_HI(last_uid[1]), HEX_LO(last_uid[1]),
                       HEX_HI(last_uid[2]), HEX_LO(last_uid[2]),
                       HEX_HI(last_uid[3]), HEX_LO(last_uid[3]));
                last_uid_valid = 0;
                GPIOE->PSOR = (1U << 29);   // Red LED off
            }
        }

        if (++poll_count % 20 == 0) {
            PRINTF("[HB] Polling... (%u rounds, state=%s)\r\n",
                   (unsigned)poll_count, last_uid_valid ? "CARD" : "empty");
        }
    }
}
