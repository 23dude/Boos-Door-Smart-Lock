/* mfrc522_auth_test.c
 *
 * Smart Lock System — MFRC522 RFID 白名單認證測試
 *
 * =====================================================================
 *  目的（與 mfrc522_test.c 的差異）
 * =====================================================================
 *  mfrc522_test.c：
 *    - 驗證硬體層（SPI、IRQ、anti-collision、UID 讀取）
 *    - 任何 ISO14443A 卡靠近都印出 UID
 *    - **沒有**合格 / 不合格的判斷
 *
 *  mfrc522_auth_test.c（本檔）：
 *    - 在 mfrc522_test.c 的硬體基礎上，**加上白名單比對**
 *    - 已知 UID 的卡 → [AUTH] PASS + 紅燈亮（模擬 servo 解鎖）
 *    - 未知 UID 的卡 → [AUTH] DENIED + 紅燈不變
 *    - 驗證 is_authorized() 演算法 + 白名單資料結構選型
 *
 *  這個測試是「standalone test → FSM 整合」之間的橋樑：
 *  把 application logic 的「認證判斷」單獨先驗證，整合 FSM 時就只剩
 *  scheduler / lock / signal 這些 concurrency 議題要 debug。
 *
 * =====================================================================
 *  專案建置方式
 * =====================================================================
 *  與 mfrc522_test.c 完全相同（依賴同一個 SPI SDK example 專案）：
 *
 *    1. MCUXpresso IDE → Import SDK example →
 *       選 frdmkl46z → 找 "spi_polling_b2b_transfer_master" → Import
 *    2. 把 example 原本的 main.c 內容**整個刪掉**，貼上這份 mfrc522_auth_test.c
 *       （或建一個新專案，pick 這支當 main）
 *    3. Build & Flash
 *
 *  ⚠️ 不要同時把 mfrc522_test.c 和 mfrc522_auth_test.c 都加進專案，
 *     兩個都有 main()、PORTA_IRQHandler() 會造成 multiple definition link error。
 *
 * =====================================================================
 *  硬體接線（依 vault Pin 分配筆記，與 mfrc522_test.c 完全一致）
 * =====================================================================
 *  MFRC522 腳  ─── KL46Z
 *    3.3V      ─── 3V3
 *    GND       ─── GND
 *    SDA/CS    ─── PTD4  (SPI1_PCS0 / GPIO 手動控)
 *    SCK       ─── PTD5  (SPI1_SCK)
 *    MOSI      ─── PTD6  (SPI1_MOSI)
 *    MISO      ─── PTD7  (SPI1_MISO)
 *    IRQ       ─── PTA13 (GPIO 外部中斷)
 *    RST       ─── 3V3   (並聯，不佔 GPIO)
 *
 * =====================================================================
 *  測試流程
 * =====================================================================
 *  1. 開機：印 SPI 通訊驗證（同 mfrc522_test.c 的 Phase 1 ~ Phase 3）
 *  2. 進入認證主迴圈：
 *     - 拿 Alice 卡（UID=85 2B 0F 02）→ [AUTH] PASS，紅燈亮
 *     - 拿 Bob 卡 (UID=45 4F C8 05) → [AUTH] PASS，紅燈亮
 *     - 拿任何別張卡（悠遊卡、別人的門禁卡）→ [AUTH] DENIED，紅燈不變
 */

#include "fsl_spi.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "clock_config.h"

// ---------- SPI1 設定 ----------
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)
#define MFRC522_VERSION_REG    0x37

// ---------- CS (PTD4) ----------
#define MFRC522_CS_PORT        PORTD
#define MFRC522_CS_GPIO        GPIOD
#define MFRC522_CS_PIN         4U

// ---------- IRQ (PTA13) ----------
#define MFRC522_IRQ_PORT       PORTA
#define MFRC522_IRQ_GPIO       GPIOA
#define MFRC522_IRQ_PIN        13U

// ---------- 板載紅燈 (PTE29) ----------
#define ONBOARD_LED_GPIO       GPIOE
#define ONBOARD_LED_PIN        29U

static volatile uint8_t card_event = 0;

// SDK 精簡版 PRINTF 的 %02X 不會補前導零，用自己的 hex helper
static inline char hex_nibble(uint8_t n) {
    return (n < 10) ? ('0' + n) : ('A' + n - 10);
}
#define HEX_HI(b)  hex_nibble(((b) >> 4) & 0x0F)
#define HEX_LO(b)  hex_nibble((b) & 0x0F)

// =====================================================================
//  ⭐ 白名單（FSM 整合會用同一份資料結構）
//
//  資料型別：static const uint8_t[][4]
//    - static const → 編譯器自動放 Flash ROM，不佔 SRAM
//    - uint8_t[4]   → 與 MFRC522_AntiColl 回傳格式直接對齊，零轉換 bug
//
//  新增授權卡片：在 array 裡加一行 {0xXX, 0xXX, 0xXX, 0xXX}
//  撤銷授權：刪掉對應那行，重新 build & flash
// =====================================================================
static const uint8_t whitelist[][4] = {
    { 0x85, 0x2B, 0x0F, 0x02 },   // Powell (測試卡 A)
};
#define WHITELIST_SIZE  (sizeof(whitelist) / 4)

// 白名單比對：4-byte UID byte-by-byte 全等才算合格
static uint8_t is_authorized(const uint8_t *uid)
{
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        if (uid[0] == whitelist[i][0] &&
            uid[1] == whitelist[i][1] &&
            uid[2] == whitelist[i][2] &&
            uid[3] == whitelist[i][3]) {
            return 1;
        }
    }
    return 0;
}

// =====================================================================
//  MFRC522 SPI Helpers (與 mfrc522_test.c 相同實作，獨立檔便於單獨編譯)
// =====================================================================
uint8_t MFRC522_ReadReg(uint8_t reg)
{
    uint8_t txData[2] = { ((reg << 1) & 0x7E) | 0x80, 0x00 };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };
    xfer.txData   = txData;
    xfer.rxData   = rxData;
    xfer.dataSize = 2;

    GPIOD->PCOR = (1U << 4);
    SPI_MasterTransferBlocking(MFRC522_SPI, &xfer);
    GPIOD->PSOR = (1U << 4);

    return rxData[1];
}

void MFRC522_WriteReg(uint8_t reg, uint8_t val)
{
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

void MFRC522_Init_Minimal(void)
{
    MFRC522_WriteReg(0x01, 0x0F);
    uint32_t timeout = 1000000;
    while ((MFRC522_ReadReg(0x01) & 0x10) && --timeout) { }

    MFRC522_WriteReg(0x2A, 0x80);
    MFRC522_WriteReg(0x2B, 0xA9);
    MFRC522_WriteReg(0x2C, 0x03);
    MFRC522_WriteReg(0x2D, 0xE8);
    MFRC522_WriteReg(0x15, 0x40);
    MFRC522_WriteReg(0x11, 0x3D);

    uint8_t txc = MFRC522_ReadReg(0x14);
    if ((txc & 0x03) != 0x03) {
        MFRC522_WriteReg(0x14, txc | 0x03);
    }
    MFRC522_WriteReg(0x02, 0xA0);
    MFRC522_WriteReg(0x04, 0x7F);
}

void MFRC522_SendREQA(void)
{
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);
    MFRC522_WriteReg(0x09, 0x26);
    MFRC522_WriteReg(0x0D, 0x07);
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x87);
}

uint8_t MFRC522_AntiColl(uint8_t *uid)
{
    uint8_t coll = MFRC522_ReadReg(0x0E);
    MFRC522_WriteReg(0x0E, coll & ~0x80);
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);
    MFRC522_WriteReg(0x09, 0x93);
    MFRC522_WriteReg(0x09, 0x20);
    MFRC522_WriteReg(0x0D, 0x00);
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x80);

    uint32_t timeout = 200000;
    while (--timeout) {
        uint8_t irq = MFRC522_ReadReg(0x04);
        if (irq & 0x20) break;
        if (irq & 0x01) return 1;
    }
    if (timeout == 0) return 2;

    uint8_t err = MFRC522_ReadReg(0x06);
    if (err & 0x1B) return 3;

    uint8_t fifo_len = MFRC522_ReadReg(0x0A) & 0x7F;
    if (fifo_len < 5) return 4;

    uint8_t bcc = 0;
    for (int i = 0; i < 4; i++) {
        uid[i] = MFRC522_ReadReg(0x09);
        bcc ^= uid[i];
    }
    uint8_t rx_bcc = MFRC522_ReadReg(0x09);
    if (bcc != rx_bcc) return 5;

    return 0;
}

// =====================================================================
//  PORTA ISR (PTA13) — 只設 flag
// =====================================================================
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        card_event = 1;
        PORTA->ISFR = (1U << 13);
    }
}

int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n--- MFRC522 RFID Authentication Test ---\r\n");
    PRINTF("Whitelist size: %u\r\n", (unsigned)WHITELIST_SIZE);
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        PRINTF("  Card #%u: UID=%c%c %c%c %c%c %c%c\r\n", i,
               HEX_HI(whitelist[i][0]), HEX_LO(whitelist[i][0]),
               HEX_HI(whitelist[i][1]), HEX_LO(whitelist[i][1]),
               HEX_HI(whitelist[i][2]), HEX_LO(whitelist[i][2]),
               HEX_HI(whitelist[i][3]), HEX_LO(whitelist[i][3]));
    }

    // ---------- Port clocks ----------
    CLOCK_EnableClock(kCLOCK_PortA);
    CLOCK_EnableClock(kCLOCK_PortD);
    CLOCK_EnableClock(kCLOCK_PortE);

    // ---------- CS (PTD4) GPIO ----------
    PORTD->PCR[4] = PORT_PCR_MUX(1);
    GPIOD->PDDR |= (1U << 4);
    GPIOD->PSOR  = (1U << 4);

    // ---------- SPI1 三線 ----------
    PORTD->PCR[5] = PORT_PCR_MUX(2);
    PORTD->PCR[6] = PORT_PCR_MUX(2);
    PORTD->PCR[7] = PORT_PCR_MUX(2);

    // ---------- IRQ (PTA13) falling edge + pull-up ----------
    PORTA->PCR[13] = PORT_PCR_MUX(1)
                   | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                   | PORT_PCR_IRQC(10);
    GPIOA->PDDR &= ~(1U << 13);
    PORTA->ISFR = (1U << 13);
    EnableIRQ(PORTA_IRQn);

    // ---------- 板載紅燈 (PTE29) 預設滅 ----------
    PORTE->PCR[29] = PORT_PCR_MUX(1);
    GPIOE->PDDR |= (1U << 29);
    GPIOE->PSOR  = (1U << 29);

    // ---------- SPI1 Master ----------
    spi_master_config_t cfg = { 0 };
    SPI_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Bps = 1000000U;
    cfg.polarity     = kSPI_ClockPolarityActiveHigh;
    cfg.phase        = kSPI_ClockPhaseFirstEdge;
    cfg.direction    = kSPI_MsbFirst;
    cfg.dataMode     = kSPI_8BitMode;
    SPI_MasterInit(MFRC522_SPI, &cfg, MFRC522_SPI_CLK_FREQ);

    // ---------- MFRC522 Smoke Test ----------
    uint8_t version = MFRC522_ReadReg(MFRC522_VERSION_REG);
    PRINTF("MFRC522 Version: 0x%c%c\r\n", HEX_HI(version), HEX_LO(version));
    if (version == 0x91 || version == 0x92 || version == 0x88 || version == 0x82) {
        PRINTF("[INIT] MFRC522 OK\r\n");
    } else {
        PRINTF("[INIT] WARN: unexpected version 0x%c%c\r\n",
               HEX_HI(version), HEX_LO(version));
    }

    MFRC522_Init_Minimal();
    PRINTF("[INIT] MFRC522 ready. Tap a card...\r\n\r\n");

    // ---------- 主迴圈：偵測 + 認證 ----------
    uint8_t  last_uid[4]   = { 0, 0, 0, 0 };
    uint8_t  last_uid_valid = 0;
    uint32_t polls_since_detection = 0;

    while (1) {
        if (card_event) {
            card_event = 0;
            uint8_t irq_flags  = MFRC522_ReadReg(0x04);
            uint8_t timer_fired = irq_flags & 0x01;
            uint8_t fifo_level  = MFRC522_ReadReg(0x0A) & 0x7F;
            uint8_t error_reg   = MFRC522_ReadReg(0x06);

            if (!timer_fired && fifo_level >= 2 && (error_reg & 0x13) == 0) {
                uint8_t atqa0 = MFRC522_ReadReg(0x09);
                uint8_t atqa1 = MFRC522_ReadReg(0x09);

                uint8_t uid[4];
                uint8_t ac_err = MFRC522_AntiColl(uid);

                if (ac_err == 0) {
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

                        // ⭐ 認證判斷
                        if (is_authorized(uid)) {
                            PRINTF("  [AUTH] PASS - access granted\r\n");
                            GPIOE->PCOR = (1U << 29);   // 紅燈亮（模擬 servo 解鎖）
                        } else {
                            PRINTF("  [AUTH] DENIED - unknown card\r\n");
                            // 紅燈不變
                        }

                        last_uid[0] = uid[0]; last_uid[1] = uid[1];
                        last_uid[2] = uid[2]; last_uid[3] = uid[3];
                        last_uid_valid = 1;
                    }
                    polls_since_detection = 0;
                }
            }
        }

        MFRC522_SendREQA();
        for (volatile uint32_t i = 0; i < 3000000; i++) { }

        if (last_uid_valid) {
            polls_since_detection++;
            if (polls_since_detection >= 5) {
                PRINTF("[CARD] Removed. (last UID=%c%c %c%c %c%c %c%c)\r\n\r\n",
                       HEX_HI(last_uid[0]), HEX_LO(last_uid[0]),
                       HEX_HI(last_uid[1]), HEX_LO(last_uid[1]),
                       HEX_HI(last_uid[2]), HEX_LO(last_uid[2]),
                       HEX_HI(last_uid[3]), HEX_LO(last_uid[3]));
                last_uid_valid = 0;
                GPIOE->PSOR = (1U << 29);   // 紅燈滅（卡離開後鎖回去）
            }
        }
    }
}
