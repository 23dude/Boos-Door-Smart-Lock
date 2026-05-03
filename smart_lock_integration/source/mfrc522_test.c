/* mfrc522_test.c
 *
 * Smart Lock System — MFRC522 RFID Reader 硬體功能測試
 *
 * =====================================================================
 *  專案建置方式 (與其他 standalone test 不同！)
 * =====================================================================
 *  MFRC522 測試**不是**純 bare-metal，依賴 MCUXpresso SDK 的 SPI driver。
 *  請依下列步驟建立專案：
 *
 *    1. MCUXpresso IDE → Import SDK example →
 *       選 frdmkl46z → 找 "spi_polling_b2b_transfer_master" → Import
 *    2. 匯入後專案會自帶 fsl_spi / fsl_port / fsl_gpio / board.c 等 SDK 檔
 *    3. 把 example 原本的 main.c 內容**整個刪掉**，貼上這份 mfrc522_test.c
 *    4. Build & Flash
 *
 *  不需要另外複製 led.c / led.h / led_lowlevel.s — 本測試走 SDK API，
 *  不使用 lab5 的 bare-metal LED / delay helpers。
 *
 * =====================================================================
 *  硬體接線 (依 vault Pin 分配筆記定案)
 * =====================================================================
 *  MFRC522 腳  ─── KL46Z
 *    3.3V      ─── 3V3                      (電源，絕對不能接 5V)
 *    GND       ─── GND
 *    SDA/CS    ─── PTD4  (SPI1_PCS0 / 本程式改用 GPIO 手動控)
 *    SCK       ─── PTD5  (SPI1_SCK)
 *    MOSI      ─── PTD6  (SPI1_MOSI)
 *    MISO      ─── PTD7  (SPI1_MISO)
 *    IRQ       ─── PTA13 (GPIO 外部中斷，Port A 獨立向量)
 *    RST       ─── 3V3   (並聯到電源，常態 HIGH，不佔 GPIO)
 *
 *  ⚠️ 不要把 RST 接到 PTC9 — PTC9 是 Reed Switch 的腳位，兩個訊號源
 *     接同一支腳會造成硬體電氣衝突。
 *
 * =====================================================================
 *  測試內容
 * =====================================================================
 *  1. 讀取 MFRC522 VersionReg (0x37)，預期值 0x91 或 0x92
 *     → 讀到 = SPI 通訊 + address 編碼 + CS 控制全部正確
 *  2. 刷卡時 MFRC522 的 IRQ 腳拉低，觸發 PTA13 中斷，印訊息並閃板載紅燈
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
#define MFRC522_VERSION_REG    0x37        // 晶片版本暫存器

// ---------- CS (PTD4) — 手動 GPIO 控制避免 SDK 中斷 multi-byte 傳輸 ----------
#define MFRC522_CS_PORT        PORTD
#define MFRC522_CS_GPIO        GPIOD
#define MFRC522_CS_PIN         4U

// ---------- IRQ (PTA13) — 卡片偵測中斷 ----------
#define MFRC522_IRQ_PORT       PORTA
#define MFRC522_IRQ_GPIO       GPIOA
#define MFRC522_IRQ_PIN        13U

// ---------- 板載紅燈 (PTD5) — 作為 visual feedback ----------
// 注意：PTD5 同時是 SPI1_SCK 的腳位！
// 這裡不能再當 LED 用，改用板載紅燈 PTE29 做 visual feedback
#define ONBOARD_LED_GPIO       GPIOE
#define ONBOARD_LED_PIN        29U         // PTE29 板載紅燈 (active low)

static volatile uint8_t card_event = 0;

// SDK 精簡版 PRINTF 的 %02X 不會補前導零，用自己的 hex helper
static inline char hex_nibble(uint8_t n) {
    return (n < 10) ? ('0' + n) : ('A' + n - 10);
}
#define HEX_HI(b)  hex_nibble(((b) >> 4) & 0x0F)
#define HEX_LO(b)  hex_nibble((b) & 0x0F)

// =====================================================================
//  MFRC522 Register Read
//
//  MFRC522 SPI address 格式:
//    bit 7   : 1=read, 0=write
//    bits 6-1: 6-bit register address
//    bit 0   : 0
//
//  例如讀 VersionReg (0x37):
//    byte = (0x37 << 1) & 0x7E | 0x80 = 0xEE
//
//  整個 transaction CS 必須維持 LOW，所以 CS 用 GPIO 手動控，
//  不讓 SPI peripheral 自動 toggle。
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

    return rxData[1];   // 第一個 byte 是 echo，第二個才是 register 值
}

void MFRC522_WriteReg(uint8_t reg, uint8_t val)
{
    // Write 格式：bit7=0, bits6-1=address, bit0=0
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
//  MFRC522 最小初始化 — 足以讓 IRQ 腳能在偵測到卡時拉低
// =====================================================================
void MFRC522_Init_Minimal(void)
{
    // --- 1. Soft reset：CommandReg (0x01) ← 0x0F ---
    MFRC522_WriteReg(0x01, 0x0F);

    // 等 reset 完成（CommandReg bit 4 = PowerDown 會自動清零）
    uint32_t timeout = 1000000;
    while ((MFRC522_ReadReg(0x01) & 0x10) && --timeout) { }

    // --- 2. Timer 設定（REQA 發完後的超時計數用）---
    MFRC522_WriteReg(0x2A, 0x80);   // TModeReg: TAuto=1 (命令結束後自動起計)
    MFRC522_WriteReg(0x2B, 0xA9);   // TPrescalerReg: f_timer ≈ 40kHz
    MFRC522_WriteReg(0x2C, 0x03);   // TReloadRegH
    MFRC522_WriteReg(0x2D, 0xE8);   // TReloadRegL: 1000 ticks → 25ms

    // --- 3. Tx 相關設定 ---
    MFRC522_WriteReg(0x15, 0x40);   // TxASKReg: Force100ASK (標準 ISO14443A)
    MFRC522_WriteReg(0x11, 0x3D);   // ModeReg: CRC preset 0x6363

    // --- 4. 啟動天線（TxControlReg bit 0 & 1 要同時為 1）---
    uint8_t txc = MFRC522_ReadReg(0x14);
    if ((txc & 0x03) != 0x03) {
        MFRC522_WriteReg(0x14, txc | 0x03);
    }

    // --- 5. 啟用 IRQ 輸出 + RX 中斷 ---
    //    ComIEnReg bit 7 = IRqInv (1 → IRQ 腳 active low，配合 PTA13 falling edge)
    //    ComIEnReg bit 5 = RxIEn  (收到卡片回應時觸發 IRQ)
    MFRC522_WriteReg(0x02, 0xA0);

    // --- 6. 清除殘留 IRQ 旗標（寫 1 清除，但 bit 7 = Set1 必須為 0）---
    MFRC522_WriteReg(0x04, 0x7F);
}

// =====================================================================
//  送 REQA (Request Type A) 命令 — 對空氣大喊一聲「有卡嗎？」
//  如果場內有 ISO14443A 卡片，它會回應 ATQA，MFRC522 收到後拉低 IRQ 腳
// =====================================================================
void MFRC522_SendREQA(void)
{
    // 清 IRQ 旗標（為這一輪新的 REQA 重新計數）
    MFRC522_WriteReg(0x04, 0x7F);

    // Flush FIFO（FIFOLevelReg bit 7 = FlushBuffer）
    MFRC522_WriteReg(0x0A, 0x80);

    // 寫 REQA opcode (0x26) 到 FIFO
    MFRC522_WriteReg(0x09, 0x26);

    // BitFramingReg: TxLastBits=7 (REQA 是 7-bit short frame)
    MFRC522_WriteReg(0x0D, 0x07);

    // 發 Transceive 命令 (CommandReg ← 0x0C)
    MFRC522_WriteReg(0x01, 0x0C);

    // 觸發發送 (BitFramingReg bit 7 = StartSend = 1)
    MFRC522_WriteReg(0x0D, 0x87);
}

// =====================================================================
//  Anti-collision (SEL cascade level 1)
//  呼叫前提：卡片已回應 ATQA，現在處於 READY 狀態
//  成功時 uid[0..3] 填入 4-byte UID，回傳 0
//  失敗時回傳非 0 error code
// =====================================================================
uint8_t MFRC522_AntiColl(uint8_t *uid)
{
    // 1. 清 CollReg 的 ValuesAfterColl bit (anticoll 前的標準步驟)
    uint8_t coll = MFRC522_ReadReg(0x0E);
    MFRC522_WriteReg(0x0E, coll & ~0x80);

    // 2. 準備 Transceive：清 IRQ、flush FIFO
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);

    // 3. FIFO 填入 [SEL=0x93, NVB=0x20]
    //    NVB=0x20 代表「我已知 UID 2 bytes 的 valid bit」→ 對卡來說就是全新詢問
    MFRC522_WriteReg(0x09, 0x93);
    MFRC522_WriteReg(0x09, 0x20);

    // 4. BitFramingReg=0x00: 送整個 byte，不做 bit-level framing
    MFRC522_WriteReg(0x0D, 0x00);

    // 5. 下 Transceive + StartSend
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x80);

    // 6. 等完成：polling ComIrqReg
    uint32_t timeout = 200000;
    while (--timeout) {
        uint8_t irq = MFRC522_ReadReg(0x04);
        if (irq & 0x20) break;     // RxIRq → 有回應
        if (irq & 0x01) return 1;  // TimerIRq → 超時沒回應
    }
    if (timeout == 0) return 2;

    // 7. 檢查 Error Register
    uint8_t err = MFRC522_ReadReg(0x06);
    if (err & 0x1B) return 3;      // Buffer ovf / parity / protocol / collision

    // 8. FIFO 應該有 5 bytes：UID[0..3] + BCC
    uint8_t fifo_len = MFRC522_ReadReg(0x0A) & 0x7F;
    if (fifo_len < 5) return 4;

    // 9. 讀 UID + BCC 校驗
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
//  Port A ISR — 只處理 PTA13 (MFRC522 IRQ)
//  用 ISR-only-flag pattern，實際工作丟回 main
// =====================================================================
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        card_event = 1;
        PORTA->ISFR = (1U << 13);     // 寫 1 清除旗標
    }
}

int main(void)
{
    // ---------- 1. 板子基礎初始化 (pins / clock / debug UART) ----------
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();
    PRINTF("\r\n--- MFRC522 SPI & IRQ Test Start ---\r\n");
    PRINTF("[CP1] Boot OK\r\n");

    // ---------- 1.5 啟用額外需要的 Port 時脈閘 ----------
    //    BOARD_InitPins() 無法保證會 gate 我們需要的所有 ports，
    //    所以 PORTA / PORTD / PORTE 全部手動開一次（idempotent）。
    CLOCK_EnableClock(kCLOCK_PortA);
    PRINTF("[CP2] PortA clock enabled\r\n");
    CLOCK_EnableClock(kCLOCK_PortD);
    PRINTF("[CP2b] PortD clock enabled\r\n");
    CLOCK_EnableClock(kCLOCK_PortE);
    PRINTF("[CP3] PortE clock enabled\r\n");

    // ---------- 2. CS (PTD4) 設為 GPIO 輸出，預設 HIGH ----------
    //    改用直接寫 register，避開 SDK struct 欄位不一致的風險
    PORTD->PCR[4] = PORT_PCR_MUX(1);                 // GPIO 模式
    PRINTF("[CP4] CS PORT configured\r\n");
    GPIOD->PDDR |= (1U << 4);                        // 輸出方向
    GPIOD->PSOR = (1U << 4);                         // 預設 HIGH (CS deassert)
    PRINTF("[CP5] CS GPIO init done\r\n");

    // ---------- 2.5 SPI1 三支通訊線的 pin mux (手動，不信 BOARD_InitPins) ----------
    PORTD->PCR[5] = PORT_PCR_MUX(2);                 // PTD5 → SPI1_SCK
    PORTD->PCR[6] = PORT_PCR_MUX(2);                 // PTD6 → SPI1_MOSI
    PORTD->PCR[7] = PORT_PCR_MUX(2);                 // PTD7 → SPI1_MISO
    PRINTF("[CP5b] SPI1 pins muxed (PTD5/6/7)\r\n");

    // ---------- 3. IRQ (PTA13) 設為 GPIO 輸入 + pull-up + falling edge 中斷 ----------
    //    PORT_PCR_IRQC(10) = 0b1010 → 下降緣觸發
    PORTA->PCR[13] = PORT_PCR_MUX(1)
                   | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK
                   | PORT_PCR_IRQC(10);
    PRINTF("[CP6] IRQ PORT configured\r\n");
    GPIOA->PDDR &= ~(1U << 13);                      // 輸入方向
    PORTA->ISFR = (1U << 13);                        // 清殘留旗標
    EnableIRQ(PORTA_IRQn);
    PRINTF("[CP7] IRQ configured & NVIC enabled\r\n");

    // ---------- 4. 板載紅燈 (PTE29) 設為輸出 ----------
    PORTE->PCR[29] = PORT_PCR_MUX(1);
    GPIOE->PDDR |= (1U << 29);
    GPIOE->PSOR = (1U << 29);                        // 預設滅 (active low)
    PRINTF("[CP8] LED init done\r\n");

    // ---------- 5. SPI1 Master 初始化 ----------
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

    // ---------- 6. Smoke test：讀 VersionReg ----------
    PRINTF("[CP11] Calling MFRC522_ReadReg...\r\n");
    uint8_t version = MFRC522_ReadReg(MFRC522_VERSION_REG);
    PRINTF("[CP12] ReadReg returned 0x%02X\r\n", version);
    PRINTF("MFRC522 Version: 0x%02X\r\n", version);

    // ---------- 6.5 Diagnostic: 多次讀同一 register 檢查 SPI 穩定性 ----------
    uint8_t v1 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    uint8_t v2 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    uint8_t v3 = MFRC522_ReadReg(MFRC522_VERSION_REG);
    PRINTF("[DIAG] VersionReg x3: 0x%02X 0x%02X 0x%02X (三個一樣=SPI 穩定)\r\n", v1, v2, v3);

    // ---------- 6.6 Diagnostic: Write-Readback 測試 ----------
    //    ModWidthReg (0x24) 是可讀可寫的暫存器，reset 後預設值為 0x26
    //    如果寫 0x55 進去再讀回 0x55 → SPI 讀寫雙向都正常
    uint8_t mw_orig = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] ModWidthReg (0x24) before write: 0x%02X (預期 0x26)\r\n", mw_orig);

    MFRC522_WriteReg(0x24, 0x55);
    uint8_t mw_after = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] After writing 0x55, read back: 0x%02X\r\n", mw_after);

    MFRC522_WriteReg(0x24, 0xAA);
    uint8_t mw_aa = MFRC522_ReadReg(0x24);
    PRINTF("[DIAG] After writing 0xAA, read back: 0x%02X\r\n", mw_aa);

    if (mw_after == 0x55 && mw_aa == 0xAA) {
        PRINTF("[DIAG] Write/Read both OK → SPI 100%% 通。0x82 只是 clone 版本號，晶片可用。\r\n");
    } else {
        PRINTF("[DIAG] Write/Read 不一致 → SPI 有 bit 層級問題，檢查接線或 CPHA/CPOL。\r\n");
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

    // ---------- 7. MFRC522 最小初始化（啟用天線 + IRQ 輸出）----------
    PRINTF("[INIT] Initializing MFRC522...\r\n");
    MFRC522_Init_Minimal();
    uint8_t txc_check = MFRC522_ReadReg(0x14);
    PRINTF("[INIT] TxControlReg = 0x%02X (bits 0,1 應為 1 → 天線 ON)\r\n", txc_check);
    PRINTF("[INIT] MFRC522 ready.\r\n");

    // ---------- 8. 主迴圈：定期送 REQA，用 TimerIRq 判斷是否有卡 ----------
    //    這顆 clone 的 RxIRq 每次都 set（不標準），但 TimerIRq 可靠：
    //      TimerIRq = 1 → 25ms 超時，沒卡
    //      TimerIRq = 0 → 卡在超時前回應了，有卡
    PRINTF("Polling for RFID card every ~300ms...\r\n");
    PRINTF("Expecting: no card → silent; card present → [CARD] ATQA output.\r\n");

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
                // 讀 ATQA (2 bytes)
                uint8_t atqa0 = MFRC522_ReadReg(0x09);
                uint8_t atqa1 = MFRC522_ReadReg(0x09);

                // 卡在 READY 狀態，立刻做 anti-collision 拿 UID
                uint8_t uid[4];
                uint8_t ac_err = MFRC522_AntiColl(uid);

                if (ac_err == 0) {
                    // 比對 UID 避免同張卡 spam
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
                    GPIOE->PCOR = (1U << 29);   // 紅燈恆亮 (有卡)
                }
                // AntiColl 失敗就靜靜忽略 (可能 flapping 中途抓到)
            }
        }

        // 定期送 REQA
        MFRC522_SendREQA();
        for (volatile uint32_t i = 0; i < 3000000; i++) { }

        // 連續 N 輪沒偵測 → 認定卡離開 (解決 flapping)
        if (last_uid_valid) {
            polls_since_detection++;
            if (polls_since_detection >= 5) {
                PRINTF("[CARD] Removed. (last UID=%c%c %c%c %c%c %c%c)\r\n",
                       HEX_HI(last_uid[0]), HEX_LO(last_uid[0]),
                       HEX_HI(last_uid[1]), HEX_LO(last_uid[1]),
                       HEX_HI(last_uid[2]), HEX_LO(last_uid[2]),
                       HEX_HI(last_uid[3]), HEX_LO(last_uid[3]));
                last_uid_valid = 0;
                GPIOE->PSOR = (1U << 29);   // 紅燈滅
            }
        }

        if (++poll_count % 20 == 0) {
            PRINTF("[HB] Polling... (%u rounds, state=%s)\r\n",
                   (unsigned)poll_count, last_uid_valid ? "CARD" : "empty");
        }
    }
}
