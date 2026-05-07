/* main.c — Smart Lock Integration Step 2b
 *
 * Step 2b 範圍: 把 RFID 完整認證流接進 fsm_task
 *   - TimerIRq 過濾 clone 假觸發
 *   - Anti-collision (SEL=0x93) 取 4-byte UID
 *   - BCC 校驗
 *   - Whitelist 比對 (is_authorized)
 *   - system_state 狀態轉換 (LOCKED ↔ UNLOCKED)
 *   - UID 去重 (避免同卡 spam)
 *
 * 不包含 (Step 2c 才做):
 *   - io_task 接 system_state
 *   - state_lock + cond_signal (Writer/Reader 同步)
 *   - 紅燈 / Servo / LCD 真實輸出
 *
 * 預期觀察:
 *   - 沒卡: 完全靜默 (除了 round-robin 心跳)
 *   - 卡 A 靠近: [CARD] Detected! UID=85 2B 0F 02 → [AUTH] PASS → state=ST_UNLOCKED
 *   - 卡 B 靠近: [CARD] Detected! UID=45 4F C8 05 → [AUTH] DENIED → state stays ST_LOCKED
 *   - 卡離開: [CARD] Removed → state=ST_LOCKED (連續 5 次沒偵測)
 */

#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "fsl_spi.h"
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"

#include "3140_concur.h"
#include "process.h"
#include "realtime.h"

// =====================================================================
// Stack & 心跳
// =====================================================================
#define STACK_SIZE       256
#define HEARTBEAT_LOOPS  5000000U

// =====================================================================
// MFRC522 SPI / IRQ 配置
// =====================================================================
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)
#define MFRC522_CS_HIGH()      (GPIOD->PSOR = (1U << 4))
#define MFRC522_CS_LOW()       (GPIOD->PCOR = (1U << 4))

// =====================================================================
// FSM 狀態 (Step 2b 只用 LOCKED / UNLOCKED;ST_ALARM_* 留 Step 3)
// =====================================================================
typedef enum {
    ST_LOCKED = 0,
    ST_UNLOCKED,
    ST_ALARM_VIBRATION,   // Step 4 才會用
    ST_ALARM_TIMEOUT,     // Step 3 才會用
} state_t;

volatile state_t system_state = ST_LOCKED;

// =====================================================================
// 白名單 (Step 2b 只授權卡 A,卡 B 故意不放當 DENIED 測試)
// =====================================================================
static const uint8_t whitelist[][4] = {
    { 0x85, 0x2B, 0x0F, 0x02 },   // 卡 A — 授權
    // 卡 B (45 4F C8 05) 故意不放,測試 DENIED 路徑
};
#define WHITELIST_SIZE  (sizeof(whitelist) / 4)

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
// PRINTF hex helper (SDK 精簡 PRINTF 不支援 %02X 補零)
// =====================================================================
static inline char hex_nibble(uint8_t n) {
    return (n < 10) ? ('0' + n) : ('A' + n - 10);
}
#define HEX_HI(b)  hex_nibble(((b) >> 4) & 0x0F)
#define HEX_LO(b)  hex_nibble((b) & 0x0F)

// =====================================================================
// ISR-Task 介面 flag (atomic byte)
// =====================================================================
volatile uint8_t rfid_detected_flag = 0;

// =====================================================================
// PORTA ISR — 只設 flag
// =====================================================================
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);
    }
}

// =====================================================================
// MFRC522 SPI Helpers
// =====================================================================
static uint8_t MFRC522_ReadReg(uint8_t reg)
{
    uint8_t txData[2] = { ((reg << 1) & 0x7E) | 0x80, 0x00 };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };
    xfer.txData   = txData;
    xfer.rxData   = rxData;
    xfer.dataSize = 2;
    MFRC522_CS_LOW();
    SPI_MasterTransferBlocking(MFRC522_SPI, &xfer);
    MFRC522_CS_HIGH();
    return rxData[1];
}

static void MFRC522_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t txData[2] = { (reg << 1) & 0x7E, val };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };
    xfer.txData   = txData;
    xfer.rxData   = rxData;
    xfer.dataSize = 2;
    MFRC522_CS_LOW();
    SPI_MasterTransferBlocking(MFRC522_SPI, &xfer);
    MFRC522_CS_HIGH();
}

static void MFRC522_Init_Minimal(void)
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

static void MFRC522_SendREQA(void)
{
    MFRC522_WriteReg(0x04, 0x7F);
    MFRC522_WriteReg(0x0A, 0x80);
    MFRC522_WriteReg(0x09, 0x26);
    MFRC522_WriteReg(0x0D, 0x07);
    MFRC522_WriteReg(0x01, 0x0C);
    MFRC522_WriteReg(0x0D, 0x87);
}

// Anti-collision (SEL=0x93) — 讀 4-byte UID + BCC 校驗
// 回傳 0 = 成功;非 0 = 失敗 (見錯誤碼註解)
static uint8_t MFRC522_AntiColl(uint8_t *uid)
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
        if (irq & 0x20) break;        // RxIRq → 有回應
        if (irq & 0x01) return 1;     // TimerIRq → 超時
    }
    if (timeout == 0) return 2;

    uint8_t err = MFRC522_ReadReg(0x06);
    if (err & 0x1B) return 3;          // 各種 error

    uint8_t fifo_len = MFRC522_ReadReg(0x0A) & 0x7F;
    if (fifo_len < 5) return 4;

    uint8_t bcc = 0;
    for (int i = 0; i < 4; i++) {
        uid[i] = MFRC522_ReadReg(0x09);
        bcc ^= uid[i];
    }
    uint8_t rx_bcc = MFRC522_ReadReg(0x09);
    if (bcc != rx_bcc) return 5;       // BCC 校驗失敗

    return 0;
}

// =====================================================================
// 4 個 task body
// =====================================================================
void buffer_update_task(void)
{
    while (1) {
        PRINTF("[T1 BufUpdate] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

void fft_task(void)
{
    while (1) {
        PRINTF("[T2 FFT] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// Task 3: FSM
//   完整 RFID 認證流: 偵測 → polled SPI → UID → validate → state transition
//   去重邏輯: 同 UID 連續刷不重複印;5 次沒偵測視為卡離開
void fsm_task(void)
{
    static uint8_t  last_uid[4]            = { 0, 0, 0, 0 };
    static uint8_t  last_uid_valid         = 0;
    static uint32_t polls_since_detection  = 0;

    while (1) {
        // 1. 主動送 REQA 探測卡片
        MFRC522_SendREQA();

        // 2. 等卡片回應 (~50ms)
        for (volatile uint32_t i = 0; i < 250000U; i++) { }

        // 3. ISR 設 flag → 處理本輪偵測結果
        if (rfid_detected_flag) {
            rfid_detected_flag = 0;

            // 讀 ComIrqReg 判斷真假觸發 (clone chip 必要)
            uint8_t irq_flags  = MFRC522_ReadReg(0x04);
            uint8_t timer_fired = irq_flags & 0x01;
            uint8_t fifo_level  = MFRC522_ReadReg(0x0A) & 0x7F;
            uint8_t error_reg   = MFRC522_ReadReg(0x06);

            if (!timer_fired && fifo_level >= 2 && (error_reg & 0x13) == 0) {
                // 真有卡 → 讀 ATQA
                uint8_t atqa0 = MFRC522_ReadReg(0x09);
                uint8_t atqa1 = MFRC522_ReadReg(0x09);

                // 卡在 READY 狀態,做 anti-collision 拿 UID
                uint8_t uid[4];
                uint8_t ac_err = MFRC522_AntiColl(uid);

                if (ac_err == 0) {
                    // 去重: 同 UID 不重複印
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

                        //    認證 + state transition
                        if (is_authorized(uid)) {
                            PRINTF("  [AUTH] PASS  → ST_UNLOCKED\r\n");
                            system_state = ST_UNLOCKED;
                        } else {
                            PRINTF("  [AUTH] DENIED → state stays ST_LOCKED\r\n");
                            // system_state 不變
                        }

                        last_uid[0] = uid[0]; last_uid[1] = uid[1];
                        last_uid[2] = uid[2]; last_uid[3] = uid[3];
                        last_uid_valid = 1;
                    }
                    polls_since_detection = 0;
                }
            }
        }

        // 4. 卡離開偵測 (連續 5 輪沒偵測 → 視為離開,回鎖定)
        if (last_uid_valid) {
            polls_since_detection++;
            if (polls_since_detection >= 5) {
                PRINTF("[CARD] Removed. (last UID=%c%c %c%c %c%c %c%c) "
                       "→ ST_LOCKED\r\n",
                       HEX_HI(last_uid[0]), HEX_LO(last_uid[0]),
                       HEX_HI(last_uid[1]), HEX_LO(last_uid[1]),
                       HEX_HI(last_uid[2]), HEX_LO(last_uid[2]),
                       HEX_HI(last_uid[3]), HEX_LO(last_uid[3]));
                last_uid_valid = 0;
                system_state   = ST_LOCKED;
            }
        }
    }
}

void io_task(void)
{
    // Step 2c 才會接 system_state,目前只印心跳
    while (1) {
        PRINTF("[T4 I/O] alive (state=%s)\r\n",
               system_state == ST_UNLOCKED ? "UNLOCKED" : "LOCKED");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// MFRC522 系統初始化
// =====================================================================
static void MFRC522_System_Init(void)
{
    GPIOD->PDDR |= (1U << 4);
    MFRC522_CS_HIGH();

    spi_master_config_t cfg = { 0 };
    SPI_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Bps = 1000000U;
    cfg.polarity     = kSPI_ClockPolarityActiveHigh;
    cfg.phase        = kSPI_ClockPhaseFirstEdge;
    cfg.direction    = kSPI_MsbFirst;
    cfg.dataMode     = kSPI_8BitMode;
    SPI_MasterInit(MFRC522_SPI, &cfg, MFRC522_SPI_CLK_FREQ);

    uint8_t version = MFRC522_ReadReg(0x37);
    PRINTF("[INIT] MFRC522 Version: 0x%c%c\r\n",
           HEX_HI(version), HEX_LO(version));

    MFRC522_Init_Minimal();
    PRINTF("[INIT] MFRC522 ready (antenna ON, IRQ enabled)\r\n");

    PORTA->ISFR = (1U << 13);
    EnableIRQ(PORTA_IRQn);
    PRINTF("[INIT] PORTA_IRQn enabled (RFID detection ready)\r\n");
}

// =====================================================================
// main
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration Step 2b ===\r\n");
    PRINTF("Goal: full RFID auth flow + system_state transition\r\n");

    PRINTF("Whitelist size: %u\r\n", (unsigned)WHITELIST_SIZE);
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        PRINTF("  Card #%u: UID=%c%c %c%c %c%c %c%c\r\n", i,
               HEX_HI(whitelist[i][0]), HEX_LO(whitelist[i][0]),
               HEX_HI(whitelist[i][1]), HEX_LO(whitelist[i][1]),
               HEX_HI(whitelist[i][2]), HEX_LO(whitelist[i][2]),
               HEX_HI(whitelist[i][3]), HEX_LO(whitelist[i][3]));
    }

    MFRC522_System_Init();

    PRINTF("\r\nCreating 4 tasks...\r\n");
    if (process_create(buffer_update_task, STACK_SIZE) < 0) { PRINTF("[ERR] T1\r\n"); while (1) { } }
    if (process_create(fft_task,            STACK_SIZE) < 0) { PRINTF("[ERR] T2\r\n"); while (1) { } }
    if (process_create(io_task,             STACK_SIZE) < 0) { PRINTF("[ERR] T4\r\n"); while (1) { } }
    if (process_create(fsm_task,            STACK_SIZE) < 0) { PRINTF("[ERR] T3\r\n"); while (1) { } }
    PRINTF("4 tasks registered. Tap RFID cards to test...\r\n\r\n");

    process_start();
    process_begin();

    PRINTF("[ERR] Scheduler returned!\r\n");
    while (1) { }
    return 0;
}
