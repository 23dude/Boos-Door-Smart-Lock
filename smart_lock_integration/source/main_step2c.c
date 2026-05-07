/* main.c — Smart Lock Integration Step 2c
 *
 * Step 2c 範圍: io_task 變成真正的 Reader,用 state_lock 保護 system_state,
 *               state_changed_flag 通知,紅燈反映 state 變化
 *
 * 新增 (相對 Step 2b):
 *   - lock_t state_lock (Lab 4 blocking lock)
 *   - volatile uint8_t state_changed_flag (Writer → Reader 通知)
 *   - fsm_task Writer pattern: l_lock → write state + set flag → l_unlock
 *   - io_task Reader pattern:  l_lock → check flag → snapshot state → l_unlock → 驅動 LED
 *   - 板載紅燈 (PTE29) 即時反映 state (UNLOCKED=亮,LOCKED=滅)
 *
 * 注意:
 *   - lock_blocking.c 必須加入 build (Step 2a 曾 exclude,現在要重新 include)
 *   - 沒用 condition variable (lab4 沒提供),io_task 用短 polling 替代
 *
 * 預期觀察:
 *   - 沒卡: 紅燈滅,console 安靜
 *   - 卡 A 靠近: PASS → ST_UNLOCKED → 紅燈亮 + io_task 立刻印新狀態
 *   - 卡 A 拿開: Removed → ST_LOCKED → 紅燈滅
 *   - 卡 B 靠近: DENIED → state 不變 → 紅燈不變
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
#include "lock.h"

// =====================================================================
// Stack & 心跳
// =====================================================================
#define STACK_SIZE       256

// =====================================================================
// MFRC522 SPI / IRQ 配置
// =====================================================================
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)
#define MFRC522_CS_HIGH()      (GPIOD->PSOR = (1U << 4))
#define MFRC522_CS_LOW()       (GPIOD->PCOR = (1U << 4))

// =====================================================================
// 板載紅燈 (PTE29, active low)
// =====================================================================
#define RED_LED_ON()           (GPIOE->PCOR = (1U << 29))
#define RED_LED_OFF()          (GPIOE->PSOR = (1U << 29))

// =====================================================================
// FSM 狀態 (Step 2c 只用 LOCKED / UNLOCKED;ALARM_* 留 Step 3/4)
// =====================================================================
typedef enum {
    ST_LOCKED = 0,
    ST_UNLOCKED,
    ST_ALARM_VIBRATION,
    ST_ALARM_TIMEOUT,
} state_t;

//   受 state_lock 保護的共享資源
volatile state_t  system_state         = ST_LOCKED;
volatile uint8_t  state_changed_flag   = 0;
lock_t            state_lock;             /* l_init 在 main 裡呼叫 */

// =====================================================================
// 白名單
// =====================================================================
static const uint8_t whitelist[][4] = {
    { 0x85, 0x2B, 0x0F, 0x02 },   // 卡 A — 授權
    // 卡 B (45 4F C8 05) 不在白名單,測試 DENIED 路徑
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
// PRINTF hex helper
// =====================================================================
static inline char hex_nibble(uint8_t n) {
    return (n < 10) ? ('0' + n) : ('A' + n - 10);
}
#define HEX_HI(b)  hex_nibble(((b) >> 4) & 0x0F)
#define HEX_LO(b)  hex_nibble((b) & 0x0F)

// =====================================================================
// ISR-Task 介面 flag
// =====================================================================
volatile uint8_t rfid_detected_flag = 0;

void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);
    }
}

// =====================================================================
// MFRC522 SPI Helpers (與 Step 2b 相同)
// =====================================================================
static uint8_t MFRC522_ReadReg(uint8_t reg)
{
    uint8_t txData[2] = { ((reg << 1) & 0x7E) | 0x80, 0x00 };
    uint8_t rxData[2] = { 0, 0 };
    spi_transfer_t xfer = { 0 };
    xfer.txData = txData; xfer.rxData = rxData; xfer.dataSize = 2;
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
    xfer.txData = txData; xfer.rxData = rxData; xfer.dataSize = 2;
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
//    Writer pattern: 寫 system_state 必須走這個 helper
// =====================================================================
static void fsm_set_state(state_t new_state)
{
    l_lock(&state_lock);
    system_state       = new_state;
    state_changed_flag = 1;
    l_unlock(&state_lock);
}

// =====================================================================
// 4 個 task body
// =====================================================================

// Task 1
void buffer_update_task(void)
{
    while (1) {
        for (volatile uint32_t i = 0; i < 5000000U; i++) { }
        // Step 2c 階段 T1 不印心跳,讓 console 乾淨,只看 [CARD] 與 [LED]
    }
}


// Task 2
void fft_task(void)
{
    while (1) {
        for (volatile uint32_t i = 0; i < 5000000U; i++) { }
        // 同上,Step 2c 階段 T2 不印心跳
    }
}

// Task 3: FSM (Writer)
void fsm_task(void)
{
    static uint8_t  last_uid[4]            = { 0, 0, 0, 0 };
    static uint8_t  last_uid_valid         = 0;
    static uint32_t polls_since_detection  = 0;

    // ─── Busy-loop calibration (跑一次,測 250000 iter 多久) ───
    {
        uint32_t t0_sec  = current_time.sec;
        uint32_t t0_msec = current_time.msec;
        for (volatile uint32_t i = 0; i < 250000U; i++) { }
        uint32_t t1_sec  = current_time.sec;
        uint32_t t1_msec = current_time.msec;
        uint32_t elapsed_ms = (t1_sec - t0_sec) * 1000 + t1_msec - t0_msec;
        PRINTF("[BENCH] 250000 busy-loop iter = %u ms "
               "(per 1000 iter ~ %u us)\r\n",
               (unsigned)elapsed_ms,
               (unsigned)(elapsed_ms * 1000U / 250U));
    }

    while (1) {
        MFRC522_SendREQA();
        for (volatile uint32_t i = 0; i < 10000U; i++) { }   /* ~10ms (real) — bench 校正後值 */

        if (rfid_detected_flag) {
            rfid_detected_flag = 0;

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

                        if (is_authorized(uid)) {
                            PRINTF("  [AUTH] PASS  → ST_UNLOCKED\r\n");
                            fsm_set_state(ST_UNLOCKED);   //   走 Writer pattern
                        } else {
                            PRINTF("  [AUTH] DENIED → state stays ST_LOCKED\r\n");
                            // 不需 fsm_set_state(LOCKED) — state 本來就是 LOCKED
                        }

                        last_uid[0] = uid[0]; last_uid[1] = uid[1];
                        last_uid[2] = uid[2]; last_uid[3] = uid[3];
                        last_uid_valid = 1;
                    }
                    polls_since_detection = 0;
                }
            }
        }

        if (last_uid_valid) {
            polls_since_detection++;
            if (polls_since_detection >= 25) {
                PRINTF("[CARD] Removed. (last UID=%c%c %c%c %c%c %c%c) "
                       "→ ST_LOCKED\r\n",
                       HEX_HI(last_uid[0]), HEX_LO(last_uid[0]),
                       HEX_HI(last_uid[1]), HEX_LO(last_uid[1]),
                       HEX_HI(last_uid[2]), HEX_LO(last_uid[2]),
                       HEX_HI(last_uid[3]), HEX_LO(last_uid[3]));
                last_uid_valid = 0;
                fsm_set_state(ST_LOCKED);   //    走 Writer pattern
            }
        }
    }
}

// Task 4: I/O (Reader)
//   Reader pattern:
//     l_lock → 檢查 state_changed_flag
//     有變 → 清 flag → snapshot state → l_unlock → 鎖外驅動硬體
//     沒變 → l_unlock → 短延遲再 poll
void io_task(void)
{
    while (1) {
        l_lock(&state_lock);
        if (state_changed_flag) {
            state_changed_flag = 0;
            state_t snapshot = system_state;
            l_unlock(&state_lock);

            // 鎖外執行硬體 I/O (避免 hold lock 太久阻塞 fsm_task)
            switch (snapshot) {
                case ST_UNLOCKED:
                    RED_LED_ON();
                    PRINTF("[T4 I/O] state=UNLOCKED → LED ON\r\n");
                    break;
                case ST_LOCKED:
                    RED_LED_OFF();
                    PRINTF("[T4 I/O] state=LOCKED   → LED OFF\r\n");
                    break;
                case ST_ALARM_VIBRATION:
                case ST_ALARM_TIMEOUT:
                    // Step 3/4 才會用到
                    PRINTF("[T4 I/O] state=ALARM (Step 3/4 處理)\r\n");
                    break;
            }
        } else {
            l_unlock(&state_lock);
            // 沒事做時短暫 spin (非阻塞 yield)
            for (volatile uint32_t i = 0; i < 100000U; i++) { }
        }
    }
}

// =====================================================================
// 系統初始化
// =====================================================================
static void System_Init_All(void)
{
    // GPIO output: PTD4 (CS) + PTE29 (LED)
    GPIOD->PDDR |= (1U << 4);
    MFRC522_CS_HIGH();
    GPIOE->PDDR |= (1U << 29);
    RED_LED_OFF();   // 開機紅燈滅

    // SPI1 Master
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

    //    初始化 state_lock
    l_init(&state_lock);
    PRINTF("[INIT] state_lock initialized\r\n");
}

// =====================================================================
// main
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration Step 2c ===\r\n");
    PRINTF("Goal: state_lock + Reader/Writer pattern + LED reflect state\r\n");

    PRINTF("Whitelist size: %u\r\n", (unsigned)WHITELIST_SIZE);
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        PRINTF("  Card #%u: UID=%c%c %c%c %c%c %c%c\r\n", i,
               HEX_HI(whitelist[i][0]), HEX_LO(whitelist[i][0]),
               HEX_HI(whitelist[i][1]), HEX_LO(whitelist[i][1]),
               HEX_HI(whitelist[i][2]), HEX_LO(whitelist[i][2]),
               HEX_HI(whitelist[i][3]), HEX_LO(whitelist[i][3]));
    }

    System_Init_All();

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
