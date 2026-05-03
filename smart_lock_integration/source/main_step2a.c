/* main.c — Smart Lock Integration Step 2a
 *
 * Step 2a 範圍: 驗證 RFID ISR → flag → fsm_task polling 的 ISR-Task 介面通了
 *
 * 包含:
 *   - SPI1 + MFRC522 最小 init (soft reset + 啟動天線 + 啟用 IRQ 輸出)
 *   - fsm_task 週期送 REQA + polling rfid_detected_flag
 *   - PORTA_IRQHandler 只設 flag (不做 SPI)
 *
 * 不包含 (Step 2b 才做):
 *   - anti-collision UID 讀取
 *   - 白名單 is_authorized()
 *   - system_state 狀態轉換
 *   - io_task 接 state (Step 2c)
 *
 * 預期觀察:
 *   - 開機印 [INIT] MFRC522 ready
 *   - T1/T2/T4 round-robin 心跳
 *   - 卡靠近 → console 印 [FSM] rfid_detected_flag set!
 *   - 不認證,只證明硬體 → ISR → flag → task polling 整條鏈路通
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
// MFRC522 SPI / IRQ 配置 (對齊 standalone test)
// =====================================================================
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)

// CS = PTD4 (GPIO 手動控)
#define MFRC522_CS_HIGH()      (GPIOD->PSOR = (1U << 4))
#define MFRC522_CS_LOW()       (GPIOD->PCOR = (1U << 4))

// IRQ = PTA13 (falling edge,在 BOARD_InitPins() 已配置)

// =====================================================================
// ISR-Task 介面 flag (volatile uint8_t = atomic byte)
// =====================================================================
volatile uint8_t rfid_detected_flag = 0;

// =====================================================================
// PORTA ISR — 只設 flag,絕不做 SPI 或其他工作
// =====================================================================
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);   // 清 ISFR (write-1-to-clear)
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

// MFRC522 最小初始化: soft reset + timer + 100% ASK + 啟動天線 + 啟用 IRQ
static void MFRC522_Init_Minimal(void)
{
    MFRC522_WriteReg(0x01, 0x0F);   // Soft reset
    uint32_t timeout = 1000000;
    while ((MFRC522_ReadReg(0x01) & 0x10) && --timeout) { }

    MFRC522_WriteReg(0x2A, 0x80);   // TModeReg
    MFRC522_WriteReg(0x2B, 0xA9);
    MFRC522_WriteReg(0x2C, 0x03);
    MFRC522_WriteReg(0x2D, 0xE8);
    MFRC522_WriteReg(0x15, 0x40);   // TxASKReg: Force100ASK
    MFRC522_WriteReg(0x11, 0x3D);   // ModeReg: CRC preset 0x6363

    uint8_t txc = MFRC522_ReadReg(0x14);
    if ((txc & 0x03) != 0x03) {
        MFRC522_WriteReg(0x14, txc | 0x03);  // 啟動天線
    }
    MFRC522_WriteReg(0x02, 0xA0);   // ComIEnReg: IRqInv=1, RxIEn=1
    MFRC522_WriteReg(0x04, 0x7F);   // 清殘留 IRQ flag
}

// 送 REQA 命令 (對空氣大喊「有卡嗎」)
static void MFRC522_SendREQA(void)
{
    MFRC522_WriteReg(0x04, 0x7F);   // 清 IRQ flag
    MFRC522_WriteReg(0x0A, 0x80);   // Flush FIFO
    MFRC522_WriteReg(0x09, 0x26);   // REQA opcode
    MFRC522_WriteReg(0x0D, 0x07);   // BitFramingReg: 7-bit short frame
    MFRC522_WriteReg(0x01, 0x0C);   // Transceive
    MFRC522_WriteReg(0x0D, 0x87);   // StartSend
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
//   每輪: 送 REQA → 短延遲 → 檢查 flag → 印訊息
//   Step 2a 不做 SPI 讀 UID 也不做認證,只驗證 ISR → flag → task 路徑
void fsm_task(void)
{
    static uint32_t poll_count = 0;
    while (1) {
        // 1. 主動送 REQA 探測卡片
        MFRC522_SendREQA();

        // 2. 短延遲讓卡片有機會回應 (約 50ms)
        for (volatile uint32_t i = 0; i < 250000U; i++) { }

        // 3. 檢查 ISR 是否設了 flag
        if (rfid_detected_flag) {
            rfid_detected_flag = 0;
            PRINTF("[FSM] rfid_detected_flag set! (poll #%u)\r\n",
                   (unsigned)poll_count);
            // Step 2b 才會在這裡做 polled SPI + UID + validate
        }

        // 4. 心跳 (每 50 輪印一次,避免淹沒 console)
        if (++poll_count % 50 == 0) {
            PRINTF("[T3 FSM] polling... (#%u)\r\n", (unsigned)poll_count);
        }
    }
}

void io_task(void)
{
    while (1) {
        PRINTF("[T4 I/O] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// MFRC522 系統初始化 (在 process_start() 之前呼叫)
// =====================================================================
static void MFRC522_System_Init(void)
{
    // GPIO Output: PTD4 (CS) — pin mux 已在 BOARD_InitPins() 配為 GPIO
    GPIOD->PDDR |= (1U << 4);
    MFRC522_CS_HIGH();   // CS 預設 HIGH

    // SPI1 Master config
    spi_master_config_t cfg = { 0 };
    SPI_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Bps = 1000000U;
    cfg.polarity     = kSPI_ClockPolarityActiveHigh;
    cfg.phase        = kSPI_ClockPhaseFirstEdge;
    cfg.direction    = kSPI_MsbFirst;
    cfg.dataMode     = kSPI_8BitMode;
    SPI_MasterInit(MFRC522_SPI, &cfg, MFRC522_SPI_CLK_FREQ);

    // 確認 MFRC522 通訊
    uint8_t version = MFRC522_ReadReg(0x37);
    PRINTF("[INIT] MFRC522 Version: 0x%02X\r\n", version);

    // MFRC522 內部初始化 (天線 + IRQ 輸出)
    MFRC522_Init_Minimal();
    PRINTF("[INIT] MFRC522 ready (antenna ON, IRQ enabled)\r\n");

    // 啟用 PORTA NVIC 中斷 (PTA13 falling edge 已在 pin_mux 配置)
    PORTA->ISFR = (1U << 13);    // 清殘留 flag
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

    PRINTF("\r\n=== Smart Lock Integration Step 2a ===\r\n");
    PRINTF("Goal: verify RFID ISR -> flag -> fsm_task polling\r\n\r\n");

    // ---------- MFRC522 系統初始化 (SPI + chip init + NVIC) ----------
    MFRC522_System_Init();

    // ---------- 註冊 4 個 round-robin task ----------
    PRINTF("\r\nCreating 4 tasks...\r\n");
    if (process_create(buffer_update_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] T1 failed\r\n"); while (1) { }
    }
    if (process_create(fft_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] T2 failed\r\n"); while (1) { }
    }
    if (process_create(io_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] T4 failed\r\n"); while (1) { }
    }
    if (process_create(fsm_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] T3 failed\r\n"); while (1) { }
    }

    PRINTF("4 tasks registered. Tap an RFID card to test...\r\n\r\n");

    process_start();
    process_begin();

    PRINTF("[ERR] Scheduler returned unexpectedly!\r\n");
    while (1) { }
    return 0;
}
