/* main.c — Smart Lock Integration Step 1
 *
 * 目標: 建立 EDF scheduler + 4 個空 task 的最小骨架,驗證:
 *   - SDK base (BOARD_InitPins / PRINTF UART / SPI / I2C / SLCD include) 與
 *     lab5 bare-metal scheduler (3140.s / process.c / realtime.h) 能共存編譯
 *   - 4 個 task 都能被排程喚醒 (3 個 round-robin + 1 個 EDF 週期)
 *   - 沒有 HardFault 或 stack overflow
 *
 * 預期輸出 (UART terminal @ 115200 baud):
 *   === Smart Lock Integration Step 1 ===
 *   Creating 4 tasks...
 *   Starting scheduler...
 *   [T3 FSM] tick 0
 *   [T3 FSM] tick 1
 *   ...
 *   [T1 BufUpdate] alive
 *   [T2 FFT] alive
 *   [T4 I/O] alive
 *   ...
 *
 *   每 ~10ms 看到 [T3] FSM tick (EDF period)
 *   每 ~1s 看到 [T1] / [T2] / [T4] 心跳 (round-robin)
 *
 * 通過後再進 Step 2: 接 RFID flag → FSM event → io_task 動 servo / LCD
 */

#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"

#include "3140_concur.h"
#include "process.h"
#include "realtime.h"

// =====================================================================
// Stack 大小 — 256 words (1024 bytes) 對空 task 已經很寬鬆
// 若 PRINTF 內部有大量字串格式化導致 stack overflow,可調大到 512
// =====================================================================
#define STACK_SIZE       256
#define HEARTBEAT_LOOPS  5000000U   // 粗略 ~1 秒延遲 (24MHz bus clock 估算)

// =====================================================================
// Task 1: Buffer Update (整合後負責: PIT ISR → IMU sample_queue 中繼到 history_buffer)
// Step 1 階段為空殼,只印心跳
// =====================================================================
void buffer_update_task(void)
{
    while (1) {
        PRINTF("[T1 BufUpdate] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// Task 2: FFT (整合後負責: P(s_imu) → snapshot history_buffer → FFT → 觸發 ALARM)
// Step 1 階段為空殼,只印心跳
// =====================================================================
void fft_task(void)
{
    while (1) {
        PRINTF("[T2 FFT] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// Task 3: FSM / Logic
//
// 設計筆記: lab5 的 process_rt_create 是「一次性 deadline」task,return 後
//           會被釋放,不會週期性重新呼叫。Step 1 用 process_create 走 round-robin
//           即可驗證共存。實際整合 (Step 2/3) 再考慮:
//             (a) 自我重新註冊: fsm_task 結束前再 process_rt_create 自己
//             (b) round-robin + current_time 軟體計時做 10ms polling
//
// 整合後負責:
//   - 輪詢 rfid_detected_flag → polled SPI 取 UID → validate
//   - 輪詢 door_closed_flag (50ms debounce + PDIR 確認)
//   - 監測 unlock_time 10s timeout
// Step 1 階段只印心跳證明被排程
// =====================================================================
void fsm_task(void)
{
    static uint32_t tick_count = 0;
    while (1) {
        PRINTF("[T3 FSM] tick %u\r\n", (unsigned)tick_count++);
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// Task 4: I/O (Reader, Condition Variable wait)
// 整合後負責: cond_wait(state_cv) → 讀 system_state snapshot → 驅動 LCD/Servo/LED/Buzzer
// Step 1 階段為空殼,只印心跳
// =====================================================================
void io_task(void)
{
    while (1) {
        PRINTF("[T4 I/O] alive\r\n");
        for (volatile uint32_t i = 0; i < HEARTBEAT_LOOPS; i++) { }
    }
}

// =====================================================================
// EDF 驗證 task — 驗證 process_rt_create 能正確優先排程
//
// 設計:
//   start    = {0, 0}     立即可執行
//   deadline = {5, 0}     5 秒寬鬆 deadline (不會 deadline_miss)
//   工作量    = 10 次 print + 短 busy loop (~800ms 完成)
//
// 預期觀察:
//   - 所有 [RT BURST] 連續 10 次出現後才看到任何 round-robin 訊息
//   - 證明 EDF 優先級高於 round-robin
//   - 跑完後 [RT BURST DONE] 出現,接著 round-robin 開始
//
// 通過後可確認:
//   ✓ process_rt_create 簽名正確 (含 realtime_t * 指標傳遞)
//   ✓ rt_ready_queue 排程邏輯正確 (RT 永遠先於 non-RT)
//   ✓ PIT preempt 後 RT 仍能被重新選中 (因 deadline 最早)
//   ✓ RT task return → process_free → 釋放 stack 與 PCB
// =====================================================================
void rt_burst_task(void)
{
    int i;
    for (i = 0; i < 10; i++) {
        PRINTF("[RT BURST] %d / 10\r\n", i + 1);
        for (volatile uint32_t j = 0; j < 1000000U; j++) { }
    }
    PRINTF("[RT BURST DONE] Yielding to round-robin...\r\n");
    /* Return — lab5 scheduler 會釋放 stack 並從 rt_ready_queue 移除 */
}

// =====================================================================
// main — 系統初始化 + 註冊 4 個 task + 啟動 scheduler
// =====================================================================
int main(void)
{
    // ---------- SDK 標準初始化 ----------
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration Step 1 ===\r\n");
    PRINTF("Goal: verify SDK + EDF scheduler + 4 task skeleton can coexist.\r\n");
    PRINTF("\r\nCreating 4 tasks...\r\n");

    // ---------- 註冊 3 個普通 task (round-robin FIFO) ----------
    if (process_create(buffer_update_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] Failed to create T1 (Buffer Update)\r\n");
        while (1) { }
    }
    if (process_create(fft_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] Failed to create T2 (FFT)\r\n");
        while (1) { }
    }
    if (process_create(io_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] Failed to create T4 (I/O)\r\n");
        while (1) { }
    }

    // ---------- 註冊 Task 3 FSM (Step 1 暫用 round-robin,非 EDF) ----------
    // 真正的 EDF 週期排程留到 Step 2/3 整合時再實作
    if (process_create(fsm_task, STACK_SIZE) < 0) {
        PRINTF("[ERR] Failed to create T3 (FSM)\r\n");
        while (1) { }
    }

    // ---------- 註冊 EDF 驗證 task (一次性,驗證完會自動釋放) ----------
    realtime_t rt_start    = { 0, 0 };
    realtime_t rt_deadline = { 5, 0 };  /* 5s 寬鬆 deadline,不會 miss */
    if (process_rt_create(rt_burst_task, STACK_SIZE, &rt_start, &rt_deadline) < 0) {
        PRINTF("[ERR] Failed to create RT burst task\r\n");
        while (1) { }
    }

    PRINTF("4 round-robin + 1 RT task registered. Starting scheduler...\r\n\r\n");

    // ---------- 啟動 scheduler ----------
    process_start();   // arm PIT timer (10ms tick)
    process_begin();   // SVC #0 → 第一次 context switch 進入第一個 task

    // ---------- 永遠不會到這 ----------
    // process_begin 只在所有 process 結束才返回。我們的 task 都是 while(1),
    // EDF task 會一直被 release,理論上不會 return。
    PRINTF("[ERR] Scheduler returned unexpectedly!\r\n");
    while (1) { }

    return 0;
}
