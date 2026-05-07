/* main.c — Smart Lock Integration Step 4 + ST_ALARM_VIBRATION
 *
 * Step 4 範圍:讓 ST_ALARM_VIBRATION 真正運作 — LOCKED 中震動觸發告警
 *
 * 行為改變(相對 Step 3c):
 *   - LOCKED 中偵測到震動 → ST_ALARM_VIBRATION(buzzer 持續 + WS2812 閃紅
 *     + LCD "ALAr" + servo 維持 0°)
 *   - ALARM_VIBRATION 中刷 valid card → ST_LOCKED(唯一解除路徑)
 *   - ALARM_VIBRATION 中刷 invalid card:完全忽略,不切 DENIED
 *   - ALARM_VIBRATION 中 reed switch:完全忽略
 *   - 偵測機制:MMA8451Q 內建 hardware transient detection,INT1 → PTC5
 *     falling edge IRQ,ELE=0 不 latch(免讀 TRANSIENT_SRC 清除)
 *
 * 保留 (從 Step 2e-iii / 3a / 3b / 3c):
 *   - 全部 hardware 行為(Servo / Buzzer / WS2812B / LCD / RFID / Reed)
 *   - ST_ALARM_TIMEOUT(門開太久)流程
 *   - reed switch 設計(PTC9 + step 1.5b ALARM_TIMEOUT polling fallback)
 *   - fsm_task EDF RT 10ms 週期,self-renew
 *   - cooldown 機制(PASS INDEFINITE / DENIED 1s timer)
 *   - io_task ALARM_* 分支(buzzer ON + WS2812 idle 閃 + servo HOLD)
 *
 * 預期觀察:
 *   - 開機:[INIT] MMA8451Q ready + [INIT] IMU INT1 ready
 *   - LOCKED 中搖板:[VIBRATION] motion detected → ST_ALARM_VIBRATION
 *                    LCD ALAr + buzzer 響不停 + WS2812 閃紅
 *   - ALARM 中刷 valid:[AUTH] PASS → ST_LOCKED (alarm released by valid card)
 *   - ALARM 中刷 invalid:[AUTH] DENIED ignored (alarm only accepts valid card)
 */

#include "fsl_common.h"
#include "fsl_debug_console.h"
#include "fsl_spi.h"
#include "fsl_i2c.h"
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"

#include "3140_concur.h"
#include "process.h"
#include "realtime.h"
#include "lock.h"
#include "lcd.h"
#include "ws2812.h"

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
// WS2812B 序列 LED (PTE3,daisy-chain 2 顆)
//   set_led 是 atomic bit-bang ~35µs/顆,期間如果 ISR 搶 CPU 會打亂時序
//   → 用 ws2812_atomic_set() helper 包起來,呼叫前 disable IRQ,
//      迴圈內連送 WS2812_LED_COUNT 顆,讓兩顆同色
//   亮度刻意壓低(64/128/255)避免太刺眼+省電流
// =====================================================================
#define WS2812_LED_COUNT 2

static const grb32_t COLOR_LOCKED   = { .blue=0,  .red=64, .green=0,  .pad=0 };  /* 紅:鎖門 */
static const grb32_t COLOR_UNLOCKED = { .blue=0,  .red=0,  .green=64, .pad=0 };  /* 綠:開門 */
static const grb32_t COLOR_DENIED   = { .blue=0,  .red=64, .green=24, .pad=0 };  /* 橙:拒絕 */
static const grb32_t COLOR_ALARM    = { .blue=0,  .red=128,.green=0,  .pad=0 };  /* 亮紅:警報 */
static const grb32_t COLOR_OFF      = { .blue=0,  .red=0,  .green=0,  .pad=0 };  /* 全滅 */

static inline void ws2812_atomic_set(grb32_t color)
{
    __disable_irq();
    for (uint32_t i = 0; i < WS2812_LED_COUNT; i++) {
        set_led(color);
    }
    __enable_irq();
}

// =====================================================================
// Servo 控制 (PTA5 / TPM0_CH2 / 50Hz PWM,從 servo standalone test 移植)
//   TPM_clk = OSCERCLK / 4 = 8MHz / 4 = 2MHz (PS = log2(4) = 2)
//   週期    = 2MHz / 50Hz = 40000 ticks → MOD = 39999
//   1.0 ms = 2000 ticks → 0°  (POS_LOCKED,鎖門)
//   1.5 ms = 3000 ticks → 90° (中立)
//   2.0 ms = 4000 ticks → 180°(POS_UNLOCKED,開門)
//
// 與 buzzer 共存:不同 TPM (TPM0 vs TPM1),MOD/PS 互不干擾
//                 共用 OSCERCLK 時脈源,TPMSRC=2 在兩個 Init 都設,
//                 因為值相同,呼叫順序無所謂
// =====================================================================
#define SERVO_PIN            5
#define SERVO_CH             2
#define SERVO_PS_LOG2        2          /* PS=2 → 除以 4 */
#define SERVO_MOD            39999

#define SERVO_POS_LOCKED     2000       /* 0°   鎖門 */
#define SERVO_POS_UNLOCKED   3000       /* 90°  開門 */

static inline void servo_set(uint16_t ticks)
{
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

static void Servo_Init(void)
{
    /* TPM0 時脈閘 */
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    /* OSCERCLK 啟用 + TPMSRC 選 OSCERCLK (與 buzzer 共用) */
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* PTA5 ALT3 = TPM0_CH2 已在 BOARD_InitPins() 配置,這裡不重設 */

    TPM0->SC = 0;                                       /* 暫停 */
    TPM0->MOD = SERVO_MOD;
    TPM0->CONTROLS[SERVO_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[SERVO_CH].CnV  = SERVO_POS_LOCKED;   /* 開機鎖門 */
    TPM0->SC = TPM_SC_CMOD(1) | TPM_SC_PS(SERVO_PS_LOG2);   /* 啟動 */
}

// =====================================================================
// Buzzer 控制 (PTE20 / TPM1_CH0 / 2kHz PWM,從 PTA12 搬離 PortA)
//   TPM_clk = OSCERCLK = 8MHz (PS=0)
//   週期    = 8MHz / 2kHz = 4000 ticks → MOD = 3999
//   50% duty = CnV = 2000  (響)
//   0%  duty = CnV = 0     (靜音)
//   pin mux 已在 BOARD_InitPins() 設好 (PORTE 20 = ALT3),這裡不重設
// =====================================================================
#define BUZZER_PIN     20
#define BUZZER_CH      0
#define BUZZER_MOD     3999       /* 2 kHz @ OSCERCLK 8MHz, PS=0 (success/alarm) */
#define BUZZER_DUTY_ON 2000

#define BUZZER_FAIL_MOD   15999   /* 500 Hz, 較沉的失敗音 */
#define BUZZER_FAIL_DUTY  8000

static inline void buzzer_on(void)
{
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_DUTY_ON;
}

static inline void buzzer_off(void)
{
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
}

/* Wall-clock based delay,不依賴 round-robin / CPU 占比
 *   用 PIT1 的 1ms tick(current_time)做 polling
 *   PIT0/PIT1 共用 IRQ 22,即使 io_task busy-loop 中,IRQ 仍會 fire →
 *   assembly ISR → process_select → PIT1_Service 更新 current_time
 *   io_task 內全部用此取代 busy-loop iter 校準,scheduler 配置改變不會壞掉 */
static void delay_ms_walltime(uint32_t ms)
{
    realtime_t start = current_time;
    while (1) {
        int dsec  = (int)current_time.sec  - (int)start.sec;
        int dmsec = (int)current_time.msec - (int)start.msec;
        int elapsed = dsec * 1000 + dmsec;
        if (elapsed >= (int)ms) break;
    }
}

/* 失敗音:500Hz 兩短 beep (90ms beep + 70ms 靜默 + 90ms beep)
 *   - 與成功音(2kHz 單聲 200ms)在頻率與節奏上都不同,使用者好分辨
 *   - 結束後把 MOD 還原為 BUZZER_MOD,以免影響後續 buzzer_on() 成功音
 *   - 用 wall-clock delay,不受 scheduler 配置影響 */
static void buzzer_fail_pattern(void)
{
    /* 切到 500Hz */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_FAIL_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);

    delay_ms_walltime(90);                              /* beep #1 */
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
    delay_ms_walltime(70);                              /* 靜默 */
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    delay_ms_walltime(90);                              /* beep #2 */
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;

    /* 還原 MOD = 3999 (2kHz),確保下次 buzzer_on() 成功音正常 */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);
}

static void Buzzer_Init(void)
{
    /* clock gates: PORTE 已由 BOARD_InitPins 開過,這裡 defensive 再開一次 */
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;

    /* OSCERCLK 周邊 gate (set15MHz 不會幫忙開,要自己補) */
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    /* TPMSRC = OSCERCLK (8MHz) */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* 改參數前先停 TPM */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM1->CONTROLS[BUZZER_CH].CnV  = 0;                         /* 開機靜音 */
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);                   /* 啟動,不分頻 */
}

// =====================================================================
// FSM 狀態 (Step 2c 只用 LOCKED / UNLOCKED;ALARM_* 留 Step 3/4)
// =====================================================================
typedef enum {
    ST_LOCKED = 0,
    ST_UNLOCKED,
    ST_ALARM_VIBRATION,
    ST_ALARM_TIMEOUT,
} state_t;

// =====================================================================
// FSM 事件列舉(Step 5 refactor:符合 PDF "State Machine Overview" 第 3 條)
//   每個 fsm_task tick:detection layer 偵測到第一個非 EV_NONE 的事件,
//   餵進 fsm_handle_event(ev) 集中處理。
// =====================================================================
typedef enum {
    EV_NONE = 0,
    EV_RFID_VALID,
    EV_RFID_INVALID,
    EV_DOOR_CLOSED_IRQ,    /* reed switch IRQ-debounce 確認門關 */
    EV_DOOR_CLOSED_POLL,   /* ALARM_TIMEOUT polling fallback 確認門關 */
    EV_VIBRATION,
    EV_UNLOCK_TIMEOUT,
    EV_COOLDOWN_EXPIRED,
} event_t;

//   受 state_lock 保護的共享資源
volatile state_t  system_state         = ST_LOCKED;
volatile uint8_t  state_changed_flag   = 0;
lock_t            state_lock;             /* l_init 在 main 裡呼叫 */

//   暫態 feedback 訊息(也由 state_lock 保護)
//   用途:DENIED 等不改 state 但要在 LCD 短暫顯示文字的場景
//   生命週期:fsm_task 設 → io_task 讀並顯示 → 下次 state 變動時 LCD 自動切回 state 字串
volatile char     feedback_msg[5]      = { 0, 0, 0, 0, 0 };  /* 4 char + null */
volatile uint8_t  feedback_pending     = 0;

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

//   Step 2e-ii: io_task → fsm_task 通知。buzzer 播完後,fsm_task 必須
//   立刻 re-init MFRC522,避免 EMI 期間 SPI 被打壞、留下 phantom detect
//   狀態(連續 DENIED 卡住的根因)
volatile uint8_t mfrc522_needs_reinit = 0;

//   Step 3a: EDF 排程狀態(只 fsm_task 用)
//   fsm_last_start 由 main() 設首次啟動時間,fsm_task body 末段每輪 += 10ms
#define FSM_PERIOD_MS  10
realtime_t fsm_last_start = { 0, 0 };

//   Cooldown 機制
//   PASS:無限期(0xFFFFFFFFU 哨兵值,不倒數,只能 reed event 解除)
//   DENIED:1 秒定時 cooldown,期滿自動解除
//   單位:fsm_task tick (10ms wall-clock,因 process.c LDVAL 已校到 24MHz bus)
#define COOLDOWN_INDEFINITE    0xFFFFFFFFU   /* PASS 用,等 reed 關門事件 */
#define COOLDOWN_DENIED_TICKS  100           /* 1 秒 = 100 × 10ms */

//   Step 3c: PASS → UNLOCKED 後 5 秒未關門 → ST_ALARM_TIMEOUT
#define UNLOCK_TIMEOUT_TICKS   500           /* 5 秒 = 500 × 10ms */
static uint32_t unlock_timeout_ticks = 0;    /* PASS 設 500,fsm_task 倒數 */
static uint32_t cooldown_ticks       = 0;    /* DENIED 1s / PASS-from-ALARM 1s lockout / INDEFINITE */

/* Reed-switch debounce / polling 用的 file-scope state(原本在 fsm_task 內 static) */
static uint8_t    door_debouncing      = 0;
static realtime_t door_debounce_start  = { 0, 0 };
static uint8_t    reed_low_count       = 0;  /* ALARM_TIMEOUT polling fallback 用 */

//   Reed switch (PTC9) — pin_mux.c 已配置 GPIO + pull-up + IRQC=0xB (either edge)
//   DOOR_CLOSED_LEVEL = 0(磁簧接通拉低 PTC9);DEBOUNCE_MS = 20(V3 實測)
#define REED_PIN              9
#define DOOR_CLOSED_LEVEL     0
#define DEBOUNCE_MS           20
volatile uint8_t door_event_flag = 0;   /* PORTC_PORTD_IRQHandler 設,fsm_task 清 */

//   Step 4: IMU INT1 (PTC5) 震動偵測
//   pin_mux.c 已配置 GPIO + pull-up + IRQC=0xA (falling edge)
//   ELE=0 不 latch:每個 transient 對應一次 falling edge IRQ,免讀 TRANSIENT_SRC
#define IMU_INT_PIN              5
volatile uint8_t  vibration_flag = 0;       /* PORTC_PORTD_IRQHandler 設,fsm_task 清 */
volatile uint32_t vibration_irq_count = 0;  /* debug:ISR 進來次數,在 [CLOCK] 印 */
static uint32_t vibration_grace_ticks = 0;  /* ALARM 解除後 N tick 內吞掉 vibration_flag */

//   Step 4: MMA8451Q I2C 與 transient register 配置
#define MMA_I2C                  I2C0
#define MMA_I2C_ADDR             0x1D
#define MMA_I2C_BAUDRATE         100000U
#define MMA_WHO_AM_I             0x0D    /* 預期 0x1A */
#define MMA_XYZ_DATA_CFG         0x0E
#define MMA_TRANSIENT_CFG        0x1D
#define MMA_TRANSIENT_SRC        0x1E    /* read clears event latch */
#define MMA_TRANSIENT_THS        0x1F
#define MMA_TRANSIENT_COUNT      0x20
#define MMA_CTRL_REG1            0x2A
#define MMA_CTRL_REG2            0x2B
#define MMA_CTRL_REG4            0x2D
#define MMA_CTRL_REG5            0x2E
#define MMA_TRANSIENT_THS_VAL    0x04    /* 7-bit, LSB = 0.063g → ~0.25g (略提高,避免桌面輕觸誤觸) */

void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);
    }
}

//   Step 3b/4: PORTC ISR — reed switch (PTC9) + IMU INT1 (PTC5) 共用
//   每個來源獨立 if 分支,各自設 flag + 清自己的 ISFR bit
void PORTC_PORTD_IRQHandler(void)
{
    if (PORTC->ISFR & (1U << REED_PIN)) {
        door_event_flag = 1;
        PORTC->ISFR = (1U << REED_PIN);
    }
    if (PORTC->ISFR & (1U << IMU_INT_PIN)) {
        vibration_flag = 1;
        vibration_irq_count++;
        PORTC->ISFR = (1U << IMU_INT_PIN);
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
    /* MFRC522 soft reset 正常 < 2ms;舊值 1,000,000 在 EMI 後 PowerDown bit
     * 卡住時會跑滿 ~30s 造成系統停滯。降到 10,000 (~300ms 上限),
     * timeout 用盡後直接繼續做後續暫存器寫入,仍能把晶片拉回正常狀態 */
    uint32_t timeout = 10000;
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

    /* MFRC522 內部 timer 會在 ~12.5ms 後觸發 TimerIRq (TPrescaler 169 +
     * TReload 1000 ticks @ 13.56MHz / 170 = 80kHz);正常情況下 IRQ
     * 會在 1-2ms 內觸發。舊值 200000 (~6s) 在 buzz EMI 把 SPI 讀回
     * 全是垃圾的情況下會跑滿 6 秒造成系統停滯。降到 5000 (~150ms),
     * 是 MFRC522 內部 timer 的 ~12 倍餘裕,健康情況下早早就跳出 */
    uint32_t timeout = 5000;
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
//    Step 4: MMA8451Q I2C helpers + transient detection init
//    參考 imu_test.c (frdmkl46z_i2c_read_accel_value_transfer 範例改編)
// =====================================================================
static status_t mma_write_reg(uint8_t reg, uint8_t val)
{
    i2c_master_transfer_t xfer = { 0 };
    xfer.slaveAddress   = MMA_I2C_ADDR;
    xfer.direction      = kI2C_Write;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = &val;
    xfer.dataSize       = 1;
    return I2C_MasterTransferBlocking(MMA_I2C, &xfer);
}

static status_t mma_read_reg(uint8_t reg, uint8_t *val)
{
    i2c_master_transfer_t xfer = { 0 };
    xfer.slaveAddress   = MMA_I2C_ADDR;
    xfer.direction      = kI2C_Read;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = val;
    xfer.dataSize       = 1;
    return I2C_MasterTransferBlocking(MMA_I2C, &xfer);
}

/* 回傳 0 = OK, -1 = WHO_AM_I 失敗, -2 = I2C 通訊失敗 */
static int MMA_Init_Transient(void)
{
    uint8_t who = 0;
    status_t s = mma_read_reg(MMA_WHO_AM_I, &who);
    if (s != kStatus_Success) return -2;
    if (who != 0x1A) return -1;

    /* Software reset (CTRL_REG2 bit 6),等 reset 完成 */
    mma_write_reg(MMA_CTRL_REG2, 0x40);
    for (volatile uint32_t i = 0; i < 100000; i++) { }

    /* Standby (CTRL_REG1 bit0=0) — 改 config 必須 standby */
    mma_write_reg(MMA_CTRL_REG1, 0x00);

    /* ±2g 量程 */
    mma_write_reg(MMA_XYZ_DATA_CFG, 0x00);

    /* Transient detection 設定:
     *   CFG: 0x0E = ZTEFE+YTEFE+XTEFE,ELE=0(不 latch,免讀 SRC)
     *   THS: 7-bit threshold,LSB = 0.063g
     *   COUNT: 5 samples × 10ms = 50ms chip 內 debounce */
    mma_write_reg(MMA_TRANSIENT_CFG,   0x0E);
    mma_write_reg(MMA_TRANSIENT_THS,   MMA_TRANSIENT_THS_VAL);
    mma_write_reg(MMA_TRANSIENT_COUNT, 0x05);

    /* INT_EN_TRANS=1:transient interrupt output enable */
    mma_write_reg(MMA_CTRL_REG4, 0x20);
    /* INT_CFG_TRANS=1:route 到 INT1 pin(而非 INT2) */
    mma_write_reg(MMA_CTRL_REG5, 0x20);

    /* Active mode + 100Hz ODR (DR[2:0]=011, ACTIVE=1 → 0x19) */
    mma_write_reg(MMA_CTRL_REG1, 0x19);

    /* Settle:standby → active 切換瞬間第一筆樣本相對於 0 等於 1g (重力),
     * 會觸發一次假 transient。等 ~50ms 讓 chip 跑過 startup window,
     * 然後讀 TRANSIENT_SRC 把 latch 清掉(即使 ELE=0,進 active 那瞬間
     * 仍可能 latch 一次)。同概念於 imu_test.c 的 first_sample bug。 */
    for (volatile uint32_t i = 0; i < 600000U; i++) { }
    uint8_t src = 0;
    mma_read_reg(MMA_TRANSIENT_SRC, &src);
    return 0;
}

// =====================================================================
// LCD 顯示輔助:把 4-字元字串依序顯示到 4 個 digit
//     整體旋轉 180°(板子倒著放)
//      - 位置反轉:digit 1↔4, 2↔3 (rp = 5 - pos)
//      - 段映射:A↔D, B↔E, C↔F,G 中段不變(7-seg 物理對稱)
// =====================================================================
static void put_seg_rot(int pos, char seg)
{
    int rp = 5 - pos;
    char rs;
    switch (seg) {
        case 'A': rs = 'D'; break;
        case 'D': rs = 'A'; break;
        case 'B': rs = 'E'; break;
        case 'E': rs = 'B'; break;
        case 'C': rs = 'F'; break;
        case 'F': rs = 'C'; break;
        default:  rs = seg; break;   /* G 不變 */
    }
    turnOnSegment(rp, rs);
}

static void lcd_display_string(const char *s)
{
    /* 先清空再寫,避免殘影 */
    clearDisplay();
    for (int i = 0; i < 4 && s[i] != '\0'; i++) {
        char c = s[i];
        int  pos = i + 1;   /* digit 1..4(旋轉前邏輯位置)*/
        /* 0-9:用段式繪製,才能套用旋轉映射 */
        if (c >= '0' && c <= '9') {
            switch (c) {
                case '0': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                          put_seg_rot(pos,'D'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); break;
                case '1': put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); break;
                case '2': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'D');
                          put_seg_rot(pos,'E'); put_seg_rot(pos,'G'); break;
                case '3': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                          put_seg_rot(pos,'D'); put_seg_rot(pos,'G'); break;
                case '4': put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); put_seg_rot(pos,'F');
                          put_seg_rot(pos,'G'); break;
                case '5': put_seg_rot(pos,'A'); put_seg_rot(pos,'C'); put_seg_rot(pos,'D');
                          put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
                case '6': put_seg_rot(pos,'A'); put_seg_rot(pos,'C'); put_seg_rot(pos,'D');
                          put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
                case '7': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); break;
                case '8': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                          put_seg_rot(pos,'D'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F');
                          put_seg_rot(pos,'G'); break;
                case '9': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                          put_seg_rot(pos,'D'); put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            }
            continue;
        }
        /* 字母:用 put_seg_rot 點對應段(7-seg 字母對照,簡化版) */
        switch (c) {
            case 'S': case 's': put_seg_rot(pos,'A'); put_seg_rot(pos,'C'); put_seg_rot(pos,'D');
                                put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            case 'H': case 'h': put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); put_seg_rot(pos,'E');
                                put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            case 'U':           put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); put_seg_rot(pos,'D');
                                put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); break;
            case 't':           put_seg_rot(pos,'D'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F');
                                put_seg_rot(pos,'G'); break;
            case 'O': case 'o': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                                put_seg_rot(pos,'D'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); break;
            case 'P': case 'p': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'E');
                                put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            case 'E': case 'e': put_seg_rot(pos,'A'); put_seg_rot(pos,'D'); put_seg_rot(pos,'E');
                                put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            case 'n':           put_seg_rot(pos,'C'); put_seg_rot(pos,'E'); put_seg_rot(pos,'G'); break;
            case 'A': case 'a': put_seg_rot(pos,'A'); put_seg_rot(pos,'B'); put_seg_rot(pos,'C');
                                put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); put_seg_rot(pos,'G'); break;
            case 'L': case 'l': put_seg_rot(pos,'D'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F'); break;
            case 'r':           put_seg_rot(pos,'E'); put_seg_rot(pos,'G'); break;
            case 'F': case 'f': put_seg_rot(pos,'A'); put_seg_rot(pos,'E'); put_seg_rot(pos,'F');
                                put_seg_rot(pos,'G'); break;
            case 'I': case 'i': put_seg_rot(pos,'B'); put_seg_rot(pos,'C'); break;
            case ' ':           /* blank */ break;
            default:             /* 不認識的字元就空白 */ break;
        }
    }
}

// 把 state_t 對應到 LCD 字串
static const char *state_to_lcd_string(state_t s)
{
    switch (s) {
        case ST_LOCKED:           return "SHUt";
        case ST_UNLOCKED:         return "OPEn";
        case ST_ALARM_VIBRATION:  return "ALAr";
        case ST_ALARM_TIMEOUT:    return "HELP";
        default:                  return "????";
    }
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

//   送暫態 feedback 訊息 (不改 system_state,只在 LCD 短暫顯示)
//   msg 必須是 4 字元字串(如 "FAIL")
static void fsm_signal_feedback(const char *msg)
{
    l_lock(&state_lock);
    feedback_msg[0] = msg[0];
    feedback_msg[1] = msg[1];
    feedback_msg[2] = msg[2];
    feedback_msg[3] = msg[3];
    feedback_msg[4] = '\0';
    feedback_pending = 1;
    l_unlock(&state_lock);
}

// =====================================================================
// 2 個 task body(Step 6 起 buffer_update / fft 兩個 dummy 已移除)
//   IMU 改用 MMA8451Q 硬體 transient detection → 不再需要軟體 FFT pipeline
// =====================================================================

// =====================================================================
//   Step 5 refactor: FSM helpers — 符合 PDF "State Machine Overview"
//
// 架構:
//   detection layer (poll_xxx / tick_xxx) — 純偵測,不改 state
//   entry actions  (enter_xxx / signal_xxx) — 集中 transition 副作用
//   transition fn  (fsm_handle_event)       — 唯一改 state 的地方
//   fsm_task body  — 6 行調用,單一職責清楚可讀
// =====================================================================

/* ---------- Detection layer ---------- */

/* reed switch IRQ + 20ms debounce → EV_DOOR_CLOSED_IRQ
 * 只在 PDIR settled = LOW 時回 event;HIGH 或 debounce 中回 NONE */
static event_t poll_door_irq(void)
{
    if (door_event_flag) {
        door_event_flag = 0;
        door_debouncing = 1;
        door_debounce_start = current_time;
    }
    if (!door_debouncing) return EV_NONE;

    int dsec  = (int)current_time.sec  - (int)door_debounce_start.sec;
    int dmsec = (int)current_time.msec - (int)door_debounce_start.msec;
    int elapsed = dsec * 1000 + dmsec;
    if (elapsed < DEBOUNCE_MS) return EV_NONE;

    uint8_t pin_lvl = (PTC->PDIR >> REED_PIN) & 1U;
    door_debouncing = 0;
    return (pin_lvl == DOOR_CLOSED_LEVEL) ? EV_DOOR_CLOSED_IRQ : EV_NONE;
}

/* ALARM_TIMEOUT 中 buzzer EMI 在 reed 線造成假 edge 風暴,IRQ debounce
 * 失效。改用 polling:LOW 連 3 ticks (30ms) 才認定關門。
 * 只在 ST_ALARM_TIMEOUT 狀態下偵測,其他狀態回 NONE。 */
static event_t poll_door_alarm_timeout(void)
{
    if (system_state != ST_ALARM_TIMEOUT) {
        reed_low_count = 0;
        return EV_NONE;
    }
    uint8_t pin_lvl = (PTC->PDIR >> REED_PIN) & 1U;
    if (pin_lvl != DOOR_CLOSED_LEVEL) {
        reed_low_count = 0;
        return EV_NONE;
    }
    if (++reed_low_count < 3) return EV_NONE;
    reed_low_count = 0;
    return EV_DOOR_CLOSED_POLL;
}

/* unlock_timeout 倒數歸零 → EV_UNLOCK_TIMEOUT
 * state guard 已擋:只在 ST_UNLOCKED 才倒數 */
static event_t tick_unlock_timeout(void)
{
    if (system_state != ST_UNLOCKED || unlock_timeout_ticks == 0) return EV_NONE;
    if (--unlock_timeout_ticks > 0) return EV_NONE;
    return EV_UNLOCK_TIMEOUT;
}

/* IMU INT1 → vibration_flag,grace 期間吞掉避免假回彈
 * 注意:本 helper 永遠消費 vibration_flag(即使 ST_LOCKED 以外),
 * fsm_handle_event 內 state guard 決定要不要切 ALARM_VIBRATION */
static event_t poll_vibration(void)
{
    if (vibration_grace_ticks > 0) {
        vibration_grace_ticks--;
        vibration_flag = 0;       /* grace 期間消費,不回 event */
        return EV_NONE;
    }
    if (!vibration_flag) return EV_NONE;
    vibration_flag = 0;
    return EV_VIBRATION;
}

/* cooldown 倒數;期滿(僅有限值)→ EV_COOLDOWN_EXPIRED
 * INDEFINITE 不倒數,持續吞 RFID flag */
static event_t tick_cooldown(void)
{
    if (cooldown_ticks == 0) return EV_NONE;
    rfid_detected_flag = 0;
    if (cooldown_ticks == COOLDOWN_INDEFINITE) return EV_NONE;
    if (--cooldown_ticks > 0) return EV_NONE;
    return EV_COOLDOWN_EXPIRED;
}

/* RFID IRQ → 讀 FIFO → AntiColl 拿 UID → is_authorized → EV_RFID_VALID/INVALID
 * 偵測到卡的 PRINTF 在這裡(屬 logging,不算 state 副作用) */
static event_t poll_rfid(void)
{
    if (!rfid_detected_flag) return EV_NONE;
    rfid_detected_flag = 0;

    uint8_t irq_flags   = MFRC522_ReadReg(0x04);
    uint8_t timer_fired = irq_flags & 0x01;
    uint8_t fifo_level  = MFRC522_ReadReg(0x0A) & 0x7F;
    uint8_t error_reg   = MFRC522_ReadReg(0x06);

    if (timer_fired || fifo_level < 2 || (error_reg & 0x13) != 0) return EV_NONE;

    uint8_t atqa0 = MFRC522_ReadReg(0x09);
    uint8_t atqa1 = MFRC522_ReadReg(0x09);
    uint8_t uid[4];
    if (MFRC522_AntiColl(uid) != 0) return EV_NONE;

    PRINTF("[CARD] Detected! ATQA=%c%c %c%c UID=%c%c %c%c %c%c %c%c\r\n",
           HEX_HI(atqa0), HEX_LO(atqa0), HEX_HI(atqa1), HEX_LO(atqa1),
           HEX_HI(uid[0]), HEX_LO(uid[0]), HEX_HI(uid[1]), HEX_LO(uid[1]),
           HEX_HI(uid[2]), HEX_LO(uid[2]), HEX_HI(uid[3]), HEX_LO(uid[3]));

    return is_authorized(uid) ? EV_RFID_VALID : EV_RFID_INVALID;
}

/* ---------- Entry actions ---------- */

/* 進 LOCKED:三條解除路徑共用此 helper
 *   from_alarm=0:reed IRQ from UNLOCKED — 直接 Init,沒 EMI 殘留
 *   from_alarm=1:reed-poll from ALARM_TIMEOUT 或 valid card from ALARM_VIBRATION
 *                — 必須 buzzer_off + deferred re-init + grace + RFID lockout */
static void enter_locked(uint8_t from_alarm)
{
    if (from_alarm) {
        buzzer_off();                        /* 立刻停 EMI */
        mfrc522_needs_reinit = 1;            /* deferred,等 EMI 散 */
        vibration_grace_ticks = 30;          /* 300ms 吞假 vibration */
        cooldown_ticks = COOLDOWN_DENIED_TICKS;  /* 1s RFID lockout */
    } else {
        MFRC522_Init_Minimal();
        cooldown_ticks = 0;
    }
    /* 共通 entry actions */
    unlock_timeout_ticks = 0;
    rfid_detected_flag = 0;
    PORTA->ISFR = (1U << 13);
    vibration_flag = 0;
    PORTC->ISFR = (1U << IMU_INT_PIN);
    door_event_flag = 0;
    door_debouncing = 0;
    PORTC->ISFR = (1U << REED_PIN);
    fsm_set_state(ST_LOCKED);
}

/* 進 UNLOCKED:僅 valid card from LOCKED */
static void enter_unlocked(void)
{
    PRINTF("  [AUTH] PASS  → ST_UNLOCKED (waiting for door close, timeout 5s)\r\n");
    cooldown_ticks = COOLDOWN_INDEFINITE;
    unlock_timeout_ticks = UNLOCK_TIMEOUT_TICKS;
    fsm_set_state(ST_UNLOCKED);
}

/* 進 ALARM_TIMEOUT:僅 unlock_timeout 倒數歸零
 * cooldown 維持 INDEFINITE(繼承 UNLOCKED),buzzer 還沒響沒 EMI */
static void enter_alarm_timeout(void)
{
    PRINTF("[ALARM] door open >5s → ST_ALARM_TIMEOUT\r\n");
    fsm_set_state(ST_ALARM_TIMEOUT);
}

/* 進 ALARM_VIBRATION:僅 vibration in LOCKED
 * 必須清 cooldown 開放 RFID 接受 valid 卡解除 */
static void enter_alarm_vibration(void)
{
    PRINTF("[VIBRATION] motion detected → ST_ALARM_VIBRATION\r\n");
    cooldown_ticks = 0;
    fsm_set_state(ST_ALARM_VIBRATION);
}

/* DENIED 不切 state,只觸發 io_task feedback + 啟 1s cooldown */
static void signal_denied(void)
{
    PRINTF("  [AUTH] DENIED → LCD show 'FAIL' (cooldown 1s)\r\n");
    fsm_signal_feedback("FAIL");
    cooldown_ticks = COOLDOWN_DENIED_TICKS;
}

/* ---------- Centralized transition ---------- */

static void fsm_handle_event(event_t ev)
{
    if (ev == EV_NONE) return;

    switch (system_state) {
    case ST_LOCKED:
        if      (ev == EV_RFID_VALID)       enter_unlocked();
        else if (ev == EV_RFID_INVALID)     signal_denied();
        else if (ev == EV_VIBRATION)        enter_alarm_vibration();
        else if (ev == EV_COOLDOWN_EXPIRED) {
            /* DENIED 1s 期滿,冪等切 LOCKED 觸發 io_task 重畫 + Init */
            PRINTF("[COOLDOWN] DENIED expired → re-display LOCKED\r\n");
            MFRC522_Init_Minimal();
            rfid_detected_flag = 0;
            PORTA->ISFR = (1U << 13);
            fsm_set_state(ST_LOCKED);
        }
        break;

    case ST_UNLOCKED:
        if      (ev == EV_DOOR_CLOSED_IRQ)  { PRINTF("[REED] door closed → ST_LOCKED\r\n"); enter_locked(0); }
        else if (ev == EV_UNLOCK_TIMEOUT)   enter_alarm_timeout();
        /* RFID / vibration / 其他 ev 全部忽略(state guard) */
        break;

    case ST_ALARM_TIMEOUT:
        if (ev == EV_DOOR_CLOSED_POLL || ev == EV_DOOR_CLOSED_IRQ) {
            PRINTF("[REED-POLL] door closed → ST_LOCKED (alarm released)\r\n");
            enter_locked(1);
        }
        break;

    case ST_ALARM_VIBRATION:
        if (ev == EV_RFID_VALID) {
            PRINTF("  [AUTH] PASS  → ST_LOCKED (alarm released by valid card, RFID lockout 1s)\r\n");
            enter_locked(1);
        } else if (ev == EV_RFID_INVALID) {
            PRINTF("  [AUTH] DENIED ignored (alarm only accepts valid card)\r\n");
        }
        /* DOOR / VIBRATION 全部忽略 */
        break;
    }
}

/* ---------- Task body ---------- */

// Task 3: FSM (Writer) — EDF RT,週期 10 ms,EDF self-renew
//   每個 tick:[CLOCK] log → post-buzz re-init → 偵測事件 → 處理事件 →
//             SendREQA(下一輪準備)→ self-renew
void fsm_task(void)
{
    static uint32_t hit_count = 0;

    /* 開機診斷 + 週期/deadline-miss instrumentation */
    if (++hit_count == 1) {
        PRINTF("[FSM-RT] first iteration\r\n");
    }
    if (hit_count % 100 == 0) {
        PRINTF("[CLOCK] hit=%u  ct=%u.%03us  met=%d  miss=%d  vib_irq=%u  state=%d\r\n",
               (unsigned)hit_count,
               (unsigned)current_time.sec, (unsigned)current_time.msec,
               process_deadline_met, process_deadline_miss,
               (unsigned)vibration_irq_count, (int)system_state);
    }

    /* post-buzz deferred re-init — 必須在任何 SPI 操作之前 */
    if (mfrc522_needs_reinit) {
        mfrc522_needs_reinit = 0;
        MFRC522_Init_Minimal();
        PORTA->ISFR = (1U << 13);
        rfid_detected_flag = 0;
        PRINTF("[RECOVER] post-buzz MFRC522 re-init (avoid phantom detect)\r\n");
    }

    /* event detection — 依優先順序,第一個非 NONE 餵進 handler */
    event_t ev = poll_door_irq();
    if (ev == EV_NONE) ev = poll_door_alarm_timeout();
    if (ev == EV_NONE) ev = tick_unlock_timeout();
    if (ev == EV_NONE) ev = poll_vibration();
    if (ev == EV_NONE) ev = tick_cooldown();
    if (ev == EV_NONE) ev = poll_rfid();

    fsm_handle_event(ev);

    /* 為下一輪準備:發 REQA(cooldown 期間也發,維持 MFRC522 內部 timer
     * 活著,IRQ flag 會在 tick_cooldown 內被吞) */
    MFRC522_SendREQA();

    /* EDF self-renew */
    fsm_last_start.msec += FSM_PERIOD_MS;
    if (fsm_last_start.msec >= 1000) {
        fsm_last_start.sec  += fsm_last_start.msec / 1000;
        fsm_last_start.msec %= 1000;
    }
    realtime_t deadline_rel = { 0, FSM_PERIOD_MS };
    if (process_rt_create(fsm_task, STACK_SIZE,
                          &fsm_last_start, &deadline_rel) < 0) {
        PRINTF("[ERR] fsm_task self-renew failed!\r\n");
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
        uint8_t handle_state = state_changed_flag;
        uint8_t handle_feedback = feedback_pending;

        if (handle_state || handle_feedback) {
            state_t snapshot = system_state;
            char    fb_local[5] = { 0 };

            if (handle_state) {
                state_changed_flag = 0;
            }
            if (handle_feedback) {
                feedback_pending = 0;
                fb_local[0] = feedback_msg[0];
                fb_local[1] = feedback_msg[1];
                fb_local[2] = feedback_msg[2];
                fb_local[3] = feedback_msg[3];
                fb_local[4] = '\0';
            }
            l_unlock(&state_lock);

            // 鎖外執行硬體 I/O。feedback 優先(暫態訊息),沒 feedback 才用 state 字串
            // (handle_feedback 與 handle_state 不互斥;若兩者同時到,LCD 顯示 feedback,
            //  下次 fsm_set_state 會再觸發切回 state 字串)
            if (handle_feedback) {
                lcd_display_string(fb_local);
                ws2812_atomic_set(COLOR_DENIED);  /* 橙色提示拒絕 */
                /* 目前所有 feedback 都代表「拒絕/失敗」,直接放 fail beep;
                 * 若未來新增其他 feedback 類型(如 "WAIT"),改成 strcmp 分流 */
                buzzer_fail_pattern();
                /*    通知 fsm_task: buzz EMI 結束,下個 iteration 必須 re-init
                 *    MFRC522,否則連續 DENIED 多次會卡死(phantom detect bug) */
                mfrc522_needs_reinit = 1;
                PRINTF("[T4 I/O] feedback   → LCD '%s' + WS2812 orange + Buzzer fail beep\r\n", fb_local);
                /* 板載 PTE29 紅燈不動(state 沒變),WS2812 會在下次 LOCKED
                 *    state change 自動切回 COLOR_LOCKED */
            } else {
                const char *lcd_str = state_to_lcd_string(snapshot);
                lcd_display_string(lcd_str);

                switch (snapshot) {
                    case ST_UNLOCKED:
                        /*    順序很重要:先做「視覺+動作」回饋(都是 < 1ms 的非阻塞操作),
                         *    再做「聽覺」回饋(buzzer beep 200ms 阻塞)。
                         *    舊順序(beep 先)會讓 servo + LED 等到 200ms 後才反應,
                         *    使用者感覺刷卡 lag。新順序下使用者瞬間看到鎖開、燈變綠,
                         *    嗶聲只是後續確認音 */
                        RED_LED_ON();                       /* 板載紅燈,0 ms */
                        servo_set(SERVO_POS_UNLOCKED);      /* 90° 開門,0 ms (只寫 CnV) */
                        ws2812_atomic_set(COLOR_UNLOCKED);  /* 兩顆綠,~70 µs */

                        /* 短促 beep (~200ms) — 持續鳴叫會 EMI 干擾 MFRC522
                         * SPI/IRQ,導致 buzzer 響後 RFID 永久死亡。
                         * Step 6 起改 wall-clock delay,不受 scheduler 配置影響 */
                        buzzer_on();
                        delay_ms_walltime(200);
                        buzzer_off();

                        /*  通知 fsm_task buzz 剛結束,下個 iteration re-init MFRC522
                         *    (跟 fail beep 同樣防 phantom detect) */
                        mfrc522_needs_reinit = 1;
                        PRINTF("[T4 I/O] state=UNLOCKED → LED ON  + Servo 90° + WS2812 green + LCD '%s' + Buzzer beep\r\n", lcd_str);
                        break;
                    case ST_LOCKED:
                        RED_LED_OFF();
                        buzzer_off();                    /* defensive */
                        servo_set(SERVO_POS_LOCKED);     /* 0° 鎖門 */
                        ws2812_atomic_set(COLOR_LOCKED); /* 紅色 */
                        PRINTF("[T4 I/O] state=LOCKED   → LED OFF + WS2812 red + LCD '%s' + Buzzer OFF + Servo 0°\r\n", lcd_str);
                        break;
                    case ST_ALARM_VIBRATION:
                    case ST_ALARM_TIMEOUT:
                        /*  Step 4: 不在這裡 buzzer_on,改由 idle 迴圈跟 WS2812
                         * 同步做 100ms ON / 100ms OFF beep。理由:持續鳴叫的
                         * buzzer EMI 會打死 MFRC522 SPI,ALARM_VIBRATION 解除
                         * 路徑(刷 valid card)就無法工作。間歇 buzzer 在 OFF
                         * 視窗內讓 EMI 消散,RFID 可正常偵測 */
                        PRINTF("[T4 I/O] state=ALARM    → WS2812 + Buzzer beep 5Hz + LCD '%s' (Servo HOLD)\r\n", lcd_str);
                        break;
                }
            }
        } else {
            l_unlock(&state_lock);

            /*    ALARM 狀態下用 idle 迴圈做 LED+buzzer 閃爍:5 Hz beep
             *    state_t 是單 byte volatile,M0+ 上讀取 atomic,無需上鎖
             *    if state 在閃爍中切回 LOCKED/UNLOCKED,fsm_task 會 set
             *    state_changed_flag,下次迴圈頭部就會跳到 state-change 分支
             *      Step 4:buzzer 從持續響改成 100ms ON / 100ms OFF beep。
             *      OFF 視窗讓 EMI 消散 → fsm_task 可正常 RFID detection
             *      → ALARM_VIBRATION 才能用刷 valid card 解除。
             *      OFF 視窗開始時設 mfrc522_needs_reinit=1,下個 fsm tick
             *      重 init MFRC522,從 EMI 期間的半 init 狀態恢復 */
            state_t current = system_state;
            if (current == ST_ALARM_VIBRATION || current == ST_ALARM_TIMEOUT) {
                /* 100ms ON:LED 亮紅 + buzzer 響 */
                ws2812_atomic_set(COLOR_ALARM);
                buzzer_on();
                delay_ms_walltime(100);
                /* 100ms OFF:LED 滅 + buzzer 停 + 通知 fsm 重 init MFRC522 */
                ws2812_atomic_set(COLOR_OFF);
                buzzer_off();
                mfrc522_needs_reinit = 1;
                delay_ms_walltime(100);
            } else {
                delay_ms_walltime(5);
            }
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

    //    Step 3b: PTC9 reed switch IRQ
    //    pin_mux.c BOARD_InitPins() 已配 GPIO + pull-up + IRQC=0xB (either edge)
    //    這裡只清開機可能殘留的 ISFR + 開 NVIC vector
    PORTC->ISFR = (1U << REED_PIN);
    EnableIRQ(PORTC_PORTD_IRQn);
    PRINTF("[INIT] Reed switch ready (PTC9, either edge, debounce %dms)\r\n",
           DEBOUNCE_MS);

    //   初始化 state_lock
    l_init(&state_lock);
    PRINTF("[INIT] state_lock initialized\r\n");

    //   Step 2d: 初始化 LCD,顯示開機字串 SHUt(預設 LOCKED)
    init_lcd();
    lcd_display_string("SHUt");
    PRINTF("[INIT] LCD ready, displaying 'SHUt' (LOCKED)\r\n");

    //   Step 2e-ii: 同時啟用 Buzzer (PTE20) 與 Servo (PTA5)
    //   Init 順序:Buzzer 先 (TPM1) → Servo 後 (TPM0)。TPMSRC 共用值相同,
    //   兩者順序無所謂;此處先 Buzzer 是因為它的 fail beep 會臨時改 MOD,
    //   早 Init 讓開機 Buzzer_Init 把 MOD 鎖定到 success 音 (3999) 即可。
    Buzzer_Init();
    PRINTF("[INIT] Buzzer ready (PTE20/TPM1_CH0, 2kHz), silent at boot\r\n");

    Servo_Init();
    PRINTF("[INIT] Servo ready (PTA5/TPM0_CH2, 50Hz), position 0° (LOCKED)\r\n");

    //    WS2812B 序列 LED (PTE3,單顆)
    //    開機顯示 LOCKED 紅色 (跟 system_state = ST_LOCKED 同步)
    ws2812_init();
    ws2812_atomic_set(COLOR_LOCKED);
    PRINTF("[INIT] WS2812B ready (PTE3 GPIO bit-bang), color=LOCKED red\r\n");

    //    Step 4: I2C0 + MMA8451Q transient detection
    //    PTE24/25 走 I2C0 (ALT5),手動 mux + clock gate(沿用 IMU standalone test)
    //    PTC5 INT1 IRQ pin_mux.c 已配 (falling edge),這裡清 ISFR;
    //    PORTC_PORTD_IRQn 已在 reed switch 段 EnableIRQ,不重複呼叫
    CLOCK_EnableClock(kCLOCK_PortE);
    PORTE->PCR[24] = PORT_PCR_MUX(5);   /* I2C0_SCL */
    PORTE->PCR[25] = PORT_PCR_MUX(5);   /* I2C0_SDA */

    i2c_master_config_t i2c_cfg;
    I2C_MasterGetDefaultConfig(&i2c_cfg);
    i2c_cfg.baudRate_Bps = MMA_I2C_BAUDRATE;
    I2C_MasterInit(MMA_I2C, &i2c_cfg, CLOCK_GetFreq(I2C0_CLK_SRC));

    int mma_rc = MMA_Init_Transient();
    if (mma_rc != 0) {
        PRINTF("[INIT] MMA8451Q init FAIL (rc=%d) — ALARM_VIBRATION disabled\r\n",
               mma_rc);
    } else {
        PRINTF("[INIT] MMA8451Q ready (transient ths=0x%02X, count=5, ELE=0, INT1)\r\n",
               (unsigned)MMA_TRANSIENT_THS_VAL);
        /* debug:readback 確認 register 真的寫進去了 */
        uint8_t rb_cfg = 0xFF, rb_ths = 0xFF, rb_cnt = 0xFF;
        uint8_t rb_r1  = 0xFF, rb_r4  = 0xFF, rb_r5  = 0xFF;
        mma_read_reg(MMA_TRANSIENT_CFG,   &rb_cfg);
        mma_read_reg(MMA_TRANSIENT_THS,   &rb_ths);
        mma_read_reg(MMA_TRANSIENT_COUNT, &rb_cnt);
        mma_read_reg(MMA_CTRL_REG1,       &rb_r1);
        mma_read_reg(MMA_CTRL_REG4,       &rb_r4);
        mma_read_reg(MMA_CTRL_REG5,       &rb_r5);
        PRINTF("[INIT] MMA readback: T_CFG=0x%02X T_THS=0x%02X T_CNT=0x%02X "
               "R1=0x%02X R4=0x%02X R5=0x%02X\r\n",
               rb_cfg, rb_ths, rb_cnt, rb_r1, rb_r4, rb_r5);
    }

    /* settle 期間 PTC5 可能已被 INT1 拉低觸發過 ISR(PORTC_PORTD_IRQn 在
     * reed switch 段就已 EnableIRQ),清掉 ISFR + vibration_flag 把 startup
     * 殘留事件丟掉,從乾淨狀態進 fsm_task */
    PORTC->ISFR = (1U << IMU_INT_PIN);
    vibration_flag = 0;
    vibration_irq_count = 0;
    PRINTF("[INIT] IMU INT1 ready (PTC5 falling edge → vibration_flag)\r\n");
}

// =====================================================================
// main
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration Step 7 ===\r\n");
    PRINTF("Goal: LOCKED 中震動 → ST_ALARM_VIBRATION;valid card 解除回 LOCKED\r\n");

    PRINTF("Whitelist size: %u\r\n", (unsigned)WHITELIST_SIZE);
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        PRINTF("  Card #%u: UID=%c%c %c%c %c%c %c%c\r\n", i,
               HEX_HI(whitelist[i][0]), HEX_LO(whitelist[i][0]),
               HEX_HI(whitelist[i][1]), HEX_LO(whitelist[i][1]),
               HEX_HI(whitelist[i][2]), HEX_LO(whitelist[i][2]),
               HEX_HI(whitelist[i][3]), HEX_LO(whitelist[i][3]));
    }

    System_Init_All();

    PRINTF("\r\nCreating 2 tasks (fsm_task = EDF RT, io_task = round-robin)...\r\n");
    if (process_create(io_task, STACK_SIZE) < 0) { PRINTF("[ERR] io_task\r\n"); while (1) { } }

    // fsm_task 是 EDF RT。第一次由 main 註冊,之後 fsm_task 自我推進。
    fsm_last_start.sec  = 0;
    fsm_last_start.msec = 50;     /* 50ms 後第一次啟動,讓 io_task 先 settle */
    realtime_t fsm_deadline_rel = { 0, FSM_PERIOD_MS };
    if (process_rt_create(fsm_task, STACK_SIZE,
                          &fsm_last_start, &fsm_deadline_rel) < 0) {
        PRINTF("[ERR] T3 (fsm_task RT)\r\n"); while (1) { }
    }
    PRINTF("4 tasks registered. Tap RFID cards to test...\r\n\r\n");

    process_start();
    process_begin();

    PRINTF("[ERR] Scheduler returned!\r\n");
    while (1) { }
    return 0;
}
