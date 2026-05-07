/* main.c — Smart Lock Integration Step 2e-ii
 *
 * Step 2e-ii 範圍: 把 Step 2e-i 兩個分支(Servo / Buzzer)合併,驗證
 *                  servo + buzzer + RFID 三者並存無干擾
 *
 * 新增 (相對 Step 2e-i Buzzer 分支):
 *   - Servo 區塊重新啟用 (取消 #if 0): PTA5 / TPM0_CH2 / 50Hz PWM
 *   - io_task UNLOCKED: 在 buzzer success beep 之後加 servo_set(POS_UNLOCKED)
 *   - io_task LOCKED:   在 buzzer_off 之後加 servo_set(POS_LOCKED)
 *   - System_Init_All() 末段加 Servo_Init()
 *
 * 保留 (從 Step 2e-i Buzzer 分支):
 *   - Buzzer 控制 (PTE20 / TPM1_CH0,success 2kHz 200ms / fail 500Hz×2)
 *   - LOCKED 轉換時 MFRC522_Init_Minimal() 強制重新初始化 (EMI 復原)
 *   - MFRC522 soft reset timeout 從 1M 降到 10K
 *
 * Servo 與 Buzzer 共存的關鍵:
 *   - 兩者使用不同 TPM 模組 (TPM0 vs TPM1) → MOD/PS 互不干擾
 *   - 兩者共用 OSCERCLK 時脈源 (TPMSRC=2),Init 順序無所謂
 *   - Servo PWM 不經 NPN 切換大電流 → 不引發 EMI,共存零問題
 *
 * 預期觀察:
 *   - 沒卡: 紅燈滅, buzzer 靜音, servo 鎖門位置 0°
 *   - 卡 A 靠近: PASS → ST_UNLOCKED → 紅燈亮 + LCD "OPEn"
 *                + buzzer success beep (2kHz × 1, 200ms) + servo 90°
 *   - 卡 A 拿開: Removed → ST_LOCKED → 紅燈滅 + LCD "SHUt"
 *                + buzzer OFF + servo 0° + MFRC522 re-init
 *   - 卡 B 靠近: DENIED → LCD "FAIL"(暫態)
 *                + buzzer fail beep (500Hz × 2, 90ms each) + servo 不動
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

/* 失敗音:500Hz 兩短 beep (90ms beep + 70ms 靜默 + 90ms beep)
 *   - 與成功音(2kHz 單聲 200ms)在頻率與節奏上都不同,使用者好分辨
 *   - 結束後把 MOD 還原為 BUZZER_MOD,以免影響後續 buzzer_on() 成功音
 *   - 校正:1 iter ≈ 1.6us → 56250 iter ≈ 90ms,43750 iter ≈ 70ms */
static void buzzer_fail_pattern(void)
{
    /* 切到 500Hz */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_FAIL_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);

    for (volatile uint32_t i = 0; i < 56250U; i++) { }   /* 90ms beep #1 */
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
    for (volatile uint32_t i = 0; i < 43750U; i++) { }   /* 70ms 靜默 */
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    for (volatile uint32_t i = 0; i < 56250U; i++) { }   /* 90ms beep #2 */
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
// LCD 顯示輔助:把 4-字元字串依序顯示到 4 個 digit
// =====================================================================
static void lcd_display_string(const char *s)
{
    /* 先清空再寫,避免殘影 */
    clearDisplay();
    for (int i = 0; i < 4 && s[i] != '\0'; i++) {
        char c = s[i];
        int  pos = i + 1;   /* digit 1..4 */
        /* 0-9 直接顯示數字 */
        if (c >= '0' && c <= '9') {
            displayDigit(pos, c - '0');
            continue;
        }
        /* 字母:用 turnOnSegment 點對應段(7-seg 字母對照,簡化版) */
        switch (c) {
            case 'S': case 's': turnOnSegment(pos,'A'); turnOnSegment(pos,'C'); turnOnSegment(pos,'D');
                                turnOnSegment(pos,'F'); turnOnSegment(pos,'G'); break;
            case 'H': case 'h': turnOnSegment(pos,'B'); turnOnSegment(pos,'C'); turnOnSegment(pos,'E');
                                turnOnSegment(pos,'F'); turnOnSegment(pos,'G'); break;
            case 'U':           turnOnSegment(pos,'B'); turnOnSegment(pos,'C'); turnOnSegment(pos,'D');
                                turnOnSegment(pos,'E'); turnOnSegment(pos,'F'); break;
            case 't':           turnOnSegment(pos,'D'); turnOnSegment(pos,'E'); turnOnSegment(pos,'F');
                                turnOnSegment(pos,'G'); break;
            case 'O': case 'o': turnOnSegment(pos,'A'); turnOnSegment(pos,'B'); turnOnSegment(pos,'C');
                                turnOnSegment(pos,'D'); turnOnSegment(pos,'E'); turnOnSegment(pos,'F'); break;
            case 'P': case 'p': turnOnSegment(pos,'A'); turnOnSegment(pos,'B'); turnOnSegment(pos,'E');
                                turnOnSegment(pos,'F'); turnOnSegment(pos,'G'); break;
            case 'E': case 'e': turnOnSegment(pos,'A'); turnOnSegment(pos,'D'); turnOnSegment(pos,'E');
                                turnOnSegment(pos,'F'); turnOnSegment(pos,'G'); break;
            case 'n':           turnOnSegment(pos,'C'); turnOnSegment(pos,'E'); turnOnSegment(pos,'G'); break;
            case 'A': case 'a': turnOnSegment(pos,'A'); turnOnSegment(pos,'B'); turnOnSegment(pos,'C');
                                turnOnSegment(pos,'E'); turnOnSegment(pos,'F'); turnOnSegment(pos,'G'); break;
            case 'L': case 'l': turnOnSegment(pos,'D'); turnOnSegment(pos,'E'); turnOnSegment(pos,'F'); break;
            case 'r':           turnOnSegment(pos,'E'); turnOnSegment(pos,'G'); break;
            case 'F': case 'f': turnOnSegment(pos,'A'); turnOnSegment(pos,'E'); turnOnSegment(pos,'F');
                                turnOnSegment(pos,'G'); break;
            case 'I': case 'i': turnOnSegment(pos,'B'); turnOnSegment(pos,'C'); break;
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
        case ST_ALARM_VIBRATION:  return "ALAr";   /* Step 4 才會用到 */
        case ST_ALARM_TIMEOUT:    return "HELP";   /* Step 3 才會用到 */
        default:                  return "????";
    }
}

// =====================================================================
//   Writer pattern: 寫 system_state 必須走這個 helper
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
// 🔬 TEMP PROBE helper — 兩個 realtime_t 之間的 ms 差
//   用途:量測 fsm_task 一個 iteration 扣掉 10ms busy-wait 後的 work-time,
//        預測切到 EDF RT 不同週期下會 miss 多少 iteration。
//   Step 3a 切完 EDF 後可整段刪除(連同 fsm_task 內所有 probe_* 變數)。
static uint32_t probe_ms_diff(realtime_t earlier, realtime_t later)
{
    if (later.sec < earlier.sec) return 0;
    if (later.sec == earlier.sec) {
        if (later.msec < earlier.msec) return 0;
        return later.msec - earlier.msec;
    }
    return (later.sec - earlier.sec) * 1000U + later.msec - earlier.msec;
}

void fsm_task(void)
{
    static uint8_t  last_uid[4]            = { 0, 0, 0, 0 };
    static uint8_t  last_uid_valid         = 0;
    static uint32_t polls_since_detection  = 0;

    // 🔬 TEMP PROBE state — buckets 對應預測:在 10/20/30 ms RT 週期下會 miss 幾次
    //   [<10ms] [10-19ms] [20-29ms] [>=30ms]
    static uint32_t probe_buckets[4]  = { 0, 0, 0, 0 };
    static uint32_t probe_total_iters = 0;
    static uint32_t probe_max_ms      = 0;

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
        realtime_t probe_t_iter_start = current_time;   // 🔬 PROBE iter 開頭

        //   Step 2e-ii: 如果 io_task 剛播完 buzzer,先 re-init MFRC522
        //   把 buzz EMI 期間可能打壞的 antenna / IRQ enable / 命令引擎
        //   狀態刷掉,避免 phantom detection 卡住 polls_since_detection
        if (mfrc522_needs_reinit) {
            mfrc522_needs_reinit = 0;
            MFRC522_Init_Minimal();
            PORTA->ISFR = (1U << 13);
            rfid_detected_flag = 0;
            PRINTF("[RECOVER] post-buzz MFRC522 re-init (avoid phantom detect)\r\n");
        }

        MFRC522_SendREQA();

        realtime_t probe_t_before_busy = current_time;  // 🔬 PROBE busy-wait 前
        for (volatile uint32_t i = 0; i < 10000U; i++) { }   /* ~10ms (real) — bench 校正後值 */
        realtime_t probe_t_after_busy = current_time;   // 🔬 PROBE busy-wait 後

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
                            PRINTF("  [AUTH] DENIED → LCD show 'FAIL'\r\n");
                            fsm_signal_feedback("FAIL");  //   暫態訊息,不改 state
                            // 卡 B 離場時 fsm_set_state(ST_LOCKED) 會自動把 LCD 切回 SHUt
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
                polls_since_detection = 0;
                fsm_set_state(ST_LOCKED);   //   走 Writer pattern

                //    Buzzer EMI/brownout 可能讓 MFRC522 antenna/IRQ 失效;
                //    在每次 LOCKED 轉換時強制重新初始化以恢復偵測能力
                MFRC522_Init_Minimal();
                PORTA->ISFR = (1U << 13);   /* 清掉 buzz 期間累積的 false flag */
                rfid_detected_flag = 0;
                PRINTF("[RECOVER] MFRC522 re-init after card cycle (buzz EMI 復原)\r\n");
            }
        }

        // 🔬 PROBE: 算 EDF-equivalent work time = (busy-wait 前的 work) + (busy-wait 後的 work)
        realtime_t probe_t_iter_end = current_time;
        uint32_t   probe_pre_ms  = probe_ms_diff(probe_t_iter_start, probe_t_before_busy);
        uint32_t   probe_post_ms = probe_ms_diff(probe_t_after_busy, probe_t_iter_end);
        uint32_t   probe_work_ms = probe_pre_ms + probe_post_ms;

        probe_total_iters++;
        if      (probe_work_ms < 10) probe_buckets[0]++;
        else if (probe_work_ms < 20) probe_buckets[1]++;
        else if (probe_work_ms < 30) probe_buckets[2]++;
        else                         probe_buckets[3]++;

        // 新 max 出現 → 即時提示(可對應「我剛才做了什麼」)
        if (probe_work_ms > probe_max_ms) {
            probe_max_ms = probe_work_ms;
            PRINTF("[PROBE] new max work=%u ms (iter %u)\r\n",
                   (unsigned)probe_max_ms, (unsigned)probe_total_iters);
        }

        // 每 500 iter 印一次 histogram(round-robin 下大約 ~8 秒一次)
        if (probe_total_iters % 500U == 0U) {
            PRINTF("[PROBE] N=%u  <10=%u(%u%%)  10-19=%u(%u%%)  "
                   "20-29=%u(%u%%)  >=30=%u(%u%%)  max=%u\r\n",
                   (unsigned)probe_total_iters,
                   (unsigned)probe_buckets[0], (unsigned)(probe_buckets[0] * 100U / probe_total_iters),
                   (unsigned)probe_buckets[1], (unsigned)(probe_buckets[1] * 100U / probe_total_iters),
                   (unsigned)probe_buckets[2], (unsigned)(probe_buckets[2] * 100U / probe_total_iters),
                   (unsigned)probe_buckets[3], (unsigned)(probe_buckets[3] * 100U / probe_total_iters),
                   (unsigned)probe_max_ms);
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
                         * 校正:250000 iter ≈ 401ms → 125000 iter ≈ 200ms */
                        buzzer_on();
                        for (volatile uint32_t i = 0; i < 125000U; i++) { }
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
                        /* ALARM 屬於異常狀態,持續鳴叫優先於 RFID 可用性
                         * Servo 維持當下位置不動,留給 Step 3/4 處理特殊行為
                         * WS2812 不在這裡設色;由 idle 分支自動閃爍 */
                        buzzer_on();
                        PRINTF("[T4 I/O] state=ALARM    → WS2812 flash red + LCD '%s' + Buzzer ON (Servo HOLD)\r\n", lcd_str);
                        break;
                }
            }
        } else {
            l_unlock(&state_lock);

            /*    ALARM 狀態下用 idle 迴圈做 LED 閃爍:亮紅 ↔ 全滅,~5 Hz
             *    state_t 是單 byte volatile,M0+ 上讀取 atomic,無需上鎖
             *    if state 在閃爍中切回 LOCKED/UNLOCKED,fsm_task 會 set
             *    state_changed_flag,下次迴圈頭部就會跳到 state-change 分支 */
            state_t current = system_state;
            if (current == ST_ALARM_VIBRATION || current == ST_ALARM_TIMEOUT) {
                ws2812_atomic_set(COLOR_ALARM);
                for (volatile uint32_t i = 0; i < 62500U; i++) { }   /* ~100ms 亮 */
                ws2812_atomic_set(COLOR_OFF);
                for (volatile uint32_t i = 0; i < 62500U; i++) { }   /* ~100ms 滅 */
            } else {
                for (volatile uint32_t i = 0; i < 30000U; i++) { }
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
}

// =====================================================================
// main
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration — Servo + Buzzer + WS2812B + RFID ===\r\n");
    PRINTF("Goal: WS2812B(PTE3) follows state — LOCKED=red, UNLOCKED=green, DENIED=orange, ALARM=bright red\r\n");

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
