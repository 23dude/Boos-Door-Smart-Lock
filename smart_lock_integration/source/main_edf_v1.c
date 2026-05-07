/* main.c — Smart Lock Integration Step 3
 *
 * Step 3 範圍:
 *   1. fsm_task 改為 EDF RT task (process_rt_create, period = 10 ms)
 *   2. Reed Switch (PTC9) 流接入: ISR → door_closed_flag → 50 ms debounce → ST_LOCKED
 *   3. 移除 Step 2 偏離 3 的「連續 25 次未偵測 → ST_LOCKED」removal debounce 過渡邏輯
 *   4. 補齊 ST_UNLOCKED → ST_LOCKED 與 ST_ALARM_TIMEOUT → ST_LOCKED transition
 *
 * ⚠️ EDF 排程模式 (本步驟核心):
 *   fsm_task 為 RT task,**無 while(1)**。每次被排程到時:
 *     檢查 RFID flag → 處理(若 set) → 檢查 Reed flag → 處理(若 set + debounce 完成)
 *     → 發 REQA(re-arm 下一輪) → 計算 next_start = last_start + 10ms
 *     → process_rt_create 自我重新註冊 → return
 *   Task 1/2/4 維持 round-robin (process_create);RT 優先級保證 fsm_task 不被 buzzer
 *   的 busy_delay 阻塞。Step 2e-ii 的「成功感應一次後系統卡死」即由此修正。
 *
 * ⚠️ 重要 — Buzzer 整合避雷:
 *   buzzer_set() 只動 PORTA->PCR[12](單一 word write,本身 atomic),
 *   絕不可呼叫 DisableIRQ(PORTA_IRQn) 或 PORTA->ISFR = 0xFFFFFFFFU。
 *   原因:RFID PTA13 與 buzzer PTA12 共用 PORTA_IRQn,任何在 io_task
 *   裡關 PORTA_IRQn / 清整個 ISFR 的操作都會吃掉 RFID flag,造成
 *   「刷一次卡後系統再也不反應」的整合 bug。
 *
 * 控制策略:
 *   TPM1 PWM 永遠運轉,切 PORTA->PCR[12] MUX 控制 buzzer ON/OFF:
 *     MUX=3 接 TPM → 響
 *     MUX=1 接 GPIO output low → 靜音
 *   音調差異透過 TPM1->MOD 動態調整(2kHz vs 500Hz)。
 *
 * 預期觀察:
 *   - 沒卡 + 門開: 紅燈滅, buzzer 靜音, console 安靜
 *   - 卡 A 靠近: PASS → ST_UNLOCKED → 1 聲高音 + 紅燈亮 + LCD "OPEn" + Servo 90°
 *   - 關門 (Reed): EV_DOOR_CLOSED → ST_LOCKED → 紅燈滅 + LCD "SHUt" + Servo 0°
 *   - 卡 B 靠近: DENIED → 2 聲低音 + LCD "FAIL"(state 不變)
 *   - 連續刷卡 5 次以上系統不卡死 (此為 Step 3 主要修復目標)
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
// Servo 控制 (PTA5 / TPM0_CH2 / 50Hz PWM,從 servo standalone test 移植)
//   TPM_clk = OSCERCLK / 4 = 8MHz / 4 = 2MHz (PS = log2(4) = 2)
//   週期    = 2MHz / 50Hz = 40000 ticks
//   MOD     = 39999
//   1.0 ms = 2000 ticks → 0°  (POS_LOCKED,鎖門)
//   1.5 ms = 3000 ticks → 90° (中立)
//   2.0 ms = 4000 ticks → 180°(POS_UNLOCKED,開門)
// =====================================================================
#define SERVO_PIN            5
#define SERVO_CH             2
#define SERVO_PS_LOG2        2          /* PS=2 → 除以 4 */
#define SERVO_MOD            39999

#define SERVO_POS_LOCKED     2000       /* 0°   鎖門 */
#define SERVO_POS_UNLOCKED   4000       /* 180° 開門 */

static inline void servo_set(uint16_t ticks)
{
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

static void Servo_Init(void)
{
    /* TPM0 時脈閘 */
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    /* OSCERCLK 啟用 + TPMSRC 選 OSCERCLK (與 buzzer 共用 OSCERCLK 路徑) */
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* PTA5 → TPM0_CH2 (ALT3);BOARD_InitPins() 不一定配置此腳,需明確設 */
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
    PORTA->PCR[SERVO_PIN] = PORT_PCR_MUX(3);

    TPM0->SC = 0;                                       /* 暫停 */
    TPM0->MOD = SERVO_MOD;
    TPM0->CONTROLS[SERVO_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[SERVO_CH].CnV  = SERVO_POS_LOCKED;   /* 開機鎖門 */
    TPM0->SC = TPM_SC_CMOD(1) | TPM_SC_PS(SERVO_PS_LOG2);   /* 啟動 */
}

// =====================================================================
// Buzzer 控制 (PTA12 / TPM1_CH0)
//   TPM_clk = OSCERCLK / 1 = 8MHz (PS=0)
//   freq    = 8MHz / (MOD + 1)
//     MOD = 3999  → 2 kHz  (success 高音)
//     MOD = 15999 → 500 Hz (denied 低音,警告感)
//   CnV 永遠 = (MOD+1)/2 → 50% duty(最大音量)
//
//   策略:TPM1 PWM 永遠運轉,切 PCR[12] MUX 控制 ON/OFF
//     MUX=3 接 TPM → 響
//     MUX=1 接 GPIO output low → 靜音
//
//   ⚠️ buzzer_set() 不可呼叫 DisableIRQ(PORTA_IRQn) 或清整個 PORTA->ISFR
//      RFID PTA13 共用 PORTA_IRQn,會吃掉 RFID flag。詳見檔頭警告。
// =====================================================================
#define BUZZER_PIN          12
#define BUZZER_CH           0
#define BUZZER_MOD_HIGH     3999    /* 2 kHz, success */
#define BUZZER_MOD_LOW      15999   /* 500 Hz, denied */

static inline void buzzer_set(uint8_t on)
{
    /* 單一 word write 是 atomic;不需要關中斷,也絕不可關 PORTA_IRQn */
    if (on) PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(3);   /* 接 TPM,PWM 響 */
    else    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(1);   /* GPIO output low,靜音 */
}

static inline void buzzer_set_freq(uint16_t mod)
{
    TPM1->MOD = mod;
    TPM1->CONTROLS[BUZZER_CH].CnV = (mod + 1) / 2;      /* 50% duty */
}

/* 1000 iter ≈ 1 ms (依 fsm_task 校正:10000 iter ≈ 10 ms) */
static inline void busy_delay_ms(uint32_t ms)
{
    for (volatile uint32_t i = 0; i < ms * 1000U; i++) { }
}

static void buzzer_play_success(void)
{
    /* 一聲 150 ms, 2 kHz 高音 */
    buzzer_set_freq(BUZZER_MOD_HIGH);
    buzzer_set(1);
    busy_delay_ms(150);
    buzzer_set(0);
}

static void buzzer_play_denied(void)
{
    /* 兩聲 80 ms, 500 Hz 低音, 中間 60 ms 間隔 */
    buzzer_set_freq(BUZZER_MOD_LOW);
    buzzer_set(1);
    busy_delay_ms(80);
    buzzer_set(0);
    busy_delay_ms(60);
    buzzer_set(1);
    busy_delay_ms(80);
    buzzer_set(0);
}

static void Buzzer_Init(void)
{
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;

    /* PTA12 預設為 GPIO output low(silent);PCR[12] ALT 由 buzzer_set 切換 */
    GPIOA->PDDR |= (1U << BUZZER_PIN);
    GPIOA->PCOR  = (1U << BUZZER_PIN);
    PORTA->PCR[BUZZER_PIN] = PORT_PCR_MUX(1);

    /* TPM1 init 後永遠運轉,runtime 只動 MOD/CnV 改頻率 */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_MOD_HIGH;
    TPM1->CONTROLS[BUZZER_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM1->CONTROLS[BUZZER_CH].CnV  = (BUZZER_MOD_HIGH + 1) / 2;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);           /* divisor = 1 → 8 MHz */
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
#define WHITELIST_SIZE  (sizeof(whitelist) / sizeof(whitelist[0]))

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
// ISR-Task 介面 flag (atomic byte,不需 __disable_irq() 保護)
// =====================================================================
volatile uint8_t rfid_detected_flag = 0;    // PORTA_IRQHandler 設,fsm_task 清
volatile uint8_t door_closed_flag   = 0;    // PORTC_PORTD_IRQHandler 設,fsm_task 清

// Reed Switch 接線:PTC9 + 內部 pull-up,磁簧開關接 GND
//   門關 → 簧片接通 → PTC9 拉到 GND → LOW (0)
//   門開 → 簧片斷開 → PTC9 經 pull-up → HIGH (1)
#define REED_PIN              9
#define DOOR_CLOSED_LEVEL     0          /* PTC9 = LOW 表示門關 */
#define DEBOUNCE_MS           50         /* Reed switch 機械彈跳保守值 */

// EDF 排程參數 (fsm_task only)
#define FSM_PERIOD_MS         10         /* 每 10 ms 檢查 flag + 發 REQA 一次 */

void PORTA_IRQHandler(void)
{
    /* RFID 中斷:MFRC522 IRQ 腳 (PTA13) falling edge */
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);
    }
}

void PORTC_PORTD_IRQHandler(void)
{
    /* Reed Switch 中斷:PTC9 either edge (門開或關都觸發,Task 端讀 PDIR 確認) */
    if (PORTC->ISFR & (1U << REED_PIN)) {
        door_closed_flag = 1;
        PORTC->ISFR = (1U << REED_PIN);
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
    /* ComlEnReg: IRqInv(7) + RxIEn(5) + TimerIEn(0)
     * TimerIEn 必須開:無卡時 timer 到期才會產生 IRQ,讓 fsm_task 能偵測到卡移開並清 last_uid_valid */
    MFRC522_WriteReg(0x02, 0xA1);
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
//    Step 3: fsm_task 為 EDF RT task。每次被叫到從頭跑、跑完即 return,
//    末尾呼叫 process_rt_create 自我重新註冊(固定步伐:next_start = last_start + 10ms)。
//    fsm_last_start 由 main() 在 process_rt_create 前初始化。
realtime_t fsm_last_start = { 0, 0 };

void fsm_task(void)
{
    /* 跨次累積的 RFID 卡片狀態(用來偵測「新卡 vs 同卡」避免重複 PRINTF) */
    static uint8_t  last_uid[4]    = { 0, 0, 0, 0 };
    static uint8_t  last_uid_valid = 0;
    /* 連續未收到 RFID IRQ 的週期數。
     * 因為 MFRC522_SendREQA 每 10ms 重置 timer 倒數(<<327ms timeout),
     * timer IRQ 實際上永遠不會觸發,不能靠它偵測「卡片離開」。
     * 改用此計數器:連續 100 個週期(=1s)沒有收到任何卡片回應 → 清 last_uid_valid。 */
    static uint32_t no_card_cycles = 0;

    /* 跨次累積的 Reed Switch debounce 狀態 */
    static uint8_t    debouncing       = 0;
    static realtime_t debounce_start   = { 0, 0 };

    // ────────────────────────────────────────────────────────────────────
    // 事件 1:RFID flag(由 PORTA_IRQHandler 設置)
    // ────────────────────────────────────────────────────────────────────
    if (rfid_detected_flag) {
        rfid_detected_flag = 0;
        no_card_cycles = 0;  /* 有收到卡片回應,重置無卡計數 */

        uint8_t irq_flags   = MFRC522_ReadReg(0x04);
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
                        /* 依 §6 transition table:
                           ST_LOCKED / ST_ALARM_VIBRATION → ST_UNLOCKED
                           ST_ALARM_TIMEOUT 忽略(刷卡無效,只能關門解除) */
                        l_lock(&state_lock);
                        switch (system_state) {
                            case ST_LOCKED:
                            case ST_ALARM_VIBRATION:
                                system_state       = ST_UNLOCKED;
                                state_changed_flag = 1;
                                break;
                            case ST_ALARM_TIMEOUT:
                            default:
                                /* 忽略 */
                                break;
                        }
                        l_unlock(&state_lock);
                    } else {
                        PRINTF("  [AUTH] DENIED → LCD show 'FAIL'\r\n");
                        fsm_signal_feedback("FAIL");
                    }

                    last_uid[0] = uid[0]; last_uid[1] = uid[1];
                    last_uid[2] = uid[2]; last_uid[3] = uid[3];
                    last_uid_valid = 1;
                }
            } else {
                /* AntiColl 失敗 → 卡片可能已移開,重置去重狀態 */
                last_uid_valid = 0;
            }
        } else {
            /* timer_fired 或 FIFO 空 → 無卡在場,重置去重狀態 */
            last_uid_valid = 0;
        }
    } else {
        /* 這個週期沒有 RFID IRQ(沒有卡片回應 REQA) */
        if (++no_card_cycles >= 100) {
            /* 連續 1 秒無回應 → 卡片已離開,允許下次相同卡片重新觸發 */
            if (last_uid_valid) {
                PRINTF("[RFID] Card away >1s → reset UID cache\r\n");
                last_uid_valid = 0;
            }
            no_card_cycles = 0;
        }
    }

    // ────────────────────────────────────────────────────────────────────
    // 事件 2:Reed Switch flag(50 ms 非阻塞 debounce + 讀 PDIR 確認穩定電位)
    //         不用 busy_delay,而是跨多次 fsm_task 呼叫累積時間
    // ────────────────────────────────────────────────────────────────────
    if (door_closed_flag) {
        if (!debouncing) {
            debouncing     = 1;
            debounce_start = current_time;
        } else {
            int dsec  = (int)current_time.sec  - (int)debounce_start.sec;
            int dmsec = (int)current_time.msec - (int)debounce_start.msec;
            int elapsed = dsec * 1000 + dmsec;
            if (elapsed >= DEBOUNCE_MS) {
                /* 讀 PDIR 確認門真的還關著(過濾 bouncing 假事件) */
                uint8_t door_now = (PTC->PDIR >> REED_PIN) & 1;
                door_closed_flag = 0;
                debouncing       = 0;

                if (door_now == DOOR_CLOSED_LEVEL) {
                    /* 依 §6 transition table:
                       ST_UNLOCKED / ST_ALARM_TIMEOUT → ST_LOCKED
                       ST_ALARM_VIBRATION 忽略(關門無效,只能刷卡解除) */
                    l_lock(&state_lock);
                    switch (system_state) {
                        case ST_UNLOCKED:
                        case ST_ALARM_TIMEOUT:
                            PRINTF("[DOOR] Closed (debounced) → ST_LOCKED\r\n");
                            system_state       = ST_LOCKED;
                            state_changed_flag = 1;
                            /* 同時清掉 last_uid,讓下次相同卡片可重新觸發 PRINTF */
                            last_uid_valid = 0;
                            break;
                        case ST_ALARM_VIBRATION:
                        default:
                            /* 忽略 */
                            break;
                    }
                    l_unlock(&state_lock);
                }
            }
        }
    } else {
        /* 門重新打開 → 重置 debounce,下次 ISR 觸發再開始計時 */
        debouncing = 0;
    }

    // ────────────────────────────────────────────────────────────────────
    // Re-arm:發 REQA,讓下一輪(10 ms 後)可能收到卡片回應
    // ────────────────────────────────────────────────────────────────────
    MFRC522_SendREQA();

    // ────────────────────────────────────────────────────────────────────
    // 自我重新註冊(固定步伐 next_start = last_start + period)
    // ────────────────────────────────────────────────────────────────────
    fsm_last_start.msec += FSM_PERIOD_MS;
    if (fsm_last_start.msec >= 1000) {
        fsm_last_start.sec  += fsm_last_start.msec / 1000;
        fsm_last_start.msec %= 1000;
    }
    realtime_t deadline_rel = { 0, FSM_PERIOD_MS };
    if (process_rt_create(fsm_task, STACK_SIZE, &fsm_last_start, &deadline_rel) < 0) {
        PRINTF("[ERR] fsm_task self-renew failed (malloc)!\r\n");
        /* 失敗就讓 fsm_task return 結束 → process_select 觸發 deadline 計算後釋放
           PCB,系統會少一個週期但不會 crash。下次仍可由其他事件喚醒(此處保守) */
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
                // lcd_display_string(fb_local);
                // buzzer_play_denied();
                PRINTF("[DEBUG] DENIED feedback '%s' - NO HARDWARE MOVEMENT\r\n", fb_local);
            } else {
                const char *lcd_str = state_to_lcd_string(snapshot);
                lcd_display_string(lcd_str);

                switch (snapshot) {
                    case ST_UNLOCKED:
                        // RED_LED_ON();
                        // servo_set(SERVO_POS_UNLOCKED);
                        // buzzer_play_success();
                        PRINTF("[DEBUG] AUTH PASS - NO HARDWARE MOVEMENT\r\n");
                        break;
                    case ST_LOCKED:
                        // RED_LED_OFF();
                        // servo_set(SERVO_POS_LOCKED);
                        PRINTF("[DEBUG] LOCKED - NO HARDWARE MOVEMENT\r\n");
                        break;
                    case ST_ALARM_VIBRATION:
                    case ST_ALARM_TIMEOUT:
                        /* ALARM 期間 servo 維持當下位置不動;Step 3/4 會在此加入持續性警報音 */
                        PRINTF("[T4 I/O] state=ALARM    → LCD '%s' (Servo HOLD, alarm tone TBD Step 3/4)\r\n", lcd_str);
                        break;
                }
            }
        } else {
            l_unlock(&state_lock);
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

    //   Step 3: Reed Switch (PTC9) 硬體初始化
    //   ALT1 = GPIO + Pull-Up enabled + Pull select up + IRQC = 0xB (either edge)
    //   對齊 reed switch standalone test V3 配置
    SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
    PORTC->PCR[REED_PIN] = PORT_PCR_MUX(1)
                         | PORT_PCR_PE_MASK
                         | PORT_PCR_PS_MASK
                         | PORT_PCR_IRQC(0xB);    /* either edge */
    GPIOC->PDDR &= ~(1U << REED_PIN);              /* input */
    PORTC->ISFR = (1U << REED_PIN);                /* 清啟動瞬間殘留 ISFR */
    EnableIRQ(PORTC_PORTD_IRQn);
    PRINTF("[INIT] PTC%u Reed Switch ready (pull-up, either edge IRQ)\r\n",
           (unsigned)REED_PIN);

    //   初始化 state_lock
    l_init(&state_lock);
    PRINTF("[INIT] state_lock initialized\r\n");

    //   Step 2d: 初始化 LCD,顯示開機字串 SHUt(預設 LOCKED)
    init_lcd();
    lcd_display_string("SHUt");
    PRINTF("[INIT] LCD ready, displaying 'SHUt' (LOCKED)\r\n");

    //   Step 2e-i: 初始化 Servo,鎖門位置 0°
    Servo_Init();
    PRINTF("[INIT] Servo ready, position 0° (LOCKED)\r\n");

    //   Step 2e-ii: 初始化 Buzzer (PTA12 / TPM1_CH0),預設靜音
    Buzzer_Init();
    PRINTF("[INIT] Buzzer ready (TPM1 PWM running, MUX=GPIO low → silent)\r\n");
}

// =====================================================================
// main
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration Step 3 ===\r\n");
    PRINTF("Goal: EDF refactor + Reed Switch integration\r\n");
    PRINTF("  - fsm_task: EDF RT (period=%ums)\r\n", (unsigned)FSM_PERIOD_MS);
    PRINTF("  - Reed Switch: PTC%u, %ums debounce\r\n",
           (unsigned)REED_PIN, (unsigned)DEBOUNCE_MS);
    PRINTF("  - Buzzer feedback: PASS=2kHz, DENIED=500Hz\r\n");
    PRINTF("  - Test target: 5+ scans without lockup\r\n");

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
    /* Task 1/2/4 維持 round-robin */
    if (process_create(buffer_update_task, STACK_SIZE) < 0) { PRINTF("[ERR] T1\r\n"); while (1) { } }
    if (process_create(fft_task,            STACK_SIZE) < 0) { PRINTF("[ERR] T2\r\n"); while (1) { } }
    if (process_create(io_task,             STACK_SIZE) < 0) { PRINTF("[ERR] T4\r\n"); while (1) { } }

    /* Task 3 fsm_task 改為 EDF RT task,週期 10 ms。
       第一次由 main() 註冊,之後由 fsm_task 自我重新註冊(固定步伐). */
    fsm_last_start.sec  = 0;
    fsm_last_start.msec = 50;     /* 第一次 50 ms 後啟動,給其他 task 一點 settle 時間 */
    realtime_t fsm_deadline_rel = { 0, FSM_PERIOD_MS };
    if (process_rt_create(fsm_task, STACK_SIZE,
                          &fsm_last_start, &fsm_deadline_rel) < 0) {
        PRINTF("[ERR] T3 (fsm_task RT)\r\n"); while (1) { }
    }
    PRINTF("4 tasks registered (T3=RT EDF, T1/T2/T4=round-robin). Tap RFID cards to test...\r\n\r\n");

    process_start();
    process_begin();

    PRINTF("[ERR] Scheduler returned!\r\n");
    while (1) { }
    return 0;
}
