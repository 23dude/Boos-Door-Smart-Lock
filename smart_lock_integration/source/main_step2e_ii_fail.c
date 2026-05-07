/* main.c — Smart Lock Integration Step 2e-ii
 *
 * Step 2e-ii 範圍: 加入 buzzer 聲音回饋 (PTA12 / TPM1_CH0)
 *   - 刷卡成功 (PASS → ST_UNLOCKED): 1 聲 150ms, 2kHz 高音
 *   - 刷卡失敗 (DENIED, feedback "FAIL"):  2 聲 80ms, 500Hz 低音 (中間 60ms 間隔)
 *   - 關鎖 (Removed → ST_LOCKED): 靜音 (乾淨)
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
 *   - 沒卡: 紅燈滅, buzzer 靜音, console 安靜
 *   - 卡 A 靠近: PASS → ST_UNLOCKED → 1 聲高音 + 紅燈亮 + LCD "OPEn" + Servo 90°
 *   - 卡 A 拿開: Removed → ST_LOCKED → 紅燈滅 + LCD "SHUt" + Servo 0° (無聲)
 *   - 卡 B 靠近: DENIED → 2 聲低音 + LCD "FAIL"(state 不變)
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
#define SERVO_POS_UNLOCKED   3000       /* 90°  開門 */

static inline void servo_set(uint16_t ticks)
{
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

static void Servo_Init(void)
{
    /* TPM0 時脈閘 (PORTA / OSCERCLK 已由 main 統一處理) */
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    /* OSCERCLK 啟用 + TPMSRC 選 OSCERCLK (與 buzzer 共用 OSCERCLK 路徑) */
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

//    受 state_lock 保護的共享資源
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
                            fsm_set_state(ST_UNLOCKED);   //    走 Writer pattern
                        } else {
                            PRINTF("  [AUTH] DENIED → LCD show 'FAIL'\r\n");
                            fsm_signal_feedback("FAIL");  //    暫態訊息,不改 state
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
                PRINTF("[T4 I/O] feedback   → LCD '%s' + buzzer DENIED (2× 500Hz)\r\n", fb_local);
                buzzer_play_denied();
                /* LED 不動,因為 state 沒變(維持 LOCKED → LED OFF) */
            } else {
                const char *lcd_str = state_to_lcd_string(snapshot);
                lcd_display_string(lcd_str);

                switch (snapshot) {
                    case ST_UNLOCKED:
                        RED_LED_ON();
                        servo_set(SERVO_POS_UNLOCKED);   /* 90° 開門 */
                        PRINTF("[T4 I/O] state=UNLOCKED → LED ON  + LCD '%s' + Servo 90° + buzzer SUCCESS (2kHz)\r\n", lcd_str);
                        buzzer_play_success();
                        break;
                    case ST_LOCKED:
                        RED_LED_OFF();
                        servo_set(SERVO_POS_LOCKED);     /* 0° 鎖門 */
                        PRINTF("[T4 I/O] state=LOCKED   → LED OFF + LCD '%s' + Servo 0° (silent)\r\n", lcd_str);
                        /* 關鎖不發聲,保持乾淨 */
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

    //    初始化 state_lock
    l_init(&state_lock);
    PRINTF("[INIT] state_lock initialized\r\n");

    //    Step 2d: 初始化 LCD,顯示開機字串 SHUt(預設 LOCKED)
    init_lcd();
    lcd_display_string("SHUt");
    PRINTF("[INIT] LCD ready, displaying 'SHUt' (LOCKED)\r\n");

    //    Step 2e-i: 初始化 Servo,鎖門位置 0°
    Servo_Init();
    PRINTF("[INIT] Servo ready, position 0° (LOCKED)\r\n");

    //    Step 2e-ii: 初始化 Buzzer (PTA12 / TPM1_CH0),預設靜音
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

    PRINTF("\r\n=== Smart Lock Integration Step 2e-ii ===\r\n");
    PRINTF("Goal: Add buzzer feedback (PTA12/TPM1_CH0)\r\n");
    PRINTF("  - PASS:   1× 150ms 2kHz beep\r\n");
    PRINTF("  - DENIED: 2× 80ms 500Hz beeps (60ms gap)\r\n");
    PRINTF("  - LOCK:   silent\r\n");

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
