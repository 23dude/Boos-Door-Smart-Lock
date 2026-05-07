/* main.c — Smart Lock Integration
 *
 * Two EDF-scheduled tasks share a single data pipeline:
 *   fsm_task  (EDF RT, 10 ms period) — detects events, drives the FSM,
 *              reads RFID cards via SPI.
 *   io_task   (event-driven, non-RT) — blocks on io_cv until fsm_task signals;
 *              drives all hardware outputs (servo, buzzer, WS2812, LCD).
 *
 * Four FSM states:
 *   ST_LOCKED           — nominal locked state; RFID + vibration active
 *   ST_UNLOCKED         — door open; 5-second door-close timer running
 *   ST_ALARM_TIMEOUT    — door left open > 5 s; reed-close to dismiss
 *   ST_ALARM_VIBRATION  — motion detected while locked; valid card to dismiss
 *
 * Key design constraints preserved throughout all steps:
 *   - Buzzer EMI corrupts MFRC522 SPI -> deferred re-init via mfrc522_needs_reinit
 *   - Buzzer EMI floods reed-switch IRQ in ALARM_TIMEOUT -> polling fallback
 *   - ALARM buzzer is 5 Hz beep (100 ms ON / 100 ms OFF), not continuous,
 *     so RFID SPI has a clean window to operate during the OFF phase
 *   - All timing uses wall-clock (current_time), not busy-loop iter counts
 *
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
// Stack
// =====================================================================
#define STACK_SIZE       256

// =====================================================================
// MFRC522 SPI / IRQ pins
// =====================================================================
#define MFRC522_SPI            SPI1
#define MFRC522_SPI_CLK_FREQ   CLOCK_GetFreq(kCLOCK_BusClk)
#define MFRC522_CS_HIGH()      (GPIOD->PSOR = (1U << 4))
#define MFRC522_CS_LOW()       (GPIOD->PCOR = (1U << 4))

// =====================================================================
// On-board red LED (PTE29, active low)
// =====================================================================
#define RED_LED_ON()           (GPIOE->PCOR = (1U << 29))
#define RED_LED_OFF()          (GPIOE->PSOR = (1U << 29))

// =====================================================================
// WS2812B serial LEDs — PTE3, daisy-chain 2 units.
// set_led() is a cycle-accurate bit-bang (~35 us/LED). An ISR preempting
// mid-frame corrupts the timing and shifts colors -> ws2812_atomic_set()
// disables IRQs for the full 2-LED frame, then re-enables.
// Brightness capped at 64-128/255 to limit current draw.
// =====================================================================
#define WS2812_LED_COUNT 2

static const grb32_t COLOR_LOCKED   = { .blue=0,  .red=64, .green=0,  .pad=0 };  /* red: locked */
static const grb32_t COLOR_UNLOCKED = { .blue=0,  .red=0,  .green=64, .pad=0 };  /* green: unlocked */
static const grb32_t COLOR_DENIED   = { .blue=0,  .red=64, .green=24, .pad=0 };  /* orange: denied */
static const grb32_t COLOR_ALARM    = { .blue=0,  .red=128,.green=0,  .pad=0 };  /* bright red: alarm */
static const grb32_t COLOR_OFF      = { .blue=0,  .red=0,  .green=0,  .pad=0 };  /* all off */

static inline void ws2812_atomic_set(grb32_t color)
{
    __disable_irq();
    for (uint32_t i = 0; i < WS2812_LED_COUNT; i++) {
        set_led(color);
    }
    __enable_irq();
}

// =====================================================================
// Servo — PTA5 / TPM0_CH2 / 50 Hz PWM
//   TPM clock: OSCERCLK / PS=4 = 8 MHz / 4 = 2 MHz
//   MOD = 39999 -> 50 Hz period (2 MHz / 50 Hz = 40000 ticks)
//   LOCKED   position: CnV = 2000 (1.0 ms pulse =  0°)
//   UNLOCKED position: CnV = 4000 (2.0 ms pulse = 90°)
//
// TPM0 (servo) and TPM1 (buzzer) both source OSCERCLK (TPMSRC=2).
// Setting TPMSRC in either Init is idempotent; init order does not matter.
// =====================================================================
#define SERVO_PIN            5
#define SERVO_CH             2
#define SERVO_PS_LOG2        2          /* PS=2 -> divide by 4 */
#define SERVO_MOD            39999

#define SERVO_POS_LOCKED     2000       /* 0°  locked */
#define SERVO_POS_UNLOCKED   4000       /* 90° unlocked */

static inline void servo_set(uint16_t ticks)
{
    TPM0->CONTROLS[SERVO_CH].CnV = ticks;
}

static void Servo_Init(void)
{
    /* TPM0 clock gate */
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    /* enable OSCERCLK; set TPMSRC=OSCERCLK (shared with buzzer) */
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* PTA5 ALT3 = TPM0_CH2 already set by BOARD_InitPins(); not repeated here */

    TPM0->SC = 0;                                           /* stop counter */
    TPM0->MOD = SERVO_MOD;
    TPM0->CONTROLS[SERVO_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[SERVO_CH].CnV  = SERVO_POS_LOCKED;       /* power-on: locked position */
    TPM0->SC = TPM_SC_CMOD(1) | TPM_SC_PS(SERVO_PS_LOG2);   /* start counter */
}

// =====================================================================
// Buzzer — PTE20 / TPM1_CH0 / 2 kHz PWM (OSCERCLK 8 MHz, PS=0)
//   Success / alarm tone: 2 kHz, MOD=3999, CnV=2000 (50% duty)
//   Fail tone           : 500 Hz, MOD=15999, CnV=8000 (used by buzzer_fail_pattern)
//   Silent              : CnV=0
// Pin mux (PTE20 ALT3) is set by BOARD_InitPins(); not repeated here.
// =====================================================================
#define BUZZER_PIN     20
#define BUZZER_CH      0
#define BUZZER_MOD     3999       /* 2 kHz @ OSCERCLK 8MHz, PS=0 (success/alarm) */
#define BUZZER_DUTY_ON 2000

#define BUZZER_FAIL_MOD   15999   /* 500 Hz, lower-pitch fail tone */
#define BUZZER_FAIL_DUTY  8000

static inline void buzzer_on(void)
{
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_DUTY_ON;
}

static inline void buzzer_off(void)
{
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
}

/* Atomic snapshot of current_time. {sec, msec} is two 32-bit fields and
 * cannot be read in one instruction on M0+; if PIT1 fires between the two
 * loads at a sec rollover (msec 999→0, sec N→N+1), a naive copy would
 * latch (N, 0) — a value 1 s in the past. Disabling IRQ around the load
 * pair makes the snapshot atomic.
 *
 * Was a real bug: a stale start snapshot caused delay_ms_walltime(200)
 * to compute elapsed=1000 ms on the first iteration and return immediately,
 * which made buzzer_on()→delay→buzzer_off() emit zero audible time. Symptom
 * was an occasional "missed first beep" on UNLOCKED after long idle. */
static inline realtime_t current_time_snapshot(void)
{
    realtime_t t;
    __disable_irq();
    t.sec  = current_time.sec;
    t.msec = current_time.msec;
    __enable_irq();
    return t;
}

/* Wall-clock delay — independent of scheduler behavior or task count.
 * Polls current_time (updated every 1 ms by PIT1 hardware timer). PIT0/PIT1
 * share IRQ 22; even while io_task busy-loops here, the PIT1 ISR fires every
 * 1 ms and increments current_time before returning.
 */
static void delay_ms_walltime(uint32_t ms)
{
    realtime_t start = current_time_snapshot();
    while (1) {
        realtime_t now = current_time_snapshot();
        int dsec  = (int)now.sec  - (int)start.sec;
        int dmsec = (int)now.msec - (int)start.msec;
        int elapsed = dsec * 1000 + dmsec;
        if (elapsed >= (int)ms) break;
    }
}

/* Fail tone — 500 Hz, two short beeps (90 ms + 70 ms silent + 90 ms).
 * Frequency + rhythm distinct from the 2 kHz success beep so users tell
 * them apart. MOD is restored to BUZZER_MOD on exit so the next
 * buzzer_on() plays the success tone. */
static void buzzer_fail_pattern(void)
{
    /* switch to 500 Hz */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_FAIL_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);

    delay_ms_walltime(90);                              /* beep #1 */
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
    delay_ms_walltime(70);                              /* silent gap */
    TPM1->CONTROLS[BUZZER_CH].CnV = BUZZER_FAIL_DUTY;
    delay_ms_walltime(90);                              /* beep #2 */
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;

    /* restore MOD=3999 (2 kHz) so the next buzzer_on() plays the success tone */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnV = 0;
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);
}

static void Buzzer_Init(void)
{
    /* clock gates: PORTE already opened by BOARD_InitPins(); defensive re-open */
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM1_MASK;

    /* OSCERCLK peripheral gate: not opened by BOARD_BootClockRUN(), must be set manually */
    OSC0->CR |= OSC_CR_ERCLKEN_MASK;

    /* TPMSRC = OSCERCLK (8 MHz) */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(2);

    /* stop TPM before changing parameters */
    TPM1->SC = 0;
    TPM1->MOD = BUZZER_MOD;
    TPM1->CONTROLS[BUZZER_CH].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM1->CONTROLS[BUZZER_CH].CnV  = 0;                         /* power-on: silent */
    TPM1->SC = TPM_SC_CMOD(1) | TPM_SC_PS(0);                   /* start, no prescaler */
}

// =====================================================================
// FSM states — 4 states covering all lock/alarm conditions.
// Transitions are centralized in fsm_handle_event(); state is never
// written directly except through fsm_set_state().
// =====================================================================
typedef enum {
    ST_LOCKED = 0,
    ST_UNLOCKED,
    ST_ALARM_VIBRATION,
    ST_ALARM_TIMEOUT,
} state_t;

// =====================================================================
// FSM events — one per detectable condition. Detection helpers (poll_xxx /
// tick_xxx) return at most one event per fsm_task tick; the first non-NONE
// wins (priority: reed > timeout > vibration > cooldown > RFID).
// IRQ vs POLL door variants are kept separate because IRQ debounce is
// unreliable while the buzzer is active (EMI floods false edges); POLL
// is the fallback used in ST_ALARM_TIMEOUT.
// =====================================================================
typedef enum {
    EV_NONE = 0,
    EV_RFID_VALID,
    EV_RFID_INVALID,
    EV_DOOR_CLOSED_IRQ,    /* reed IRQ + 20 ms debounce confirms door closed */
    EV_DOOR_CLOSED_POLL,   /* ALARM_TIMEOUT polling fallback (buzzer EMI environment) */
    EV_VIBRATION,
    EV_UNLOCK_TIMEOUT,
    EV_COOLDOWN_EXPIRED,
} event_t;

// [KEY] Shared state — protected by state_lock (writer-reader pattern).
//   system_state + state_changed_flag: written only by fsm_task (via
//     fsm_set_state), read by io_task inside the lock.
volatile state_t  system_state         = ST_LOCKED;
volatile uint8_t  state_changed_flag   = 0;
lock_t            state_lock;             /* l_init() called in main() */

/* io_task wakeup CV: fsm_task signals after every fsm_set_state /
 * fsm_signal_feedback. Lets io_task block in cv_wait instead of polling
 * during LOCKED/UNLOCKED idle. cv_init() runs in System_Init_All. */
cv_t              io_cv;

// [KEY] Transient LCD feedback (also under state_lock):
//   For events that do not change system_state but need a brief LCD message
//   (e.g., DENIED -> "FAIL"). io_task consumes feedback_pending and the LCD
//   reverts to the state string on the next state change.
volatile char     feedback_msg[5]      = { 0, 0, 0, 0, 0 };  /* 4 char + null */
volatile uint8_t  feedback_pending     = 0;

// =====================================================================
// RFID whitelist
// =====================================================================
static const uint8_t whitelist[][4] = {
    { 0x85, 0x2B, 0x0F, 0x02 },   // Card A — authorized
    // Card B (45 4F C8 05) not in whitelist — used to test DENIED path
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
// ISR-to-task interface flags (atomic byte; no lock needed)
// =====================================================================
volatile uint8_t rfid_detected_flag = 0;

// [KEY] io_task -> fsm_task notification. Set by io_task after buzzer_off();
// fsm_task re-inits MFRC522 on the next tick (~10 ms after EMI dissipates).
// Without this, consecutive DENIED swipes corrupt SPI state and lock RFID out.
volatile uint8_t mfrc522_needs_reinit = 0;

// EDF scheduler state (used only by fsm_task).
// fsm_last_start: set by main() for first arrival; fsm_task advances by 10 ms
// at the end of each tick to register the next deadline.
#define FSM_PERIOD_MS  10
realtime_t fsm_last_start = { 0, 0 };

// [KEY] Cooldown — prevents spurious re-trigger after card events.
//   COOLDOWN_INDEFINITE (sentinel): used after PASS. Suppresses RFID until
//     the door closes (reed event clears it).
//   COOLDOWN_DENIED_TICKS (100 * 10 ms = 1 s): used after DENIED or after
//     alarm dismissal so the user has time to remove the card.
#define COOLDOWN_INDEFINITE    0xFFFFFFFFU
#define COOLDOWN_DENIED_TICKS  100

// [KEY] 5 s door-close timeout: started on PASS -> UNLOCKED.
// tick_unlock_timeout() decrements once per fsm tick; reaching 0 fires
// EV_UNLOCK_TIMEOUT -> ST_ALARM_TIMEOUT. State guard auto-stops the timer
// when state changes (no explicit cancel needed).
#define UNLOCK_TIMEOUT_TICKS   500
static uint32_t unlock_timeout_ticks = 0;
static uint32_t cooldown_ticks       = 0;    /* DENIED 1s / post-alarm 1s lockout / INDEFINITE */

/* Reed-switch debounce / polling state (file-scope so detection helpers can share) */
static uint8_t    door_debouncing           = 0;
static realtime_t door_debounce_start       = { 0, 0 };
static uint8_t    reed_low_count            = 0;  /* used by ALARM_TIMEOUT polling fallback */
/* [KEY] door-opened guard flag: after entering ST_UNLOCKED, EV_DOOR_CLOSED_IRQ
 * is rejected until pin=HIGH (door actually opened) is observed. Prevents
 * buzzer EMI from faking a falling edge -> debounce reads LOW -> false close. */
static uint8_t    door_opened_since_unlock  = 0;

// Reed switch — PTC9, active-LOW (magnet closes contact, pulls pin low).
// IRQC=0xA (falling edge) configured in pin_mux.c. DEBOUNCE_MS=20.
// door_event_flag: set by ISR, consumed + cleared by poll_door_irq().
#define REED_PIN              9
#define DOOR_CLOSED_LEVEL     0
#define DEBOUNCE_MS           20
volatile uint8_t door_event_flag = 0;

// [KEY] IMU vibration — MMA8451Q INT1 on PTC5, falling-edge IRQ.
// Hardware transient detection (ELE=0, no latch) gives one falling edge per
// transient without needing to read TRANSIENT_SRC.
// vibration_grace_ticks: after alarm dismissal, suppresses false vibration
// caused by buzzer EMI residue on PTC5 (300 ms = 30 ticks).
#define IMU_INT_PIN              5
volatile uint8_t  vibration_flag = 0;
volatile uint32_t vibration_irq_count = 0;  /* debug counter, printed in [CLOCK] log */
static uint32_t vibration_grace_ticks = 0;

// MMA8451Q I2C address + transient detection registers
#define MMA_I2C                  I2C0
#define MMA_I2C_ADDR             0x1D
#define MMA_I2C_BAUDRATE         100000U
#define MMA_WHO_AM_I             0x0D    /* expected value: 0x1A */
#define MMA_XYZ_DATA_CFG         0x0E
#define MMA_TRANSIENT_CFG        0x1D
#define MMA_TRANSIENT_SRC        0x1E    /* read clears event latch */
#define MMA_TRANSIENT_THS        0x1F
#define MMA_TRANSIENT_COUNT      0x20
#define MMA_CTRL_REG1            0x2A
#define MMA_CTRL_REG2            0x2B
#define MMA_CTRL_REG4            0x2D
#define MMA_CTRL_REG5            0x2E
#define MMA_TRANSIENT_THS_VAL    0x02    /* 7-bit, LSB = 0.063 g -> ~0.13 g threshold */

// PORTA ISR — MFRC522 IRQ on PTA13 (falling edge, card present).
// Sets rfid_detected_flag; fsm_task's poll_rfid() consumes it.
// ISR sets flag only; all SPI happens in task context.
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;
        PORTA->ISFR = (1U << 13);
    }
}

// [KEY] PORTC/PORTD shared ISR — handles two independent sources:
//   PTC9 (reed switch): sets door_event_flag, debounced by poll_door_irq()
//   PTC5 (IMU INT1)   : sets vibration_flag + increments debug counter
// Each source has its own if-branch and clears only its own ISFR bit, so
// one source cannot mask or delay the other.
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
// MFRC522 SPI helpers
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
    /* Soft reset normally completes in < 2 ms. Cap timeout at 10000
     * (~300 ms upper bound) instead of the original 1,000,000 (~30 s):
     * if buzzer EMI has latched the PowerDown bit, spinning 30 s stalls the
     * whole system. On timeout exhaustion we continue with the remaining
     * register writes, which is sufficient to restore normal operation.
     */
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

    /* MFRC522 internal TimerIRq fires within ~12.5 ms (TPresc=169, TReload=1000
     * @ 80 kHz); healthy cards respond in 1-2 ms. Cap at 5000 iterations
     * (~150 ms, ~12x hardware timer) instead of the original 200,000 (~6 s)
     * to fail-fast when buzzer EMI corrupts SPI reads, so the next fsm tick
     * can recover. */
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
// MMA8451Q I2C helpers + hardware transient detection init.
// Adapted from frdmkl46z_i2c_read_accel_value_transfer example.
// MMA_Init_Transient() returns 0=OK, -1=WHO_AM_I mismatch, -2=I2C failure.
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

/* Returns 0=OK, -1=WHO_AM_I mismatch, -2=I2C communication failure */
static int MMA_Init_Transient(void)
{
    uint8_t who = 0;
    status_t s = mma_read_reg(MMA_WHO_AM_I, &who);
    if (s != kStatus_Success) return -2;
    if (who != 0x1A) return -1;

    /* software reset (CTRL_REG2 bit 6); wait for completion */
    mma_write_reg(MMA_CTRL_REG2, 0x40);
    for (volatile uint32_t i = 0; i < 100000; i++) { }

    /* standby mode (CTRL_REG1 bit0=0) — required before changing config registers */
    mma_write_reg(MMA_CTRL_REG1, 0x00);

    /* ±2 g full-scale range */
    mma_write_reg(MMA_XYZ_DATA_CFG, 0x00);

    /* Transient detection config (ELE=0 = no latch):
     *   CFG=0x0E: XTEFE+YTEFE+ZTEFE enabled. ELE=0 makes each event
     *     auto re-arm without reading TRANSIENT_SRC (keeps fsm SPI-only).
     *   THS=0x02: ~0.13 g threshold (LSB = 0.063 g).
     *   COUNT=0x05: 5 samples * 10 ms = 50 ms on-chip debounce.
     */
    mma_write_reg(MMA_TRANSIENT_CFG,   0x0E);
    mma_write_reg(MMA_TRANSIENT_THS,   MMA_TRANSIENT_THS_VAL);
    mma_write_reg(MMA_TRANSIENT_COUNT, 0x05);

    /* INT_EN_TRANS=1: transient interrupt output enable */
    mma_write_reg(MMA_CTRL_REG4, 0x20);
    /* INT_CFG_TRANS=1: route interrupt to INT1 pin (not INT2) */
    mma_write_reg(MMA_CTRL_REG5, 0x20);

    /* active mode + 100 Hz ODR (DR[5:3]=011, ACTIVE=1 -> 0x19) */
    mma_write_reg(MMA_CTRL_REG1, 0x19);

    /* Settle ~50 ms: the first sample after standby->active is measured
     * relative to the previous (0) sample, equalling ~1 g (gravity), which
     * always crosses the threshold and fires one spurious transient. Wait
     * past the startup window, then read TRANSIENT_SRC to clear the latched
     * event (even with ELE=0, the activation moment can latch once). */
    for (volatile uint32_t i = 0; i < 600000U; i++) { }
    uint8_t src = 0;
    mma_read_reg(MMA_TRANSIENT_SRC, &src);
    return 0;
}

// =====================================================================
// LCD display helpers — 4-character string to 7-segment display.
// The board is mounted upside-down, so the display is rotated 180°:
//   - Digit position reversed: logical digit N maps to physical 5-N.
//   - Segment mapping: A<->D, B<->E, C<->F, G unchanged (vertical symmetry).
// put_seg_rot() applies both transforms; lcd_display_string() iterates
// chars 0-3 and calls put_seg_rot() for each active segment.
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
        default:  rs = seg; break;   /* G stays */
    }
    turnOnSegment(rp, rs);
}

static void lcd_display_string(const char *s)
{
    /* clear display before writing to avoid ghost segments */
    clearDisplay();
    for (int i = 0; i < 4 && s[i] != '\0'; i++) {
        char c = s[i];
        int  pos = i + 1;   /* digit 1..4 (logical position before rotation) */
        /* digits 0-9: draw via segment calls so rotation mapping applies */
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
        /* letters: light individual segments via put_seg_rot (simplified 7-seg charset) */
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
            default:             /* unknown character — leave blank */ break;
        }
    }
}

// Map FSM state to the corresponding 4-char LCD string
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
// [KEY] fsm_set_state() — the only function that writes system_state.
// All transitions flow through here; callers are enter_xxx() helpers
// inside fsm_handle_event(). state_lock makes the write + flag set
// atomic relative to io_task's reader pattern.
// =====================================================================
static void fsm_set_state(state_t new_state)
{
    l_lock(&state_lock);
    system_state       = new_state;
    state_changed_flag = 1;
    cv_signal(&io_cv);    /* wake io_task; held inside state_lock to avoid lost wakeup */
    l_unlock(&state_lock);
}

// [KEY] fsm_signal_feedback() — signals a transient LCD message without
// changing system_state (e.g., DENIED -> "FAIL"). msg must be a 4-char
// string. io_task reads feedback_pending in the same critical section
// as state_changed_flag.
static void fsm_signal_feedback(const char *msg)
{
    l_lock(&state_lock);
    feedback_msg[0] = msg[0];
    feedback_msg[1] = msg[1];
    feedback_msg[2] = msg[2];
    feedback_msg[3] = msg[3];
    feedback_msg[4] = '\0';
    feedback_pending = 1;
    cv_signal(&io_cv);    /* wake io_task; held inside state_lock to avoid lost wakeup */
    l_unlock(&state_lock);
}

// =====================================================================
// Task bodies — fsm_task (RT) + io_task. IMU uses hardware transient
// detection on MMA8451Q (no software FFT pipeline).
// =====================================================================

// =====================================================================
// [KEY] FSM implementation — 3-layer separation:
//   Detection layer (poll_xxx / tick_xxx): pure sensing, no side effects,
//                   returns an event_t per tick.
//   Handler         (fsm_handle_event)   : routes (state, event) to the
//                   correct entry action; the only place that changes state.
//   Entry actions   (enter_xxx)          : each state's entry actions
//                   written once, called only from fsm_handle_event().
// =====================================================================

/* ---------- Detection layer ---------- */

/* Reed IRQ + 20 ms debounce -> EV_DOOR_CLOSED_IRQ.
 * Returns the event only if PDIR settles LOW (door closed); HIGH means a
 * spurious edge fired the flag.
 * In ST_UNLOCKED: additionally requires door_opened_since_unlock == 1 (pin
 * must have gone HIGH at least once since unlock) to reject EMI-induced false
 * closes when the door was never physically opened.
 * NOTE: this debounce strategy fails in ST_ALARM_TIMEOUT because buzzer EMI
 * generates continuous false edges that constantly reset the timer.
 * poll_door_alarm_timeout() is the fallback for that state. */
static event_t poll_door_irq(void)
{
    /* Track door opening while in UNLOCKED state */
    if (system_state == ST_UNLOCKED) {
        uint8_t pin = (PTC->PDIR >> REED_PIN) & 1U;
        if (pin != DOOR_CLOSED_LEVEL) door_opened_since_unlock = 1;
    }

    if (door_event_flag) {
        door_event_flag = 0;
        door_debouncing = 1;
        door_debounce_start = current_time_snapshot();
    }
    if (!door_debouncing) return EV_NONE;

    realtime_t now = current_time_snapshot();
    int dsec  = (int)now.sec  - (int)door_debounce_start.sec;
    int dmsec = (int)now.msec - (int)door_debounce_start.msec;
    int elapsed = dsec * 1000 + dmsec;
    if (elapsed < DEBOUNCE_MS) return EV_NONE;

    uint8_t pin_lvl = (PTC->PDIR >> REED_PIN) & 1U;
    door_debouncing = 0;
    if (pin_lvl != DOOR_CLOSED_LEVEL) return EV_NONE;

    /* ST_UNLOCKED extra guard: door never actually opened -> reject (EMI false trigger) */
    if (system_state == ST_UNLOCKED && !door_opened_since_unlock) return EV_NONE;

    return EV_DOOR_CLOSED_IRQ;
}

/* [KEY] Reed polling fallback — only active in ST_ALARM_TIMEOUT.
 * The active buzzer's NPN PWM switching couples EMI onto the reed wire,
 * flooding PTC9 with false edges faster than any debounce can clear.
 * Solution: ignore ISR edges, poll PDIR directly each 10 ms tick; 3
 * consecutive LOW readings (30 ms) confirm door-closed.
 */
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

/* unlock_timeout countdown -> EV_UNLOCK_TIMEOUT.
 * State guard ensures the counter only runs in ST_UNLOCKED, so reed-close
 * or any other transition stops it automatically (no explicit cancel). */
static event_t tick_unlock_timeout(void)
{
    if (system_state != ST_UNLOCKED || unlock_timeout_ticks == 0) return EV_NONE;
    if (--unlock_timeout_ticks > 0) return EV_NONE;
    return EV_UNLOCK_TIMEOUT;
}

/* [KEY] IMU transient -> EV_VIBRATION.
 * Grace period (vibration_grace_ticks): after alarm dismissal, io_task may
 * still be mid-cycle in its 200 ms ALARM beep; residual EMI fires false
 * falling edges on PTC5. 30 ticks (300 ms) absorbs them.
 * Helper consumes vibration_flag every tick (in any state); fsm_handle_event
 * enforces the ST_LOCKED state guard before triggering ALARM_VIBRATION.
 */
static event_t poll_vibration(void)
{
    if (vibration_grace_ticks > 0) {
        vibration_grace_ticks--;
        vibration_flag = 0;       /* swallow during grace; do not emit event */
        return EV_NONE;
    }
    if (!vibration_flag) return EV_NONE;
    vibration_flag = 0;
    return EV_VIBRATION;
}

/* Cooldown countdown + RFID suppression while active.
 *   COOLDOWN_INDEFINITE: never decrements; rfid_detected_flag drained each
 *     tick (used during UNLOCKED — door must close to re-enable RFID).
 *   Finite value: counts down each tick; emits EV_COOLDOWN_EXPIRED at 0
 *     (DENIED 1 s lockout, post-alarm 1 s re-trigger guard). */
static event_t tick_cooldown(void)
{
    if (cooldown_ticks == 0) return EV_NONE;
    rfid_detected_flag = 0;
    if (cooldown_ticks == COOLDOWN_INDEFINITE) return EV_NONE;
    if (--cooldown_ticks > 0) return EV_NONE;
    return EV_COOLDOWN_EXPIRED;
}

/* RFID IRQ -> read FIFO -> AntiColl for UID -> whitelist check ->
 * EV_RFID_VALID / EV_RFID_INVALID. Returns EV_NONE if no card or read failed.
 * Card-detected PRINTF lives here (logging only, not a state side effect). */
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

/* [KEY] enter_locked(from_alarm) — shared entry for all 3 paths back to LOCKED:
 *   from_alarm=0: reed IRQ close from UNLOCKED — buzzer never on, init now.
 *   from_alarm=1: reed-poll from ALARM_TIMEOUT or valid card from ALARM_VIBRATION
 *                 — buzzer was active, must (a) buzzer_off(), (b) defer SPI
 *                 re-init (~10 ms for EMI to dissipate), (c) 300 ms vibration
 *                 grace, (d) 1 s RFID lockout (card-still-present guard).
 * Common actions (clear flags, ISFR, fsm_set_state) run in both paths.
 */
static void enter_locked(uint8_t from_alarm)
{
    if (from_alarm) {
        buzzer_off();                        /* stop EMI immediately */
        mfrc522_needs_reinit = 1;            /* deferred — wait for EMI to dissipate */
        vibration_grace_ticks = 30;          /* 300 ms vibration grace */
        cooldown_ticks = COOLDOWN_DENIED_TICKS;  /* 1 s RFID lockout */
    } else {
        MFRC522_Init_Minimal();
        cooldown_ticks = 0;
    }
    /* common entry actions */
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

/* Enter UNLOCKED: sets cooldown=INDEFINITE (suppresses RFID until door
 * closes) and arms the 5 s door-close timer. Called only on EV_RFID_VALID
 * from ST_LOCKED.
 * Clears door debounce state + ISFR so any pre-existing flag from ST_LOCKED
 * does not immediately fire in ST_UNLOCKED. Resets door_opened_since_unlock
 * so EV_DOOR_CLOSED_IRQ is blocked until the door actually opens. */
static void enter_unlocked(void)
{
    PRINTF("  [AUTH] PASS  -> ST_UNLOCKED (waiting for door close, timeout 5s)\r\n");
    door_event_flag = 0;
    door_debouncing = 0;
    door_opened_since_unlock = 0;
    PORTC->ISFR = (1U << REED_PIN);
    cooldown_ticks = COOLDOWN_INDEFINITE;
    unlock_timeout_ticks = UNLOCK_TIMEOUT_TICKS;
    fsm_set_state(ST_UNLOCKED);
}

/* Enter ALARM_TIMEOUT: cooldown remains INDEFINITE (inherited from UNLOCKED),
 * so RFID stays suppressed. Buzzer has not sounded yet, so no EMI mitigation
 * is needed on entry. io_task wakes on the state change and enters the 5 Hz
 * beep loop. */
static void enter_alarm_timeout(void)
{
    PRINTF("[ALARM] door open >5s -> ST_ALARM_TIMEOUT\r\n");
    fsm_set_state(ST_ALARM_TIMEOUT);
}

/* Enter ALARM_VIBRATION: clears cooldown to re-enable RFID, since the only
 * dismissal path is a valid card swipe. If a recent DENIED set
 * COOLDOWN_DENIED_TICKS (1 s RFID lockout), we must undo it here, otherwise
 * the dismissal swipe would be ignored until the lockout expires. */
static void enter_alarm_vibration(void)
{
    PRINTF("[VIBRATION] motion detected -> ST_ALARM_VIBRATION\r\n");
    cooldown_ticks = 0;
    fsm_set_state(ST_ALARM_VIBRATION);
}

/* DENIED — does not change system_state. Triggers io_task feedback (LCD
 * "FAIL" + orange WS2812 + fail beep) and starts 1 s cooldown to suppress
 * repeats while the card is still in range. */
static void signal_denied(void)
{
    PRINTF("  [AUTH] DENIED -> LCD show 'FAIL' (cooldown 1s)\r\n");
    fsm_signal_feedback("FAIL");
    cooldown_ticks = COOLDOWN_DENIED_TICKS;
}

/* ---------- Centralized transition (only place that calls enter_xxx) ---------- */

/* [KEY] fsm_handle_event() — centralized FSM transition table.
 * Rows = current state, columns = event; unmatched (state, event) pairs
 * are silently ignored (state-guard semantics).
 */
static void fsm_handle_event(event_t ev)
{
    if (ev == EV_NONE) return;

    switch (system_state) {
    case ST_LOCKED:
        if      (ev == EV_RFID_VALID)       enter_unlocked();
        else if (ev == EV_RFID_INVALID)     signal_denied();
        else if (ev == EV_VIBRATION)        enter_alarm_vibration();
        else if (ev == EV_COOLDOWN_EXPIRED) {
            /* DENIED 1 s expired; idempotent re-enter LOCKED to redraw LCD + re-init */
            PRINTF("[COOLDOWN] DENIED expired -> re-display LOCKED\r\n");
            MFRC522_Init_Minimal();
            rfid_detected_flag = 0;
            PORTA->ISFR = (1U << 13);
            fsm_set_state(ST_LOCKED);
        }
        break;

    case ST_UNLOCKED:
        if      (ev == EV_DOOR_CLOSED_IRQ)  { PRINTF("[REED] door closed -> ST_LOCKED\r\n"); enter_locked(0); }
        else if (ev == EV_UNLOCK_TIMEOUT)   enter_alarm_timeout();
        /* RFID / vibration / others ignored by state guard */
        break;

    case ST_ALARM_TIMEOUT:
        if (ev == EV_DOOR_CLOSED_POLL || ev == EV_DOOR_CLOSED_IRQ) {
            PRINTF("[REED-POLL] door closed -> ST_LOCKED (alarm released)\r\n");
            enter_locked(1);
        }
        break;

    case ST_ALARM_VIBRATION:
        if (ev == EV_RFID_VALID) {
            PRINTF("  [AUTH] PASS  -> ST_LOCKED (alarm released by valid card, RFID lockout 1s)\r\n");
            enter_locked(1);
        } else if (ev == EV_RFID_INVALID) {
            PRINTF("  [AUTH] DENIED ignored (alarm only accepts valid card)\r\n");
        }
        /* DOOR / VIBRATION ignored */
        break;
    }
}

/* ---------- Task body ---------- */

// Task 1: fsm_task — EDF real-time, 10 ms period, self-renewing.
// Per tick: log clock stats -> deferred MFRC522 re-init -> poll 6 detection
// helpers (first non-NONE wins) -> handle event -> send REQA -> self-renew.
void fsm_task(void)
{
    static uint32_t hit_count = 0;

    /* boot diagnostic + periodic deadline-miss instrumentation */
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

    /* [KEY] Post-buzz deferred MFRC522 re-init — must run before any SPI op.
     * Set by io_task after buzzer_off(); the 10 ms gap to this fsm tick
     * provides the EMI dissipation window. Without it, MFRC522 gets
     * initialized mid-EMI and enters a corrupted state (phantom detects /
     * permanent RFID failure).
     */
    if (mfrc522_needs_reinit) {
        mfrc522_needs_reinit = 0;
        MFRC522_Init_Minimal();
        PORTA->ISFR = (1U << 13);
        rfid_detected_flag = 0;
        PRINTF("[RECOVER] post-buzz MFRC522 re-init (avoid phantom detect)\r\n");
    }

    /* Event detection — priority order (first non-EV_NONE wins):
     * reed IRQ > reed poll (alarm) > unlock timeout > vibration >
     * cooldown > RFID. Reed first so a closing door always dismisses alarms. */
    event_t ev = poll_door_irq();
    if (ev == EV_NONE) ev = poll_door_alarm_timeout();
    if (ev == EV_NONE) ev = tick_unlock_timeout();
    if (ev == EV_NONE) ev = poll_vibration();
    if (ev == EV_NONE) ev = tick_cooldown();
    if (ev == EV_NONE) ev = poll_rfid();

    fsm_handle_event(ev);

    /* SendREQA each tick keeps the MFRC522 internal timer alive so the
     * card-present IRQ fires reliably. During cooldown, tick_cooldown()
     * drains rfid_detected_flag before poll_rfid() runs, so this cannot
     * cause spurious detections. */
    MFRC522_SendREQA();

    /* EDF self-renew: advance arrival by FSM_PERIOD_MS (10 ms) and re-register.
     * fsm_last_start tracks logical start time to avoid context-switch drift. */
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

// Task 2: io_task — event-driven (non-RT), blocks on io_cv until fsm_task
//   signals a state change or feedback.
// Reader pattern: lock -> cv_wait until a flag is set -> snapshot under
//   lock -> unlock -> drive hardware OUTSIDE the lock.
// ALARM states run a software 5 Hz blink loop (100 ms ON / 100 ms OFF)
//   that exits when fsm_task sets state_changed_flag.
// Hardware I/O is never called under the lock.
void io_task(void)
{
    while (1) {
        l_lock(&state_lock);

        /* Sleep until a state change or feedback arrives. cv_wait returns
         * with the lock re-acquired and at least one flag set, so no
         * outer "if (any flag)" guard is needed. */
        while (!state_changed_flag && !feedback_pending) {
            cv_wait(&io_cv, &state_lock);
        }

        uint8_t handle_state    = state_changed_flag;
        uint8_t handle_feedback = feedback_pending;
        state_t snapshot        = system_state;
        char    fb_local[5]     = { 0 };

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

        // Hardware I/O outside the lock. feedback takes priority over
        // state display: if both arrive together, LCD shows feedback;
        // the next fsm_set_state call will redraw the state string.
        if (handle_feedback) {
            lcd_display_string(fb_local);
            ws2812_atomic_set(COLOR_DENIED);  /* orange = denied */
            /* All current feedback means "rejected/failed" -> fail beep.
             * If a "WAIT"-style feedback is added later, branch on strcmp. */
            buzzer_fail_pattern();
            /* [KEY] Notify fsm_task: buzz finished -> next tick must
             * re-init MFRC522, else consecutive DENIED swipes corrupt
             * SPI state (phantom detect bug). */
            mfrc522_needs_reinit = 1;
            PRINTF("[T2 I/O] feedback   -> LCD '%s' + WS2812 orange + Buzzer fail beep\r\n", fb_local);
            /* On-board PTE29 red LED unchanged (state did not change);
             * WS2812 reverts to COLOR_LOCKED on the next LOCKED state change */
        } else {
            const char *lcd_str = state_to_lcd_string(snapshot);
            lcd_display_string(lcd_str);

            switch (snapshot) {
                case ST_UNLOCKED:
                    /* Output order matters: visual + mechanical feedback
                     * (servo, WS2812) BEFORE audible (buzzer beep). The
                     * 200 ms beep would otherwise lag the unlock by 200 ms. */
                    RED_LED_ON();                       /* on-board LED, 0 ms */
                    servo_set(SERVO_POS_UNLOCKED);      /* 90° unlock, 0 ms (CnV write) */
                    ws2812_atomic_set(COLOR_UNLOCKED);  /* both LEDs green, ~70 us */

                    /* Short 200 ms beep — continuous tone would EMI-corrupt
                     * MFRC522 SPI permanently. Wall-clock delay is immune
                     * to scheduler reconfiguration. */
                    buzzer_on();
                    delay_ms_walltime(200);
                    buzzer_off();

                    /* Notify fsm_task: buzz finished, re-init MFRC522
                     * next tick to recover from any EMI-induced corruption */
                    mfrc522_needs_reinit = 1;
                    PRINTF("[T2 I/O] state=UNLOCKED -> LED ON  + Servo 90° + WS2812 green + LCD '%s' + Buzzer beep\r\n", lcd_str);
                    break;
                case ST_LOCKED:
                    RED_LED_OFF();
                    buzzer_off();                    /* defensive */
                    servo_set(SERVO_POS_LOCKED);     /* 0° locked */
                    ws2812_atomic_set(COLOR_LOCKED); /* red */
                    PRINTF("[T2 I/O] state=LOCKED   -> LED OFF + WS2812 red + LCD '%s' + Buzzer OFF + Servo 0°\r\n", lcd_str);
                    break;
                case ST_ALARM_VIBRATION:
                case ST_ALARM_TIMEOUT:
                    /* ALARM entry: software 5 Hz beep (100 ms ON / 100 ms OFF).
                     * The OFF window lets EMI dissipate so RFID SPI can operate
                     * — critical for ALARM_VIBRATION dismissal via valid card.
                     *
                     * Loop exits when fsm_task sets state_changed_flag /
                     * feedback_pending mid-cycle. We DO NOT clear those flags
                     * here on exit — the outer while(1) re-acquires the lock,
                     * the inner cv_wait predicate sees the flag still set,
                     * skips waiting, and falls through to handle the new
                     * state on the very next iteration. cv_signal sent
                     * during our delay was lost (we weren't in cv_wait),
                     * but the flag persistence makes the wakeup sticky. */
                    PRINTF("[T2 I/O] state=ALARM    -> WS2812 + Buzzer 5Hz + LCD '%s' (Servo HOLD)\r\n", lcd_str);
                    while (!(state_changed_flag || feedback_pending)) {
                        ws2812_atomic_set(COLOR_ALARM);
                        buzzer_on();
                        delay_ms_walltime(100);
                        ws2812_atomic_set(COLOR_OFF);
                        buzzer_off();
                        mfrc522_needs_reinit = 1;
                        delay_ms_walltime(100);
                    }
                    break;
            }
        }
    }
}

// =====================================================================
// System_Init_All — hardware initialization sequence.
// Must complete before process_start(). Order matters where noted below.
// =====================================================================
static void System_Init_All(void)
{
    // GPIO output: PTD4 (CS) + PTE29 (LED)
    GPIOD->PDDR |= (1U << 4);
    MFRC522_CS_HIGH();
    GPIOE->PDDR |= (1U << 29);
    RED_LED_OFF();   // power-on: board LED off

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

    // Reed switch IRQ (PTC9): pin_mux.c already configured GPIO, pull-up,
    // and either-edge IRQC. Clear any boot-time residual ISFR before
    // enabling the NVIC vector to avoid a spurious door event at startup.
    PORTC->ISFR = (1U << REED_PIN);
    EnableIRQ(PORTC_PORTD_IRQn);
    PRINTF("[INIT] Reed switch ready (PTC9, either edge, debounce %dms)\r\n",
           DEBOUNCE_MS);

    // Initialize state_lock (must precede any fsm_set_state call)
    l_init(&state_lock);
    PRINTF("[INIT] state_lock initialized\r\n");

    // Initialize io_cv (must precede any cv_signal/cv_wait call)
    cv_init(&io_cv);
    PRINTF("[INIT] io_cv initialized\r\n");

    // LCD init: display "SHUt" (LOCKED state) at boot
    init_lcd();
    lcd_display_string("SHUt");
    PRINTF("[INIT] LCD ready, displaying 'SHUt' (LOCKED)\r\n");

    // Buzzer (TPM1) initialized before Servo (TPM0). Both use OSCERCLK
    // (TPMSRC=2); init order is harmless. Buzzer first ensures TPM1 MOD
    // is set to the 2 kHz success tone before any other code runs
    // (buzzer_fail_pattern() temporarily changes MOD).
    Buzzer_Init();
    PRINTF("[INIT] Buzzer ready (PTE20/TPM1_CH0, 2kHz), silent at boot\r\n");

    Servo_Init();
    PRINTF("[INIT] Servo ready (PTA5/TPM0_CH2, 50Hz), position 0° (LOCKED)\r\n");

    // WS2812B serial LEDs (PTE3): display LOCKED red at boot to match system_state
    ws2812_init();
    ws2812_atomic_set(COLOR_LOCKED);
    PRINTF("[INIT] WS2812B ready (PTE3 GPIO bit-bang), color=LOCKED red\r\n");

    // I2C0 + MMA8451Q transient detection.
    // PTE24/25 manually muxed to ALT5 (I2C0_SCL/SDA); not covered by BOARD_InitPins().
    // PTC5 INT1 IRQ: pin_mux.c configured falling edge; PORTC_PORTD_IRQn was
    // already EnableIRQ()'d by the reed switch block above (no re-enable).
    CLOCK_EnableClock(kCLOCK_PortE);
    PORTE->PCR[24] = PORT_PCR_MUX(5);   /* PTE24 ALT5 = I2C0_SCL */
    PORTE->PCR[25] = PORT_PCR_MUX(5);   /* PTE25 ALT5 = I2C0_SDA */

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
        /* debug: readback to verify register writes took effect */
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

    /* Clear any vibration events that fired during MMA_Init_Transient's
     * settle delay. PORTC_PORTD_IRQn was already enabled (reed switch block),
     * so PTC5 ISR may have run and set vibration_flag before settle completed.
     * Discard it here for a clean initial state. */
    PORTC->ISFR = (1U << IMU_INT_PIN);
    vibration_flag = 0;
    vibration_irq_count = 0;
    PRINTF("[INIT] IMU INT1 ready (PTC5 falling edge -> vibration_flag)\r\n");
}

// =====================================================================
// main — board init, whitelist log, system init, task creation, scheduler.
// =====================================================================
int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== Smart Lock Integration ===\r\n");
    PRINTF("Goal: vibration in LOCKED -> ST_ALARM_VIBRATION; valid card dismisses to LOCKED\r\n");

    PRINTF("Whitelist size: %u\r\n", (unsigned)WHITELIST_SIZE);
    for (uint8_t i = 0; i < WHITELIST_SIZE; i++) {
        PRINTF("  Card #%u: UID=%c%c %c%c %c%c %c%c\r\n", i,
               HEX_HI(whitelist[i][0]), HEX_LO(whitelist[i][0]),
               HEX_HI(whitelist[i][1]), HEX_LO(whitelist[i][1]),
               HEX_HI(whitelist[i][2]), HEX_LO(whitelist[i][2]),
               HEX_HI(whitelist[i][3]), HEX_LO(whitelist[i][3]));
    }

    System_Init_All();

    PRINTF("\r\nCreating 2 tasks (fsm_task = EDF RT, io_task = event-driven)...\r\n");
    if (process_create(io_task, STACK_SIZE) < 0) { PRINTF("[ERR] io_task\r\n"); while (1) { } }

    // fsm_task: EDF real-time. main() registers the first arrival at +50 ms
    // (so io_task settles first); fsm_task then self-renews at +10 ms each tick.
    fsm_last_start.sec  = 0;
    fsm_last_start.msec = 50;     /* first arrival delayed 50 ms so io_task settles */
    realtime_t fsm_deadline_rel = { 0, FSM_PERIOD_MS };
    if (process_rt_create(fsm_task, STACK_SIZE,
                          &fsm_last_start, &fsm_deadline_rel) < 0) {
        PRINTF("[ERR] fsm_task (RT)\r\n"); while (1) { }
    }
    PRINTF("2 tasks registered. Tap RFID cards to test...\r\n\r\n");

    process_start();
    process_begin();

    PRINTF("[ERR] Scheduler returned!\r\n");
    while (1) { }
    return 0;
}
