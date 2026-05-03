# Smart Lock System — ECE 3140 Final Project

**Team:** jx393, yw2839

A FRDM-KL46Z smart lock that unlocks for valid RFID cards and detects intruders
via vibration. Built with the onboard IMU + LCD plus an external RFID reader,
servo motor, reed switch, WS2812 LEDs, passive buzzer, and a custom 3D-printed
door.

- **Website + video** (full design, circuit diagram, demo, design rationale):
  [pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839](https://pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839/)

## How It Works

- A user scans a valid student ID → the door unlocks.
- Someone tries to open the door without scanning first → IMU detects unusual
  vibration and triggers an alarm until a valid ID dismisses it.
- Door auto-re-locks after closing.
- Door left open too long → alarm triggers until the door is closed.

## Repo Layout

```
jx393-yw2839/
├── README.md
├── smart-lock-fsm.md                — FSM design notes
├── smart_lock_integration/          — main MCUXpresso project (integrated firmware)
│   ├── .project, .cproject, .settings/, .mex   — IDE project descriptors
│   ├── source/                      — our code (see "Source File Map" below)
│   ├── board/                       — pin mux (modified) + clock config
│   └── CMSIS/, drivers/, startup/, utilities/  — bundled NXP KL46Z SDK
└── hardware_tests/                  — standalone per-peripheral test projects
    ├── reed_switch/  buzzer/  servo/
    └── mfrc522/      lcd/     imu/
```

The NXP SDK folders are bundled in-tree so the project builds out of the box
without a separate SDK install.

## Code Architecture

The system uses **two ISRs** that capture hardware events as atomic flag-sets,
and **two concurrent tasks** that handle all logic and hardware output.

### Interrupt handlers — flag-set only

| ISR | Trigger | Action |
|-----|---------|--------|
| `PORTA_IRQHandler` | MFRC522 IRQ pin falling edge (PTA13) | Sets `rfid_detected_flag`; clears ISFR; exits |
| `PORTC_PORTD_IRQHandler` | Reed switch either-edge (PTC9) **or** IMU INT1 falling (PTC5) | Sets `door_event_flag` or `vibration_flag` respectively; each source clears only its own ISFR bit |

Neither ISR reads SPI or I2C — all protocol work happens in task context to
keep interrupt latency under 1 µs.

### Tasks

| Task | Scheduling | Role |
|------|------------|------|
| `fsm_task` | EDF real-time, 10 ms period | Polls the three flags each tick; reads RFID UID via polled SPI when card detected; runs the FSM (detection → handler → entry action); calls `fsm_set_state()` to update `system_state` and wake `io_task` |
| `io_task` | Non-RT, event-driven | Sleeps on `cv_wait(&io_cv, &state_lock)` until signaled; snapshots `system_state` under the lock; drives all hardware outputs (LCD, WS2812, servo, buzzer) **outside** the lock; runs a 5 Hz beep loop during ALARM states |

### Shared state

| Resource | Writer | Reader | Protection |
|----------|--------|--------|------------|
| `system_state`, `state_changed_flag`, `feedback_msg` | `fsm_task` (sole writer) | `io_task` | Blocking lock `state_lock` + CV `io_cv` |
| `rfid_detected_flag`, `door_event_flag`, `vibration_flag` | ISRs | `fsm_task` | Atomic `uint8_t` store — no lock needed |
| `current_time` (sec + msec) | PIT1 hardware timer | Both tasks | `__disable_irq()` atomic snapshot helper |
| `mfrc522_needs_reinit` | `io_task` (after buzzer off) | `fsm_task` (next tick) | Atomic `uint8_t` — reverse notification flag |

### Event flow

```mermaid
flowchart TB
    subgraph HW_IN["Hardware IRQ Sources"]
        H1["MFRC522 IRQ<br/>(PTA13)"]
        H2["Reed Switch<br/>(PTC9)"]
        H3["IMU INT1<br/>(PTC5)"]
    end
    subgraph ISRS["ISRs — flag-set only"]
        ISR1["PORTA_IRQHandler"]
        ISR2["PORTC_PORTD_IRQHandler"]
    end
    subgraph FLAGS["Atomic flags"]
        F1["rfid_detected_flag"]
        F2["door_event_flag"]
        F3["vibration_flag"]
    end
    FSM["fsm_task<br/>(EDF RT, 10 ms)"]
    IO["io_task<br/>(non-RT, cv_wait)"]
    SS["system_state<br/>state_lock + io_cv"]
    subgraph HW_OUT["Hardware Outputs"]
        LCD["LCD"]
        LED["WS2812"]
        SERVO["Servo"]
        BUZ["Buzzer"]
    end
    H1 --> ISR1; H2 --> ISR2; H3 --> ISR2
    ISR1 --> F1; ISR2 --> F2; ISR2 --> F3
    F1 --> FSM; F2 --> FSM; F3 --> FSM
    FSM -->|"cv_signal under lock"| SS
    SS -->|"cv_wait wakeup"| IO
    IO --> LCD; IO --> LED; IO --> SERVO; IO --> BUZ
    IO -.->|"mfrc522_needs_reinit (post-buzz)"| FSM
```

## Finite State Machine

4 states. All transitions handled by `fsm_task` through a three-layer pipeline:
**detection** (`poll_xxx`/`tick_xxx`, pure sensing) → **handler**
(`fsm_handle_event`, the only place that writes state) → **entry actions**
(`enter_xxx`).

| State | Meaning | LCD | LEDs | Servo |
|-------|---------|-----|------|-------|
| `LOCKED` | Door locked, idle | `SHUt` | Red | 0° |
| `UNLOCKED` | Door unlocked, waiting to close | `OPEn` | Green | 90° |
| `ALARM_TIMEOUT` | Door left open > 5 s | `HELP` | Red 5 Hz flash | Hold 90° |
| `ALARM_VIBRATION` | Motion detected while locked | `ALAr` | Red 5 Hz flash | Hold 0° |

```mermaid
stateDiagram-v2
    [*] --> LOCKED
    LOCKED --> UNLOCKED : valid card scanned
    LOCKED --> ALARM_VIBRATION : vibration detected
    UNLOCKED --> LOCKED : door closed
    UNLOCKED --> ALARM_TIMEOUT : door open > 5 s
    ALARM_VIBRATION --> LOCKED : valid card (dismissal)
    ALARM_TIMEOUT --> LOCKED : door closed
```

**Mutually exclusive alarm exits** (security):
- `ALARM_VIBRATION` dismissed **only** by a valid card. An intruder cannot
  silence the alarm by briefly closing/reopening the door.
- `ALARM_TIMEOUT` dismissed **only** by physically closing the door. A card
  scan is ignored — the user must fix the actual problem.

**EMI-aware alarm.** Both alarm states run the buzzer at 5 Hz (100 ms ON /
100 ms OFF) rather than continuously. The OFF window lets the buzzer's
switching noise dissipate so the RFID SPI bus can operate cleanly — critical
for `ALARM_VIBRATION` dismissal. In `ALARM_TIMEOUT` the reed-switch IRQ is
flooded by buzzer EMI, so the system falls back to directly polling PTC9 three
consecutive times to confirm door-closed.

## Concurrency Mechanisms

Three primitives, chosen by **who shares the resource** (ISR↔task vs.
task↔task) and **data width** (single byte vs. multi-word).

### 1. ISR → `fsm_task`: atomic flag

ISRs cannot block. Each ISR writes a single `uint8_t` flag and exits — a
single-byte store (`STRB`) is one CPU instruction and hardware-atomic on the
ARM Cortex-M0+:

```c
void PORTA_IRQHandler(void) {
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;        // single STRB — hardware atomic
        PORTA->ISFR = (1U << 13);
    }
}
```

### 2. `fsm_task` → `io_task`: blocking lock + condition variable

`system_state` is multi-byte, so it needs a lock. We use a **blocking** lock
(not a spinlock) so a waiting task yields the CPU. Without a CV, `io_task`
would have to poll. With `cv_wait`, two races are explicitly prevented:

```c
// fsm_task — signal under lock prevents lost wakeup
static void fsm_set_state(state_t new_state) {
    l_lock(&state_lock);
    system_state       = new_state;
    state_changed_flag = 1;
    cv_signal(&io_cv);     // before unlock — atomic with flag write
    l_unlock(&state_lock);
}

// io_task — while loop prevents spurious wakeup
while (!state_changed_flag && !feedback_pending)
    cv_wait(&io_cv, &state_lock);   // atomically releases lock + sleeps
```

The lock is held only for the snapshot copy (< 1 µs); servo, LCD, WS2812, and
buzzer all run outside the lock.

### 3. PIT ISR → both tasks: interrupt-disable snapshot

`current_time` has two 32-bit fields (`sec`, `msec`). Two `LDR` instructions
can be split by a PIT1 interrupt at a second rollover, producing a stale
timestamp. Caused a real bug: the unlock beep intermittently did not play
because the delay function thought 1000 ms had already elapsed.

```c
static inline realtime_t current_time_snapshot(void) {
    realtime_t t;
    __disable_irq();
    t.sec  = current_time.sec;    // LDR #1
    t.msec = current_time.msec;   // LDR #2 — no IRQ between these
    __enable_irq();
    return t;
}
```

The IRQ-disable window is 2 LDR instructions (< 4 cycles at 48 MHz), far too
short to drop a 1 ms PIT tick.

## Scheduling

`fsm_task` is registered with EDF at a 10 ms period and self-renews with
logical-time accumulation (not by reading the current clock — that would
accumulate context-switch jitter into drift):

```c
fsm_last_start.msec += FSM_PERIOD_MS;
if (fsm_last_start.msec >= 1000) { fsm_last_start.sec++; fsm_last_start.msec -= 1000; }
process_rt_create(fsm_task, STACK_SIZE, &fsm_last_start, &deadline_rel);
```

Measured over 20 000 iterations: zero deadline misses, zero clock drift.

`io_task` is non-RT and sleeps in `cv_wait` consuming **zero CPU when idle**.
With both queues empty, the scheduler enters a tight `PIT->CHANNEL[1].TFLG`
polling loop and promotes `fsm_task` with sub-µs latency at its next arrival
time.

## Source File Map

Active source files in `smart_lock_integration/source/` (everything else under
`source/` is `main_step*.c` development snapshots, kept for reference and
explicitly excluded from build via `.cproject`):

| File | Role |
|------|------|
| `main.c` | ISRs, both task bodies, FSM, hardware init |
| `lcd.{c,h}` | Onboard SLCD driver (rotated 180° for board orientation) |
| `ws2812.{c,h}` + `ws2812_lowlevel.s` | WS2812B GPIO bit-bang (Lab 2, ported to 48 MHz) |
| `process.{c,h}`, `realtime.h` | EDF real-time scheduler (Lab 4, course-supplied) |
| `lock_blocking.c`, `lock.h` | Blocking lock + condition variable (Lab 5, course-supplied) |
| `3140_concur.{c,h}`, `3140.s` | Round-robin scheduler primitives (course-supplied) |

## Build & Run

**Requires:** MCUXpresso IDE 11.x. SDK files are bundled, so no separate SDK
install is needed.

1. **File → Import → General → Existing Projects into Workspace**, root =
   `jx393-yw2839/smart_lock_integration/`. Click Finish.
2. **Project → Build Project**. Output goes to
   `Debug/smart_lock_integration.axf` (auto-created, gitignored).
3. Connect FRDM-KL46Z via the **OpenSDA** USB port. Click **Debug** to flash.
4. Open a serial terminal at **115200 / 8N1** on the OpenSDA virtual COM port
   to view the boot log and runtime FSM transitions.

The same Import → Build → Debug flow works for any project under
`hardware_tests/`.

## Hardware

| Component | KL46Z Pin | Function | Notes |
|-----------|-----------|----------|-------|
| MMA8451Q IMU — I²C | PTE24 / PTE25 | I2C0_SCL / SDA | Onboard |
| MMA8451Q IMU — interrupt | PTC5 | GPIO edge IRQ | shares ISR with reed |
| LCD | — | Onboard SLCD | |
| MFRC522 — SPI | PTD4-7 | SPI1 CS/SCK/MOSI/MISO | **VCC must be 3.3 V** |
| MFRC522 — IRQ | PTA13 | GPIO edge IRQ | dedicated vector |
| MFRC522 — RST | tied to 3.3 V | — | saves a GPIO |
| Reed Switch | PTC9 | GPIO edge IRQ | shares ISR with IMU |
| Servo | PTA5 | TPM0_CH2 | 50 Hz PWM, **external 5 V**, common ground |
| Buzzer | PTE20 | TPM1_CH0 | 2 kHz PWM via NPN switch; separate TPM from servo |
| WS2812B (×2) | PTE3 | GPIO bit-bang | Lab 2 expansion board |

**Why these pins.** RFID IRQ on PTA13 → dedicated `PORTA_IRQHandler` (no ISFR
check needed). Reed + IMU share `PORTC_PORTD_IRQHandler` and the handler
checks each ISFR bit independently. Servo and buzzer use **separate TPM
modules** (TPM0 vs. TPM1) because all channels in one TPM share a single
frequency register — 50 Hz and 2 kHz from the same TPM is impossible.

Circuit diagram + power-domain detail on the project website.

## Resources

- **NXP MCUXpresso SDK** examples adapted: `slcd`,
  `spi_polling_b2b_transfer_master`, `i2c_read_accel_value_transfer`.
- **ECE 3140 course materials**: `process.c` (EDF, Lab 4),
  `lock_blocking.c` (CV, Lab 5), `ws2812_lowlevel.s` (Lab 2).
- All FSM logic, ISR / task structure, and hardware integration written from
  scratch.
