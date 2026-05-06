# Boo's Door — Smart Lock System (ECE 3140 Final Project)

<<<<<<< HEAD
**Team:** jx393, yw2839

A FRDM-KL46Z smart lock themed after Boo's door in *Monsters, Inc.* — unlocks
for valid RFID cards and detects intruders via vibration. Built with the
onboard IMU + LCD plus an external RFID reader, servo motor, reed switch,
WS2812 LEDs, passive buzzer, and a custom 3D-printed door.

- **Website + video** (full design, circuit diagram, demo): [pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839](https://pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839/)

## How It Works

- A user scans a valid RFID card → the door unlocks.
- Someone tries to open the door without scanning first → IMU detects unusual
  vibration and triggers an alarm until a valid ID dismisses it.
- Door auto-re-locks after closing.
- Door left open too long → alarm triggers until the door is closed.

## Repo Layout & Build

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

**Build & Run** (MCUXpresso IDE 11.x required):

1. **File → Import → General → Existing Projects into Workspace**, root =
   `jx393-yw2839/smart_lock_integration/`. Click Finish.
2. **Project → Build Project**.
3. Connect FRDM-KL46Z via the **OpenSDA** USB port. Click **Debug** to flash.
4. Open a serial terminal at **115200 / 8N1** on the OpenSDA virtual COM port
   to view boot log + runtime FSM transitions.

The same Import → Build → Debug flow works for any project under
`hardware_tests/`.

## Code Architecture

**Two ISRs + two concurrent tasks**, all in `source/main.c`:

- **`PORTA_IRQHandler`** sets `rfid_detected_flag`; **`PORTC_PORTD_IRQHandler`**
  sets `door_event_flag` or `vibration_flag`. Both ISRs are flag-set only —
  no SPI/I2C in interrupt context.
- **`fsm_task`** (EDF real-time, 10 ms period) polls the three flags, reads
  the RFID UID via SPI when a card is detected, runs the FSM (detection →
  handler → entry-action layers), and calls `fsm_set_state()`.
- **`io_task`** (non-RT, event-driven) sleeps in `cv_wait(&io_cv, &state_lock)`
  until signaled, snapshots `system_state` under the lock, then drives LCD /
  WS2812 / servo / buzzer **outside** the lock.

Shared state uses three concurrency mechanisms picked by ISR-vs-task and data
width: atomic `uint8_t` flags (ISR → task), blocking lock + condition variable
(task ↔ task on multi-byte `system_state`), and an `__disable_irq()` snapshot
helper for the multi-word `current_time`. Detailed rationale + code snippets
are on the project website (System Description → Concurrency Architecture).

```mermaid
flowchart TB
    subgraph HWIN["Hardware IRQ sources"]
        direction LR
        H1["MFRC522 IRQ<br/>(PTA13, PORTA)"]
        H2["Reed switch<br/>(PTC9, PORTC)"]
        H3["IMU INT1<br/>(PTC5, PORTC)"]
    end

    subgraph FLG["ISR-set atomic flags"]
        direction LR
        F1[rfid_detected_flag]
        F2[door_event_flag]
        F3[vibration_flag]
    end

    H1 -->|set flag| F1
    H2 -->|set flag| F2
    H3 -->|set flag| F3

    FSM["fsm_task<br/>(EDF RT, 10 ms, sole writer)<br/>detection → handler → entry → set_state"]

    F1 --> FSM
    F2 --> FSM
    F3 --> FSM

    IO["io_task<br/>(non-RT, sole reader/driver)<br/>snapshot state → drive hardware outside lock<br/>ALARM idle: 5 Hz beep + WS2812 flash"]

    FSM -->|"state_changed_flag = 1<br/>(under state_lock + cv_signal)"| IO

    subgraph HWOUT["Hardware drivers"]
        direction LR
        D1["LCD SLCD<br/>(PTB/C/D/E)"]
        D2["WS2812 ASM<br/>(PTE3 GPIO)"]
        D3["Servo TPM<br/>(PTA5 PWM)"]
        D4["Buzzer TPM<br/>(PTE20 PWM)"]
    end

    IO --> D1
    IO --> D2
    IO --> D3
    IO --> D4

    IO -.->|"mfrc522_needs_reinit = 1<br/>(post-buzz reverse notify)"| FSM
```

## Finite State Machine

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

**Mutually exclusive alarm exits:** `ALARM_VIBRATION` is dismissed **only** by
a valid card; `ALARM_TIMEOUT` **only** by physically closing the door.

**EMI-aware alarm:** Both alarm states pulse the buzzer at 5 Hz so the OFF
window leaves the SPI bus clean for RFID. In `ALARM_TIMEOUT` the reed-switch
IRQ is flooded by buzzer EMI, so the system polls PTC9 directly (3 consecutive
LOW reads = door closed).

## Source File Map

Active source files in `smart_lock_integration/source/`. Other `main_step*.c`
files are development snapshots, kept for reference and excluded from build
via `.cproject`.

| File | Role |
|------|------|
| `main.c` | ISRs, both task bodies, FSM, hardware init |
| `lcd.{c,h}` | Onboard SLCD driver (rotated 180°) |
| `ws2812.{c,h}` + `ws2812_lowlevel.s` | WS2812B GPIO bit-bang |
| `process.{c,h}`, `realtime.h` | EDF real-time scheduler |
| `lock_blocking.c`, `lock.h` | Blocking lock + condition variable |
| `3140_concur.{c,h}`, `3140.s` | Round-robin scheduler primitives |

## Hardware

External: MFRC522 RFID reader (3.3 V), reed switch, SG90 servo (external 5 V,
common ground), passive buzzer + NPN switch, WS2812B 2-LED strip. Onboard:
MMA8451Q IMU, SLCD. Full pin table + circuit diagram on the project website.

## Resources

- **NXP MCUXpresso SDK** examples adapted: `slcd`,
  `spi_polling_b2b_transfer_master`, `i2c_read_accel_value_transfer`.
- **ECE 3140 course materials**: `process.c` (EDF, Lab 4),
  `lock_blocking.c` (CV, Lab 5), `ws2812_lowlevel.s` (Lab 2).
- All FSM logic, ISR / task structure, and hardware integration written from
  scratch.
