# Smart Lock System — ECE 3140 Final Project (jx393, yw2839)

A smart lock built on the FRDM-KL46Z that unlocks for valid RFID cards and
detects intruders via vibration. Full project description, circuit diagram, and
design rationale are on the project page:
[pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839](https://pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839/).

## Repo Layout

```
jx393-yw2839/
├── README.md                 — this file
├── smart-lock-fsm.md         — FSM design notes
└── hardware_tests/           — standalone per-peripheral test programs
    ├── reed_switch/          — PTC9 either-edge IRQ + 20 ms debounce
    ├── buzzer/               — PTA12 / TPM1_CH0, 2 kHz PWM (OSCERCLK)
    ├── servo/                — PTA5 / TPM0_CH2, 50 Hz PWM
    ├── mfrc522/              — SPI1 + PTA13 IRQ, REQA + AntiColl UID read
    ├── lcd/                  — onboard SLCD: digits, alphabet, status strings
    └── imu/                  — MMA8451Q WHO_AM_I + XYZ + shake detection
```

The integrated firmware (`source/main.c` + supporting modules) is the
`smart_lock_integration` MCUXpresso project — the same `main.c` that ties the
FSM, EDF scheduler, ISRs, and all six peripherals together.

## Code Structure

The integrated firmware follows a strict separation:

- **2 ISRs (flag-set only, < 1 µs):** `PORTA_IRQHandler` (RFID),
  `PORTC_PORTD_IRQHandler` (reed switch + IMU INT1). Each ISR sets one
  `volatile uint8_t` flag and clears the corresponding ISFR bit. No SPI/I2C in
  ISR context.
- **`fsm_task` (EDF real-time, 10 ms period):** Polls the three ISR flags,
  reads RFID UID via SPI when a card is detected, runs the FSM in a three-layer
  pipeline (detection → handler → entry actions), calls `fsm_set_state()` to
  update `system_state` and signal `io_task`. Self-renews every 10 ms using
  logical-time accumulation (no clock-read drift).
- **`io_task` (non-RT, event-driven):** Sleeps in `cv_wait(&io_cv,
  &state_lock)` until signaled. Snapshots `system_state` under the lock, then
  drives LCD / WS2812 / servo / buzzer **outside** the lock. Runs a 5 Hz beep
  loop during ALARM states so the buzzer-OFF window leaves the SPI bus clean
  for RFID dismissal.

**Concurrency primitives:**

| Boundary                | Mechanism                          |
|-------------------------|------------------------------------|
| ISR → `fsm_task`        | atomic `uint8_t` flag (single STRB)|
| `fsm_task` → `io_task`  | blocking lock + condition variable |
| PIT ISR → both tasks    | `__disable_irq()` snapshot helper for `current_time` (sec, msec) |
| `io_task` → `fsm_task`  | atomic `mfrc522_needs_reinit` flag (post-buzz SPI re-init request) |

**FSM (4 states):** `LOCKED` → `UNLOCKED` (valid card) → `LOCKED` (door
closed) or `ALARM_TIMEOUT` (open > 5 s). `LOCKED` → `ALARM_VIBRATION` (motion
detected). Alarm exits are mutually exclusive: `ALARM_VIBRATION` is dismissed
**only** by a valid card; `ALARM_TIMEOUT` **only** by physically closing the
door. Both alarms run a 5 Hz buzzer beep so RFID SPI has a clean operating
window during the OFF phase.

## How to Build & Run

**Tools:** MCUXpresso IDE 11.x or later, FRDM-KL46Z dev board.

### Integrated firmware

1. Open MCUXpresso IDE.
2. **File → Import → MCUXpresso IDE → Existing projects in workspace** and
   select the `smart_lock_integration` project folder (the project containing
   `source/main.c` plus the modules listed below).
3. Click **Build** (hammer icon). The default `Debug` configuration produces
   `smart_lock_integration.axf`.
4. Connect the FRDM-KL46Z via USB (OpenSDA port).
5. Click **Debug** to flash and run, or use **Quickstart Panel → Program Flash**
   for stand-alone execution.
6. Optional: open a serial terminal at **115200 / 8N1** on the OpenSDA virtual
   COM port to view the `PRINTF` log (boot banner, card UIDs, FSM transitions,
   periodic `[CLOCK]` deadline-met / -miss counters).

### Source files in the integration project

| File                              | Role |
|-----------------------------------|------|
| `source/main.c`                   | All FSM logic, ISRs, both task bodies, hardware init |
| `source/3140_concur.{c,h}` `3140.s` | Course-supplied round-robin scheduler primitives |
| `source/process.{c,h}`, `realtime.h` | EDF real-time scheduler (Lab 4) |
| `source/lock_blocking.c`, `lock.h` | Blocking lock + condition variable (Lab 5) |
| `source/lcd.{c,h}`                | Onboard SLCD driver (rotated 180° for board orientation) |
| `source/ws2812.{c,h}` + `ws2812_lowlevel.s` | WS2812B GPIO bit-bang (Lab 2, ported to 48 MHz) |

Hardware connections follow the pin table on the project page (RFID on SPI1/PTD
+ PTA13 IRQ, IMU on I2C0/PTC5, reed on PTC9, servo on PTA5/TPM0, buzzer on
PTE20/TPM1, WS2812 on PTE3, RFID VCC on 3.3 V, servo on external 5 V with
common ground).

### Standalone hardware tests

Each `hardware_tests/<peripheral>/` folder is an independent MCUXpresso
project. Import the same way (Import → Existing projects), build, and flash.
Pass criteria are described in the project page **Testing → Standalone Tests**
table.

## Resources

- **NXP MCUXpresso SDK** examples: `slcd`, `spi_polling_b2b_transfer_master`,
  `i2c_read_accel_value_transfer`.
- **ECE 3140 course materials**: `process.c` (EDF), `lock_blocking.c`
  (blocking lock + CV), `ws2812_lowlevel.s` (Lab 2 bit-bang).

All FSM logic, concurrency wiring, and hardware integration written from scratch.
