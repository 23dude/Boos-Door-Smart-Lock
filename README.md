# Smart Lock System — ECE 3140 Final Project

**Team:** jx393, yw2839

A FRDM-KL46Z smart lock that unlocks for valid RFID cards and triggers an alarm
on intrusion (vibration / door left open).

- **Website** (full design + circuit diagram + video): [pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839](https://pages.github.coecis.cornell.edu/ece3140-spr2026/jx393-yw2839/)

## Repo Layout

```
jx393-yw2839/
├── README.md
├── smart-lock-fsm.md             — FSM design notes
├── smart_lock_integration/       — main MCUXpresso project (integrated firmware)
│   ├── source/                   — our code (see "Source File Map" below)
│   ├── board/                    — pin mux + clock config (modified)
│   └── .project, .cproject, *.mex
└── hardware_tests/               — standalone per-peripheral test projects
    ├── reed_switch/  buzzer/  servo/
    └── mfrc522/      lcd/     imu/
```

## Source File Map

All authored code lives in `smart_lock_integration/source/`:

| File                                            | Role |
|-------------------------------------------------|------|
| `main.c`                                        | ISRs, both task bodies, FSM, hardware init |
| `lcd.{c,h}`                                     | Onboard SLCD driver (rotated 180° for board orientation) |
| `ws2812.{c,h}` + `ws2812_lowlevel.s`            | WS2812B GPIO bit-bang (Lab 2, ported to 48 MHz) |
| `process.{c,h}`, `realtime.h`                   | EDF real-time scheduler (Lab 4, course-supplied) |
| `lock_blocking.c`, `lock.h`                     | Blocking lock + condition variable (Lab 5, course-supplied) |
| `3140_concur.{c,h}`, `3140.s`                   | Round-robin scheduler primitives (course-supplied) |

`main.c` runs **two ISRs** (flag-set only), **`fsm_task`** (EDF, 10 ms period —
polls flags, runs FSM, signals state change), and **`io_task`** (event-driven,
sleeps in `cv_wait` until signaled — drives LCD / WS2812 / servo / buzzer
outside the lock). Full architecture, FSM diagram, and concurrency rationale
are on the project website.

## Build & Run

**Requires:** MCUXpresso IDE 11.x, FRDM-KL46Z SDK installed in the IDE.

1. **File → Import → General → Existing Projects into Workspace**, root =
   `jx393-yw2839/smart_lock_integration/`. Click Finish.
2. **Project → Build Project**.
3. Connect FRDM-KL46Z via the **OpenSDA** USB port. Click **Debug** to flash.
4. Open a serial terminal at **115200 / 8N1** on the OpenSDA virtual COM port
   to view the boot log and runtime FSM transitions.

The same Import → Build → Debug flow works for any project under
`hardware_tests/`.

## Hardware

External: MFRC522 RFID reader (3.3 V), reed switch, SG90 servo (external 5 V,
common ground), passive buzzer + NPN switch, WS2812B 2-LED strip. Onboard:
MMA8451Q IMU, SLCD. Pin assignments and circuit diagram are on the project
website (System Description → Hardware).

## Resources

- **NXP MCUXpresso SDK** examples adapted: `slcd`,
  `spi_polling_b2b_transfer_master`, `i2c_read_accel_value_transfer`.
- **ECE 3140 course materials**: `process.c` (EDF, Lab 4),
  `lock_blocking.c` (CV, Lab 5), `ws2812_lowlevel.s` (Lab 2).
- All FSM logic, ISR / task structure, and hardware integration written from
  scratch.
