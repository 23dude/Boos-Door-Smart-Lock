<script type="module">
  import mermaid from 'https://cdn.jsdelivr.net/npm/mermaid@10/dist/mermaid.esm.min.mjs';
  mermaid.initialize({ startOnLoad: false, theme: 'default' });
  document.querySelectorAll('pre > code.language-mermaid').forEach((el) => {
    const div = document.createElement('div');
    div.className = 'mermaid';
    div.textContent = el.textContent;
    el.parentElement.replaceWith(div);
  });
  await mermaid.run({ querySelector: '.mermaid' });
</script>

# ECE3140 page for netid-netid!

You can modify this page to create your final project page. Right now, the page is generated from a Markdown file (index.md) in the `page` branch. You can edit it directly from the git web interface or push it to the branch. There are a few [standard themes](https://pages.github.com/themes/) github provides. This one is `minimal`. If you'd like to change it, you can edit the `_config.yml` file.

The Markdown interface is easy, but if you would like to do something different you can add an index.html file to the branch (and any supporitng style sheets etc.) and it will be served as the webpage instead. 

*Your website must have the following headlines (do not change them)*

# Smart Lock System

## Introduction

Our project is a Smart Lock System that unlocks for valid users and detects intruders who try to break in. Built on the FRDM-KL46Z with an onboard IMU (for vibration detection) and LCD, plus an external RFID reader, servo motor, reed switch, WS2812 LEDs, and passive buzzer with a custom 3D-printed door.

**How it works:**

- When a user scans a valid student ID, the door unlocks.
- When someone tries to open the door without scanning a valid ID first, the system detects unusual vibration and triggers an alarm until a valid ID disarms it.
- The door automatically re-locks after it is closed.
- If the door remains open too long, the alarm triggers until a valid ID disarms it.

### Key Concepts Applied

We utilize many key concepts of system design taught in class. Our system:

- Implements **real-time scheduling (EDF)**
- Implements **Mesa-Style Condition Variables** to eliminate CPU waste
- Applies **blocking locks** to protect shared state between tasks
- **Disables interrupts** to protect shared state between ISRs and tasks
- Uses **SPI and I2C communication protocols**
- Uses a **Finite State Machine** for system logic

### What We Learned

While building the project, we learned that:

- **Hardware is really tricky!** 
- Keep ISRs short (preferably atomic flag-sets only) — never use locks inside ISRs
- Hardware offloading beats software complexity
- Hardware EMI requires software workarounds
- Build and test in small steps — it's much easier to debug 
- Dedicated hardware timers prevent timing conflicts between peripherals

## System Overview

The system uses two ISRs that capture hardware events as atomic flag-sets, and two concurrent tasks that handle all logic and hardware output.

**Interrupt Handlers (ISRs) — flag-set only**

| ISR | Trigger | Action |
|-----|---------|--------|
| **`PORTA_IRQHandler`** | MFRC522 IRQ pin falling edge (PTA13) | Sets `rfid_detected_flag`; clears ISFR; exits immediately |
| **`PORTC_PORTD_IRQHandler`** | Reed switch either-edge (PTC9) **or** IMU INT1 falling (PTC5) | Sets `door_event_flag` or `vibration_flag` respectively; each source clears only its own ISFR bit |

Neither ISR reads SPI or I2C — all protocol work happens in task context to keep interrupt latency under 1 µs.

**Tasks:**

| Task | Scheduling | Role |
|------|-----------|------|
| **`fsm_task`** | EDF real-time, 10 ms period | Polls the three flags each tick; reads RFID UID via polled SPI when card detected; runs the FSM (detection → handler → entry action); calls `fsm_set_state()` to update `system_state` and wake `io_task` |
| **`io_task`** | Non-RT, event-driven | Sleeps on `cv_wait(&io_cv, &state_lock)` until signaled; snapshots `system_state` under the lock; drives all hardware outputs (LCD, WS2812, servo, buzzer) **outside** the lock; runs a 5 Hz beep loop during ALARM states |

**Shared-state interface between tasks:**

| Resource | Writer | Reader | Protection |
|----------|--------|--------|------------|
| `system_state`, `state_changed_flag`, `feedback_msg` | `fsm_task` (sole writer) | `io_task` | Blocking lock `state_lock` |
| `rfid_detected_flag`, `door_event_flag`, `vibration_flag` | ISRs | `fsm_task` | Atomic `uint8_t` store — no lock needed |
| `current_time` (sec + msec) | PIT1 hardware timer | Both tasks | `__disable_irq()` atomic snapshot helper |
| `mfrc522_needs_reinit` | `io_task` (after buzzer off) | `fsm_task` (next tick) | Atomic `uint8_t` — reverse notification flag |

The diagram below shows how events flow from hardware sensors through ISRs and tasks to the output peripherals.

```mermaid
flowchart TB
    subgraph HW_IN["Hardware IRQ Sources"]
        direction LR
        H1["MFRC522 IRQ<br/>(PTA13)"]
        H2["Reed Switch<br/>(PTC9)"]
        H3["IMU INT1<br/>(PTC5)"]
    end

    subgraph ISRS["ISRs — flag-set only, &lt;1 µs"]
        direction LR
        ISR1["PORTA_IRQHandler"]
        ISR2["PORTC_PORTD_IRQHandler"]
    end

    subgraph FLAGS["Atomic flags (ISR → task handoff)"]
        direction LR
        F1["rfid_detected_flag"]
        F2["door_event_flag"]
        F3["vibration_flag"]
    end

    FSM["fsm_task<br/>(EDF RT, 10 ms)<br/><i>poll flags → FSM logic → fsm_set_state()</i>"]
    IO["io_task<br/>(non-RT, event-driven)<br/><i>cv_wait → snapshot → drive hardware</i>"]

    SS["system_state<br/>state_lock + io_cv"]

    subgraph HW_OUT["Hardware Outputs"]
        direction LR
        LCD["LCD"]
        LED["WS2812 LEDs"]
        SERVO["Servo Motor"]
        BUZ["Buzzer"]
    end

    H1 --> ISR1
    H2 --> ISR2
    H3 --> ISR2

    ISR1 --> F1
    ISR2 --> F2
    ISR2 --> F3

    F1 --> FSM
    F2 --> FSM
    F3 --> FSM

    FSM -->|"cv_signal (under lock)"| SS
    SS -->|"cv_wait wakeup"| IO

    IO --> LCD
    IO --> LED
    IO --> SERVO
    IO --> BUZ

    IO -.->|"mfrc522_needs_reinit<br/>(after buzz, atomic flag)"| FSM

    classDef hw     fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px
    classDef isr    fill:#ffd6d6,stroke:#c62828,stroke-width:2px
    classDef flag   fill:#fff4cc,stroke:#b8860b,stroke-width:2px
    classDef task   fill:#d6e8ff,stroke:#1565c0,stroke-width:2px
    classDef shared fill:#ecd9ff,stroke:#6a1b9a,stroke-width:2px
    classDef out    fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px

    class H1,H2,H3 hw
    class ISR1,ISR2 isr
    class F1,F2,F3 flag
    class FSM,IO task
    class SS shared
    class LCD,LED,SERVO,BUZ out
```

**Legend:**

- 🟩 **Sensors / Outputs** — physical hardware sources and output peripherals
- 🟥 **ISRs** — two ultra-short handlers; set one flag each and exit immediately
- 🟨 **Atomic flags** — single-byte ISR-to-task handoff; no lock required
- 🟦 **Tasks** — `fsm_task` owns all FSM logic; `io_task` owns all hardware output
- 🟪 **Shared state** — `system_state` protected by blocking lock + condition variable

*(Video: coming soon)*

## System Description

### Hardware

**Pin assignments:**

| Component | KL46Z Pin | Protocol / Function | Notes |
|-----------|-----------|---------------------|-------|
| **IMU (MMA8451Q)** — I²C | PTE24 / PTE25 | I2C0_SCL / SDA | Onboard; PCB hardwired |
| **IMU (MMA8451Q)** — interrupt | PTC5 | GPIO edge interrupt | `PORTC_PORTD_IRQHandler`; vibration threshold trigger |
| **LCD** | — | Onboard SLCD | Status display; PCB hardwired |
| **MFRC522** — SPI | PTD4 / PTD5 / PTD6 / PTD7 | SPI1 CS / SCK / MOSI / MISO | ⚠ VCC must be 3.3 V — 5 V destroys the module |
| **MFRC522** — IRQ | PTA13 | GPIO edge interrupt | `PORTA_IRQHandler` — dedicated vector, no ISFR check needed |
| **MFRC522** — RST | Tied to 3.3 V | — | Permanently high; saves a GPIO |
| **Reed Switch** | PTC9 | GPIO edge interrupt | `PORTC_PORTD_IRQHandler`; shares ISR with IMU INT1 |
| **Servo** | PTA5 | TPM0_CH2 | 50 Hz PWM |
| **Buzzer** | PTE20 | TPM1_CH0 | 2 kHz PWM through NPN transistor switch; separate TPM from servo |
| **LED Strip (WS2812B)** | PTE3 | GPIO bit-bang | Lab 2 expansion board; no interrupt needed |

**Pin allocation rationale.** Interrupt-driven sensors go to Port A/C; SPI signals are fixed to Port D by hardware; PWM outputs need a TPM-capable pin on Port A; simple outputs go to Port E.

Placing RFID IRQ (PTA13) on Port A gives it a **dedicated interrupt vector** (`PORTA_IRQHandler`), while reed switch (PTC9) and IMU interrupt (PTC5) share Port C's vector (`PORTC_PORTD_IRQHandler`) — the hardware routes them automatically with no software ISFR check needed for RFID. Servo and buzzer use **separate TPM modules** (TPM0 and TPM1) because all channels within one TPM share a single frequency register, making it impossible to run 50 Hz and 2 kHz simultaneously from the same module. The LED strip goes on Port E precisely because Port E has no interrupt support, freeing the scarcer A/C pins for sensors.

**Power domains:**

- 🟢 **Board-powered:** RFID reader, reed switch, buzzer (switched by the NPN), LED strip (via expansion board), and the onboard IMU/LCD — all drawn from the KL46Z's 3.3 V or on-board 5 V pins.
- 🔴 **External 5 V (servo only):** The servo's stall current exceeds what the board regulator can supply, so it runs from its own supply. The external GND must tie back to board GND (e.g. J3 pin 14) or the PWM reference drifts and the signal fails.

#### Circuit Diagram

![Circuit Diagram](finalcircuitdiagram.png)

### Finite State Machine

The system has 4 states. All state transitions are handled exclusively by the Logic Task (`fsm_task`) through a three-layer pipeline: a **detection layer** that reads sensor signals each tick, a **handler** that looks up the transition table, and **entry actions** that update the system state and reset timers.

**States:**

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

**Key design decision — mutually exclusive alarm exits.** The two alarm states have completely non-overlapping exit conditions:

- `ALARM_VIBRATION` is dismissed **only** by a valid card scan. Closing the door is ignored — an intruder cannot silence the alarm by briefly closing and reopening the door.
- `ALARM_TIMEOUT` is dismissed **only** by physically closing the door. A card scan is ignored — the user must fix the problem (close the door) rather than tap out of the alarm.

This was a direct response to a security flaw found in an earlier single-`ALARM` design.

**EMI-aware alarm design.** Both alarm states run the buzzer at 5 Hz (100 ms ON / 100 ms OFF) rather than continuously. The OFF window lets the buzzer's switching noise dissipate so the RFID reader's SPI bus can operate cleanly — critical for `ALARM_VIBRATION` where a card tap must be readable to dismiss the alarm. In `ALARM_TIMEOUT`, the reed switch IRQ is corrupted by buzzer EMI, so the system falls back to directly polling the pin 3 consecutive times to confirm the door is closed.

### Concurrency Architecture

Two tasks run concurrently and share `system_state`. The concurrency design uses three mechanisms, each matched to the severity of the race it protects against.

#### 1. ISR → Logic Task: atomic flag (no lock needed)

ISRs cannot call locks — if a lock is held by another task, the ISR would spin forever waiting, deadlocking the system. Instead, each ISR writes a single `uint8_t` flag (`rfid_detected_flag`, `door_event_flag`, `vibration_flag`). A single-byte store is one CPU instruction and is hardware-atomic on the ARM Cortex-M0+, so no lock is needed. The Logic Task reads and clears each flag on its next 10 ms tick.

#### 2. Logic Task → Output Task: blocking lock + condition variable

`system_state` is a multi-byte value shared between the two tasks. We use a **blocking lock** (`state_lock`) to protect it — unlike a spinlock, a task that cannot acquire a blocking lock sleeps and yields the CPU rather than spinning, which is required on a single-CPU preemptive system where spinning would deadlock.

Without a condition variable, the Output Task would have to repeatedly wake up, grab the lock, check whether the state changed, and go back to sleep — wasting CPU even when nothing has happened. With `cv_wait`, the Output Task atomically releases the lock and sleeps until the Logic Task calls `cv_signal` after updating the state. Two races are explicitly prevented:

- **Lost wakeup**: `cv_signal` is called *inside* the lock, so the flag write and the signal are atomic from the Output Task's perspective.
- **Spurious wakeup**: `cv_wait` is wrapped in a `while` predicate loop, so the Output Task always re-checks the condition before acting.

All hardware I/O (servo, LCD, WS2812, buzzer) runs **outside** the lock — the lock is held only for the snapshot copy, keeping the critical section under 1 µs.

#### 3. Multi-word shared timer: interrupt-disable snapshot

`current_time` stores elapsed time as two separate 32-bit fields (`sec` and `msec`). Reading both fields takes two CPU instructions, and a hardware timer interrupt can fire between them at a second rollover, producing a corrupted timestamp one second in the past. This caused an intermittent bug where the unlock beep would occasionally not play. The fix wraps both reads in a `__disable_irq()` / `__enable_irq()` pair — a window of fewer than 4 CPU cycles.

#### Unexpected benefit: EDF scheduling precision

When the Output Task is sleeping in `cv_wait`, it is completely removed from the ready queue. With no tasks to run, the scheduler enters a tight polling loop that manually checks the hardware timer every few hundred cycles. When the Logic Task's next deadline arrives, it is scheduled with sub-microsecond latency — compared to up to 10 ms of additional delay in the old design where the Output Task was always in the ready queue. This raised EDF timing accuracy from ~1 ms drift per second to zero measurable drift over 20,000 iterations.

### Scheduling Strategy

`fsm_task` is the only **real-time task**, registered with EDF at a 10 ms period. It self-renews by registering its next deadline using logical time accumulation (previous start + 10 ms) rather than reading the current clock — preventing context-switch jitter from accumulating into timing drift.

`io_task` is **non-real-time**, running on a best-effort basis whenever the Logic Task is idle. It has no hard deadline because its job (driving hardware outputs) is inherently variable in duration and event-driven by nature. When there is nothing to do, it sleeps entirely via `cv_wait`, consuming zero CPU.

## Testing

We used a **two-stage strategy**: every peripheral was verified in isolation with a dedicated standalone test program before being wired into the full FSM.

### Standalone Tests

Each test lives under `hardware_tests/<peripheral>/` and can be flashed independently. Pass criteria were confirmed via UART debug-console `PRINTF` output, the on-board LCD, or direct physical observation.

| Peripheral | What we verified | Pass criterion |
|-----------|-----------------|----------------|
| **Reed switch** (PTC9) | Either-edge interrupt + 20 ms software debounce | On-board green LED tracks magnet presence with no spurious edges during sustained contact |
| **Passive buzzer** (PTA12 / TPM1_CH0) | 2 kHz PWM sourced from OSCERCLK (8 MHz) | Audible tone only after `OSC0->CR \|= ERCLKEN_MASK` — silent before, which pinpointed the missing clock gate |
| **Servo** (PTA5 / TPM0_CH2) | 50 Hz PWM at `CnV` = 2000 / 3000 / 4000 ticks | Arm lands at 0° / 90° / 180°; external 5 V supply with shared ground is required (board LDO cannot handle 1 A start-up surge) |
| **MFRC522 RFID** (SPI1 + PTA13 IRQ) | Register R/W, REQA polling, anti-collision UID read | Write-readback of `ModWidthReg` returns `0x55` and `0xAA` unchanged; two test cards return distinct UIDs `85 2B 0F 02` and `45 4F C8 05`; `ComIrqReg` bit 0 (`TimerIRq`) reliably discriminates card-present from card-absent |
| **On-board LCD** (SLCD) | Digits 0–9, decimal point, colon, and extended A–Z alphabet | Six-phase cycle displays "3140", "3.14", "12:34", a 0000–9999 sweep, a 10 s countdown, and status strings "OPEn" / "SHUt" / "PASS" / "FAIL" correctly |
| **MMA8451Q IMU** (I2C0) | `WHO_AM_I`, 14-bit XYZ data path, shake detection | `WHO_AM_I = 0x1A`; Z ≈ 4212 ≈ 1.03 g at rest (within the ±5 % spec); manual shaking produces per-axis deltas > 1000 with no false triggers when static |

### Integration Testing

Once every peripheral passed in isolation, we verified the full system by physically walking through each FSM transition: scanning a valid card unlocks the servo, closing the door re-locks it, leaving the door open past the timeout triggers `ST_ALARM_TIMEOUT`, and shaking the locked enclosure triggers `ST_ALARM_VIBRATION`. We specifically confirmed the **exclusive-exit design** of the two alarm states — a card scan cannot silence `ST_ALARM_TIMEOUT`, and closing the door cannot silence `ST_ALARM_VIBRATION` — which was the security property that motivated splitting the original single `ST_ALARM` into two dedicated sub-states.

## Resources
- Cite the resources you used for this project. If this is based on another codebase, link it here. If you did not use any other code, please still include this section and state that you did everything from scratch. 

## Work Distribution
- Describe how you worked together, and who did what. If you encountered difficulties, then how did you deal with them?

## AI Usage
- Indicate if you used GenAI for help with this project (as a TA in compliance with the course restrictions of course), and how. 
