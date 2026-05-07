---
title: "Boo's Door (from Monsters INC)"
description: "Smart Lock System by Yi-Chia Wu (yw2839) and Jason Xu (jx393)"
---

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

<script type="module">
  // Auto-build sticky top nav from h2 headings
  const headings = document.querySelectorAll('.main-content h2');
  if (headings.length) {
    const nav = document.createElement('nav');
    nav.className = 'top-nav';
    const inner = document.createElement('div');
    inner.className = 'top-nav-inner';
    nav.appendChild(inner);

    const brand = document.createElement('a');
    brand.className = 'top-nav-brand';
    brand.href = '#';
    brand.textContent = "Boo's Door";
    inner.appendChild(brand);

    const items = [];
    headings.forEach((h) => {
      if (!h.id) {
        h.id = h.textContent.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '');
      }
      const link = document.createElement('a');
      link.href = `#${h.id}`;
      link.textContent = h.textContent;
      link.className = 'top-nav-item';
      inner.appendChild(link);
      items.push(link);
    });

    document.body.insertBefore(nav, document.body.firstChild);

    function setActive(id) {
      items.forEach((l) => l.classList.toggle('active', l.getAttribute('href') === `#${id}`));
    }

    // Click feedback — set active immediately without waiting for scrollspy
    inner.addEventListener('click', (e) => {
      const link = e.target.closest('.top-nav-item');
      if (link) setActive(link.getAttribute('href').slice(1));
    });

    // Scrollspy — passive only, never triggers scroll itself
    const observer = new IntersectionObserver((entries) => {
      const visible = entries.filter((e) => e.isIntersecting);
      if (visible.length === 0) return;
      const topMost = visible.reduce((a, b) =>
        a.boundingClientRect.top < b.boundingClientRect.top ? a : b
      );
      setActive(topMost.target.id);
    }, { rootMargin: '-10% 0px -75% 0px', threshold: 0 });

    headings.forEach((h) => observer.observe(h));
  }
</script>

# Smart Lock System

## Introduction

Our project is a Smart Lock System that unlocks for valid users and detects intruders who try to break in. Inspired by Boo's door in Monsters, Inc. — but from her parents' perspective — no monster shall ever walk through that door without our permission (of course, Sulley & Mike are welcome, but Randall is not). Built on the FRDM-KL46Z with an onboard IMU (for vibration detection) and LCD, plus an external RFID reader, servo motor, reed switch, WS2812 LEDs, and passive buzzer with a custom 3D-printed door.

**How it works:**

- When a user scans a valid RFID card, the door unlocks.
- When someone tries to open the door without scanning a valid ID first, the system detects unusual vibration and triggers an alarm until a valid ID disarms it.
- The door automatically re-locks after it is closed.
- If the door remains open too long, the alarm triggers until the door is closed.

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
- Separation of Concerns keeps bugs isolated — logic and hardware output in separate tasks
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

## Video

<div style="position:relative;padding-bottom:56.25%;height:0;overflow:hidden;max-width:100%;margin:1em 0;">
  <iframe style="position:absolute;top:0;left:0;width:100%;height:100%;"
    src="https://www.youtube.com/embed/ILUF562mM9k"
    title="Smart Lock System Demo"
    frameborder="0"
    allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share"
    allowfullscreen>
  </iframe>
</div>

## System Description

### Hardware

**Pin assignments:**

| Component | KL46Z Pin | Protocol / Function | Notes |
|-----------|-----------|---------------------|-------|
| **IMU (MMA8451Q)** — I²C | PTE24 / PTE25 | I2C0_SCL / SDA | Onboard; PCB hardwired |
| **IMU (MMA8451Q)** — interrupt | PTC5 | GPIO edge interrupt | `PORTC_PORTD_IRQHandler`; vibration threshold trigger |
| **LCD** | — | Onboard SLCD | Status display; PCB hardwired |
| **MFRC522** — SPI | PTD4 / PTD5 / PTD6 / PTD7 | SPI1 CS / SCK / MOSI / MISO | ⚠ VCC must be 3.3 V |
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

The system has 4 states. All state transitions are handled exclusively by `fsm_task` through a three-layer pipeline: a **detection layer** that reads sensor signals each tick, a **handler** that looks up the transition table, and **entry actions** that update the system state and reset timers.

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

This was a direct response to a security flaw in an earlier single-`ALARM` design: an intruder could trigger the vibration alarm and then briefly close/reopen the door to silence it without ever presenting a valid card. Splitting `ALARM` into two states with mutually exclusive exits closes that bypass — the dismissal credential matches the threat.

**EMI-aware alarm design.** Both alarm states run the buzzer at 5 Hz (100 ms ON / 100 ms OFF) rather than continuously. The OFF window lets the buzzer's switching noise dissipate so the RFID reader's SPI bus can operate cleanly — critical for `ALARM_VIBRATION` where a card tap must be readable to dismiss the alarm. In `ALARM_TIMEOUT`, the reed switch IRQ is corrupted by buzzer EMI, so the system falls back to directly polling the pin 3 consecutive times to confirm the door is closed.

### Concurrency Architecture

Two tasks run concurrently with separated responsibilities — a deliberate **Separation of Concerns** design:

- **`fsm_task`** owns all logic: it polls sensor flags, runs the FSM transition table, and writes `system_state`. It never touches hardware directly.
- **`io_task`** owns all hardware output: it drives LCD, WS2812, servo, and buzzer. It never reads sensors or makes FSM decisions.

This split means each task can be reasoned about and debugged independently.

Shared resources require concurrency protection. Three mechanisms are used, chosen by two factors:

1. **Who shares the resource** — ISR ↔ task, or task ↔ task? An ISR cannot block or wait, so we cannot use blocking lock inside ISR. The only method is to disable interrupt but must keep it as short as possible. The standard mechanism to protect task and task shared resources is using locks, in our system (single-core), blocking lock is the only way.
2. **Data width** — 1 byte or multi-word? On the Cortex-M0+, a single-byte store (`STRB`) is one instruction and hardware-atomic, requiring no further protection. A multi-word read cannot be done atomically in one instruction and needs an explicit snapshot.

#### 1. ISR → `fsm_task`: atomic flag

ISRs cannot call locks — if a lock is held by another task, the ISR would spin forever waiting, deadlocking the system. Instead, each ISR writes a single `uint8_t` flag and immediately exits. A single-byte store is one CPU instruction and is hardware-atomic on the ARM Cortex-M0+, so no lock is needed.

```c
void PORTA_IRQHandler(void) {
    if (PORTA->ISFR & (1U << 13)) {
        rfid_detected_flag = 1;        // single STRB — hardware atomic
        PORTA->ISFR = (1U << 13);
    }
}

void PORTC_PORTD_IRQHandler(void) {
    if (PORTC->ISFR & (1U << REED_PIN)) {
        door_event_flag = 1;           // single STRB — hardware atomic
        PORTC->ISFR = (1U << REED_PIN);
    }
    if (PORTC->ISFR & (1U << IMU_INT_PIN)) {
        vibration_flag = 1;            // single STRB — hardware atomic
        PORTC->ISFR = (1U << IMU_INT_PIN);
    }
}
```

`fsm_task` reads and clears each flag on its next 10 ms tick.

#### 2. `fsm_task` → `io_task`: blocking lock + condition variable

`system_state` is a multi-byte value shared between the two tasks. We use a **blocking lock** to protect it — unlike a spinlock, a task that cannot acquire a blocking lock sleeps and yields the CPU rather than spinning, which is required on a single-CPU preemptive system where spinning would deadlock.

Without a condition variable, `io_task` would have to repeatedly wake up, grab the lock, check whether state changed, and go back to sleep — wasting CPU when nothing has happened. With `cv_wait`, it sleeps until signaled. Two races are explicitly prevented:

```c
// fsm_task — signal under lock prevents lost wakeup
static void fsm_set_state(state_t new_state) {
    l_lock(&state_lock);
    system_state       = new_state;
    state_changed_flag = 1;
    cv_signal(&io_cv);     // called before unlock — atomic with flag write
    l_unlock(&state_lock);
}

// io_task — while loop prevents spurious wakeup
void io_task(void) {
    while (1) {
        l_lock(&state_lock);
        while (!state_changed_flag && !feedback_pending)
            cv_wait(&io_cv, &state_lock);  // atomically releases lock + sleeps

        state_t snapshot = system_state;   // snapshot under lock
        state_changed_flag = 0;
        l_unlock(&state_lock);

        // all hardware I/O happens outside the lock
        servo_set(...); lcd_display_string(...); ...
    }
}
```

The lock is held only for the snapshot copy — under 1 µs — while servo, LCD, WS2812, and buzzer all run outside the lock.

#### 3. PIT ISR → both tasks, multi-word: interrupt-disable snapshot

`current_time` has two 32-bit fields (`sec` and `msec`). Reading both takes two CPU instructions, and a hardware timer interrupt can fire between them at a second rollover, producing a timestamp one second in the past. This caused a real bug: the unlock beep intermittently did not play because the delay function thought 1000 ms had already elapsed on its first iteration.

```c
static inline realtime_t current_time_snapshot(void) {
    realtime_t t;
    __disable_irq();
    t.sec  = current_time.sec;    // LDR #1
    t.msec = current_time.msec;   // LDR #2  — no interrupt can fire between these
    __enable_irq();
    return t;
}
```

The IRQ-disable window is only 2 `LDR` instructions — under 4 CPU cycles at 48 MHz, far too short for the 1 ms PIT tick to be missed. This is fundamentally different from disabling interrupts around a long operation, which would cause timer ticks to be dropped.

### Scheduling Strategy

| Task | Queue | Why |
|------|-------|-----|
| **`fsm_task`** | RT (EDF) | Must enforce the 5 s door-open timeout and 20 ms reed debounce — hard deadlines |
| **`io_task`** | Non-RT, event-driven | LCD writes and servo motion are slow background output; no hard deadline |

`fsm_task` is the only **real-time task**, registered with EDF at a 10 ms period. It self-renews at the end of each tick using logical time accumulation rather than reading the current clock:

```c
// end of fsm_task body — self-renew with logical time
fsm_last_start.msec += FSM_PERIOD_MS;   // accumulate, don't read current_time
if (fsm_last_start.msec >= 1000) {
    fsm_last_start.sec++;
    fsm_last_start.msec -= 1000;
}
process_rt_create(fsm_task, STACK_SIZE, &fsm_last_start, &deadline_rel);
```

Adding 10 ms to the previous logical start prevents context-switch jitter from accumulating into timing drift. Measured over 20,000 iterations: zero deadline misses, zero clock drift.

`io_task` is **non-real-time** and event-driven. When idle it sleeps entirely in `cv_wait`, consuming zero CPU.

**Unexpected benefit: EDF scheduling precision.** When `io_task` is sleeping in `cv_wait`, it is completely removed from the ready queue. With both tasks absent, `process_select` enters a tight hardware-polling loop — interrupts disabled, checking the PIT1 timer flag every few hundred cycles:

```c
// process.c — scheduler idle path when both queues are empty
while (is_empty(&rt_ready_queue) && is_empty(&process_queue)) {
    if (is_empty(&unready_queue)) return NULL;

    if (PIT->CHANNEL[1].TFLG & 1) {
        PIT1_Service();   // clear flag, increment current_time
    }
    // immediately check if any RT task's arrival_time has been reached
    while (!is_empty(&unready_queue) &&
           compare_time(unready_queue.head->arrival_time, current_time) <= 0) {
        enqueue_rt_ready(dequeue(&unready_queue));
    }
}
```

As soon as `fsm_task`'s arrival time is reached, it is enqueued and scheduled with sub-microsecond latency. Without a condition variable, `io_task` would stay in the ready queue and be round-robined continuously, forcing the scheduler to wait up to a full 10 ms PIT tick before promoting `fsm_task`.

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

We integrated the system incrementally, one peripheral or subsystem at a time, and confirmed each step before moving to the next.

Every step's source snapshot is preserved in the repo at `smart_lock_integration/source/main_step*.c` (excluded from build via `.cproject` so the active firmware compiles cleanly). The active integrated firmware is `smart_lock_integration/source/main.c`.

| Step | What was added | Key challenge / pass criterion |
|------|---------------|-------------------------------|
| **1** | EDF scheduler + 2-task skeleton | `fsm_task` promoted on time each 10 ms tick; no deadline miss |
| **2a–c** | RFID auth flow wired into FSM | Valid card → `ST_UNLOCKED`; invalid card → DENIED feedback; distinct UIDs confirmed |
| **2d** | LCD integrated into `io_task` | `init_lcd()` on boot displays "SHUt"; `io_task` maps state → "SHUt" / "OPEn" / "FAIL" in real time |
| **2e-i** | Servo (PTA5) + buzzer (PTE20) integrated separately | Servo reaches 0°/90° reliably; buzzer EMI corrupts MFRC522 SPI → fixed with deferred re-init after buzz |
| **2e-ii** | Servo + buzzer + RFID coexisting | Phantom detects and AntiColl timeouts during buzzer ON eliminated |
| **2e-iii** | WS2812B LED strip (Lab 2 ASM ported to 48 MHz) | 2-LED daisy chain shows correct colors; ALARM 5 Hz flash works |
| **3a** | `fsm_task` work-time profiled → EDF period set to 10 ms | Bimodal work-time distribution measured; PIT LDVAL 1.6× offset corrected |
| **3b** | Reed switch (PTC9) door-close detection | `ST_UNLOCKED` → `ST_LOCKED` on door close; 20 ms debounce eliminates spurious edges |
| **3c** | `ST_ALARM_TIMEOUT` (door open > 5 s) | Alarm triggers reliably; buzzer EMI floods reed IRQ → polling fallback confirms door closed |
| **4** | `ST_ALARM_VIBRATION` (MMA8451Q hardware transient) | 5 Hz beep creates SPI window for card dismissal; grace period + lockout prevents false re-triggers |
| **5** | FSM refactored to detection / handler / entry-action layers | Behavior 100% equivalent; transition logic centralized in one table |
| **6** | Dummy tasks removed; busy-loop delays → wall-clock delays | Timing no longer depends on iteration-count calibration |
| **7** | `cv_wait` replaces polling in `io_task` | `io_task` consumes 0% CPU while idle; `fsm_task` scheduled with sub-µs latency via TFLG1 polling loop |

## Key Challenges

### 1. Replacing Round-Robin with Event-Driven IO

With only two tasks, Round-Robin was wasteful — the IO task would be context-switched in and out even when idle. We switched to a condition-variable model: the FSM task signals the IO task after each state change, the IO task drives the hardware and goes back to sleep. This eliminates unnecessary scheduling overhead entirely.

### 2. Buzzer EMI Locking Up the RFID Reader

Motor + RFID worked. Buzzer + motor worked. All three together: the system froze after the first swipe and never recovered. After ruling out pin conflicts, we identified buzzer EMI as the culprit — it silently corrupts the RFID SPI bus. Fix: after every buzz, a flag is set and the RFID module performs a full soft reset on the next FSM tick, once the EMI has dissipated.

### 3. Hardware Offloading Replaced a Complex FFT Pipeline

We originally planned a multi-stage software pipeline — ISR → relay buffer → temporary buffer → FFT compute task — to detect abnormal vibration. During implementation we found the onboard IMU has built-in Transient Detection: it monitors acceleration internally and fires an interrupt when a threshold is exceeded. This eliminated the entire pipeline: 0% CPU overhead, 0 KB RAM, one flag. The lesson: always check what the hardware can already do before building a software solution.

### 4. Phantom Re-Lock After Unlock

After unlocking, the unlock beep's EMI spikes the reed switch pin for a few microseconds, triggering a fake "door closed" event and immediately re-locking the system. Standard debounce cannot help — both real and fake close events look identical 20 ms later.

Fix: a guard flag encoding a simple physical invariant — a door cannot close without first having opened. We reject any close event unless the pin has been observed HIGH at least once since unlock. EMI spikes last only microseconds and are essentially never caught by the 10 ms sampling tick; a real door opening lasts hundreds of milliseconds and is sampled dozens of times. The guard flag exploits this timing difference to cleanly separate the two cases.

## Resources

The FSM, concurrency architecture, and hardware integration were written entirely from scratch with no external codebase.

We referenced the following official resources:

- **NXP MCUXpresso SDK** — driver examples for peripheral configuration: `slcd` (onboard LCD), `spi_polling_b2b_transfer_master` (MFRC522 RFID), `i2c_read_accel_value_transfer` (MMA8451Q IMU)
- **ECE 3140 Course Materials** — real-time EDF scheduler (`process.c`), blocking locks (`lock_blocking.c`), and WS2812 bit-bang assembly (`ws2812_lowlevel.s`) adapted from Labs 2–5

## Work Distribution
Yi-Chia Wu (yw2839) took the lead on implementing the finite state machine (FSM) logic, concurrency architecture, and hardware assembly, including sensor integration and debugging. Jason Xu (jx393) focused on website design and polish, video production, and creating diagrams for the documentation. We met in person regularly to test hardware, record the project video, and discuss the overall presentation.

## AI Usage
We used AI to assist with generating Mermaid diagrams, polishing the GitHub Pages website layout and styling, and checking the logical correctness of our FSM pseudocode before implementation. All AI-generated suggestions were reviewed, tested, and integrated only after verification by team members.
