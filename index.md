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

# A very catchy title

## Introduction

Our project is a Smart Lock System that detects intruders who try to break in. Built on the FRDM-KL46Z with an onboard IMU and LCD, plus an external RFID reader, servo motor, reed switch, LED strip, and buzzer with a custom 3D-printed door.

**How it works:**

- When a user scans a valid student ID, the door unlocks.
- When someone tries to open the door without scanning a valid ID first, the system detects unusual vibration via FFT-based analysis and triggers an alarm until a valid ID disarms the system.
- The door also automatically locks after it is closed, and triggers the alarm if the door remains open for too long.

### Key Concepts Applied

We utilize many key concepts of system design taught in class. Our system:

- Implements **real-time scheduling (EDF)**
- Uses **SPI and I2C** communication protocols
- Applies **separation of concerns** to handle ISR-Task and Task-Task shared memory
- Solves **Producer-Consumer synchronization** under severely mismatched rates
- Uses a **Finite State Machine** for system logic

### What We Learned

While building the project, we learned that:

- Calling `P()`, `wait`, or `lock` inside an ISR causes deadlock.
- The `__disable_irq()` window must be kept minimal.
- Holding a lock through heavy work (FFT, I/O) blocks everyone else — the solution is to copy a snapshot, release the lock, then do the slow part in private.
- System design must be as precise as possible from the beginning to prevent concurrency bugs.

## System Overview

The system runs three interrupt handlers (ISRs) that quickly capture hardware events, and four concurrent tasks that process the data and drive the outputs.

**Interrupt Handlers (ISRs):**

| ISR | Trigger | Action |
|-----|---------|--------|
| **PIT ISR** | 100 Hz timer | Samples the IMU and enqueues into `sample_queue` |
| **SPI ISR** | RFID card detected | Reads the card UID and enqueues into `uid_queue` |
| **GPIO ISR** | Reed switch edge | Sets `door_closed_flag` |

**Tasks:**

| Task | Role |
|------|------|
| **Task 1 — Buffer Update** | Collects new samples into the shared history buffer |
| **Task 2 — FFT Analysis** | Detects abnormal vibration via frequency analysis |
| **Task 3 — State Machine** | Validates RFID, tracks door closure and timeouts |
| **Task 4 — Output Driver** | Updates the LCD, LED strip, servo motor, and buzzer |

The diagram below shows how data flows from the hardware sensors, through the interrupt handlers and tasks, to the output peripherals.

```mermaid
flowchart TD
    %% Inputs
    IMU["IMU Sensor"]
    RFID["RFID Reader"]
    REED["Reed Switch"]

    %% ISRs
    PIT["PIT ISR"]
    SPI["SPI ISR"]
    GPIO["GPIO ISR"]

    %% Queues / flags
    SQ["sample_queue"]
    UQ["uid_queue"]
    FLAG["door_closed_flag"]

    %% Tasks
    T1["Task 1<br/>Buffer Update<br/><i>collects new samples<br/>into the history buffer</i>"]
    T2["Task 2<br/>FFT Analysis<br/><i>detects abnormal vibration<br/>via frequency analysis</i>"]
    T3["Task 3<br/>State Machine<br/><i>validates RFID, tracks door<br/>closure and timeouts</i>"]
    T4["Task 4<br/>Output Driver<br/><i>updates LCD, LED,<br/>servo and buzzer</i>"]

    %% Shared
    HB["history_buffer"]
    SS["system_state"]

    %% Outputs
    LCD["LCD"]
    SERVO["Servo Motor"]
    LED["LED Strip"]
    BUZ["Buzzer"]

    IMU --> PIT
    RFID --> SPI
    REED --> GPIO

    PIT --> SQ
    SPI --> UQ
    GPIO --> FLAG

    SQ --> T1
    UQ --> T3
    FLAG --> T3

    T1 --> HB
    HB --> T2

    T2 --> SS
    T3 --> SS
    SS --> T4

    T4 --> LCD
    T4 --> SERVO
    T4 --> LED
    T4 --> BUZ

    classDef hw     fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px
    classDef isr    fill:#ffd6d6,stroke:#c62828,stroke-width:2px
    classDef queue  fill:#fff4cc,stroke:#b8860b,stroke-width:2px
    classDef task   fill:#d6e8ff,stroke:#1565c0,stroke-width:2px
    classDef shared fill:#ecd9ff,stroke:#6a1b9a,stroke-width:2px
    classDef io     fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px

    class IMU,RFID,REED hw
    class PIT,SPI,GPIO isr
    class SQ,UQ,FLAG queue
    class T1,T2,T3,T4 task
    class HB,SS shared
    class LCD,SERVO,LED,BUZ io
```

**Legend:**

- 🟩 **Sensors / Outputs** — physical inputs (IMU, RFID, reed switch) and outputs (LCD, servo, LED, buzzer)
- 🟥 **ISRs** — tiny interrupt handlers that quickly buffer incoming data
- 🟨 **Queues / flags** — handoff points between interrupts and tasks
- 🟦 **Tasks** — four concurrent workers, each responsible for one job
- 🟪 **Shared resources** — the history buffer and the global system state

*(Video: coming soon)*

## System Description

Before diving into the details, here is how the system's shared-memory interactions map to the two classic concurrency problems covered in class:

| Textbook Pattern | Where it appears in the system | How we solved it |
|------------------|-------------------------------|------------------|
| **Producer-Consumer** | ISR → Task via `sample_queue` / `uid_queue` (Layer 1); Task 1 → Task 2 via `history_buffer` (Layer 2a) | Single semaphore + drop-on-full at Layer 1; Blocking Lock + Snapshot at Layer 2a |
| **Readers-Writers** | Task 2 and Task 3 (Writers) ↔ Task 4 (Reader) over `system_state` (Layer 2b) | Blocking Lock + Condition Variable |

*(Hardware schematic: coming soon)*

### Finite State Machine

The system is governed by a 4-state finite state machine with a **dual-writer** design: Task 2 (FFT) writes `ST_ALARM_VIBRATION` directly when abnormal vibration is detected, while Task 3 (FSM / Logic) handles every other transition. Both writers acquire `state_lock` before updating `system_state` and then `signal()` Task 4 to drive the hardware.

```mermaid
stateDiagram-v2
    [*] --> ST_LOCKED
    ST_LOCKED --> ST_UNLOCKED : EV_RFID_VALID (Task 3)
    ST_LOCKED --> ST_ALARM_VIBRATION : EV_VIBRATION (Task 2)
    ST_UNLOCKED --> ST_LOCKED : EV_DOOR_CLOSED (Task 3)
    ST_UNLOCKED --> ST_ALARM_TIMEOUT : EV_TIMEOUT (Task 3)
    ST_ALARM_VIBRATION --> ST_UNLOCKED : EV_RFID_VALID (Task 3)
    ST_ALARM_TIMEOUT --> ST_LOCKED : EV_DOOR_CLOSED (Task 3)
```

**Key design decision — mutually exclusive alarm exits.** The two alarm sub-states have completely non-overlapping exit paths:

- `ST_ALARM_VIBRATION` is cleared **only** by a valid card scan. `EV_DOOR_CLOSED` is ignored — otherwise an intruder could silence the alarm simply by opening and re-closing the door.
- `ST_ALARM_TIMEOUT` is cleared **only** by physically closing the door. A card scan is ignored — the user must actually fix the problem they caused.

This dedicated-exit design was the direct result of identifying a security flaw in an earlier single-`ST_ALARM` version.

### Concurrency Architecture

The system shares memory across three interrupt handlers and four concurrent tasks. Rather than applying one coarse protection scheme everywhere, we match each sharing pattern with the lightest mechanism that still guarantees correctness.

**The ISR Golden Rule.** An ISR can never call `P()`, `wait()`, or `lock()` — if it blocks, the scheduler cannot preempt it, and the system deadlocks instantly. ISRs only ever enqueue data and call `V()`.

**Layer 1 — ISR ↔ Task (small queues):** `__disable_irq()` + Semaphore.
The interrupt handler pushes one sample into a small ring buffer and signals a semaphore. The consuming task briefly disables interrupts **only while copying the queue into a private `temp` array** — a window of a few CPU cycles. Because interrupts are globally disabled here, this also implements the **Non-Preemptive Protocol (NPP)**, which eliminates Priority Inversion at its root.

**Layer 2a — Task ↔ Task (large buffer):** Blocking Lock + Snapshot.
Task 2 must read the entire `history_buffer` (thousands of samples) to run an FFT. Holding the lock across the whole computation would starve Task 1, so instead Task 2 takes a snapshot under the lock and releases immediately:

```c
l_lock(&buffer_lock);
memcpy(fft_in, history_buffer, sizeof(history_buffer));
l_unlock(&buffer_lock);   // released in microseconds
compute_fft(fft_in);      // heavy work happens outside the lock
```

**Layer 2b — Task ↔ Task (shared state):** Blocking Lock + Condition Variable.
Task 4 (the Reader) only needs to run when `system_state` actually changes. Instead of polling, it calls `wait()` on a condition variable, atomically releasing the lock and going to sleep. Task 2 and Task 3 (the Writers) call `signal()` after updating the state. This gives **zero-spinning** — Task 4 consumes no CPU until something actually happens.

### Scheduling Strategy

Our system maps cleanly onto the **mixed-scheduling** architecture supported by our Lab 5 EDF scheduler: real-time tasks live in the RT queue and are strictly protected by EDF, while non-real-time tasks live in the general queue and run on a best-effort basis whenever the CPU is idle.

**Real-Time Task (RT queue, EDF-scheduled):**

| Task | Why RT |
|------|--------|
| **Task 3 — FSM / Logic** | The **only RT task** in the system. It must enforce the 10-second unlock timeout and the 50ms reed-switch debounce, both of which are hard deadlines. EDF wakes it periodically; the function has no `while(1)` and uses `try_P()` to check events before returning immediately. |

**Non-Real-Time Tasks (general queue, event-driven blocking):**

| Task | Why NRT |
|------|---------|
| **Task 1 — Buffer Update** | Moves data out of the ISR, but the `sample_queue` ring buffer already absorbs bursts, so no hard deadline is needed. Uses `while(1)` + blocking `P(s_imu)` and sleeps in the Wait Queue between samples. |
| **Task 2 — FFT** | Batch computation over thousands of samples — takes several milliseconds and has no millisecond-level deadline. Same `while(1)` + blocking `P(s_imu)` event-driven pattern as Task 1. |
| **Task 4 — Output Driver** | LCD writes and servo motions are inherently slow, so these are classic background operations. Sleeps on a condition variable `wait()` until a state-change `signal()` arrives. |

**How the two queues interact.** When Task 3's period arrives, the EDF scheduler preempts whichever NRT task is currently holding the CPU — typically Task 2 in the middle of an FFT or Task 4 mid-LCD-write — and guarantees that the alarm logic and state machine react on time. The NRT tasks then resume once the RT queue is empty.

This split is deliberate: giving every task a hard deadline would force every context switch through EDF's priority logic for no benefit, while letting Task 3 run best-effort would risk missing the timeout alarm under heavy FFT load. Only the task that *needs* real-time guarantees gets them.

*(Producer-Consumer solution and Reed Switch handling: coming soon)*

## Testing 
- Describe your testing procedure and how you determined that the system works correctly. Some projects may not have traditional test cases (e.g. tested the system by human interaction with it), but all projects must be tested. 

## Resources
- Cite the resources you used for this project. If this is based on another codebase, link it here. If you did not use any other code, please still include this section and state that you did everything from scratch. 

## Work Distribution
- Describe how you worked together, and who did what. If you encountered difficulties, then how did you deal with them?

## AI Usage
- Indicate if you used GenAI for help with this project (as a TA in compliance with the course restrictions of course), and how. 
