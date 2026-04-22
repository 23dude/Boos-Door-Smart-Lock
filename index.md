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

The block diagram below shows how the system's hardware sensors, ISRs, tasks, shared resources, and output peripherals interact. Each edge is labeled with its protection mechanism where applicable.

```mermaid
flowchart TD
    %% Hardware sensors (inputs)
    IMU["IMU Sensor<br/>(MMA8451Q)"]
    RFID["RFID Reader"]
    REED["Reed Switch"]

    %% ISRs
    PIT["PIT ISR<br/>(100Hz)"]
    SPI["SPI ISR<br/>(RFID edge)"]
    GPIO["GPIO ISR<br/>(Reed edge)"]

    %% Queues / flags (ISR-Task shared)
    SQ["sample_queue<br/>(Ring Buffer)"]
    UQ["uid_queue"]
    FLAG["door_closed_flag"]

    %% Tasks
    T1["Task 1: Buffer Update<br/>while(1) + P(s_imu)<br/>private temp[]"]
    T2["Task 2: FFT<br/>while(1) + P(s_imu)<br/>private fft_in[]"]
    T3["Task 3: FSM / Logic<br/>EDF periodic + try_P()<br/>private temp_uid"]
    T4["Task 4: Peripheral I/O<br/>Condition Variable wait()<br/>private local_state"]

    %% Shared resources (Task-Task shared)
    HB["history_buffer<br/>(shared buffer)"]
    SS["system_state<br/>(shared state)"]

    %% Output peripherals
    LCD["LCD"]
    SERVO["Servo Motor"]
    LED["LED Strip"]
    BUZ["Buzzer"]

    %% Hardware -> ISR
    IMU --> PIT
    RFID --> SPI
    REED --> GPIO

    %% ISR -> queue/flag (V signals semaphore)
    PIT -->|V s_imu| SQ
    SPI -->|V s_rfid| UQ
    GPIO --> FLAG

    %% Layer 1: ISR-Task shared, protected by __disable_irq()
    SQ -.->|disable_irq| T1
    UQ -.->|disable_irq| T3
    FLAG -.-> T3

    %% Layer 2a: Task-Task shared, Blocking Lock + Snapshot
    T1 -.->|Blocking Lock| HB
    HB -.->|Lock + Snapshot| T2

    %% Layer 2b: Task-Task shared, Blocking Lock + Condition Variable
    T2 -.->|Lock + signal| SS
    T3 -.->|Lock + signal| SS
    SS -.->|Lock + wait/signal CV| T4

    %% Task 4 -> hardware outputs
    T4 --> LCD
    T4 --> SERVO
    T4 --> LED
    T4 --> BUZ

    classDef hw fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px
    classDef isr fill:#ffd6d6,stroke:#c62828,stroke-width:2px
    classDef queue fill:#fff4cc,stroke:#b8860b
    classDef task fill:#d6e8ff,stroke:#1565c0,stroke-width:2px
    classDef shared fill:#ecd9ff,stroke:#6a1b9a
    classDef io fill:#d9f2d9,stroke:#2e7d32

    class IMU,RFID,REED hw
    class PIT,SPI,GPIO isr
    class SQ,UQ,FLAG queue
    class T1,T2,T3,T4 task
    class HB,SS shared
    class LCD,SERVO,LED,BUZ io
```

**Legend:**

- 🟢 **Hardware sensors / outputs** — physical components
- 🔴 **ISRs** — interrupt handlers (extremely short, non-blocking)
- 🟡 **Queues / flags** — ISR-Task shared resources
- 🔵 **Tasks** — scheduler-managed threads, with their scheduling mode and private buffers
- 🟣 **Shared buffers / state** — Task-Task shared resources

**Edge style:**

- **Solid arrow** (`→`): hardware signal or ISR wake-up (`V()` on a semaphore)
- **Dashed arrow** (`-.->`): data flow protected by the labeled concurrency mechanism

**Three-layer protection:**

- **Layer 1** (ISR ↔ Task): `__disable_irq()` — protects the tiny `sample_queue` / `uid_queue` reads; the interrupt-disabled window is kept to just a few CPU cycles.
- **Layer 2a** (Task ↔ Task, buffer): Blocking Lock + Snapshot — Task 2 copies `history_buffer` under the lock, releases immediately, and computes FFT privately.
- **Layer 2b** (Task ↔ Task, state): Blocking Lock + Condition Variable — Task 2 and Task 3 act as Writers, Task 4 is the sole Reader; `wait()` / `signal()` give zero-spinning.

*(Video: coming soon)*

## System Description 
- Explain how your system/software works. This should be at an appropriate level of detail to allow us to evaluate design decisions. Feel free to include code snippets where appropriate. Projects with additional hardware must include a schematic.
- Please upload a draft of this text/schematic by the project check-in date (Apr 21st) 

## Testing 
- Describe your testing procedure and how you determined that the system works correctly. Some projects may not have traditional test cases (e.g. tested the system by human interaction with it), but all projects must be tested. 

## Resources
- Cite the resources you used for this project. If this is based on another codebase, link it here. If you did not use any other code, please still include this section and state that you did everything from scratch. 

## Work Distribution
- Describe how you worked together, and who did what. If you encountered difficulties, then how did you deal with them?

## AI Usage
- Indicate if you used GenAI for help with this project (as a TA in compliance with the course restrictions of course), and how. 
