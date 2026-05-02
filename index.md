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

The system has three layers: sensors trigger **interrupt handlers** that instantly capture events, a **Logic Task** that decides what the lock should do, and an **Output Task** that drives the physical hardware.

**Interrupt Handlers** fire the moment a hardware event occurs and immediately hand off a signal to the Logic Task — they do nothing else, keeping response time under 1 µs.

| Interrupt | Triggered by | Passes to Logic Task |
|-----------|-------------|----------------------|
| RFID interrupt | Card tapped on reader | "A card was detected" |
| Door interrupt | Reed switch edge | "Door state changed" |
| Vibration interrupt | IMU motion threshold crossed | "Vibration detected" |

**Tasks** run concurrently on the microcontroller:

| Task | Role |
|------|------|
| **Logic Task** | Runs every 10 ms; reads the signals from interrupts; runs the state machine to decide the lock state |
| **Output Task** | Sleeps until the Logic Task signals a state change; then updates LCD, LEDs, servo, and buzzer |

```mermaid
flowchart LR
    subgraph SENSORS["Sensors"]
        direction TB
        S1["RFID Reader"]
        S2["Reed Switch"]
        S3["IMU (Vibration)"]
    end

    subgraph ISRS["Interrupt Handlers\n(fire instantly on event)"]
        direction TB
        I1["RFID Interrupt"]
        I2["Door Interrupt"]
        I3["Vibration Interrupt"]
    end

    LOGIC["Logic Task\n(every 10 ms)\nruns state machine"]
    STATE(["Lock State\nLOCKED / UNLOCKED\n/ ALARM"])
    OUTPUT["Output Task\n(wakes on change)\ndrives hardware"]

    subgraph OUTPUTS["Outputs"]
        direction TB
        O1["LCD"]
        O2["LEDs"]
        O3["Servo"]
        O4["Buzzer"]
    end

    S1 --> I1
    S2 --> I2
    S3 --> I3

    I1 -->|signal| LOGIC
    I2 -->|signal| LOGIC
    I3 -->|signal| LOGIC

    LOGIC -->|updates| STATE
    STATE -->|wakes| OUTPUT
    OUTPUT --> OUTPUTS

    classDef sensor  fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px
    classDef isr     fill:#ffd6d6,stroke:#c62828,stroke-width:2px
    classDef task    fill:#d6e8ff,stroke:#1565c0,stroke-width:2px
    classDef state   fill:#ecd9ff,stroke:#6a1b9a,stroke-width:2px
    classDef out     fill:#d9f2d9,stroke:#2e7d32,stroke-width:2px

    class S1,S2,S3 sensor
    class I1,I2,I3 isr
    class LOGIC,OUTPUT task
    class STATE state
    class O1,O2,O3,O4 out
```

**Legend:**
- 🟩 **Sensors / Outputs** — physical hardware
- 🟥 **Interrupt Handlers** — instant event capture; hand off a signal and exit
- 🟦 **Tasks** — concurrent workers; Logic Task owns all decisions, Output Task owns all hardware
- 🟪 **Lock State** — the shared decision that connects the two tasks

*(Video: coming soon)*

## System Description

### Hardware

**Pin assignments:**

| Component | KL46Z Pin | Protocol / Function | Notes |
|-----------|-----------|---------------------|-------|
| IMU (MMA8451Q) | — | I²C (onboard) | Vibration FFT source |
| LCD | — | onboard | Status display |
| **MFRC522 MOSI** | PTD6 | SPI1_MOSI | ⚠ VCC must be 3.3 V — 5 V destroys the module |
| **MFRC522 MISO** | PTD7 | SPI1_MISO | |
| **MFRC522 SCK** | PTD5 | SPI1_SCK | |
| **MFRC522 CS / SS** | PTD4 | GPIO (active-low) | |
| **MFRC522 IRQ** | PTA13 | GPIO edge interrupt | `PORTA_IRQHandler` (its own vector) |
| **MFRC522 RST** | Tied to 3.3 V | — | Permanently high; saves a GPIO |
| **Reed Switch** | PTC9 | GPIO edge interrupt | `PORTC_PORTD_IRQHandler`; software pull-up |
| **Servo (PWM)** | PTA5 | `TPM0_CH2` | 50 Hz PWM |
| **Buzzer (PWM base)** | PTA12 | `TPM1_CH0` | 2 kHz tone; PTA12 drives the buzzer through an S8050 NPN low-side switch (1 kΩ base resistor) |
| **LED Strip (WS2812B)** | PTE3 | GPIO | Lab 2 expansion board (LED1 & LED2) — plug-and-play |

**Pin allocation constraints.** SPI1 can only land on PTD4–PTD7. Servo and buzzer need *separate* TPM modules (channels of one TPM share a single `MOD` register and therefore a single frequency), so they take TPM0 and TPM1 respectively. RFID IRQ (PTA13) and reed switch (PTC9) are placed on Ports A and C so the hardware dispatches them to two independent interrupt vectors with no shared `ISFR` check. The LED strip goes on Port E precisely because Port E has no pin-interrupt support — freeing the scarcer A/C/D pins for sensors that need them.

**Power domains:**

- 🟢 **Board-powered:** RFID reader, reed switch, buzzer (switched by the NPN), LED strip (via expansion board), and the onboard IMU/LCD — all drawn from the KL46Z's 3.3 V or on-board 5 V pins.
- 🔴 **External 5 V (servo only):** The servo's stall current exceeds what the board regulator can supply, so it runs from its own supply. The external GND must tie back to board GND (e.g. J3 pin 14) or the PWM reference drifts and the signal fails.

#### Circuit Diagram

![Circuit Diagram](finalcircuitdiagram.png)

### Finite State Machine

The system has 4 states. The two writers identified above split the work by **scope**: Task 2 writes only `ST_ALARM_VIBRATION` — the vibration alarm goes directly from FFT detection to the state machine without routing through Task 3. Task 3 handles every other transition (RFID authentication, door closure, timeout).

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

Before diving into the details, here is how the system's shared-memory interactions map to the two classic concurrency problems covered in class:

| Textbook Pattern | Where it appears in the system | How we solved it |
|------------------|-------------------------------|------------------|
| **Producer-Consumer** | ISR → Task handoff via `sample_queue` (PIT → Task 1) and `rfid_event` / `door_closed_flag` (GPIO ISRs → Task 3); Task 1 → Task 2 handoff via `history_buffer` | Single semaphore + drop-on-full for PIT → Task 1; flag-only for GPIO ISRs; Blocking Lock + Snapshot for Task → Task |
| **Readers-Writers** | Task 2 and Task 3 (Writers) ↔ Task 4 (Reader) over `system_state` | Blocking Lock + Condition Variable |

#### How do ISRs safely hand off data to tasks?

- An ISR can never call `P()` or `lock()` — if the queue is full and the ISR blocks waiting for a consumer, the consumer can never be scheduled to free space, causing an immediate deadlock. So the ISR simply **discards** new samples when the queue is full instead of waiting.
- The consuming task briefly calls `__disable_irq()` only while copying the queue into a private `temp` array — a window of a few CPU cycles. This implements the **Non-Preemptive Protocol (NPP)**, which eliminates Priority Inversion at the ISR-Task boundary for free.
- The semaphore `s_imu` (or `s_rfid`) keeps only the "prevent empty read" role from the standard Producer-Consumer model; the "prevent overflow" semaphore is dropped entirely so the ISR never blocks.

#### How do two tasks share a large buffer without blocking each other?

- Letting the ISR protect `history_buffer` directly with `__disable_irq()` would disable all interrupts for the full FFT copy — potentially milliseconds — and cause the system to miss RFID swipes and reed-switch events. Instead, Task 1 acts as a **relay task** whose private `temp` array **physically separates the two protection mechanisms**. This is the concrete embodiment of **Separation of Concerns**: the ISR-Task protection (short `__disable_irq()` window) and the Task-Task protection (blocking lock) are adjacent but never overlap.

  ```c
  // Task 1 — Buffer Update (the relay task)
  void buffer_update_task(void) {
      while (1) {
          P(s_imu);                      // sleep until PIT ISR signals

          __disable_irq();               // --- ISR-Task protection ---
          dequeue(&sample_queue, temp);  // brief copy, few CPU cycles
          __enable_irq();                // -----------------------------

          l_lock(&buffer_lock);          // --- Task-Task protection ---
          append(history_buffer, temp);
          l_unlock(&buffer_lock);        // -----------------------------
      }
  }
  ```

- Task 2 then acquires the lock only long enough to `memcpy` a **snapshot** of `history_buffer` into its private `fft_in`, then releases immediately:

  ```c
  // Task 2 — FFT (the consumer)
  l_lock(&buffer_lock);
  memcpy(fft_in, history_buffer, sizeof(history_buffer));
  l_unlock(&buffer_lock);   // released in microseconds
  compute_fft(fft_in);      // heavy work happens outside the lock
  ```

- Using a **blocking** lock (not a spinlock) means whichever task loses the race sleeps in the block queue instead of burning CPU — achieving zero spinning during contention.

#### How does the Reader avoid polling for state changes?

- Without a condition variable, Task 4 would have to repeatedly wake, acquire the lock, check whether `system_state` changed, and release it — an implicit form of spinning that wastes CPU even when nothing has happened.
- By calling `wait()` on a condition variable, Task 4 atomically releases the lock and enters the block queue, consuming zero CPU until a Writer (Task 2 or Task 3) calls `signal()`.
- After being signaled, Task 4 copies `system_state` into a local snapshot and releases the lock before driving the LCD, servo, and buzzer — keeping the critical section to a single copy while the slow hardware I/O runs outside.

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
