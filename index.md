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
- 🟨 **ISR-Task shared** (queues / flags) — handoff buffers between interrupt handlers and tasks
- 🟦 **Tasks** — four concurrent workers, each responsible for one job
- 🟪 **Task-Task shared** (buffers / state) — the history buffer and the global system state

*(Video: coming soon)*

## System Description

Before diving into the details, here is how the system's shared-memory interactions map to the two classic concurrency problems covered in class:

| Textbook Pattern | Where it appears in the system | How we solved it |
|------------------|-------------------------------|------------------|
| **Producer-Consumer** | ISR → Task handoff via `sample_queue` / `uid_queue`; Task 1 → Task 2 handoff via `history_buffer` | Single semaphore + drop-on-full for ISR → Task; Blocking Lock + Snapshot for Task → Task |
| **Readers-Writers** | Task 2 and Task 3 (Writers) ↔ Task 4 (Reader) over `system_state` | Blocking Lock + Condition Variable |

### Hardware

The FRDM-KL46Z is the controller. Peripherals are split into two power domains: low-current components are powered directly from the board (3.3 V rail or the onboard 5 V pin), while high-current components (servo, buzzer) are driven from a separate external 5 V supply with a common ground.

**Pin assignments:**

| Component | KL46Z Pin | Protocol / Function | Notes |
|-----------|-----------|---------------------|-------|
| IMU (MMA8451Q) | — | I²C (onboard) | Accelerometer used for vibration FFT |
| LCD | — | onboard | Status display |
| **RFID MOSI** | PTD6 | SPI1 MOSI | |
| **RFID MISO** | PTD7 | SPI1 MISO | |
| **RFID SCK** | PTD5 | SPI1 SCK | Shares the onboard green LED — it blinks during card scans, which is expected |
| **RFID CS / SS** | PTD4 | GPIO | |
| **RFID IRQ** | PTA13 | GPIO edge interrupt | Port A edge-trigger capable |
| **Reed Switch** | PTC9 | GPIO edge interrupt | Port C edge-trigger; needs software pull-up |
| **Servo (PWM)** | PTA5 | `TPM0_CH2` | 50 Hz PWM |
| **Buzzer (PWM gate)** | PTA12 | `TPM1_CH0` | 2 kHz alarm tone, driven through a MOSFET |
| **LED Strip (WS2812B data)** | PTE3 | GPIO | Reuses Lab 2 expansion board's WS2812B (LED1 & LED2) — only 2 LEDs, so 5 V can be drawn safely from the board; expansion board has a built-in level shifter, so it's plug-and-play |

**Power domains:**

- 🟢 **Board-powered (3.3 V / onboard 5 V):** RFID reader, Reed switch, LED strip, and the onboard IMU/LCD.
- 🔴 **External 5 V (separate supply):** Servo motor and buzzer driver. These must **not** draw from the board — doing so can brown out the KL46Z and reset the MCU.

**Critical wiring constraint — common ground.**
Every externally-powered component's GND must be tied back to the board's GND (e.g. J3 pin 14). Without a shared ground reference, the PWM signals from `PTA5` / `PTA12` to the servo and buzzer will fail silently.

<div style="background:#0b0d12;border:1px solid #1e2330;border-radius:8px;padding:20px;overflow-x:auto;margin:16px 0;">
<svg width="1060" height="900" viewBox="0 0 1060 900" font-family="'JetBrains Mono','Courier New',monospace">
<defs>
  <marker id="a" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#475569"/>
  </marker>
  <marker id="spi" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#38bdf8"/>
  </marker>
  <marker id="irq" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#fbbf24"/>
  </marker>
  <marker id="reed" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#34d399"/>
  </marker>
  <marker id="led" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#fbbf24"/>
  </marker>
  <marker id="srv" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#f97316"/>
  </marker>
  <marker id="buz" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#ec4899"/>
  </marker>
  <marker id="i2c" markerWidth="7" markerHeight="7" refX="3.5" refY="3.5" orient="auto">
    <path d="M0,0 L7,3.5 L0,7 Z" fill="#a78bfa"/>
  </marker>
  <symbol id="gnd" viewBox="0 0 24 18">
    <line x1="12" y1="0" x2="12" y2="8" stroke="#64748b" stroke-width="1.5"/>
    <line x1="2"  y1="8" x2="22" y2="8" stroke="#64748b" stroke-width="1.5"/>
    <line x1="6"  y1="12" x2="18" y2="12" stroke="#64748b" stroke-width="1.5"/>
    <line x1="9"  y1="16" x2="15" y2="16" stroke="#64748b" stroke-width="1.5"/>
  </symbol>
</defs>

<rect x="420" y="60" width="240" height="780" rx="8" fill="#0f172a" stroke="#3b82f6" stroke-width="2"/>
<text x="540" y="86" text-anchor="middle" font-size="13" fill="#60a5fa" font-weight="700">MKL46Z256VLL4</text>
<text x="540" y="101" text-anchor="middle" font-size="8" fill="#334155">ARM Cortex-M0+  ·  48 MHz</text>

<text x="435" y="164" font-size="8" fill="#7dd3fc">PTD6  MOSI</text>
<text x="435" y="224" font-size="8" fill="#7dd3fc">PTD7  MISO</text>
<text x="435" y="284" font-size="8" fill="#7dd3fc">PTD5  SCK</text>
<text x="435" y="344" font-size="8" fill="#7dd3fc">PTD4  CS</text>
<text x="435" y="404" font-size="8" fill="#fbbf24">PTA13 IRQ</text>
<text x="435" y="464" font-size="8" fill="#34d399">PTC9  REED</text>
<text x="435" y="524" font-size="8" fill="#fde68a">PTE3  LED</text>
<text x="435" y="584" font-size="8" fill="#fdba74">PTA5  SERVO</text>
<text x="435" y="644" font-size="8" fill="#f9a8d4">PTA12 BUZZ</text>

<circle cx="420" cy="160" r="3.5" fill="#3b82f6"/>
<circle cx="420" cy="220" r="3.5" fill="#3b82f6"/>
<circle cx="420" cy="280" r="3.5" fill="#3b82f6"/>
<circle cx="420" cy="340" r="3.5" fill="#3b82f6"/>
<circle cx="420" cy="400" r="3.5" fill="#fbbf24"/>
<circle cx="420" cy="460" r="3.5" fill="#34d399"/>
<circle cx="420" cy="520" r="3.5" fill="#f59e0b"/>
<circle cx="420" cy="580" r="3.5" fill="#f97316"/>
<circle cx="420" cy="640" r="3.5" fill="#ec4899"/>

<text x="645" y="164" font-size="8" fill="#a78bfa" text-anchor="end">PTE24  I2C SDA</text>
<text x="645" y="224" font-size="8" fill="#a78bfa" text-anchor="end">PTE25  I2C SCL</text>
<text x="645" y="284" font-size="8" fill="#c084fc" text-anchor="end">LCD CTRL</text>
<text x="645" y="344" font-size="8" fill="#c084fc" text-anchor="end">SysTick / PIT</text>

<circle cx="660" cy="160" r="3.5" fill="#8b5cf6"/>
<circle cx="660" cy="220" r="3.5" fill="#8b5cf6"/>
<circle cx="660" cy="280" r="3.5" fill="#7c3aed"/>
<circle cx="660" cy="340" r="3.5" fill="#7c3aed"/>

<line x1="540" y1="60" x2="540" y2="48" stroke="#22c55e" stroke-width="1.5"/>
<text x="548" y="46" font-size="8" fill="#22c55e">3.3V</text>
<line x1="540" y1="840" x2="540" y2="858" stroke="#64748b" stroke-width="1.5"/>
<use href="#gnd" x="528" y="858" width="24" height="18"/>

<rect x="20" y="128" width="170" height="76" rx="5" fill="#0c1929" stroke="#0ea5e9" stroke-width="1.5"/>
<text x="105" y="147" text-anchor="middle" font-size="11" fill="#38bdf8" font-weight="700">MFRC522 RFID</text>
<text x="105" y="160" text-anchor="middle" font-size="7.5" fill="#0369a1">SPI · 3.3V · IRQ on PTA13</text>
<text x="28" y="174" font-size="7.5" fill="#7dd3fc">MOSI · MISO · SCK · CS · IRQ</text>
<text x="28" y="187" font-size="7.5" fill="#0369a1">VCC=3.3V · GND</text>

<polyline points="190,155 370,155 370,160 420,160" fill="none" stroke="#38bdf8" stroke-width="1.5" marker-end="url(#spi)"/>
<polyline points="190,163 375,163 375,220 420,220" fill="none" stroke="#38bdf8" stroke-width="1.5" marker-end="url(#spi)"/>
<polyline points="190,171 380,171 380,280 420,280" fill="none" stroke="#38bdf8" stroke-width="1.5" marker-end="url(#spi)"/>
<polyline points="190,179 385,179 385,340 420,340" fill="none" stroke="#38bdf8" stroke-width="1.5" marker-end="url(#spi)"/>
<polyline points="190,187 390,187 390,400 420,400" fill="none" stroke="#fbbf24" stroke-width="1.5" stroke-dasharray="5,2" marker-end="url(#irq)"/>

<line x1="105" y1="128" x2="105" y2="116" stroke="#22c55e" stroke-width="1.5"/>
<text x="113" y="114" font-size="7.5" fill="#22c55e">3.3V</text>
<line x1="105" y1="204" x2="105" y2="218" stroke="#64748b" stroke-width="1.5"/>
<use href="#gnd" x="93" y="218" width="24" height="18"/>

<rect x="20" y="308" width="170" height="64" rx="5" fill="#0a1f18" stroke="#10b981" stroke-width="1.5"/>
<text x="105" y="327" text-anchor="middle" font-size="11" fill="#34d399" font-weight="700">Reed Switch</text>
<text x="105" y="341" text-anchor="middle" font-size="7.5" fill="#065f46">GPIO Interrupt · PTC9</text>
<text x="105" y="355" text-anchor="middle" font-size="7.5" fill="#6ee7b7">SW pull-up enabled</text>
<text x="105" y="368" text-anchor="middle" font-size="7.5" fill="#065f46">Signal · GND</text>

<polyline points="190,345 395,345 395,460 420,460" fill="none" stroke="#10b981" stroke-width="1.5" marker-end="url(#reed)"/>

<line x1="105" y1="372" x2="105" y2="388" stroke="#64748b" stroke-width="1.5"/>
<use href="#gnd" x="93" y="388" width="24" height="18"/>

<rect x="20" y="488" width="170" height="68" rx="5" fill="#1a1208" stroke="#f59e0b" stroke-width="1.5"/>
<text x="105" y="507" text-anchor="middle" font-size="11" fill="#fbbf24" font-weight="700">WS2812B Strip</text>
<text x="105" y="520" text-anchor="middle" font-size="7.5" fill="#92400e">Lab2 expansion board</text>
<text x="105" y="533" text-anchor="middle" font-size="7.5" fill="#d97706">Data ── PTE3</text>
<text x="28" y="546" font-size="7.5" fill="#78350f">Level-shifter built-in</text>
<text x="28" y="558" font-size="7.5" fill="#78350f">5V via expansion board</text>

<polyline points="190,533 400,533 400,520 420,520" fill="none" stroke="#f59e0b" stroke-width="1.5" marker-end="url(#led)"/>

<rect x="20" y="640" width="170" height="48" rx="5" fill="#1c0d0a" stroke="#dc2626" stroke-width="1.8"/>
<text x="105" y="660" text-anchor="middle" font-size="11" fill="#ef4444" font-weight="700">External 5V Supply</text>
<text x="105" y="676" text-anchor="middle" font-size="7.5" fill="#7f1d1d">USB bank / adapter</text>
<text x="105" y="689" text-anchor="middle" font-size="7.5" fill="#991b1b">5V+ · GND</text>

<line x1="190" y1="655" x2="250" y2="655" stroke="#ef4444" stroke-width="2"/>
<text x="218" y="649" font-size="7.5" fill="#ef4444">5V</text>

<line x1="105" y1="688" x2="105" y2="720" stroke="#64748b" stroke-width="1.5"/>
<line x1="105" y1="720" x2="540" y2="720" stroke="#64748b" stroke-width="1.5" stroke-dasharray="5,3"/>
<line x1="540" y1="720" x2="540" y2="858" stroke="#64748b" stroke-width="1.5" stroke-dasharray="5,3"/>
<text x="320" y="714" text-anchor="middle" font-size="7.5" fill="#475569">shared GND</text>

<rect x="20" y="740" width="170" height="72" rx="5" fill="#1a0f0a" stroke="#f97316" stroke-width="1.5"/>
<text x="105" y="759" text-anchor="middle" font-size="11" fill="#fb923c" font-weight="700">Servo Motor</text>
<text x="105" y="773" text-anchor="middle" font-size="7.5" fill="#9a3412">PWM · TPM0_CH2 · PTA5</text>
<text x="105" y="786" text-anchor="middle" font-size="7.5" fill="#c2410c">50 Hz signal · VCC=5V ext</text>
<text x="28" y="800" font-size="7" fill="#7c2d12">⚠ GND → board GND</text>
<text x="28" y="811" font-size="7" fill="#7c2d12">Signal · VCC · GND</text>

<line x1="250" y1="655" x2="250" y2="770" stroke="#ef4444" stroke-width="1.5"/>
<line x1="190" y1="770" x2="250" y2="770" stroke="#ef4444" stroke-width="1.5"/>

<polyline points="190,780 405,780 405,580 420,580" fill="none" stroke="#f97316" stroke-width="1.5" marker-end="url(#srv)"/>

<line x1="105" y1="812" x2="105" y2="820" stroke="#64748b" stroke-width="1.5"/>
<use href="#gnd" x="93" y="820" width="24" height="18"/>

<rect x="230" y="740" width="170" height="72" rx="5" fill="#1a0a12" stroke="#ec4899" stroke-width="1.5"/>
<text x="315" y="759" text-anchor="middle" font-size="11" fill="#f472b6" font-weight="700">Passive Buzzer</text>
<text x="315" y="773" text-anchor="middle" font-size="7.5" fill="#9d174d">PWM · TPM1_CH0 · PTA12</text>
<text x="315" y="786" text-anchor="middle" font-size="7.5" fill="#be185d">2 kHz · MOSFET gate drive</text>
<text x="238" y="800" font-size="7" fill="#831843">⚠ GND → board GND</text>
<text x="238" y="811" font-size="7" fill="#831843">Gate · VCC · GND</text>

<line x1="250" y1="655" x2="315" y2="655" stroke="#ef4444" stroke-width="1.5"/>
<line x1="315" y1="655" x2="315" y2="740" stroke="#ef4444" stroke-width="1.5"/>

<polyline points="400,773 410,773 410,640 420,640" fill="none" stroke="#ec4899" stroke-width="1.5" marker-end="url(#buz)"/>

<line x1="315" y1="812" x2="315" y2="820" stroke="#64748b" stroke-width="1.5"/>
<use href="#gnd" x="303" y="820" width="24" height="18"/>

<rect x="720" y="128" width="300" height="88" rx="5" fill="#110f1a" stroke="#8b5cf6" stroke-width="1.5"/>
<text x="870" y="148" text-anchor="middle" font-size="11" fill="#a78bfa" font-weight="700">MMA8451Q (Onboard IMU)</text>
<text x="870" y="163" text-anchor="middle" font-size="7.5" fill="#6d28d9">I2C · addr 0x1D</text>
<text x="870" y="177" text-anchor="middle" font-size="7.5" fill="#7c3aed">SDA = PTE24 · SCL = PTE25</text>
<text x="870" y="191" text-anchor="middle" font-size="7.5" fill="#5b21b6">3-axis accel → FFT vibration detect</text>
<text x="870" y="205" text-anchor="middle" font-size="7.5" fill="#4c1d95">INT2_ACCEL → PTD1 (optional)</text>

<polyline points="660,160 700,160 700,168 720,168" fill="none" stroke="#8b5cf6" stroke-width="1.5" marker-end="url(#i2c)"/>
<polyline points="660,220 705,220 705,182 720,182" fill="none" stroke="#8b5cf6" stroke-width="1.5" marker-end="url(#i2c)"/>

<rect x="720" y="248" width="300" height="72" rx="5" fill="#110f1a" stroke="#8b5cf6" stroke-width="1.5"/>
<text x="870" y="268" text-anchor="middle" font-size="11" fill="#a78bfa" font-weight="700">Segment LCD (Onboard)</text>
<text x="870" y="283" text-anchor="middle" font-size="7.5" fill="#6d28d9">4-digit · LUMEX LCD-S401M16KR</text>
<text x="870" y="297" text-anchor="middle" font-size="7.5" fill="#7c3aed">Displays: LOCK / OPEN / UARN</text>
<text x="870" y="311" text-anchor="middle" font-size="7.5" fill="#5b21b6">Driven by KL46 LCD controller</text>

<polyline points="660,280 720,280" fill="none" stroke="#7c3aed" stroke-width="1.5" marker-end="url(#i2c)"/>

<rect x="720" y="370" width="320" height="310" rx="5" fill="#0d1117" stroke="#1e2330" stroke-width="1"/>
<text x="880" y="392" text-anchor="middle" font-size="10" fill="#94a3b8" font-weight="700" letter-spacing="1">PIN SUMMARY</text>
<line x1="725" y1="398" x2="1035" y2="398" stroke="#1e2330" stroke-width="1"/>
<text x="732" y="411" font-size="8" fill="#475569">PERIPHERAL</text>
<text x="870" y="411" font-size="8" fill="#475569">PIN</text>
<text x="940" y="411" font-size="8" fill="#475569">TIMER / FUNCTION</text>
<line x1="725" y1="416" x2="1035" y2="416" stroke="#1e2330" stroke-width="1"/>

<g font-size="8.5">
  <text x="732" y="432" fill="#7dd3fc">RFID MOSI</text>  <text x="870" y="432" fill="#94a3b8">PTD6</text>  <text x="940" y="432" fill="#475569">SPI1_MOSI</text>
  <text x="732" y="449" fill="#7dd3fc">RFID MISO</text>  <text x="870" y="449" fill="#94a3b8">PTD7</text>  <text x="940" y="449" fill="#475569">SPI1_MISO</text>
  <text x="732" y="466" fill="#7dd3fc">RFID SCK</text>   <text x="870" y="466" fill="#94a3b8">PTD5</text>  <text x="940" y="466" fill="#475569">SPI1_SCK ★onboard LED</text>
  <text x="732" y="483" fill="#7dd3fc">RFID CS</text>    <text x="870" y="483" fill="#94a3b8">PTD4</text>  <text x="940" y="483" fill="#475569">SPI1_PCS0</text>
  <text x="732" y="500" fill="#fbbf24">RFID IRQ</text>   <text x="870" y="500" fill="#94a3b8">PTA13</text> <text x="940" y="500" fill="#475569">Port A edge IRQ</text>
  <text x="732" y="517" fill="#34d399">Reed Switch</text><text x="870" y="517" fill="#94a3b8">PTC9</text>  <text x="940" y="517" fill="#475569">Port C edge IRQ</text>
  <text x="732" y="534" fill="#fde68a">LED Strip</text>  <text x="870" y="534" fill="#94a3b8">PTE3</text>  <text x="940" y="534" fill="#475569">WS2812B Data</text>
  <text x="732" y="551" fill="#fdba74">Servo</text>      <text x="870" y="551" fill="#94a3b8">PTA5</text>  <text x="940" y="551" fill="#475569">TPM0_CH2  50 Hz PWM</text>
  <text x="732" y="568" fill="#f9a8d4">Buzzer Gate</text><text x="870" y="568" fill="#94a3b8">PTA12</text> <text x="940" y="568" fill="#475569">TPM1_CH0  2 kHz PWM</text>
  <text x="732" y="585" fill="#a78bfa">IMU SDA</text>    <text x="870" y="585" fill="#94a3b8">PTE24</text> <text x="940" y="585" fill="#475569">I2C0_SCL</text>
  <text x="732" y="602" fill="#a78bfa">IMU SCL</text>    <text x="870" y="602" fill="#94a3b8">PTE25</text> <text x="940" y="602" fill="#475569">I2C0_SDA</text>
</g>
<line x1="725" y1="610" x2="1035" y2="610" stroke="#1e2330" stroke-width="1"/>
<text x="732" y="624" font-size="7" fill="#475569">★ PTD5 shared w/ onboard green LED — flicker during SPI is normal</text>

<rect x="720" y="700" width="320" height="60" rx="5" fill="#1a0e0e" stroke="#dc2626" stroke-width="1.5" stroke-dasharray="5,2"/>
<text x="880" y="722" text-anchor="middle" font-size="10" fill="#f87171" font-weight="700">⚠  CRITICAL: Common Ground Rule</text>
<text x="880" y="738" text-anchor="middle" font-size="7.5" fill="#fca5a5">Servo &amp; Buzzer external 5V GND</text>
<text x="880" y="752" text-anchor="middle" font-size="7.5" fill="#fca5a5">MUST connect to board GND  (e.g. J3 pin 14)</text>

<rect x="20" y="848" width="680" height="44" rx="5" fill="#0d1117" stroke="#1e2330" stroke-width="1"/>
<text x="30" y="862" font-size="7.5" fill="#475569" font-weight="600">LEGEND:</text>
<line x1="78" y1="857" x2="102" y2="857" stroke="#38bdf8" stroke-width="2"/>
<text x="106" y="862" font-size="7.5" fill="#64748b">SPI</text>
<line x1="135" y1="857" x2="159" y2="857" stroke="#fbbf24" stroke-width="2" stroke-dasharray="5,2"/>
<text x="163" y="862" font-size="7.5" fill="#64748b">IRQ</text>
<line x1="192" y1="857" x2="216" y2="857" stroke="#10b981" stroke-width="2"/>
<text x="220" y="862" font-size="7.5" fill="#64748b">GPIO Reed</text>
<line x1="275" y1="857" x2="299" y2="857" stroke="#f59e0b" stroke-width="2"/>
<text x="303" y="862" font-size="7.5" fill="#64748b">LED Data</text>
<line x1="358" y1="857" x2="382" y2="857" stroke="#f97316" stroke-width="2"/>
<text x="386" y="862" font-size="7.5" fill="#64748b">Servo PWM</text>
<line x1="449" y1="857" x2="473" y2="857" stroke="#ec4899" stroke-width="2"/>
<text x="477" y="862" font-size="7.5" fill="#64748b">Buzzer PWM</text>
<line x1="545" y1="857" x2="569" y2="857" stroke="#8b5cf6" stroke-width="2"/>
<text x="573" y="862" font-size="7.5" fill="#64748b">I2C Built-in</text>

<text x="30" y="883" font-size="7.5" fill="#475569" font-weight="600">POWER:</text>
<line x1="72" y1="878" x2="96" y2="878" stroke="#22c55e" stroke-width="2"/>
<text x="100" y="883" font-size="7.5" fill="#64748b">3.3V (board)</text>
<line x1="168" y1="878" x2="192" y2="878" stroke="#ef4444" stroke-width="2"/>
<text x="196" y="883" font-size="7.5" fill="#64748b">5V ext</text>
<line x1="234" y1="878" x2="258" y2="878" stroke="#64748b" stroke-width="2" stroke-dasharray="5,3"/>
<text x="262" y="883" font-size="7.5" fill="#64748b">Shared GND</text>
</svg>
</div>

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
- Describe your testing procedure and how you determined that the system works correctly. Some projects may not have traditional test cases (e.g. tested the system by human interaction with it), but all projects must be tested. 

## Resources
- Cite the resources you used for this project. If this is based on another codebase, link it here. If you did not use any other code, please still include this section and state that you did everything from scratch. 

## Work Distribution
- Describe how you worked together, and who did what. If you encountered difficulties, then how did you deal with them?

## AI Usage
- Indicate if you used GenAI for help with this project (as a TA in compliance with the course restrictions of course), and how. 
