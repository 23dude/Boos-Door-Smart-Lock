# Smart Lock System: Dual Data Stream & Separation of Concerns

## Introduction

Our project is a Smart Lock system built on the FRDM-KL46Z board, mounted on a 3D-printed door model. It integrates an onboard IMU and LCD with an external RFID module, a servo motor, a reed switch, an LED strip, and a buzzer.

In its default LOCKED state, the IMU continuously runs FFT-based vibration detection; the LCD displays "LOCK", the LED strip is solid red, and the servo remains locked. When a user scans a valid RFID card, the system authenticates the UID, temporarily disables IMU detection, starts a 10-second timer, unlocks the servo, turns the LED green, and updates the LCD to "OPEN". If forced entry is detected via abnormal vibration, or if the door is left open for more than 10 seconds, the system triggers an ALARM state (flashing red LED, buzzer, "WARN" on LCD). This alarm persists until a valid card is scanned (for vibration alarms) or until the door is physically closed (for timeout alarms). An additional feature includes auto-locking when the reed switch detects door closure.

**What we accomplished & learned:**
We successfully implemented a dual-data-stream architecture managed by an EDF (Earliest Deadline First) scheduler. Throughout this project, we mastered "Separation of Concerns" and advanced concurrency control. By creatively combining Semaphores, `__disable_irq()` (NPP), Blocking Locks, and Condition Variables, we were able to completely eliminate busy-spinning, priority inversion, and ISR deadlocks.

## System Overview

Our software architecture strictly separates Execution Contexts into Hardware Interrupts (ISRs) and Scheduler-managed Tasks to ensure real-time responsiveness.

**ISRs (Extremely short, non-blocking):**
- **PIT ISR (100Hz):** Triggers IMU I2C reads and pushes data to `sample_queue`.
- **GPIO Edge ISR (RFID):** Reads the UID via SPI and pushes it to `uid_queue`.
- **GPIO Edge ISR (Reed Switch):** Detects door closure and sets the `door_closed_flag`.

**Tasks (Managed by EDF Scheduler):**
- **Task 1 (Buffer Update):** Extracts data from `sample_queue` to a private `temp` array, then safely writes to the global `history_buffer`.
- **Task 2 (FFT):** Copies a snapshot of `history_buffer` to compute the FFT. If vibration exceeds thresholds (and `current_state == ST_LOCKED`), it updates the state to ALARM.
- **Task 3 (FSM / Logic):** Centralizes logic by verifying UIDs, handling 50ms reed switch debouncing, and managing timeout/alarm state transitions.
- **Task 4 (Peripheral I/O):** Reads a snapshot of `system_state` to execute slow I/O operations (LCD, Servo PWM, LED, Buzzer) safely outside critical sections.

*(Video: coming soon)*

## System Description

The core of our system relies on a "Dual-Stream Parallel Processing" design protected by a 4-layer concurrency mechanism.

**Layer 1 (ISR to Task — Deadlock Immunity):**
We bridge the speed gap between our Producer ISRs and Consumer Tasks using a Single-Semaphore approach combined with `__disable_irq()` (acting as a Non-Preemptive Protocol). Standard dual-semaphore models fail here because an ISR cannot safely call a blocking `P()` operation without causing a system deadlock. Instead, our ISRs check if a queue is full and simply drop the data if it is, only calling `V()` to wake up sleeping tasks. Tasks use `P()` to sleep (using zero CPU cycles) and briefly disable interrupts only while copying queue data.

**Layer 2a (Task to Task — Buffer Protection):**
Task 1 and Task 2 share the large `history_buffer`. We use a Blocking Lock combined with a Snapshot technique. Task 2 locks the buffer, copies the data to a private array, and unlocks it instantly. The heavy FFT computation happens completely outside the critical section, ensuring the fast buffer updates are never delayed.

**Layer 2b (Task to Task — State Updates):**
Our system utilizes distributed Writers (Task 2 and Task 3) that update the global `system_state`. They acquire the lock, update the state, and call `signal()`. Task 4 (the Reader) utilizes a Condition Variable (`wait()`). If the state hasn't changed, Task 4 releases the lock and enters a block queue. This achieves Zero Spinning, as slow peripheral updates never poll the CPU wastefully.

*(Schematic: coming soon)*

## Testing

*(To be filled in)*

## Resources

*(To be filled in)*

## Work Distribution

*(To be filled in)*

## AI Usage

*(To be filled in)*
