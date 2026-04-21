# Smart Lock FSM Architecture Design

## Key Design Decision: Dual Writer

The FSM is **not** purely centralized in Task 3. Under the dual-stream architecture, the system has two independent state Writers:

| Writer | Responsible Transitions | Mechanism |
|--------|------------------------|-----------|
| **Task 2 (FFT Task)** | ST_LOCKED → ST_ALARM_VIBRATION (vibration exceeded) | `lock()` → update `system_state` → `signal()` |
| **Task 3 (FSM / Logic Task)** | All other transitions (RFID auth, reed switch, timeout) | Same as above |

Task 4 (Peripheral I/O Task) is the sole Reader — woken by `signal()` to execute hardware output.

---

## States

| State | Description | Hardware Output |
|-------|-------------|-----------------|
| **`ST_LOCKED`** (default) | Locked; IMU FFT continuously running | LCD "LOCK", LED solid red |
| **`ST_UNLOCKED`** | Unlocked; IMU paused, 10s timer started | LCD "OPEN", LED solid green, Servo unlocked |
| **`ST_ALARM_VIBRATION`** | Vibration alarm; cleared only by card scan | LCD "WARN", LED flashing red, Buzzer ON |
| **`ST_ALARM_TIMEOUT`** | Timeout alarm; cleared only by closing door | LCD "WARN", LED flashing red, Buzzer ON |

---

## Events

| Event | Source | Implementation |
|-------|--------|----------------|
| **`EV_VIBRATION`** | Task 2 (FFT Task) | Determined directly after FFT computation — does not go through Task 3 |
| **`EV_RFID_VALID`** | Task 3 (FSM Task) | Pop UID from `uid_queue`, compare against whitelist |
| **`EV_DOOR_CLOSED`** | Task 3 (FSM Task) | Detect `door_closed_flag` set by Reed Switch ISR (requires 50ms debounce) |
| **`EV_TIMEOUT`** | Task 3 (FSM Task) | 10s timer expires while in ST_UNLOCKED |

---

## Transition Table

| Current State | Event | Next State | Writer | Task 4 Actions |
|--------------|-------|-----------|--------|----------------|
| ST_LOCKED | EV_RFID_VALID | **ST_UNLOCKED** | Task 3 | Servo unlock, LED green, LCD "OPEN", start 10s timer, pause FFT |
| ST_LOCKED | EV_VIBRATION | **ST_ALARM_VIBRATION** | Task 2 | LED flash red, Buzzer ON, LCD "WARN" |
| ST_UNLOCKED | EV_DOOR_CLOSED | **ST_LOCKED** | Task 3 | Servo lock, LED red, LCD "LOCK", cancel timer, resume FFT |
| ST_UNLOCKED | EV_TIMEOUT | **ST_ALARM_TIMEOUT** | Task 3 | LED flash red, Buzzer ON, LCD "WARN" |
| ST_ALARM_VIBRATION | EV_RFID_VALID | **ST_UNLOCKED** | Task 3 | Buzzer OFF, Servo unlock, LED green, LCD "OPEN", start 10s timer |
| ST_ALARM_VIBRATION | EV_DOOR_CLOSED | **(ignored)** | — | — |
| ST_ALARM_TIMEOUT | EV_DOOR_CLOSED | **ST_LOCKED** | Task 3 | Buzzer OFF, Servo lock, LED red, LCD "LOCK", resume FFT |
| ST_ALARM_TIMEOUT | EV_RFID_VALID | **(ignored)** | — | — |

> **Design Note**: The two alarm sub-states have **fully exclusive and dedicated** exit paths:
> - **`ST_ALARM_VIBRATION`**: Only `EV_RFID_VALID` (card scan) can clear it. `EV_DOOR_CLOSED` is ignored — prevents an intruder from clearing the alarm by simply opening and re-closing the door.
> - **`ST_ALARM_TIMEOUT`**: Only `EV_DOOR_CLOSED` (physically closing the door) can clear it. `EV_RFID_VALID` is ignored — forces the user to go close the door themselves.

---

## State Diagram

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

> The two alarm exit paths **never cross**: vibration alarm cleared by card scan only, timeout alarm cleared by door close only.

---

## Implementation Skeleton (C)

```c
// Task 3: FSM / Logic Task (called periodically by EDF scheduler — no while(1))
// Handles three events: EV_RFID_VALID, EV_DOOR_CLOSED, EV_TIMEOUT

static uint32_t unlock_time   = 0;  // Timestamp when ST_UNLOCKED was entered
static uint32_t debounce_time = 0;  // Timestamp when debounce started
static uint8_t  debouncing    = 0;  // Currently in debounce window

void fsm_task(void) {

    // ── Event 1: EV_RFID_VALID (non-blocking check) ──────────────────
    if (try_P(s_rfid)) {  // Only enters if a new UID is available
        __disable_irq();
        uint32_t uid = queue_get(&uid_queue);
        __enable_irq();

        if (validate_uid(uid)) {
            l_lock(&state_lock);
            switch (system_state) {
                case ST_LOCKED:
                case ST_ALARM_VIBRATION:   // Vibration alarm: card scan valid
                    system_state = ST_UNLOCKED;
                    unlock_time  = get_tick();
                    state_changed_flag = 1;
                    break;
                case ST_ALARM_TIMEOUT:     // Timeout alarm: card scan ignored
                default: break;
            }
            cond_signal(&state_cv);
            l_unlock(&state_lock);
        }
    }

    // ── Event 2: EV_DOOR_CLOSED (50ms debounce) ──────────────────────
    if (door_closed_flag) {
        if (!debouncing) {
            debouncing    = 1;
            debounce_time = get_tick();
        } else if (get_tick() - debounce_time >= 50) {
            door_closed_flag = 0;
            debouncing       = 0;

            l_lock(&state_lock);
            switch (system_state) {
                case ST_UNLOCKED:
                case ST_ALARM_TIMEOUT:     // Timeout alarm: door close valid
                    system_state = ST_LOCKED;
                    state_changed_flag = 1;
                    break;
                case ST_ALARM_VIBRATION:   // Vibration alarm: door close ignored
                default: break;
            }
            cond_signal(&state_cv);
            l_unlock(&state_lock);
        }
    } else {
        debouncing = 0;  // Reset debounce if door reopens
    }

    // ── Event 3: EV_TIMEOUT (10s timer) ──────────────────────────────
    l_lock(&state_lock);
    if (system_state == ST_UNLOCKED && get_tick() - unlock_time >= 10000) {
        system_state = ST_ALARM_TIMEOUT;
        state_changed_flag = 1;
        cond_signal(&state_cv);
    }
    l_unlock(&state_lock);
}

// Task 2: FFT Task (event-driven blocking — while(1) + blocking P(s_imu), NOT EDF periodic)
// Woken by PIT ISR via V(s_imu); sleeps most of the time waiting in Block Queue.
void fft_task(void) {
    while (1) {
        P(s_imu);               // Block until PIT ISR fires V(s_imu)

        // Snapshot history_buffer under lock, then compute outside the lock
        l_lock(&buffer_lock);
        memcpy(fft_in, history_buffer, sizeof(history_buffer));
        l_unlock(&buffer_lock); // Release immediately — FFT runs lock-free

        compute_fft(fft_in);

        if (fft_result > THRESHOLD) {
            l_lock(&state_lock);
            if (system_state == ST_LOCKED) {  // Only trigger alarm when locked
                system_state = ST_ALARM_VIBRATION;
                state_changed_flag = 1;
                cond_signal(&state_cv);
            }
            l_unlock(&state_lock);
        }
    }
}
```
