# Smart Lock FSM Architecture Design

## Key Design Decision: Dual Writer

The FSM is **not** purely centralized in Task 3. Under the dual-stream architecture, the system has two independent state Writers:

| Writer | Responsible Transitions | Mechanism |
|--------|------------------------|-----------|
| **Task 2 (FFT Task)** | ST_LOCKED → ST_ALARM (vibration exceeded) | `lock()` → update `system_state` → `signal()` |
| **Task 3 (FSM / Logic Task)** | All other transitions (RFID auth, reed switch, timeout) | Same as above |

Task 4 (Peripheral I/O Task) is the sole Reader — woken by `signal()` to execute hardware output.

---

## States

| State | Description | Hardware Output |
|-------|-------------|-----------------|
| **`ST_LOCKED`** (default) | Locked; IMU FFT continuously running | LCD "LOCK", LED solid red |
| **`ST_UNLOCKED`** | Unlocked; IMU paused, 10s timer started | LCD "OPEN", LED solid green, Servo unlocked |
| **`ST_ALARM`** | Alarm; buzzer sounding, LED flashing | LCD "WARN", LED flashing red, Buzzer ON |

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
| ST_LOCKED | EV_VIBRATION | **ST_ALARM** | Task 2 | LED flash red, Buzzer ON, LCD "WARN" |
| ST_UNLOCKED | EV_DOOR_CLOSED | **ST_LOCKED** | Task 3 | Servo lock, LED red, LCD "LOCK", cancel timer, resume FFT |
| ST_UNLOCKED | EV_TIMEOUT | **ST_ALARM** | Task 3 | LED flash red, Buzzer ON, LCD "WARN" |
| ST_ALARM | EV_RFID_VALID | **ST_UNLOCKED** | Task 3 | Buzzer OFF, Servo unlock, LED green, LCD "OPEN", start 10s timer |
| ST_ALARM | EV_DOOR_CLOSED | **ST_LOCKED** | Task 3 | Buzzer OFF, Servo lock (timeout alarm cleared), LED red, LCD "LOCK" |

> **Design Note**: ST_ALARM has two exit paths:
> - **Vibration alarm**: cleared only by `EV_RFID_VALID` (card scan to authenticate)
> - **Timeout alarm**: cleared only by `EV_DOOR_CLOSED` (door physically closed)
>
> A single `ST_ALARM` state with both exit paths is sufficient for this project. Could be extended to `ST_ALARM_VIBRATION` / `ST_ALARM_TIMEOUT` sub-states if needed.

---

## State Diagram

```
                    EV_VIBRATION (Task 2)
         ┌─────────────────────────────────┐
         │                                 ▼
    [ST_LOCKED] ──EV_RFID_VALID──→ [ST_UNLOCKED]
         ▲                                 │
         │                    EV_DOOR_CLOSED│  EV_TIMEOUT
         │                                 │       │
         │                                 ▼       ▼
         │                            [ST_ALARM]
         │                           /           \
         │          EV_RFID_VALID ──┘             └── EV_DOOR_CLOSED
         │                │                                │
         └────────────────┘                                │
              (→ ST_UNLOCKED)                     (→ ST_LOCKED)
```

---

## Implementation Skeleton (C)

```c
// Task 3: FSM / Logic Task (handles RFID and Reed Switch)
void fsm_task(void) {
    while (1) {
        // Wait for RFID event
        P(s_rfid);
        __disable_irq();
        uint32_t uid = queue_get(&uid_queue);
        __enable_irq();

        l_lock(&state_lock);
        system_state_t current = system_state;
        l_unlock(&state_lock);

        if (!validate_uid(uid)) continue;  // Invalid card, ignore

        // EV_RFID_VALID
        l_lock(&state_lock);
        switch (current) {
            case ST_LOCKED:
            case ST_ALARM:
                system_state = ST_UNLOCKED;
                state_changed_flag = 1;
                break;
            default: break;
        }
        cond_signal(&state_cv);
        l_unlock(&state_lock);

        // This task also handles door_closed_flag detection and timer
    }
}

// Task 2: FFT Task (directly writes ST_ALARM)
void fft_task(void) {
    while (1) {
        P(s_imu);
        // ... extract data, compute FFT ...
        if (fft_result > THRESHOLD) {
            l_lock(&state_lock);
            if (system_state == ST_LOCKED) {  // Only trigger alarm when locked
                system_state = ST_ALARM;
                state_changed_flag = 1;
                cond_signal(&state_cv);
            }
            l_unlock(&state_lock);
        }
    }
}
```
