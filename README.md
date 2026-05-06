# jx393-yw2839 — Boo's Door (Smart Lock System)
ECE 3140 Spring 2026 Final Project

A smart door lock built on the FRDM-KL46Z (ARM Cortex-M0+), themed after Boo's door in *Monsters, Inc.* Unlocks on valid RFID card scan, alarms on vibration or door-left-open, and re-locks on door close.

## Hardware
MFRC522 RFID reader (SPI), MMA8451Q IMU (I2C), servo motor, passive buzzer, reed switch, WS2812B LEDs, onboard LCD.

## Software highlights
- EDF real-time scheduler (`fsm_task`, 10 ms period)
- Mesa-style condition variable (`io_task` sleeps at zero CPU when idle)
- Blocking lock protecting shared `system_state`
- Atomic `uint8_t` flags for ISR-to-task handoff
- 4-state FSM with mutually exclusive alarm exits

## Project page
See main branch
