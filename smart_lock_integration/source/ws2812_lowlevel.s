/*
 * ws2812_lowlevel.s — WS2812B serial LED bit-bang (48 MHz core build)
 *
 * Ported from Lab 2 Part 4 ECE3140_lowlevel.s.
 * Lab 2 ran on set15MHz() (15 MHz core); the NOP counts here are
 * recalibrated for BOARD_BootClockRUN()'s 48 MHz core.
 *
 * 1 cycle @ 48 MHz = 20.83 ns
 *
 * WS2812B spec vs target cycle counts:
 *   +------+------------------+------------+--------------------------+
 *   |Signal| Spec             | Target cyc | Time at 48 MHz           |
 *   +------+------------------+------------+--------------------------+
 *   | T0H  | 350 ns +/- 150   |     17     | 354 ns                   |
 *   | T0L  | 800 ns +/- 150   |     38     | 791 ns                   |
 *   | T1H  | 700 ns +/- 150   |     34     | 708 ns                   |
 *   | T1L  | 600 ns +/- 150   |     29     | 604 ns                   |
 *   | Reset| >= 50 us LOW     |  >= 2400   | natural LOW after frame  |
 *   +------+------------------+------------+--------------------------+
 *
 * Cycle accounting (from Lab 2 notes):
 *   STR to GPIO peripheral  = 3 cycles (M0+ + APB bridge wait state)
 *   LSLS imm                = 1 cycle
 *   BCS not taken           = 1 cycle
 *   BCS taken               = 2 cycles
 *   NOP                     = 1 cycle
 *   SUBS imm                = 1 cycle
 *   BNE taken               = 2 cycles
 *
 * If timing measures off, tune .equ N?H / N?L NOP counts only;
 * core logic doesn't need to change.
 */

.section .text
.syntax unified

@ --- Tuning constants (48 MHz) ----------------------------------------
.equ N0H, 12    @ extra NOPs: send_0 HIGH segment (base 5 cycles + 12 = 17)
.equ N0L, 32    @ extra NOPs: send_0 LOW  segment (base 6 cycles + 32 = 38)
.equ N1H, 28    @ extra NOPs: send_1 HIGH segment (base 6 cycles + 28 = 34)
.equ N1L, 23    @ extra NOPs: send_1 LOW  segment (base 6 cycles + 23 = 29)

@ --- PTE3 GPIO register addresses -------------------------------------
.equ PTE_PSOR, 0x400FF104
.equ PTE_PCOR, 0x400FF108

@ --- General-purpose 3-cycle delay loop (optional) --------------------
.global loop_3cycles
.type loop_3cycles, %function
loop_3cycles:
    SUBS R0, #1
    BNE  loop_3cycles
    BX   LR

@ --- set_led: write one grb32_t (R0) out to the PTE3 serial LED -------
@   arg R0 = full 32-bit grb32_t: byte0=B, byte1=R, byte2=G, byte3=pad
@   LSLS #8 first to push pad out, so G7 lands at bit 31; then use
@   LSLS+BCS to send one bit at a time, MSB-first, 24 bits total.
.global set_led
.type set_led, %function
set_led:
    PUSH {R4, R5, R6, R7, LR}

    LDR  R4, =PTE_PSOR
    LDR  R5, =PTE_PCOR
    MOVS R6, #8              @ bitmask = (1 << 3)  (PTE3)
    MOVS R7, #24             @ 24 bits = G(8) + R(8) + B(8)

    LSLS R0, R0, #8          @ shift out pad byte; G7 -> bit 31

bit_loop:
    @ -- pull HIGH (bit start) -------------------------
    STR  R6, [R4]            @ +3 cycles (start of HIGH window)
    LSLS R0, R0, #1          @ +1 cycle  (MSB -> C flag)
    BCS  send_1              @ +1 nt / +2 taken; branch on C flag

@ ----------------- send_0: emit "0" bit waveform -----------------
@   T0H target 17 cycles: STR(3) + LSLS(1) + BCS_nt(1) + N0H NOPs = 5+12 = 17
@   T0L target 38 cycles: STR(3) + N0L NOPs + SUBS(1) + BNE_t(2) = 6+32 = 38
send_0:
    .rept N0H
    NOP
    .endr
    STR  R6, [R5]            @ +3 cycles (start of LOW window)
    .rept N0L
    NOP
    .endr
    SUBS R7, R7, #1
    BNE  bit_loop
    B    end

@ ----------------- send_1: emit "1" bit waveform -----------------
@   T1H target 34 cycles: STR(3) + LSLS(1) + BCS_t(2) + N1H NOPs = 6+28 = 34
@   T1L target 29 cycles: STR(3) + N1L NOPs + SUBS(1) + BNE_t(2) = 6+23 = 29
send_1:
    .rept N1H
    NOP
    .endr
    STR  R6, [R5]            @ +3 cycles (start of LOW window)
    .rept N1L
    NOP
    .endr
    SUBS R7, R7, #1
    BNE  bit_loop

end:
    POP {R4, R5, R6, R7, PC}
