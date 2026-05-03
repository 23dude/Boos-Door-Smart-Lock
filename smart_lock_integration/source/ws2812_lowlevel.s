/*
 * ws2812_lowlevel.s — WS2812B 序列 LED bit-bang(48 MHz core 版)
 *
 * 從 Lab 2 Part 4 的 ECE3140_lowlevel.s 移植。
 * 原 Lab 2 用 set15MHz() (15 MHz core),這裡的 NOP 數量已重新校正成
 * BOARD_BootClockRUN() 的 48 MHz core 用。
 *
 * 1 cycle @ 48 MHz = 20.83 ns
 *
 * WS2812B 規格與本檔目標 cycle 數:
 *   ┌──────┬──────────────────┬────────────┬─────────────────────────┐
 *   │ 訊號  │ 規格             │ 目標 cycle  │ 換算時間                │
 *   ├──────┼──────────────────┼────────────┼─────────────────────────┤
 *   │ T0H  │ 350 ns ± 150     │     17     │ 354 ns                 │
 *   │ T0L  │ 800 ns ± 150     │     38     │ 791 ns                 │
 *   │ T1H  │ 700 ns ± 150     │     34     │ 708 ns                 │
 *   │ T1L  │ 600 ns ± 150     │     29     │ 604 ns                 │
 *   │ Reset│ ≥ 50 µs LOW      │  ≥ 2400    │ 連續 24-bit 結束自然 LOW│
 *   └──────┴──────────────────┴────────────┴─────────────────────────┘
 *
 * Cycle 計算假設(沿用 Lab 2 註解):
 *   STR  到 GPIO peripheral = 3 cycles (M0+ + APB bridge wait state)
 *   LSLS imm                = 1 cycle
 *   BCS not taken           = 1 cycle
 *   BCS taken               = 2 cycles
 *   NOP                     = 1 cycle
 *   SUBS imm                = 1 cycle
 *   BNE taken               = 2 cycles
 *
 * 若實測時序不對,調整 .equ N?H / N?L 的 NOP 數即可,主要邏輯不需動。
 */

.section .text
.syntax unified

@ ─── Tuning constants (48 MHz) ────────────────────────────────────────
.equ N0H, 12    @ 額外 NOPs:send_0 HIGH 段(基底 5 cycles + 12 = 17)
.equ N0L, 32    @ 額外 NOPs:send_0 LOW  段(基底 6 cycles + 32 = 38)
.equ N1H, 28    @ 額外 NOPs:send_1 HIGH 段(基底 6 cycles + 28 = 34)
.equ N1L, 23    @ 額外 NOPs:send_1 LOW  段(基底 6 cycles + 23 = 29)

@ ─── PTE3 GPIO 暫存器位址 ─────────────────────────────────────────────
.equ PTE_PSOR, 0x400FF104
.equ PTE_PCOR, 0x400FF108

@ ─── 一般用 3-cycle 延遲迴圈(可選) ──────────────────────────────────
.global loop_3cycles
.type loop_3cycles, %function
loop_3cycles:
    SUBS R0, #1
    BNE  loop_3cycles
    BX   LR

@ ─── set_led: 把一個 grb32_t (R0) 寫到 PTE3 序列 LED ──────────────────
@   入參 R0 = grb32_t 結構整個 32-bit:byte0=B, byte1=R, byte2=G, byte3=pad
@   先 LSLS #8 把 pad 推出去,讓 G7 在 bit 31,接著用 LSLS+BCS 一個 bit
@   一個 bit 送出。MSB-first,共 24 bits。
.global set_led
.type set_led, %function
set_led:
    PUSH {R4, R5, R6, R7, LR}

    LDR  R4, =PTE_PSOR
    LDR  R5, =PTE_PCOR
    MOVS R6, #8              @ bitmask = (1 << 3)  (PTE3)
    MOVS R7, #24             @ 24 bits = G(8) + R(8) + B(8)

    LSLS R0, R0, #8          @ 把 pad byte 推出去,G7 對齊到 bit 31

bit_loop:
    @ ── 拉 HIGH(bit 起始) ──────────────────────────────
    STR  R6, [R4]            @ +3 cycles (HIGH 邊起算)
    LSLS R0, R0, #1          @ +1 cycle  (MSB 進位 → C flag)
    BCS  send_1              @ +1 nt / +2 taken,依 C flag 分流

@ ───────────────── send_0: 送 "0" bit 波形 ─────────────────
@   T0H 目標 17 cycles:STR(3) + LSLS(1) + BCS_nt(1) + N0H NOPs = 5+12 = 17
@   T0L 目標 38 cycles:STR(3) + N0L NOPs + SUBS(1) + BNE_t(2) = 6+32 = 38
send_0:
    .rept N0H
    NOP
    .endr
    STR  R6, [R5]            @ +3 cycles (LOW 邊起算)
    .rept N0L
    NOP
    .endr
    SUBS R7, R7, #1
    BNE  bit_loop
    B    end

@ ───────────────── send_1: 送 "1" bit 波形 ─────────────────
@   T1H 目標 34 cycles:STR(3) + LSLS(1) + BCS_t(2) + N1H NOPs = 6+28 = 34
@   T1L 目標 29 cycles:STR(3) + N1L NOPs + SUBS(1) + BNE_t(2) = 6+23 = 29
send_1:
    .rept N1H
    NOP
    .endr
    STR  R6, [R5]            @ +3 cycles (LOW 邊起算)
    .rept N1L
    NOP
    .endr
    SUBS R7, R7, #1
    BNE  bit_loop

end:
    POP {R4, R5, R6, R7, PC}
