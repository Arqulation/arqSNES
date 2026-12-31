; SPDX-License-Identifier: MPL-2.0
; The shared number operations as macros, those that are used in line where a subroutine would cost too many clocks.
; A multiplication leaves k * l * 2 in M:N, so M alone is mul(k, l): the product of two fractions, rounded down.

; TRIG for a size: in: A = g, 0..8000h unsigned. Out: A = cosine, B = sine, not yet held in range (flags OVA0, OVB0). Uses K, L, RP.
; The index is g >> 8 and the step d = (g & 255) * 25736 >> 13; sine = S[i] + mul(d, C[i]), cosine = C[i] - mul(d, S[i]).
.macro TRIG_BODY
    ld l, 0x0080
    add a, a | mov k, a             ; M = g >> 8, A = 2g
    add a, a                        ; A = 4g: its low 10 bits are 4 * (g & 255)
    ld b, SINE >> 1
    or b, m
    add b, b                        ; B = SINE + 2i (MINUS_HALF_TURN + 1 for 8000h)
    mov rp, a
    ld k, 25736
    mov l, rp                       ; M = d
    mov rp, b | xor b, b
    or b, m
    mov klr, b | rpdec              ; L = S[i], M = mul(d, S[i]); on to the cosine
    mov b, l
    mov a, ro
    sub a, m | mov l, ro            ; A = cosine; M = mul(d, C[i])
    add b, m                        ; B = sine
.endm

; ... and held in range: a cosine out of range is -32767, a sine 32767.
.macro TRIG_CLAMPED
    TRIG_BODY
    jnova0 $+2
    ld a, -32767
    jnovb0 $+2
    ld b, 32767
.endm
