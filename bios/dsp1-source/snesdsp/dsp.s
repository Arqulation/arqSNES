; SPDX-License-Identifier: MPL-2.0
; The program of the SNES DSP-1 (uPD7725). One source builds both versions: REV_B is 0 for dsp1.rom (DSP-1 and 1A), 1 for dsp1b.rom.
;
; The behaviour is the specification's: its section numbers are given at each part. model.py says the same in Python and the tests hold one to the
; other, word for word, and to the clocks of section 7.
;
; Time shapes the program. A command byte is decoded a bit at a time (the chip has no indirect jump), low bits first, and each command's code sits
; at its leaf, which reads its own words. Reading a word asks for the next one, so what a leaf does between two reads is what a host waits for.
;
; Conventions. Nothing is assumed between commands: a reset sets nothing up in RAM. Each command ends with `jmp done`, which answers 0080h and
; waits for the next byte.
;
; `klm` loads L from the bus and K from RAM at DP with bit 6 set, both at once: what K is to be lives where DP | 40h reaches it.

.ifndef REV_B
.error "say which version: -D REV_B=0 or -D REV_B=1"
.endif

.include "tables.inc"
.include "round.inc"

ROM_VERSION = 0x0100 + REV_B        ; what 27h and 2Fh answer
ARCCOS_C = 542 - 2 * REV_B          ; 4.6.6
DRC = 0x0400                        ; SR: the data register is 8 bits wide
IDLE_VALUE = 0x0080
NOT_A_COMMAND = 0x00c0              ; a byte with one of these bits is swallowed

; ---- RAM ---------------------------------------------------------------------------------------------------------------------------------------
; 00h-0Fh: one command's working values at a time.
; 10h-1Fh and 20h-25h: what 02 leaves for 0A, 06 and 0E.
S_SZ = 0x10
S_LC = 0x11
S_ZM = 0x12
S_ZE = 0x13
S_J1M = 0x14
S_J1E = 0x15
S_J2M = 0x16
S_J2E = 0x17
S_Q1 = 0x18
S_Q3 = 0x19
S_Q2 = 0x1a
S_Q4 = 0x1b
S_CX = 0x1c
S_CY = 0x1d
S_LES = 0x1e
S_P = 0x1f
S_EYE = 0x20                        ; three 32-bit numbers, low word first
; 40h-6Fh: the attitude matrices. Element (r, c) of matrix m (0 = A, 1 = B, 2 = C) is at 40h + 10h*r + 4*m + 3 - c, so that `klm` with DP in
; 00h-2Fh reaches it and DPDEC walks a row. Matrix 3 is what 31h writes and 39h, 3Dh and 33h read: nothing documented.
; 70h-7Ah: the projection's matrix, element (i, c) at 70h + 4*c + i: `klm` with DP in 30h-3Ah walks a column.
S_MATRIX = 0x70
S_MATRIX_LOW = 0x30

; ---- the end of a command ------------------------------------------------------------------------------------------------------------------------
; A command ends with `jmp done` after its last result has gone into DR.
; ---- 2.2, 2.3: reset, idle and the command byte ------------------------------------------------------------------------------------------------
; The chip starts to wait a clock after the idle request rises, and two after it rises again for an ignored byte: a byte written sooner is
; noticed only then, so that a host that transfers at once finds the mode still 8-bit where it expects it to be. Hence the instruction, or the two,
; between each read or write of DR and the `jrqm` that follows. A holds 00C0h at each read.
.code
reset:
    ld a, NOT_A_COMMAND
    ld sr, DRC
    ld dr, IDLE_VALUE
    jmp idle                        ; a clock
done:
    jrqm $                          ; the last result goes
    ld sr, DRC
    ld dr, IDLE_VALUE
    ld a, NOT_A_COMMAND             ; a clock
idle:
    jrqm $
    and a, dr | mov b, dr
    jza decode
    ; 40h-FFh: taken and ignored. Every way to a command costs the same: the two tests above the last jump to the decode, the last falls into
    ; it, and jumps back when the byte is to be ignored again.
second:
    ld a, NOT_A_COMMAND
    jrqm $
    and a, dr | mov b, dr
    jza decode
    ld a, NOT_A_COMMAND
    jrqm $
    and a, dr | mov b, dr
    jnza second
; ---- 2.3, 2.5: decode -----------------------------------------------------------------------------------------------------------------------------
; A = 0, B = the byte, shifted right a bit at each test: at each leaf it holds bits 4 and 5.
decode:
    shr1 b | mov sr, b              ; 16 bits from the fourth clock; bit 0
    jcb odd
    shr1 b                          ; bit 1
    jcb x26ae
    shr1 b                          ; x0 x4 x8 xC          ; bit 2
    jcb x4c
    shr1 b                          ; bit 3
    jcb x8
                                    ; falls into x0: each node of the tree falls into the command whose time is closest
; ==== 4.1: arithmetic ==============================================================================================================================
; ---- 00h, 20h: multiply. 10h, 30h: inverse --------------------------------------------------------------------------------------------------------
x0:                                 ; B = bits 4 and 5
    jnzb multiply_not
    jrqm $
    mov k, dr
    jrqm $
    mov l, drnf
    or b, m
    mov dr, b
    jmp done
multiply_not:
    shr1 b
    jcb inverse
    jrqm $                          ; 20h: B = 1
    mov k, dr
    jrqm $
    mov l, drnf
    or b, m
    mov dr, b
    jmp done

; INV(NORM(c, x)) = (r, 1 - (x - n)). NORM, INV and their subroutines are in line: the answer is due soon after x.
inverse:
    jrqm $
    mov tr, dr
    add a, tr | mov non, tr         ; A = c
    jza inverse_of_zero
    ld b, 1023
    ld trb, 0x8000
    ld rp, 1023
    jsa0 inverse_negative
    jrqm $
    sub b, drnf                     ; B = 1023 - x
inverse_positive_norm:
    add a, a | rpdec
    jova0 inverse_positive_shift
    add a, a | rpdec
    jova0 inverse_positive_shift
    add a, a | rpdec
    jova0 inverse_positive_shift
    add a, a | rpdec
    jnova0 inverse_positive_norm
inverse_positive_shift:
    shr1 a
    xor a, trb
    sub b, rp | mov non, rp         ; B = 1 + n - x
    mov tr, a | xor a, a
    mov k, tr
    ld l, 0x0100                    ; M = a >> 7
    or a, m
    mov rp, a
    mov klr, tr                     ; M = mul(a, r0)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a             ; M = mul(t, r0)
    or a, m
    add a, m | mov k, tr
    jnova0 $+2
    ld a, 32767
    mov l, a                        ; M = mul(a, r1)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a
    or a, m
    add a, m
    jnova0 $+2
    ld a, 32767
    mov dr, a                       ; r
    jrqm $
    mov dr, b
    jmp done
inverse_negative:
    jrqm $
    sub b, drnf
inverse_negative_norm:
    add a, a | rpdec
    jova0 inverse_negative_shift
    add a, a | rpdec
    jova0 inverse_negative_shift
    add a, a | rpdec
    jova0 inverse_negative_shift
    add a, a | rpdec
    jnova0 inverse_negative_norm
inverse_negative_shift:
    shr1 a
    xor a, trb
    sub b, rp | mov non, rp         ; B = 1 + n - x
    cmp a
    inc a                           ; -m, and 32767 for 8000h
    jnsa0 $+2
    ld a, 32767
    mov tr, a | xor a, a
    mov k, tr
    ld l, 0x0100                    ; M = a >> 7
    or a, m
    mov rp, a
    mov klr, tr                     ; M = mul(a, r0)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a             ; M = mul(t, r0)
    or a, m
    add a, m | mov k, tr            ; neither step leaves the range for a > 4000h
    mov l, a                        ; M = mul(a, r1)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a
    sub a, m
    sub a, m
    mov dr, a                       ; -r
    jrqm $
    mov dr, b
    jmp done
inverse_of_zero:
    jrqm $
    mov non, drnf
    ld dr, 32767
    jrqm $
    ld dr, 47
    jmp done

; ---- 04h, 24h: sine and cosine. 14h, 34h: see gyrate ----------------------------------------------------------------------------------------------
x4c:
    shr1 b                          ; bit 3
    jcb xc
x4:
    shr1 b                          ; bit 4
    jcb gyrate
    jrqm $
    mov tr, dr
    sub a, tr | mov non, tr         ; A = -angle
    jsa0 triangle_positive
    TRIG_CLAMPED
    mov tr, a | xor a, a
    sub a, b | mov non, b           ; minus the sine of the size
    mov k, a | xor a, a             ; K = the sine
    xor b, b | mov non, b
triangle_radius:
    jrqm $
    mov l, drnf                     ; M = mul(sine, r)
    or a, m | mov k, tr             ; M = mul(cosine, r)
    or b, m | mov dr, a
    jrqm $
    mov dr, b
    jmp done
triangle_positive:
    cmp a
    inc a
    TRIG_CLAMPED
    mov tr, a | xor a, a
    mov k, b | xor b, b             ; K = the sine
    jmp triangle_radius

; ==== 4.2: vectors =================================================================================================================================
; 08h, 28h, and 18h, 38h: exact squares, twice over: M:N of x * x is 2 x^2. The sum is B (high), A (low).
x8:
    shr1 b                          ; bit 4
    jcb range
    shr1 b                          ; bit 5: B = 0
    jcb distance
    jrqm $
    mov k, dr
    mov l, k                        ; M:N = 2 x^2
    or a, n
    jrqm $
    mov k, dr | or b, m
    mov l, k
    add a, n
    jrqm $
    mov k, drnf | adc b, m
    mov l, k
    add a, n
    adc b, m
    mov dr, a
    jrqm $
    mov dr, b
    jmp done

; 18h, 38h: (2 (x^2 + y^2 + z^2 - r^2) + c) >> 16, c = 00010001h for 38h. Every other term is even, so the low 1 of c never carries: B starts
; at bit 5 of the byte and nothing else differs.
range:
    jrqm $
    mov k, dr
    mov l, k                        ; M:N = 2 x^2; B = bit 5
    or a, n
    jrqm $
    mov k, dr | add b, m            ; y; ask for z
    mov l, k                        ; y^2
    add a, n
    jrqm $
    mov k, dr | adc b, m            ; z; ask for r
    mov l, k                        ; z^2
    add a, n
    jrqm $
    mov k, drnf | adc b, m
    mov l, k                        ; r^2
    sub a, n
    sbb b, m
    mov dr, b
    jmp done

distance:                           ; TOFIX(SQRT(NORM32(s), with 1 off its exponent))
    jrqm $
    mov k, dr
    mov l, k                        ; M:N = 2 x^2
    or a, n
    jrqm $
    mov k, dr | or b, m
    mov l, k
    add a, n
    jrqm $
    mov k, drnf | adc b, m
    mov l, k
    add a, n
    adc b, m
    call norm32                     ; A = m, B = e
    dec b
    ; SQRT: h = e >> 1; an odd e halves m and adds 1 to h
    shr1 b
    jncb distance_even
    shr1 a
    inc b
distance_even:
    mov k, a                        ; K = m
    ld l, 64                        ; M = k = m >> 9
    ld a, ROOT - 16 + 1
    add a, m
    mov rp, a                       ; L(k + 1)
    ld l, 32                        ; N = m << 6
.if REV_B
    ld a, 0x7fc0
.else
    ld a, 0xffc0                    ; the DSP-1 leaves bit 9 of m in the fraction's sign
.endif
    and a, n
    mov tr, a                       ; f
    mov a, ro | rpdec
    sub a, ro
    mov k, a
    mov l, tr
    mov a, ro
    add a, m                        ; A = the root; B = h, 0..16
    jsa0 distance_any
    mov rp, b
    ld trb, -15
    add b, trb
    jnsb0 distance_any_big
    mov klr, a                      ; M = m >> (15 - h)
    xor b, b | mov non, b
    or b, m
    mov dr, b
    jmp done
distance_any_big:
    sub b, trb
distance_any:
    call tofix
    mov dr, a
    jmp done

; ==== 4.3: rotations ===============================================================================================================================
; ---- 0Ch, 2Ch: X = mul(x, c) + mul(y, s), Y = mul(y, c) - mul(x, s). 1Ch, 3Ch: see polar -----------------------------------------------------------
xc:
    shr1 b                          ; bit 4
    jcb polar
    jrqm $
    mov tr, dr
    jrqm $
    mov trb, dr                     ; x; ask for y
    sub a, tr | mov non, tr         ; A = -angle
    jsa0 rotate_positive
    TRIG_CLAMPED
    cmp b
    inc b
    mov k, a | xor a, a             ; K = c
    mov l, trb                      ; M = mul(c, x)
    or a, m | mov tr, k             ; A = mul(x, c); TR = c
    mov k, b | xor b, b             ; K = s
    sub b, m                        ; B = -mul(x, s)
    jrqm $
    mov l, drnf                     ; y: M = mul(s, y)
    add a, m | mov k, tr            ; X; M = mul(c, y)
    add b, m | mov dr, a            ; Y
    jrqm $
    mov dr, b
    jmp done
rotate_positive:
    cmp a
    inc a
    TRIG_CLAMPED
    mov k, a | xor a, a             ; K = c
    mov l, trb                      ; M = mul(c, x)
    or a, m | mov tr, k             ; A = mul(x, c); TR = c
    mov k, b | xor b, b             ; K = s
    sub b, m                        ; B = -mul(x, s)
    jrqm $
    mov l, drnf                     ; y: M = mul(s, y)
    add a, m | mov k, tr            ; X; M = mul(c, y)
    add b, m | mov dr, a            ; Y
    jrqm $
    mov dr, b
    jmp done

; ---- 1Ch, 3Ch: the same turn about Z, then Y, then X ------------------------------------------------------------------------------------------------
; The second result is wanted 6 clocks after the first is taken, so all three are worked out before the first is offered. Only X and Z's turn about
; Y needs z, so everything else is done while z is on its way, and the sines and cosines of all three angles with it.
;   x1 = mul(x, cz) + mul(y, sz), y1 = mul(y, cz) - mul(x, sz)
;   X = mul(x1, cy) - mul(z, sy), z1 = mul(x1, sy) + mul(z, cy)
;   Y = mul(y1, cx) + mul(z1, sx), Z = mul(z1, cx) - mul(y1, sx)
; A cell's upper half is chosen freely, so that each step's XOR and one step of the lower half reach the next one.
P_AY = 0x02                         ; then Ax, x, y, as they come in
P_AX = 0x03
P_X1 = 0x34
P_Y1 = 0x33
P_SY = P_AY
P_CX = P_AX
P_Y0 = 0x83                         ; mul(y1, cx)
P_W = 0x93                          ; mul(y1, sx)
P_SX = 0xe3                         ; where `klm` reads it with DP = a3h
polar:
    ld dp, P_AY
    jrqm $
    sub a, dr | mov non, dr         ; -Az; ask for Ay
    jrqm $
    mov mem, dr | dpinc             ; Ay; ask for Ax
    jrqm $
    mov mem, dr | dpinc             ; Ax; ask for x
    jrqm $
    mov mem, dr | dpinc             ; x; ask for y
    jrqm $
    mov mem, dr                     ; y; ask for z
    call trig                       ; A = cz, B = sz
    ; x1 and y1, with DP going between x (04h) and y
    mov k, a | xor a, a | dpdec     ; cz
    mov l, mem | dpinc              ; mul(cz, x)
    or a, m | mov l, mem | dpdec    ; mul(cz, y)
    xor b, b | mov tr, b            ; sz
    or b, m | mov k, tr             ; mul(sz, y)
    add a, m | mov l, mem | m3      ; A = x1; mul(sz, x); DP = P_X1
    sub b, m                        ; B = y1
    xor a, a | mov mem, a | dpdec
    mov mem, b | m3 | dpdec         ; DP = P_AY
    sub a, ram
    call trig                       ; A = cy, B = sy
    mov mem, b | dpinc              ; P_SY; DP = P_AX
    xor a, a | mov tr, a            ; TR = cy
    sub a, ram
    call trig                       ; A = cx, B = sx
    mov mem, a | m3                 ; P_CX; DP = P_Y1
    mov k, mem | mb                 ; y1; DP = P_Y0
    xor a, a | mov l, a             ; mul(y1, cx)
    or a, m | mov l, b              ; mul(y1, sx)
    xor a, a | mov mem, a | mb | dpinc          ; P_Y0; DP = P_X1
    or a, m | mov k, mem | ma | dpdec           ; x1; DP = P_W
    xor a, a | mov mem, a | m7                  ; P_W; DP = P_SX
    xor b, b | mov mem, b | me | dpdec          ; P_SX; DP = P_SY
    mov l, tr                       ; mul(x1, cy)
    or a, m | mov l, mem | ma | dpinc           ; A = mul(x1, cy); L = sy: mul(x1, sy); DP = a3h
    jrqm $
    or b, m | mov k, drnf           ; B = mul(x1, sy); z: mul(z, sy)
    sub a, m | mov l, tr            ; A = X; mul(z, cy)
    add b, m                        ; B = z1
    mov klm, b | m2                 ; L = z1, K = P_SX: mul(z1, sx); DP = P_Y0
    mov b, mem | m8                 ; DP = P_CX
    add b, m | mov dr, a            ; B = Y; X is offered
    mov k, mem | m9                 ; mul(z1, cx); DP = P_W
    xor a, a
    or a, m
    sub a, ram                      ; A = Z
    jrqm $
    mov dr, b
    jrqm $
    mov dr, a
    jmp done

; ---- 14h, 34h: the three angles after small turns about the body's own axes. Most of the work is between the words. ---------------------------------
; DP goes from cell to cell with the reads and stores: a cell's upper half is chosen freely, its lower half next to the cell before.
G_AZ = 0x00                         ; then Ax, Ay, U, F
G_AX = 0x01
G_AY = 0x02
G_U = 0x03
G_F = 0x04
G_SX = 0x31
G_SM = 0x80                         ; the secant of Ax, then its exponent
G_TM = 0x90                         ; the tangent, then its exponent
G_CY = 0x33                         ; then sin Ay: in U's column, so that XORing DP's upper half goes between
G_NEW_AZ = 0xb1
G_NEW_AX = 0xc2
gyrate:                             ; B = bit 5: 34h
    ; The words come first, one after the other: a host that counts clocks has no more than two between them. L stays in DR.
    ld dp, G_AZ
    jrqm $
    mov mem, dr | dpinc             ; Az; ask for Ax
    jrqm $
    mov mem, dr | or a, dr | dpinc  ; Ax; ask for Ay
    jrqm $
    mov mem, dr | dpinc             ; Ay; ask for U
    jrqm $
    mov mem, dr | dpinc             ; U; ask for F
    jrqm $
    mov mem, dr                     ; F; ask for L
    ld dp, G_SX
    or a, b | mov non, b            ; 34h gives TRIG the angle with its low bit set
    cmp a
    inc a
    call trig                       ; A = cx, B = sx
    mov mem, b | mb | dpdec         ; sx; DP = G_SM
    ld b, 16
    call norm_e_small
    call inv                        ; A = sm, B = se
    mov mem, a | dpinc
    mov mem, b | mb                 ; DP = G_SX
    mov a, mem | mb | dpdec         ; DP = G_SM
    call norm_e_small               ; NORM(sx, se): A = nm, B = te
    mov k, a
    mov l, mem | m1 | dpinc         ; mul(sm, nm); DP = G_TM + 1
    mov mem, b | dpdec
    xor a, a | mov non, a
    or a, m
    mov mem, a | m9 | dpinc         ; DP = G_AX
    xor a, a | dpinc                ; DP = G_AY
    sub a, ram | m3 | dpinc         ; DP = G_CY
    call trig                       ; A = cy, B = sy
    mov mem, a | xor a, a | dpinc
    mov mem, b | xor b, b | m3 | dpdec  ; DP = G_U
    ; P = 2 U cy - 2 F sy
    mov k, mem | m3                 ; U; DP = G_CY
    mov l, mem | dpinc              ; 2 U cy
    or a, n
    or b, m | mov l, mem | m3       ; sy; DP = G_F
    mov k, mem | m8 | dpclr         ; 2 F sy; DP = G_SM
    sub a, n
    sbb b, m
    call norm32                     ; A = pm, B = pe
    mov k, a
    mov l, mem | dpinc              ; mul(pm, sm)
    add b, ram | m8 | dpdec         ; pe + se; DP = G_AZ
    xor a, a | mov non, a
    or a, m
    call tofix
    add a, ram | mb | dpinc         ; DP = G_NEW_AZ
    mov mem, a | mb                 ; DP = G_AX
    ; new Ax = mul(U, sy) + mul(F, cy) + Ax
    mov a, mem
    ld dp, G_U
    mov k, mem | m3 | dpinc         ; U; DP = sin Ay
    mov l, mem | m3                 ; mul(U, sy); DP = G_F
    add a, m | mov k, mem | m3 | dpdec  ; F; DP = G_CY
    mov l, mem                      ; mul(F, cy)
    add a, m | mf | dpdec           ; DP = G_NEW_AX
    mov mem, a | xor a, a | mc | dpinc  ; DP = G_U
    xor b, b | mov non, b
    ; Q = 2 U cy + 2 F sy
    mov k, mem | m3                 ; U; DP = G_CY
    mov l, mem | dpinc              ; 2 U cy
    or a, n
    or b, m | mov l, mem | m3       ; sy; DP = G_F
    mov k, mem | m9 | dpclr         ; 2 F sy; DP = G_TM
    add a, n
    adc b, m
    call norm32                     ; A = qm, B = qe
    mov k, a
    mov l, mem | dpinc              ; mul(qm, tm)
    add b, ram | m9 | dpinc         ; qe + te; DP = G_AY
    xor a, a | mov non, a
    sub a, m
    call tofix
    add a, ram | mb | dpdec         ; all of the new Ay but L; DP = G_NEW_AZ
    mov b, a
    mov a, mem | m7 | dpinc         ; DP = G_NEW_AX
    jrqm $                          ; L is there
    add b, drnf
    mov dr, a
    jrqm $
    mov dr, mem
    jrqm $
    mov dr, b
    jmp done

; ==== 4.4: attitude ================================================================================================================================
; 01h 11h 21h 31h (05h...): S/2 times the rotation of Az, Ay, Ax into matrix A, B, C or the fourth. B = which.
; The chip is wanted idle 133 clocks after Ax, so what does not need Ax is done before Ax is waited for, and each product is made once:
;   h = S >> 1, p = mul(h, cz), q = mul(h, sz), a1 = mul(p, cx), a2 = mul(q, cx), a3 = mul(h, cx), b1, b2, b3 the same with sx
;   row 0: mul(p, cy), -mul(q, cy), mul(h, sy)
;   row 1: a2 + mul(b1, sy), a1 - mul(b2, sy), -mul(b3, cy)
;   row 2: b2 - mul(a1, sy), mul(a2, sy) + b1, mul(a3, cy)
; DP stays in the matrix's own columns (low half 4m + 3 down to 4m + 1, DPDEC walking a row) and the upper half picks the row or a working cell:
; 0 h, 3 p, 8 q, 9 cy, Ah sy, Bh a1 (all at column 1), and 4, 5, 6 the matrix rows 0, 1, 2.
odd:
    shr1 b                          ; bit 1
    jcb x37bf
    shr1 b                          ; x1 x5 x9 xD          ; bit 2
    shr1 b                          ; bit 3
    jcb x9d
x15:
    shl2 b                          ; 4m + 3
    ld trb, 0x40
    add b, trb
    mov dp, b                       ; element (0, 0)
    jrqm $
    mov b, dr                       ; S; ask for Az
    shr1 b | m4 | dpdec             ; h = S >> 1
    mov mem, b                      ; h
    jrqm $
    sub a, dr | mov non, dr         ; -Az (A is 0 from the decode); ask for Ay
    jrqm $
    mov trb, dr                     ; Ay; ask for Ax
    call trig                       ; A = cz, B = sz
    mov k, mem | m3                 ; h
    xor a, a | mov l, a             ; mul(h, cz)
    or a, m | mov l, b              ; p; mul(h, sz)
    xor a, a | mov mem, a | mb      ; p
    or a, m                         ; q
    xor a, a | mov mem, a           ; q
    sub a, trb                      ; -Ay
    call trig                       ; A = cy, B = sy
    mov k, a                        ; cy
    mov l, mem | m1                 ; q: mul(q, cy)
    xor a, a | mov mem, a | ma      ; cy
    sub a, m | mov l, mem | m7 | dpinc          ; (0, 1); p: mul(p, cy)
    xor a, a | mov tr, a            ; TR = (0, 1)
    or a, m | mov k, b              ; (0, 0); sy
    xor a, a | mov mem, a | dpdec   ; (0, 0)
    mov mem, tr | m4                ; (0, 1)
    mov l, mem | m4 | dpdec         ; h: mul(h, sy)
    or a, m                         ; (0, 2)
    xor a, a | mov mem, a | me | dpinc          ; (0, 2)
    mov mem, b                      ; sy
    jrqm $
    sub a, drnf                     ; -Ax
    call trig                       ; A = cx, B = sx
    ; (2, 2) = mul(a3, cy), (1, 2) = -mul(b3, cy)
    xor b, b | mov trb, b | ma      ; TRB = sx
    mov k, a                        ; cx
    mov l, mem | m9                 ; h: a3
    xor a, a | mov tr, a            ; TR = cx
    or a, m | mov k, trb            ; a3; sx: b3
    or b, m | mov k, mem | mf | dpdec           ; b3; cy
    xor a, a | mov l, a             ; mul(a3, cy)
    or a, m | mov l, b              ; (2, 2); mul(b3, cy)
    xor a, a | mov mem, a | m3      ; (2, 2)
    sub a, m                        ; (1, 2)
    xor a, a | mov mem, a | m6 | dpinc          ; (1, 2)
    ; (1, 0) and (2, 1) from a2 and b1
    mov k, trb                      ; sx
    mov l, mem | mb                 ; p: b1
    xor b, b
    or b, m | mov k, tr             ; b1; cx: a1
    or a, m | mov l, mem | m3       ; a1; q: a2
    xor a, a | mov mem, a | m1      ; a1
    or a, m | mov k, mem | mf | dpinc           ; a2; sy
    mov l, b                        ; mul(b1, sy)
    add a, m | mov l, a             ; (1, 0); mul(a2, sy)
    add b, m | mov mem, a | m3 | dpdec          ; (2, 1); (1, 0)
    xor b, b | mov mem, b | me      ; (2, 1)
    ; (1, 1) and (2, 0) from a1 and b2
    mov k, trb                      ; sx
    mov l, mem | m3                 ; q: b2
    or b, m | mov a, mem | m1       ; b2; a1
    mov k, mem | mf                 ; sy
    mov l, b                        ; mul(b2, sy)
    sub a, m | mov l, a             ; (1, 1); mul(a1, sy)
    sub b, m | mov mem, a | m3 | dpinc          ; (2, 0); (1, 1)
    mov mem, b                      ; (2, 0)
    jmp done

; ==== 4.5: the commands that use a matrix =============================================================================================================
; 0Dh 1Dh 2Dh (09h...): word r = mul(M[r][0], x) + mul(M[r][1], y) + mul(M[r][2], z). B = which. TR keeps x, TRB y, L z.
x9d:
    shl2 b                          ; DP = 4m + 3: (0, 0) through `klm`
    mov dp, b | xor b, b
    jrqm $
    mov tr, dr
    mov klm, tr | dpdec
    or a, m
    jrqm $
    mov klm, dr | dpdec             ; (0, 1) y; ask for z
    add a, m | mov trb, l           ; keep y
    jrqm $
    mov klm, drnf | m5              ; (0, 2) z; DP = (1, 2), direct
    add a, m | mov k, mem | m3      ; word 0; (1, 2), L = z; DP = (2, 2)
    or b, m | mov k, mem | m7 | dpinc   ; then (2, 2); DP = (1, 1) through `klm`
    mov dr, a | xor a, a
    or a, m | mov klm, trb | dpinc  ; (1, 1) y; DP = (1, 0)
    add b, m | mov klm, tr | m3     ; (1, 0) x; DP = (2, 0)
    add b, m | mov klm, tr | dpdec  ; (2, 0) x; DP = (2, 1)
    jrqm $
    mov dr, b                       ; word 1
    add a, m | mov klm, trb         ; (2, 1) y
    add a, m
    jrqm $
    mov dr, a                       ; word 2
    jmp done

; 03h 13h 23h: the transpose: word c = mul(M[0][c], f) + mul(M[1][c], l) + mul(M[2][c], u). B = which. TR keeps f, TRB l, L u.
x37bf:
    shr1 b                          ; bit 2
    jcb x7f
    shr1 b                          ; x3 xB          ; bit 3
    jcb xb
x3:
    shl2 b
    mov dp, b | xor b, b
    jrqm $
    mov tr, dr
    mov klm, tr | m1                ; (0, 0) f; DP = (1, 0)
    or a, m
    jrqm $
    mov klm, dr | m3                ; (1, 0) l; DP = (2, 0); ask for u
    add a, m | mov trb, l
    jrqm $
    mov klm, drnf | m4 | dpdec      ; (2, 0) u; DP = (2, 1), direct
    add a, m | mov k, mem | dpdec   ; word 0; (2, 1), L = u; DP = (2, 2)
    or b, m | mov k, mem | m6 | dpinc   ; then (2, 2); DP = (0, 1) through `klm`
    mov dr, a | xor a, a
    or a, m | mov klm, tr | m1      ; (0, 1) f; DP = (1, 1)
    add b, m | mov klm, trb | m1 | dpdec  ; (1, 1) l; DP = (0, 2)
    add b, m | mov klm, tr | m1     ; (0, 2) f; DP = (1, 2)
    jrqm $
    mov dr, b                       ; word 1
    add a, m | mov klm, trb         ; (1, 2) l
    add a, m
    jrqm $
    mov dr, a                       ; word 2
    jmp done

; 0Bh 1Bh 2Bh, and 3Bh = 0Bh: the first row dot v, the exact products added first. B = which.
xb:
    shl2 b
    mov dp, b
    jdplnf $+2
    ld dp, 3                        ; 3Bh
    jrqm $
    mov klm, dr | dpdec
    xor b, b | mov non, b
    or a, n
    jrqm $
    mov klm, dr | or b, m | dpdec   ; ask for z
    add a, n
    adc b, m
    jrqm $
    mov klm, drnf
    add a, n
    adc b, m
    mov dr, b
    jmp done

; ==== 4.6: projection ==============================================================================================================================
; ---- 02h 12h 22h 32h: set the view. B = p. ----------------------------------------------------------------------------------------------------
V_FX = 0x00                         ; then Fy, Fz, Lfe, Les, Aas, Azs
V_LFE = 0x03
V_LES = 0x04
V_AAS = 0x05
V_AZS = 0x06
V_GX = 0x07                         ; the centre
V_GY = 0x08
V_GZ = 0x09
V_CC = 0x0a                         ; the clipped tilt: cosine, sine
V_SC = 0x0b
V_W = 0x0c
V_VOF = 0x0d
V_VVA = 0x0e
V_T = 0x0f

; P[i][c] <- mul(K, L) of what the two loads leave
x2:
    ; What needs the first six words only is done before the seventh is waited for: a host that waits does not see it.
    ld dp, V_FX
    jrqm $
    mov mem, dr | dpinc             ; Fx
    jrqm $
    mov mem, dr | dpinc             ; Fy
    jrqm $
    mov mem, dr | dpinc             ; Fz
    jrqm $
    mov mem, dr | dpinc             ; Lfe
    jrqm $
    mov mem, dr | dpinc             ; Les
    jrqm $
    mov mem, dr                     ; Aas; ask for Azs
    ld dp, S_P                      ; p, still in B
    mov mem, b
    ; Les is kept
    ld dp, V_LES
    mov tr, mem
    ld dp, S_LES
    mov mem, tr
    ; (ca, sa) = TRIG(Aas): q1 = ca, q2 = -sa, q3 = sa, q4 = ca
    ld dp, V_AAS
    xor a, a | mov non, a
    sub a, ram
    call trig
    ld dp, S_Q1
    mov mem, a | dpinc
    xor a, a | mov tr, a            ; TR = ca
    mov mem, b | dpinc              ; q3 = sa
    sub a, b | mov non, b           ; q2 = -sa
    mov mem, a | dpinc
    mov mem, tr                     ; q4 = ca
    ; The matrix, element (i, c) at 70h + 4c + i. Each store goes with the clearing of A for the next product.
    ; Column 0: mul(ca, 32767), mul(sa, 32767), 0.
    mov trb, a                      ; q2
    ld k, 32767
    mov l, tr                       ; ca
    ld dp, S_MATRIX
    xor a, a | mov non, a
    or a, m | mov l, b              ; sa
    mov mem, a | xor a, a | dpinc
    or a, m
    mov mem, a | xor a, a | dpinc
    mov mem, a
    ; (cz, sz) = TRIG(Azs). TR and TRB keep ca and q2 through it.
    ld dp, V_AZS
    jrqm $
    mov mem, drnf
    xor a, a | mov non, a
    sub a, ram
    call trig                       ; A = cz, B = sz
    ld dp, S_SZ
    mov mem, b
    ; (0, 1) = mul(q2, cz), (1, 1) = mul(ca, cz), (2, 2) = mul(cz, 32767)
    ld dp, S_MATRIX + 4
    mov l, a                        ; cz
    mov k, trb
    xor a, a | mov non, a
    or a, m | mov k, tr
    mov mem, a | xor a, a | dpinc
    or a, m
    ld k, 32767
    mov mem, a | xor a, a
    ; (1, 2) = mul(ca, sz), (0, 2) = mul(q2, sz)
    ld dp, S_MATRIX + 10
    or a, m | mov l, b              ; sz
    mov k, tr
    mov mem, a | xor a, a | dpdec
    or a, m | mov k, trb
    mov mem, a | xor a, a | dpdec
    or a, m
    mov mem, a
    ; (2, 1) = mul(-sz, 32767)
    cmp b
    inc b
    ld dp, S_MATRIX + 6
    ld k, 32767
    mov l, b
    xor b, b | mov non, b
    or b, m
    mov mem, b
    ; G = F + mul(column 2, Lfe), E = G - mul(column 2, Les), E kept in 32 bits
.macro CENTRE_AND_EYE i
    mov k, tr                       ; Lfe
    ld dp, S_MATRIX + 8 + \i
    mov l, mem                      ; mul(v, Lfe)
    ld dp, V_FX + \i
    xor a, a | mov non, a
    or a, m
    add a, ram                      ; G
    ld dp, V_GX + \i
    mov mem, a
    mov k, trb                      ; mul(v, Les)
    sub a, m                        ; E
    ld dp, S_EYE + 2 * \i
    mov mem, a | dpinc
    shl1 a                          ; the sign, into CA
    xor b, b | mov non, b
    sbb b, b                        ; B = -CA
    mov mem, b
.endm
    ld dp, V_LFE                    ; TR = Lfe, TRB = Les
    mov tr, mem | dpinc
    mov trb, mem
    CENTRE_AND_EYE 0
    CENTRE_AND_EYE 1
    CENTRE_AND_EYE 2
    ; (zm, ze) = NORM(Gz, 15)
    ld dp, V_GZ
    mov a, mem
    ld b, 15
    call norm_e
    ld dp, S_ZM
    mov mem, a | dpinc
    mov mem, b
    ; lim = TOFIX(INV(NORM(4608 + ze, -11))): 4608 + ze takes two places, so it is half of the reciprocal of 4 * (4608 + ze)
    ld a, 4608
    add a, b | mov non, b
    add a, a | mov non, a
    add a, a | mov non, a
    call inv_core                   ; B = r
    shr1 b                          ; lim
    ; g = |Azs|; clipped where g - lim >= 0: T, w
    ld dp, V_AZS
    xor a, a | mov non, a
    add a, ram
    jnsa0 parameter_size
    cmp a
    inc a
    jnsa0 parameter_size
    ld a, 32767
parameter_size:
    sub a, b | mov non, b           ; n = g - lim
    jsa0 parameter_free
    mov tr, a                       ; n
    xor a, a | mov non, a
    add a, ram                      ; Azs
    jsa0 parameter_up
    xor a, a | mov non, a
    sub a, tr                       ; b = -n
    mov tr, b                       ; T = lim
    jmp parameter_excess
parameter_up:                       ; T = -mul(lim, 32767), b = mul(n, 32767)
    ld k, 32767
    mov l, b
    xor b, b | mov non, b
    sub b, m
    mov l, tr
    mov tr, b
    xor a, a | mov non, a
    or a, m
parameter_excess:                   ; w = 4b + 3
    add a, a | mov non, a
    add a, a | mov non, a
    ld trb, 3
    add a, trb
    jmp parameter_tilt
parameter_free:                     ; T = Azs, w = 0
    mov tr, mem
    xor a, a | mov non, a
parameter_tilt:                     ; TR = T, A = w
    ld dp, V_W
    mov mem, a
    xor a, a | mov non, a
    sub a, tr | mov non, tr
    call trig                       ; A = cc, B = sc
    ld dp, V_CC
    mov mem, a | dpinc
    mov mem, b
    ; (j1m, j1e) = INV(NORM(cc, 0))
    ld b, 0
    call norm_e
    call inv
    ld dp, S_J1M
    mov mem, a | dpinc
    mov mem, b
    ; t = mul(w, 25736 + mul(w, mul(w, 5292))); Vof = -mul(Les, t)
    ld dp, V_W
    xor b, b | mov non, b
    or b, ram | mov k, mem
    jzb parameter_zero_correction
    ld l, 5292
    xor a, a | mov non, a
    or a, m
    mov l, a                        ; mul(w, mul(w, 5292))
    ld a, 25736
    add a, m
    mov l, a
    xor a, a | mov non, a
    or a, m                         ; t
    mov l, a
    ld dp, S_LES
    mov k, mem                      ; mul(Les, t)
    xor a, a | mov non, a
    sub a, m
    ld dp, V_VOF
    mov mem, a
    ; w2 = mul(w, w); u = mul(w2, 10106 + mul(w2, 2598)); c2 = cc + mul(cc, u); lc = mul(Les, c2)
    ld dp, V_W
    mov k, mem
    mov l, mem                      ; w2
    xor a, a | mov non, a
    or a, m
    mov k, a
    ld l, 2598
    ld a, 10106
    add a, m
    mov l, a                        ; mul(w2, ...)
    xor a, a | mov non, a
    or a, m                         ; u
    ld dp, V_CC
    mov k, mem
    mov l, a                        ; mul(cc, u)
    mov a, mem
    add a, m                        ; c2
    jmp parameter_lc
parameter_zero_correction:
    ld dp, V_VOF
    mov mem, b                      ; Vof = 0
    ld dp, V_CC
    mov a, mem                      ; c2 = cc
parameter_lc:
    ld dp, S_LES
    mov k, mem
    mov l, a                        ; mul(Les, c2)
    xor b, b | mov non, b
    or b, m
    ld dp, S_LC
    mov mem, b
    ; (j2m, j2e) = INV(NORM(c2, 0))
    ld b, 0
    call norm_e
    call inv
    ld dp, S_J2M
    mov mem, a | dpinc
    mov mem, b
    ; (am, ae) = INV(NORM(sc, -15)); (nm, ne) = NORM(lc, ae); Vva = TOFIX(-mul(am, nm), ne)
    ld dp, V_SC
    mov a, mem
    ld b, -15
    call norm_e
    call inv                        ; A = am, B = ae
    mov tr, a
    ld dp, S_LC
    xor a, a | mov non, a
    add a, ram
    call norm_e                     ; A = nm, B = ne
    mov k, tr
    mov l, a
    xor a, a | mov non, a
    sub a, m
    call tofix
    ld dp, V_VVA
    mov mem, a
    ; D = TOFIX(mul(j1m, zm), ze + j1e); k = mul(sc, D)
    ld dp, S_J1M
    mov k, mem
    ld dp, S_ZM
    mov l, mem                      ; mul(j1m, zm)
    ld dp, S_J1E
    mov b, mem
    ld dp, S_ZE
    add b, ram
    xor a, a | mov non, a
    or a, m
    call tofix
    mov l, a
    ld dp, V_SC
    mov k, mem                      ; k
    xor a, a | mov non, a
    or a, m
    mov l, a
    ; Cx = mul(sa, k) + Gx, Cy = Gy - mul(ca, k)
    ld dp, V_GX
    mov a, mem | dpinc
    mov b, mem                      ; Gy
    ld dp, S_Q3
    mov k, mem | dpdec              ; mul(sa, k); DP = S_Q1
    add a, m | mov k, mem           ; Cx; mul(ca, k)
    ld dp, S_CX
    mov mem, a | dpinc
    sub b, m                        ; Cy
    mov mem, b
    ld dp, V_VOF
    jrqm $
    mov dr, mem | dpinc             ; V_VVA follows
    jrqm $
    mov dr, mem
    jrqm $
    mov dr, a                       ; Cx
    jrqm $
    mov dr, b                       ; Cy
    jmp done

; ---- 0Ah, and 1Ah 2Ah 3Ah: the raster. B = which. -------------------------------------------------------------------------------------------------
; Each line computes its depth and both scales before presenting An. DP moves along with the reads, and Dn leaves it at the next line number.
R_LINE = 0x00
R_KIND = 0x8b                       ; 0 for 0Ah
R_M = 0x80                          ; m, then x in the next cell
R_C = 0x89                          ; Cn, then Bn: each reached from its q by the XOR 9

; The reciprocal of a size: in: A = a in 4000h..7FFFh. Out: A = r. Uses TR, RP, K, L. Keeps B, TRB, DP. (`inv_core`, in A and in line.)
.macro INV_IN_A
    mov tr, a | xor a, a
    mov k, tr
    ld l, 0x0100                    ; M = a >> 7
    or a, m
    mov rp, a
    mov klr, tr                     ; M = mul(a, r0)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a
    or a, m
    add a, m | mov k, tr
    jnova0 $+2
    ld a, 32767
    mov l, a                        ; M = mul(a, r1)
    ld a, 0x8000
    sub a, m
    mov k, a | xor a, a
    or a, m
    add a, m
    jnova0 $+2
    ld a, 32767
.endm

; If -128 <= A <= 127, move its low byte to the high byte and drop the old sign extension.
; In either case the following normalization loop starts with RP = 1023 minus the shift so far.
.macro NORM_START rp
    mov k, a
    ld trb, 128
    add a, trb
    ld trb, 0xff00
    and a, trb
    mov a, k
    jnza ready\@
    xchg a
    and a, trb
    ld rp, \rp
ready\@:
    ld trb, 0x8000
.endm

; What a screen line's depth gives, for 0Ah (bias 1016) and 0Eh (1015), written out in line with DP moved along with the reads:
;   in:  A = d with its flags, DP = S_ZE
;   out: A = r, INV's mantissa of NORM(d, e); B = x = ie + ze, which is ze + bias - 1022 + n for d shifted n places; DP = S_ZM
; DEPTH_ASIDE is the rest of it, d below 0 or 0, placed out of the way.
.macro DEPTH bias, below, flat, power, back
    mov b, mem | dpdec              ; ze
    ld trb, \bias
    add b, trb
    jza \flat
    ld rp, 1023
    NORM_START 1015
nloop\@:
    add a, a | rpdec
    jova0 nshift\@
    add a, a | rpdec
    jova0 nshift\@
    add a, a | rpdec
    jova0 nshift\@
    add a, a | rpdec
    jnova0 nloop\@
nshift\@:                             ; RP = 1022 - n
    sub b, rp | mov non, rp         ; x
    jnsa0 \below                   ; the overflowing doubling reversed the sign
    shr1 a
    xor a, trb                      ; NORM's mantissa
    INV_IN_A
\back:
.endm

.macro DEPTH_ASIDE bias, below, flat, power, back
\below:
    jza \power                     ; only -32768 doubles to zero on signed overflow
    shr1 a
    xor a, trb                      ; NORM's mantissa
    cmp a
    inc a                           ; -m
    INV_IN_A
    cmp a
    inc a
    jmp \back
\power:                              ; normalized d was -32768; INV clips its size to 32767
    ld a, -16384
    jmp \back
\flat:                               ; d = 0: INV gives (32767, 47)
    ld trb, 47 - \bias
    add b, trb
    ld a, 32767
    jmp \back
.endm

x26ae:
    shr1 b                          ; bit 2
    jcb x6e
    shr1 b                          ; bit 3
    jncb x2
xa:
    ld dp, R_KIND
    mov mem, b | m8 | dpclr         ; DP = R_LINE
    jrqm $
    mov b, drnf
raster_depth:
    ; d = mul(sz, v) + lc; (nm, ne) = NORM(d, 7); r = INV's mantissa; x = ie + ze, which is ze + n - 6 for d shifted n places
    inc b | mov l, b                ; L = v, B = the next line's v: after Dn there are no clocks for it
    mov mem, b | m1                 ; DP = S_SZ
    mov k, mem | dpinc              ; mul(sz, v); DP = S_LC
    mov a, mem | dpinc
    add a, m | dpinc                ; d; DP = S_ZE
    DEPTH 1016, raster_below, raster_flat, raster_power, raster_scale
    ; m = mul(zm, r). Save m and x for the second scale.
    mov k, a | xor a, a
    mov l, mem | m9 | dpclr         ; DP = R_M
    or a, m
    mov mem, a | dpinc
    mov mem, b
    ; s1 = TOFIX(m, x); An = mul(s1, q1), Cn = mul(s1, q3). Keep An in TR.
    call tofix_line
    ld dp, S_Q1
    mov k, a | xor a, a
    mov l, mem | dpinc
    or a, m | mov l, mem | m9       ; An; mul(s1, q3), DP = R_C
    xor a, a | mov tr, a
    or a, m
    mov mem, a | dpclr              ; Cn; DP = R_M
    ; s2 = TOFIX(mul(j2m, m), x + j2e); Bn = mul(s2, q2), Dn = mul(s2, q4).
    mov a, mem | dpinc
    mov b, mem
    ld dp, S_J2M
    mov k, a | xor a, a
    mov l, mem | dpinc
    or a, m
    add b, ram
    call tofix
    ld dp, S_Q2
    mov k, a | xor a, a
    mov l, mem | dpinc
    or a, m | mov l, mem | m9 | dpdec  ; Bn; mul(s2, q4), DP = R_C + 1
    mov mem, a | xor a, a | dpinc   ; Bn; DP = R_KIND
    xor b, b | mov non, b
    add a, ram | dpdec              ; kind, A was 0; DP = R_C + 1
    jnza raster_other
    jrqm $
    mov dr, tr | or b, m            ; An; Dn stays in B
    jrqm $
    mov dr, mem | dpdec             ; Bn
    jrqm $
    mov dr, mem                     ; Cn
    jrqm $
    mov dr, b | m8 | dpclr          ; Dn; DP = R_LINE
    ; A word in place of Dn ends the raster, and the next command byte follows it closely: A holds the decode's mask before the word is there.
    ld a, NOT_A_COMMAND
    jrqm $
    sub b, drnf                     ; the register still holds Dn?
    jzb raster_line
    ld sr, DRC                      ; `done`, without its wait
    ld dr, IDLE_VALUE
    jmp idle
raster_other:                       ; 1Ah 2Ah 3Ah: only An waits; Bn, Cn and Dn follow at 2 clocks each
    jrqm $
    mov dr, tr | or b, m            ; An; Dn stays in B
    jrqm $
    mov dr, mem | dpdec             ; Bn, at 2
    ld trb, 0                       ; a clock
    mov dr, mem                     ; Cn, at 4
    ld trb, 0
    mov dr, b | m8 | dpclr          ; Dn, at 6; DP = R_LINE
    ld trb, 0
    sub b, drnf                     ; a write in between ends it
    jnzb raster_end
    jmp raster_line
raster_end:
    jmp done
raster_line:
    mov b, mem                      ; DP = R_LINE
    jmp raster_depth
    DEPTH_ASIDE 1016, raster_below, raster_flat, raster_power, raster_scale

; ---- 06h 16h 26h 36h: a point on the screen. B = which. ------------------------------------------------------------------------------------------------
; DP goes from cell to cell with the reads and stores, as in 14h: rows 8-F are scratch here. A cell's name says its row, then its place.
O_P = 0x00                          ; the point
O_A = 0xb3                          ; a_0, a_1, a_2: every fourth cell
O_G = 0xd0                          ; (M_i are at 81h, 82h and A3h, their exponents at 91h-93h, f + top at C0h, V at E0h)

; (m, e) of d_i = X_i - E_i, halved. In: A = X_i, B = its sign, DP = the eye's low word. Out: (m, e) in A and B, the exponent one short.
.macro DIFFERENCE cell
    sub a, ram | dpinc              ; low
    sbb b, ram | \cell              ; high
    call norm32
.endm

; A = X_i, B = its sign, for y and z. \hop and \step take DP to the eye's low word.
.macro SIGNED_POINT hop, step
    mov a, mem | \step
    shl1 a | mov tr, a | \hop | dpinc   ; the sign, into CA
    xor b, b | mov non, b
    sbb b, b
    mov a, tr
.endm

; A = mul(m_i, W(top - e_i)), W(n) = 0 from 16 on. B = top - 16; DP = e_i's cell. \hop takes DP to m_i's.
.macro ALIGN hop
    mov a, b
    sub a, ram | \hop               ; n - 16
    jsa0 lookup\@
    ld a, 0                         ; 16 places or more: nothing is left
    jmp aligned\@
lookup\@:
    add a, trb
    xor a, a | mov rp, a
    mov klr, mem
    or a, m
aligned\@:
.endm

; a_c = mul(P[0][c], m_0) + mul(P[1][c], m_1) + mul(P[2][c], m_2). DP = 30h + 4c.
.macro ALONG after
    mov klm, tr | dpinc
    xor b, b | mov non, b
    or b, m | mov klm, trb | dpinc
    add b, m | mov klm, a | dpinc
    add b, m | m8
    mov mem, b | \after             ; a_c
.endm

x6:
    ld dp, O_P
    jrqm $
    mov mem, dr | dpinc             ; ask for y
    jrqm $
    mov mem, dr | dpinc             ; ask for z
    jrqm $
    mov mem, drnf | dpclr
    ; x, with B = the byte's bits 4 and 5 for the upper half of a number that is not negative
    mov a, mem | m2                 ; DP = the eye
    shl1 a | mov tr, a              ; the sign, into CA
    jnca $+2
    ld b, 0xffff
    mov a, tr
    DIFFERENCE ma                   ; DP = 81h
    shr1 a
    inc b
    mov mem, a | m1
    mov mem, b | m9                 ; DP = 01h
    SIGNED_POINT m2, m0
    DIFFERENCE ma                   ; DP = 83h
    shr1 a | dpdec
    inc b
    mov mem, a | m1
    mov mem, b | m9                 ; DP = 02h
    SIGNED_POINT m2, dpinc
    DIFFERENCE m8                   ; DP = A5h
    shr1 a | dpdec
    inc b | dpdec
    mov mem, a | m3
    mov mem, b | dpdec              ; DP = 92h
    ; top = the largest e_i
    mov a, b
    sub a, ram
    jnsa0 $+2
    ld a, 0
    add a, ram | dpdec              ; max(e_1, e_2)
    sub a, ram
    jnsa0 $+2
    ld a, 0
    add a, ram | m2 | dpdec         ; DP = B0h
    mov mem, a | m2 | dpinc         ; top; DP = 91h
    ld trb, 16
    sub a, trb
    mov b, a                        ; top - 16
    ld trb, WEIGHTS + 16
    ALIGN m1                        ; DP = 81h
    mov tr, a | m1 | dpinc          ; m_0
    mov non, trb | dpinc            ; DP = 93h
    ALIGN m3                        ; DP = A3h
    mov mem, a | m3                 ; m_2
    mov non, trb | dpdec            ; DP = 92h
    ALIGN m1                        ; DP = 82h
    mov trb, a | m2 | dpinc         ; m_1; DP = A3h
    mov a, mem | m9 | dpclr         ; m_2; DP = 30h
    ALONG m8 | dpinc
    ALONG m8 | dpinc
    ALONG dpclr                     ; DP = B0h
    ; K = TO32(-a_2, top) + Les (unsigned) + p * 65536, the upper half held in range
    xor a, a | mov non, a
    sub a, b | mov non, b
    mov b, mem
    call to32                       ; A = high, B = low
    ld dp, S_LES
    add b, ram | dpinc              ; DP = S_P
    mov tr, b
    or a, a | mov non, a            ; the overflow flags are A's history: start over
    ld b, 0                         ; (a load keeps the carry)
    adc a, b | mov non, b
    add a, ram | dpdec              ; DP = S_LES
    jnova1 $+2
    mov a, sgn
    mov b, a
    xor a, a | mov non, a
    add a, tr | mov non, tr         ; B:A = K
    call norm32
    call inv                        ; A = im, B = ie
    mov tr, a
    mov a, mem | m8                 ; Les; DP = 9Eh
    mov mem, b                      ; ie
    ld b, 15
    call norm_e                     ; A = lm, B = le
    xor a, a | mov k, a
    mov l, tr                       ; g = mul(im, lm)
    add b, ram | m4 | dpclr         ; f = le + ie; DP = O_G
    or a, m
    mov mem, a | m6                 ; g; DP = B0h
    mov tr, b
    add b, ram | m7                 ; f + top; DP = C0h
    mov mem, b
    mov b, tr
    ld trb, 8
    add b, trb
    call tofix
    mov tr, a                       ; M
    ; V = TOFIX(mul(a_1, g), f + top), H = TOFIX(mul(a_0, g), f + top)
.macro SCREEN c
    ld dp, O_A + 4 * \c
    mov k, mem | m6 | dpclr         ; DP = O_G
    mov l, mem | m1                 ; DP = C0h
    mov b, mem | m2                 ; DP = E0h
    xor a, a | mov non, a
    or a, m
    call tofix
.endm
    SCREEN 1
    mov mem, a                      ; V
    SCREEN 0
    jrqm $
    mov dr, a                       ; H
    jrqm $
    mov dr, mem                     ; V
    jrqm $
    mov dr, tr                      ; M
    jmp done

; TO32(A = v, B = x) -> A = high half, B = low half. v * 2^(x - 15), with three shifts that are not plain.
to32:
    ld trb, 15
    sub b, trb
    jzb to32_whole
    jnsb0 to32_left
    call tofix_right
    jmp to32_whole
to32_left:
    ld trb, 5
    sub b, trb
    jsb0 to32_short_left
    ld trb, 20
    add b, trb
    or a, a | mov non, a
    jza to32_zero
    ld rp, 1023
    call norm
    add b, rp | mov non, rp
    ld trb, -1022 - 15
    add b, trb                      ; B = k = x - n - 15
    jsb0 to32_right
    jzb to32_whole
    ld trb, 5
    sub b, trb
    jnzb $+2
    ld b, -4                        ; a shift of 5 is a shift of 1
    add b, trb
    ld trb, 16
    sub b, trb
    jzb to32_sixteen
    jsb0 $+2
    ld b, -1                        ; 17 is 15
    add b, trb
to32_product:
    dec b
    mov rp, b
    mov klr, a | xor a, a            ; M:N = v' * 2^k
    or a, m
    xor b, b | mov non, b
    or b, n | ret
to32_short_left:
    add b, trb
    jmp to32_product
to32_sixteen:                       ; v' * 65534, or 80010000h
    or a, a | mov non, a
    jsa0 to32_low
    xor b, b | mov non, b
    sub b, a | mov non, a
    sub b, a | mov non, a           ; -2 v', low
    jzb $+2
    dec a                           ; borrow from the high half
    mov non, trb | ret
to32_low:
    ld a, 0x8001
    ld b, 0
    mov non, trb | ret
to32_right:                         ; k < 0
    ld trb, 15
    add b, trb
    jsb0 to32_zero
    mov rp, b
    mov klr, a
    xor b, b | mov non, b
    or b, m
    xor a, a | mov non, a
    add b, b | mov non, b           ; the sign, into CB
    sbb a, a
    shr1 b | ret
to32_whole:
    mov trb, a
    add a, a | mov non, a           ; the sign, into CA
    xor b, b | mov non, b
    sbb b, b
    mov a, b
    mov b, trb
    ret
to32_zero:
    ld a, 0
    ld b, 0
    mov non, trb | ret

; ---- 0Eh 1Eh 2Eh 3Eh: the ground under a screen position. B = n. ---------------------------------------------------------------------------------------
E_V8 = 0x85
E_X = 0x0c
E_H = 0x34                          ; h8
E_M = 0x03                          ; m, then x in the next cell
x6e:
    shr1 b                                  ; bit 3
    jncb x6
xe:
    ld l, 0x0080                    ; N = 256 H once K is loaded
    ld dp, E_H
    jrqm $
    mov k, dr                       ; H; ask for V
    or a, n                         ; A was cleared in the decode
    add a, b | mov non, b           ; + n
    mov mem, a | xor a, a | mb | dpinc  ; DP = E_V8
    jrqm $
    mov k, drnf                     ; V: N = 256 V, and mul(sz, V) as soon as L is sz
    or a, n
    mov mem, a | m9 | dpclr         ; v8; DP = S_SZ
    ; d = mul(sz, V) + lc; (im, ie) = INV(NORM(d, 8)); m = mul(zm, im); x = ie + ze; s1 = TOFIX(m, x), s2 = TOFIX(mul(j1m, m), x + j1e)
    mov l, mem | dpinc              ; sz
    mov a, mem | dpinc              ; lc
    add a, m | dpinc                ; d; DP = S_ZE
    DEPTH 1015, ground_below, ground_flat, ground_power, ground_scale
    mov k, a | xor a, a
    mov l, mem | m1 | dpinc         ; DP = E_M
    or a, m
    mov mem, a | dpinc
    mov mem, b
    call tofix_line
    ; a = mul(h8, s1); X = Cx + mul(a, q1), Y = Cy - mul(q3, a) so far
    mov k, a | xor a, a | m3        ; DP = E_H
    mov l, mem
    or a, m                         ; a
    mov k, a | xor a, a
    ld dp, S_Q1
    mov l, mem | dpinc              ; mul(a, q1)
    or a, m | mov l, mem            ; q3: mul(a, q3)
    ld dp, S_CX
    add a, ram | dpinc
    mov b, mem                      ; Cy
    sub b, m | m1 | dpdec           ; DP = E_X
    mov mem, a | dpinc
    mov mem, b
    ; s2 = TOFIX(mul(j1m, m), x + j1e); b = mul(v8, s2); then + mul(b, q2), + mul(q4, b)
    ld dp, E_M
    mov a, mem | dpinc
    mov b, mem
    ld dp, S_J1M
    mov k, a | xor a, a
    mov l, mem | dpinc
    or a, m
    add b, ram
    call tofix
    mov k, a | xor a, a | m9        ; DP = E_V8
    mov l, mem
    or a, m                         ; b
    mov k, a
    ld dp, S_Q2
    mov l, mem                      ; mul(b, q2)
    ld dp, E_X
    mov a, mem | dpinc
    add a, m | mov b, mem           ; X
    ld dp, S_Q4
    jrqm $
    mov dr, a
    mov l, mem                      ; mul(q4, b)
    add b, m                        ; Y
    jrqm $
    mov dr, b
    jmp done
    DEPTH_ASIDE 1015, ground_below, ground_flat, ground_power, ground_scale

; s1 of 0Ah and 0Eh: TOFIX(A = m, B = x), except that with what a memory test leaves stored (x far below any a view gives) it is mul(m', A(n))
; (4.6.6). Keeps nothing.
tofix_line:
    or b, b | mov non, b
    jnsb0 tofix
    mov trb, b
    add b, b                        ; overflows where x is negative and bit 14 is clear: only then
    mov b, trb
    jnovb0 tofix
    call norm_e                     ; A = m', B = x'
    ld trb, 49 - 15
    add b, trb                      ; k + 49
    mov rp, b                       ; mod 1024
    mov b, rp
    ld trb, ARCCOS_C + ARCCOS_FIRST - ARCCOS
    sub b, trb
    mov rp, b
    mov klr, a
    xor a, a | mov non, a
    or a, m
    mov non, trb | ret

; ==== 4.7: the system commands ======================================================================================================================
; 07h 0Fh memory test, 17h 1Fh dump, 27h 2Fh version, 37h 3Fh dump from word 1. B = bits 4 and 5.
x7f:
    shr1 b                          ; bit 3: 07h is 0Fh
system:
    shr1 b                          ; bit 4
    jcb dump
    shr1 b                          ; bit 5
    jcb version
    ; the memory test: the stored state becomes what section 6 lists
    jrqm $
    mov non, drnf
    ld a, 21845
    ld b, -21846
.macro ROW r
    ld dp, 0x40 + 0x10 * \r + 1
    mov mem, a | dpinc              ; A: 21845, -21846, 21845 along columns 2, 1, 0
    mov mem, b | dpinc
    mov mem, a
    ld dp, 0x40 + 0x10 * \r + 5
    mov mem, b | dpinc
    mov mem, a | dpinc
    mov mem, b
    ld dp, 0x40 + 0x10 * \r + 9
    mov mem, a | dpinc
    mov mem, b | dpinc
    mov mem, a
.endm
    ROW 0
    ROW 1
    ROW 2
    ld dp, S_SZ
    mov mem, a
    ld dp, S_LC
    mov mem, b
    ld dp, S_ZM
    mov mem, b | dpinc
    mov mem, b | dpinc              ; S_J1M
    mov mem, b | dpinc
    mov mem, b | dpinc              ; S_J2M
    mov mem, a | dpinc
    mov mem, a
    ld dp, S_Q1
    mov mem, a | dpinc
    mov mem, a | dpinc
    mov mem, b | dpinc
    mov mem, b
    ld dp, S_CX
    mov mem, a | dpinc
    mov mem, a | dpinc              ; S_CY
    mov mem, b | dpinc              ; S_LES
    mov mem, b                      ; S_P
    ld dp, S_EYE
    mov mem, a | dpinc
    mov mem, a | dpinc
    mov mem, a | dpinc
    mov mem, a | dpinc
    mov mem, a | dpinc
    mov mem, a
.macro COLUMN c, v
    ld dp, S_MATRIX + 4 * \c
    mov mem, \v | dpinc
    mov mem, \v | dpinc
    mov mem, \v
.endm
    COLUMN 0, b
    COLUMN 1, a
    COLUMN 2, b
    ld dr, 0
    jmp done

version:
    jrqm $
    ld dr, ROM_VERSION
    jmp done

dump:                               ; 1,024 words from word 0, or from word 1 with word 0 last. B = bit 5, which is where to start.
    mov a, b
    mov rp, b | inc a
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    ld b, -255                      ; 1 word gone: then two, 255 rounds of four, and the last
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    jrqm $
    mov dr, ro
    mov rp, a | inc a
dump_loop:
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    inc b                           ; one extra instruction after a word: four clocks, the most allowed
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    jrqm $
    mov dr, ro
    mov rp, a | inc a
    jnzb dump_loop
    jrqm $
    mov dr, ro
    jmp done

; ==== 3: the shared operations =========================================================================================================================
; NORM of a word that is not 0: in: A = v, RP = 1023. Out: A = v * 2^n with n the largest shift that still fits, RP = 1022 - n.
; Double until it overflows, then halve back and restore the sign. Keeps B.
norm:
    ld trb, 0x8000
norm_loop:
    add a, a | rpdec
    jova0 norm_end
    add a, a | rpdec
    jova0 norm_end
    add a, a | rpdec
    jova0 norm_end
    add a, a | rpdec
    jnova0 norm_loop
norm_end:
    shr1 a
    xor a, trb | ret

; NORM(v, e): in: A = v, B = e. Out: (A, B) = (v * 2^n, e - n), or (0, 0) for v = 0. Uses K, RP, TRB.
; Gyrate often needs to normalize one tiny trigonometric result. Test the
; first doubling directly for the other result, which is already normalized.
norm_e_small:
    or a, a | mov non, a
    jza norm_of_zero
    ld rp, 1023
    ld trb, 0x8000
    add a, a | rpdec
    jova0 norm_e_undo
    NORM_START 1014
    call norm_loop
    jmp norm_e_count
norm_e_undo:
    shr1 a
    xor a, trb
    jmp norm_e_count

norm_e:
    or a, a | mov non, a
norm_e_checked:
    jza norm_of_zero
    ld rp, 1023
    call norm
norm_e_count:
    add b, rp | mov non, rp
    ld trb, -1022
    add b, trb | ret
norm_of_zero:
    ld b, 0
    mov non, trb | ret

; NORM32: in: B = high half, A = low half. Out: (A, B) = (m, e). Uses TR, TRB, RP, K, L.
norm32:
    or b, b | mov non, b
    jzb norm32_high_zero
    inc b
    jzb norm32_high_ones
    dec b
    ld trb, 0x7fff
    shr1 a
    and a, trb
    mov tr, a                       ; low >> 1, unsigned
    mov a, b
    ld rp, 1023                     ; NORM of the high half, in line
    ; Shifting seven is safe for -256 <= high <= 255.
    mov k, a
    ld trb, 256
    add a, trb
    ld trb, 0xfe00
    and a, trb
    jnza norm32_no_skip
    ld l, 64
    or a, n
    ld rp, 1016
    jmp norm32_sign
norm32_no_skip:
    mov a, k
norm32_sign:
    ld trb, 0x8000
norm32_norm:
    add a, a | rpdec
    jova0 norm32_shift
    add a, a | rpdec
    jova0 norm32_shift
    add a, a | rpdec
    jova0 norm32_shift
    add a, a | rpdec
    jnova0 norm32_norm
norm32_shift:                       ; RP = 1022 - n
    shr1 a
    xor a, trb
    mov klr, tr                     ; M = low >> (16 - n), and nothing for n = 4: a shift of 4 drops the low half
    add a, m | mov b, rp
    ld trb, -991                    ; e = 31 - n
    add b, trb | ret
norm32_high_zero:
    or a, a | mov non, a
    jsa0 norm32_half
    ld b, 15
    jmp norm_e_checked
norm32_half:
    shr1 a
    ld trb, 0x7fff
    and a, trb
    ld b, 16
    ret
norm32_high_ones:
    or a, a | mov non, a
    jsa0 norm32_small_negative
    shr1 a
    ld trb, 0x8000
    or a, trb
    ld b, 16
    ret
norm32_small_negative:
    ld b, 15
    jmp norm_e_checked

; TOFIX(A = m, B = e) -> A. Uses B, TRB, RP, K, L.
tofix:
    ld trb, 15
    sub b, trb                      ; e - 15, as a word
    jsb0 tofix_right
    jzb tofix_done
    ; Up to three doublings cheaply handle small shifts and early saturation.
    add a, a
    jova0 tofix_overflow
    dec b
    jzb tofix_done
    add a, a
    jova0 tofix_overflow
    dec b
    jzb tofix_done
    add a, a
    jova0 tofix_overflow
    dec b
    jzb tofix_done
    ld trb, 16
    sub b, trb
    jnsb0 tofix_far
    add b, trb
    dec b
    mov rp, b
    mov klr, a                      ; M:N = m * 2^(e - 15)
    xor b, b | mov non, b
    or b, n
    shl1 b                          ; CB = the top bit of N
    xor a, a | mov non, a
    adc a, m                        ; 0 exactly when the product is a word
    jnza tofix_saturate
    or a, n
tofix_done:
    mov non, trb | ret
tofix_overflow:                     ; the overflowing doubling reversed the sign
    jnsa0 tofix_negative
    ld a, 32767
    ret
tofix_far:                          ; 16 places or more
    or a, a | mov non, a
    jza tofix_done
tofix_saturate:                     ; by A's sign
    jsa0 $+3
    ld a, 32767
    mov non, trb | ret
tofix_negative:
    ld a, -32767
    ret
tofix_right:
    add b, trb
    jsb0 tofix_zero                 ; 16 places or more
    mov rp, b
    mov klr, a | xor a, a            ; M = floor(m * 2^(e - 15))
    or a, m
    inc a
    jnza $+4
    xor b, b | mov non, b
    or b, n
    jsb0 tofix_done                 ; -1 from -0.5 or nearer to 0 is 0: the shift that normalises m would have been 16
    dec a | ret
tofix_zero:
    ld a, 0
    mov non, trb | ret

; TRIG: in: A = minus the angle, with the flags of that. Out: A = cosine, B = sine. Uses K, L, RP. (An angle below 0 costs no negation of A, one
; above 0 none of the sine: either way the same time.)
trig:
    jsa0 trig_positive              ; -angle below 0: the angle is above 0, or -8000h
    TRIG_CLAMPED
    cmp b
    inc b | ret                     ; the sine of an angle below 0
trig_positive:
    cmp a
    inc a
    TRIG_CLAMPED
    mov non, trb | ret

; INV(A = m, B = e) -> (A, B) = (r, 1 - e); m normalised or 0. Uses TR, TRB, RP, K, L.
inv:
    or a, a | mov non, a
    jza inv_of_zero
    mov trb, b
    jsa0 inv_negative
    call inv_core
    mov a, b
    ld b, 1
    sub b, trb | ret
inv_negative:
    cmp a
    inc a
    inc a
    jsa0 inv_minimum                ; both -32768 and -32767 use a size of 32767
    dec a
    call inv_core
    xor a, a | mov non, a
    sub a, b | mov non, b
    ld b, 1
    sub b, trb | ret
inv_minimum:
    ld a, -16384
    ld b, 1
    sub b, trb | ret
inv_of_zero:
    ld a, 32767
    ld b, 47
    mov non, trb | ret

; The reciprocal of a size: in: A = a in 4000h..7FFFh. Out: B = r. Uses A, TR, RP, K, L. Keeps TRB, DP.
; The start is the data ROM's word at a >> 7; two refinements r <- DOUBLE(mul(8000h - mul(a, r), r)).
inv_core:
    mov tr, a | xor a, a
    mov k, tr
    ld l, 0x0100                    ; M = a >> 7
    or a, m
    mov rp, a
    mov klr, tr                     ; M = mul(a, r0)
    ld b, 0x8000
    sub b, m
    mov k, b | xor b, b             ; M = mul(t, r0)
    or b, m
    add b, m | mov k, tr
    jnovb0 $+2
    ld b, 32767
    mov l, b                        ; M = mul(a, r1)
    ld b, 0x8000
    sub b, m
    mov k, b | xor b, b
    or b, m
    add b, m
    jnovb0 $+2
    ld b, 32767
    mov non, trb | ret
