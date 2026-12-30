# SPDX-License-Identifier: MPL-2.0
"""The data ROM: every word comes from a formula here and is made at build time, never committed. Where each table sits is part of the program's
arithmetic (an index is made straight from the number looked up), so the addresses are fixed here and dsp.s uses the same ones.

  gen_tables.py OUT.inc
"""
import math
import sys

POWERS = 0              # 2^j, j = 0..14, then 32767
WEIGHTS = 16            # object projection: how much a coordinate shifted n places keeps
ARCCOS = 32             # arccos(n / 256) in half turns, n = 166..183
ARCCOS_FIRST, ARCCOS_LAST = 166, 183
RECIPROCAL = 128        # 2^22 / (128 + j), j = 0..127: where the reciprocal's two refinements start
ROOT = 256              # 32767 * sqrt(k / 64), k = 16..64; the program reads it at 240 + k, so that k below 16 falls into RECIPROCAL
SINE = 512              # sine of i * pi / 128 at 512 + 2i, cosine at 511 + 2i, i = 0..127
MINUS_HALF_TURN = 767   # cosine and sine of -32768: 767, 768
DOWN = 1022             # 2^n at DOWN - n, n = 0..15, read with what a normalisation's count leaves in RP; none at n = 4 (NORM32's own shift)
SIZE = 1024


def reciprocal_start(j):
    return min(32767, (2 ** 23 // (128 + j) + 1) // 2)


def root_entry(k):
    """floor(32767 * sqrt(k / 64)), but for one entry."""
    return 32510 if k == 63 else math.isqrt(32767 * 32767 * k // 64)


def sine_entry(i):
    return min(32767, math.floor(32768 * math.sin(i * math.pi / 128)))


def cosine_entry(i):
    return min(32767, math.trunc(32768 * math.cos(i * math.pi / 128)))


def arccos_entry(n):
    return math.floor(32768 * math.acos(n / 256) / math.pi + 0.5)


def words():
    """All 1,024 words; what no table uses is 0."""
    rom = [0] * SIZE
    rom[POWERS:POWERS + 16] = [min(32767, 1 << j) for j in range(16)]
    rom[WEIGHTS:WEIGHTS + 16] = [32767] + [1 << (15 - n) for n in range(1, 16)]
    rom[WEIGHTS + 11] = 1
    rom[ARCCOS:ARCCOS + 18] = [arccos_entry(n) for n in range(ARCCOS_FIRST, ARCCOS_LAST + 1)]
    rom[RECIPROCAL:RECIPROCAL + 128] = [reciprocal_start(j) for j in range(128)]
    rom[ROOT:ROOT + 49] = [root_entry(k) for k in range(16, 65)]
    for i in range(128):
        rom[SINE + 2 * i] = sine_entry(i)
        rom[SINE + 2 * i - 1] = cosine_entry(i)
    rom[MINUS_HALF_TURN], rom[MINUS_HALF_TURN + 1] = -32768, 0
    for n in range(16):
        rom[DOWN - n] = 0 if n == 4 else min(32767, 1 << n)
    return [w & 0xFFFF for w in rom]


def render():
    lines = ["; SPDX-License-Identifier: MPL-2.0", "; made by gen_tables.py: do not edit", ".data", ".org 0"]
    rom = words()
    lines += ["    .word " + ", ".join(f"0x{w:04x}" for w in rom[i:i + 8]) for i in range(0, len(rom), 8)]
    lines.append(".code")
    names = ("POWERS", "WEIGHTS", "ARCCOS", "ARCCOS_FIRST", "RECIPROCAL", "ROOT", "SINE", "MINUS_HALF_TURN")
    lines += [f"{name} = {globals()[name]}" for name in names]
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    with open(sys.argv[1], "w") as f:
        f.write(render())
