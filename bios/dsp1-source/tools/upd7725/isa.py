# SPDX-License-Identifier: MPL-2.0
"""Instruction set of the NEC uPD77C25 / uPD7725: the fields of the 24-bit word and their names (data sheet Figures 4 to 6, Tables 5 to 14).

  bit 23 22 21 20 19..16 15  14..13 12..9 8   7..4 3..0
  OP     0  0  [P ] [ALU]  ASL DPL    DPH   RP  SRC  DST      (RT: bit 22 set, same fields, then return)
  JP     1  0  [ BRCH/CND 21..13 ] [ NA 12..2 ] 0 0
  LD     1  1  [ ID 21..6 ] 0 0 [ DST 3..0 ]
"""
P_SELECT = ("ram", "idb", "m", "n")
ALU = ("nop", "or", "and", "xor", "sub", "add", "sbb", "adc", "dec", "inc", "cmp", "shr1", "shl1", "shl2", "shl4", "xchg")
ONE_OPERAND = ("dec", "inc", "cmp", "shr1", "shl1", "shl2", "shl4", "xchg")   # these do not read the P input
ACC = ("a", "b")
DPL = ("dpnop", "dpinc", "dpdec", "dpclr")
SRC = ("trb", "a", "b", "tr", "dp", "rp", "ro", "sgn", "dr", "drnf", "sr", "sim", "sil", "k", "l", "mem")
DST = ("non", "a", "b", "tr", "dp", "rp", "dr", "sr", "sol", "som", "k", "klr", "klm", "l", "trb", "mem")
BRCH = {
    "jmp": 0x100, "call": 0x140,
    "jnca": 0x080, "jca": 0x082, "jncb": 0x084, "jcb": 0x086, "jnza": 0x088, "jza": 0x08A, "jnzb": 0x08C, "jzb": 0x08E,
    "jnova0": 0x090, "jova0": 0x092, "jnovb0": 0x094, "jovb0": 0x096, "jnova1": 0x098, "jova1": 0x09A, "jnovb1": 0x09C, "jovb1": 0x09E,
    "jnsa0": 0x0A0, "jsa0": 0x0A2, "jnsb0": 0x0A4, "jsb0": 0x0A6, "jnsa1": 0x0A8, "jsa1": 0x0AA, "jnsb1": 0x0AC, "jsb1": 0x0AE,
    "jdpl0": 0x0B0, "jdpln0": 0x0B1, "jdplf": 0x0B2, "jdplnf": 0x0B3, "jnsiak": 0x0B4, "jsiak": 0x0B6, "jnsoak": 0x0B8, "jsoak": 0x0BA,
    "jnrqm": 0x0BC, "jrqm": 0x0BE,
}
_BRCH_NAME = {v: k for k, v in BRCH.items()}
PROGRAM_WORDS, DATA_WORDS, RAM_WORDS = 2048, 1024, 256


def _index(table, name, what):
    if name not in table:
        raise ValueError(f"no such {what}: {name}")
    return table.index(name)


def encode_op(alu="nop", acc="a", p="ram", dpl="dpnop", dph=0, rpdec=False, src="trb", dst="non", rt=False):
    if not 0 <= dph <= 15:
        raise ValueError(f"high data pointer mask out of range: {dph}")
    return (int(bool(rt)) << 22 | _index(P_SELECT, p, "P select") << 20 | _index(ALU, alu, "ALU function") << 16
            | _index(ACC, acc, "accumulator") << 15 | _index(DPL, dpl, "low data pointer change") << 13 | dph << 9
            | int(bool(rpdec)) << 8 | _index(SRC, src, "source") << 4 | _index(DST, dst, "destination"))


def encode_jp(cond, na):
    if cond not in BRCH:
        raise ValueError(f"no such branch: {cond}")
    if not 0 <= na < PROGRAM_WORDS:
        raise ValueError(f"address out of range: {na}")
    return 0x800000 | BRCH[cond] << 13 | na << 2


def encode_ld(dst, imm):
    if not -0x8000 <= imm <= 0xFFFF:
        raise ValueError(f"immediate does not fit 16 bits: {imm}")
    return 0xC00000 | (imm & 0xFFFF) << 6 | _index(DST, dst, "destination")


def decode(word):
    """The fields of one instruction word. Raises ValueError for a word no mnemonic gives (unknown branch code, reserved bit set)."""
    if not 0 <= word < 1 << 24:
        raise ValueError(f"not a 24-bit word: {word}")
    if word >> 23 == 0:
        return {"type": "op", "rt": bool(word >> 22 & 1), "p": P_SELECT[word >> 20 & 3], "alu": ALU[word >> 16 & 15], "acc": ACC[word >> 15 & 1],
                "dpl": DPL[word >> 13 & 3], "dph": word >> 9 & 15, "rpdec": bool(word >> 8 & 1), "src": SRC[word >> 4 & 15], "dst": DST[word & 15]}
    if word >> 22 == 2:
        code = word >> 13 & 0x1FF
        if code not in _BRCH_NAME or word & 3:
            raise ValueError(f"no jump instruction is {word:06x}")
        return {"type": "jp", "cond": _BRCH_NAME[code], "na": word >> 2 & 0x7FF}
    if word & 0x30:
        raise ValueError(f"no load instruction is {word:06x}")
    return {"type": "ld", "dst": DST[word & 15], "imm": word >> 6 & 0xFFFF}
