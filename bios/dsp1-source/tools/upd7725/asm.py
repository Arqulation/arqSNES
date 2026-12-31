#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Assembler for the NEC uPD77C25 / uPD7725 (isa.py has the word layouts). The syntax is in README.md beside this file.

  asm.py SOURCE -o OUT [-D NAME[=VALUE]]... [--symbols FILE]     OUT: 8,192 bytes (program words, then data words, low byte first)
"""
import argparse
import ast
import operator
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from upd7725 import isa  # noqa: E402

MAX_MACRO_DEPTH = 32


class AsmError(Exception):
    pass


class Image:
    def __init__(self):
        self.program = [0] * isa.PROGRAM_WORDS
        self.data = [0] * isa.DATA_WORDS
        self.program_used = 0      # words the source wrote
        self.data_used = 0
        self.program_end = 0       # one past the highest address written
        self.data_end = 0
        self.labels = {}           # program labels
        self.data_labels = {}
        self.constants = {}
        self.files = []

    def to_bytes(self):
        return image_bytes(self.program, self.data)


def image_bytes(program, data):
    return b"".join(w.to_bytes(3, "little") for w in program) + b"".join(w.to_bytes(2, "little") for w in data)


def split_image(blob):
    n = isa.PROGRAM_WORDS * 3
    if len(blob) != n + isa.DATA_WORDS * 2:
        raise ValueError(f"an image is {n + isa.DATA_WORDS * 2} bytes, not {len(blob)}")
    return ([int.from_bytes(blob[i:i + 3], "little") for i in range(0, n, 3)],
            [int.from_bytes(blob[i:i + 2], "little") for i in range(n, len(blob), 2)])


class Line:
    def __init__(self, path, number, text):
        self.path, self.number, self.text = path, number, text

    def error(self, msg):
        return AsmError(f"{self.path}:{self.number}: {msg}")


# ---- expressions ------------------------------------------------------------------------------------------------------------------------------------

_BIN = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod,
        ast.LShift: operator.lshift, ast.RShift: operator.rshift, ast.BitAnd: operator.and_, ast.BitOr: operator.or_, ast.BitXor: operator.xor,
        ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge}
_UNARY = {ast.USub: operator.neg, ast.UAdd: operator.pos, ast.Invert: operator.invert, ast.Not: operator.not_}


def evaluate(text, lookup, line, here=None):
    """An integer expression: numbers (decimal, 0x, $hex, %binary), names, `$` for this address, + - * // % << >> & | ^ ~, comparisons, defined(NAME)."""
    src = re.sub(r"\$([0-9A-Fa-f]+)\b", r"0x\1", text.strip())
    src = re.sub(r"(^|[(\s,+\-*/&|^~=<>])%([01]+)\b", r"\g<1>0b\2", src)
    src = src.replace("$", " _here_ ")
    src = re.sub(r"\b(?!not\b)([A-Za-z_]\w*)", r"_n_\1", src)    # Python's parser reads this, and `await`, `if`, `None` are names here
    try:
        tree = ast.parse(src.strip(), mode="eval").body
    except SyntaxError:
        raise line.error(f"bad expression: {text.strip()}") from None

    def walk(n):
        if isinstance(n, ast.Constant) and type(n.value) is int:
            return n.value
        if isinstance(n, ast.Name):
            name = n.id.removeprefix("_n_")
            if name == "_here_":
                if here is None:
                    raise line.error("`$` has no address here")
                return here
            return lookup(name, line)
        if isinstance(n, ast.BinOp) and type(n.op) in _BIN:
            a, b = walk(n.left), walk(n.right)
            if isinstance(n.op, (ast.FloorDiv, ast.Mod)) and b == 0:
                raise line.error("division by zero")
            return _BIN[type(n.op)](a, b)
        if isinstance(n, ast.UnaryOp) and type(n.op) in _UNARY:
            return int(_UNARY[type(n.op)](walk(n.operand)))
        if isinstance(n, ast.Compare) and len(n.ops) == 1 and type(n.ops[0]) in _BIN:
            return int(_BIN[type(n.ops[0])](walk(n.left), walk(n.comparators[0])))
        raise line.error(f"not an integer expression: {text.strip()}")

    return walk(tree)


def split_top(text, sep):
    """Splits on `sep` outside brackets and quotes."""
    out, depth, quote, last = [], 0, False, 0
    for i, c in enumerate(text):
        if c == '"':
            quote = not quote
        elif quote:
            continue
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
        elif c == sep and depth == 0:
            out.append(text[last:i])
            last = i + 1
    out.append(text[last:])
    return [p.strip() for p in out]


def strip_comment(text):
    quote = False
    for i, c in enumerate(text):
        if c == '"':
            quote = not quote
        elif c == ";" and not quote:
            return text[:i]
    return text


# ---- first pass: includes, macros, conditions, addresses -------------------------------------------------------------------------------------------

class Assembler:
    def __init__(self, defines, include_dirs):
        self.img = Image()
        self.include_dirs = list(include_dirs)
        self.constants = {}                                  # name -> int, or (expression, Line, here) not yet evaluated
        for k, v in (defines or {}).items():
            self.constants[k] = int(v)
        self.items = []                                      # (section, address, Line, statement)
        self.asserts = []
        self.macros = {}
        self.section = "code"
        self.addr = {"code": 0, "data": 0}
        self.taken = {"code": set(), "data": set()}
        self.stack = []                                      # one [this branch is on, a branch was taken, the outer block is on] per open .if
        self.open_files = []
        self.expansions = 0

    # names

    def lookup(self, name, line, pending=()):
        if name in self.img.labels:
            return self.img.labels[name]
        if name in self.img.data_labels:
            return self.img.data_labels[name]
        if name not in self.constants:
            raise line.error(f"unknown name: {name}")
        value = self.constants[name]
        if isinstance(value, tuple):
            if name in pending:
                raise line.error(f"{name} is defined from itself")
            expr, at, here = value
            value = evaluate(expr, lambda n, ln: self.lookup(n, ln, pending + (name,)), at, here)
            self.constants[name] = value
        return value

    def value(self, expr, line, here=None):
        m = re.fullmatch(r"\s*defined\s*\(\s*(\w+)\s*\)\s*", expr)
        if m:
            return int(self.defined(m.group(1)))
        return evaluate(expr, self.lookup, line, here)

    def defined(self, name):
        return name in self.constants or name in self.img.labels or name in self.img.data_labels

    def define(self, name, table, value, line):
        if self.defined(name):
            raise line.error(f"{name} is defined twice")
        table[name] = value

    # source

    def read(self, path, at=None):
        real = os.path.realpath(path)
        if real in self.open_files:
            raise at.error(f"{os.path.basename(path)} includes itself")
        try:
            with open(path, encoding="utf-8") as f:
                text = f.read()
        except OSError as e:
            if at:
                raise at.error(f"cannot read {path}: {e.strerror}") from None
            raise AsmError(f"cannot read {path}: {e.strerror}") from None
        self.img.files.append(path)
        self.open_files.append(real)
        self.feed([Line(path, i + 1, t) for i, t in enumerate(text.splitlines())], 0)
        self.open_files.pop()

    def include(self, arg, line):
        m = re.fullmatch(r'"([^"]+)"', arg)
        if not m:
            raise line.error('.include needs a "file"')
        for d in [os.path.dirname(line.path)] + self.include_dirs:
            path = os.path.join(d, m.group(1))
            if os.path.isfile(path):
                return self.read(path, line)
        raise line.error(f"no such include file: {m.group(1)}")

    def on(self):
        return not self.stack or self.stack[-1][0]

    def condition(self, word, arg, line):
        if word in (".if", ".ifdef", ".ifndef"):
            outer = self.on()
            truth = False
            if outer:
                truth = bool(self.value(arg, line)) if word == ".if" else self.defined(arg) == (word == ".ifdef")
            self.stack.append([outer and truth, truth, outer])
            return
        if not self.stack:
            raise line.error(f"{word} without .if")
        if word == ".endif":
            self.stack.pop()
        else:
            top = self.stack[-1]
            top[0] = top[2] and not top[1]
            top[1] = True

    def feed(self, lines, depth):
        i, opened = 0, len(self.stack)
        while i < len(lines):
            line = lines[i]
            i += 1
            text = strip_comment(line.text).strip()
            head, _, arg = text.partition(" ")
            word, arg = head.lower(), arg.strip()
            if word in (".if", ".ifdef", ".ifndef", ".else", ".endif"):
                self.condition(word, arg, line)
                continue
            if word == ".macro":
                body = []
                while i < len(lines) and strip_comment(lines[i].text).strip().lower() != ".endm":
                    body.append(lines[i])
                    i += 1
                if i == len(lines):
                    raise line.error(".macro without .endm")
                i += 1
                if self.on():
                    name, _, params = arg.partition(" ")
                    if not re.fullmatch(r"[A-Za-z_]\w*", name) or name.lower() in self.macros:
                        raise line.error(f"bad or repeated macro name: {name}")
                    self.macros[name.lower()] = ([p for p in split_top(params, ",") if p], body)
                continue
            if not self.on():
                continue
            if word == ".endm":
                raise line.error(".endm without .macro")
            self.statement(text, line, depth)
        if len(self.stack) != opened:
            raise lines[-1].error(".if without .endif")

    def expand(self, name, arg, line, depth):
        params, body = self.macros[name]
        args = [a for a in split_top(arg, ",")] if arg else []
        if len(args) != len(params):
            raise line.error(f"{name} takes {len(params)} arguments, not {len(args)}")
        if depth >= MAX_MACRO_DEPTH:
            raise line.error(f"macro {name} nests too deep")
        self.expansions += 1
        n = str(self.expansions)

        def sub(text):
            text = text.replace("\\@", n)
            for p, a in sorted(zip(params, args), key=lambda x: -len(x[0])):
                text = text.replace("\\" + p, a)
            return text

        self.feed([Line(line.path, line.number, sub(b.text)) for b in body], depth + 1)

    def place(self, line, count):
        size = isa.PROGRAM_WORDS if self.section == "code" else isa.DATA_WORDS
        start = self.addr[self.section]
        if start + count > size:
            raise line.error(f"the {'program' if self.section == 'code' else 'data'} image is too large: past {size} words")
        for a in range(start, start + count):
            if a in self.taken[self.section]:
                raise line.error(f"address {a} is already written")
            self.taken[self.section].add(a)
        self.addr[self.section] = start + count
        return start

    def statement(self, text, line, depth):
        while True:
            m = re.match(r"([A-Za-z_]\w*):\s*", text)
            if not m:
                break
            table = self.img.labels if self.section == "code" else self.img.data_labels
            self.define(m.group(1), table, self.addr[self.section], line)
            text = text[m.end():]
        if not text:
            return
        m = re.fullmatch(r"(?:\.equ\s+([A-Za-z_]\w*)\s*,|([A-Za-z_]\w*)\s*=(?!=))\s*(.+)", text, re.I)
        if m:
            self.define(m.group(1) or m.group(2), self.constants, (m.group(3), line, self.addr[self.section]), line)
            return
        head, _, arg = text.partition(" ")
        word, arg = head.lower(), arg.strip()
        if word in (".code", ".text"):
            self.section = "code"
        elif word == ".data":
            self.section = "data"
        elif word == ".include":
            self.include(arg, line)
        elif word == ".org":
            to = self.value(arg, line, self.addr[self.section])
            size = isa.PROGRAM_WORDS if self.section == "code" else isa.DATA_WORDS
            if not 0 <= to < size:
                raise line.error(f".org {to} is outside the {size} words")
            self.addr[self.section] = to
        elif word in (".word", ".fill", ".space"):
            if self.section != "data":
                raise line.error(f"{word} belongs in .data")
            args = [a for a in split_top(arg, ",")]
            if word == ".word":
                values = args
            else:
                count = self.value(args[0], line, self.addr["data"])
                if count < 0 or len(args) != (2 if word == ".fill" else 1):
                    raise line.error(f"{word} needs a count" + (" and a value" if word == ".fill" else ""))
                values = [args[1] if word == ".fill" else "0"] * count
            start = self.place(line, len(values))
            for i, v in enumerate(values):
                self.items.append(("data", start + i, line, v))
        elif word == ".assert":
            self.asserts.append((arg, line, self.addr[self.section]))
        elif word == ".error":
            raise line.error(arg.strip('"'))
        elif word in self.macros:
            self.expand(word, arg, line, depth)
        else:
            if self.section != "code":
                raise line.error("an instruction belongs in .code")
            self.items.append(("code", self.place(line, 1), line, text))

    # second pass

    def finish(self):
        if self.stack:
            raise AsmError("an .if is still open")
        img = self.img
        for section, address, line, text in self.items:
            if section == "data":
                v = self.value(text, line, address)
                if not -0x8000 <= v <= 0xFFFF:
                    raise line.error(f"data word does not fit 16 bits: {v}")
                img.data[address] = v & 0xFFFF
            else:
                img.program[address] = self.instruction(text, line, address)
        for name in list(self.constants):
            self.lookup(name, self.constants[name][1] if isinstance(self.constants[name], tuple) else None)
        for arg, line, here in self.asserts:
            parts = split_top(arg, ",")
            if not self.value(parts[0], line, here):
                raise line.error("assertion failed: " + (parts[1].strip('"') if len(parts) > 1 else parts[0]))
        img.constants = dict(self.constants)
        img.program_used, img.data_used = len(self.taken["code"]), len(self.taken["data"])
        img.program_end = max(self.taken["code"], default=-1) + 1
        img.data_end = max(self.taken["data"], default=-1) + 1
        return img

    def target(self, expr, line, address):
        name = expr.strip()
        if name in self.img.data_labels:
            raise line.error(f"{name} is not a program label")
        v = self.value(expr, line, address)
        if not 0 <= v < isa.PROGRAM_WORDS:
            raise line.error(f"jump target out of range: {v}")
        return v

    def instruction(self, text, line, address):
        parts = split_top(text, "|")
        parsed = []
        for part in parts:
            head, _, arg = part.partition(" ")
            parsed.append((head.lower(), [a for a in split_top(arg.strip(), ",")] if arg.strip() else []))
        for word, args in parsed:
            if word in isa.BRCH or word in ("ld", "ldi", ".raw"):
                if len(parsed) != 1:
                    raise line.error(f"{word} stands alone on its line")
                if word in isa.BRCH:
                    self.count(line, word, args, 1)
                    return isa.encode_jp(word, self.target(args[0], line, address))
                if word == ".raw":
                    self.count(line, word, args, 1)
                    v = self.value(args[0], line, address)
                    if not 0 <= v < 1 << 24:
                        raise line.error(f"not a 24-bit word: {v}")
                    return v
                self.count(line, word, args, 2)
                dst = args[0].lower()
                if dst not in isa.DST:
                    raise line.error(f"{dst} is not a destination")
                v = self.value(args[1], line, address)
                if not -0x8000 <= v <= 0xFFFF:
                    raise line.error(f"immediate does not fit 16 bits: {v}")
                return isa.encode_ld(dst, v)
        return self.op(parsed, line)

    def count(self, line, word, args, n):
        if len(args) != n:
            raise line.error(f"{word} takes {n} operand{'s' if n > 1 else ''}, not {len(args)}")

    def op(self, parsed, line):
        f = {}
        move = alu = None
        for word, args in parsed:
            if word == "mov":
                self.count(line, word, args, 2)
                if move:
                    raise line.error("one move per instruction")
                dst, src = args[0].lower(), args[1].lower()
                src = "trb" if src == "non" else src
                if dst not in isa.DST:
                    raise line.error(f"{dst} is not a destination")
                if src not in isa.SRC:
                    raise line.error(f"{src} is not a source")
                move = (dst, src)
            elif word in isa.ALU and not (word == "nop" and not args):
                if alu:
                    raise line.error("one ALU operation per instruction")
                if not args:
                    raise line.error(f"{word} needs an accumulator operand")
                acc = args[0].lower()
                if acc not in isa.ACC:
                    raise line.error(f"{acc} is not an accumulator (a or b)")
                operand = args[1].lower() if len(args) == 2 else None
                if len(args) > 2 or (operand is None and word not in isa.ONE_OPERAND):
                    raise line.error(f"{word} takes an accumulator and one operand")
                alu = (word, acc, operand)
            elif word in isa.DPL[1:]:
                self.once(line, f, "dpl", word, "one change of the low data pointer per instruction")
            elif re.fullmatch(r"m[0-9a-f]", word):
                self.once(line, f, "dph", int(word[1], 16), "one change of the high data pointer per instruction")
            elif word == "rpdec":
                self.once(line, f, "rpdec", True, "one rpdec per instruction")
            elif word in ("ret", "rt"):
                self.once(line, f, "rt", True, "one ret per instruction")
            elif word == "nop":
                pass
            else:
                raise line.error(f"unknown instruction: {word}")
            if word not in ("mov",) and word not in isa.ALU and args:
                raise line.error(f"{word} takes no operand")
        if move:
            f["dst"], f["src"] = move
        if alu:
            word, acc, operand = alu
            f["alu"], f["acc"] = word, acc
            if operand in ("ram", "m", "n"):
                f["p"] = operand
            elif operand == "idb":
                f["p"] = "idb"
                if word != "nop" and not move:
                    raise line.error(f"`{word} {acc}, idb` needs a mov that drives the bus, or name the source register instead")
            elif operand is not None:
                if operand not in isa.SRC:
                    raise line.error(f"{operand} is not a source")
                if move and move[1] != operand:
                    raise line.error(f"one source per instruction: the move reads {move[1]}, the ALU reads {operand}")
                f["p"], f["src"] = "idb", operand
        self.prohibited(f, line)
        return isa.encode_op(**f)

    def once(self, line, f, key, value, msg):
        if key in f:
            raise line.error(msg)
        f[key] = value

    def prohibited(self, f, line):
        src, dst, alu = f.get("src", "trb"), f.get("dst", "non"), f.get("alu", "nop")
        same = {"drnf": "dr"}.get(src, src)
        if dst != "non" and dst == same:
            raise line.error(f"source and destination are the same register: {dst}")
        if dst in ("klr", "klm") and src in ("k", "l"):
            raise line.error(f"{dst} cannot take {src} as its source")
        if alu != "nop" and dst == "mem" and f.get("p", "ram") == "ram":
            raise line.error("an ALU input from ram cannot go with a store to mem")
        if (dst == "dp" and ("dpl" in f or f.get("dph"))) or (dst == "rp" and "rpdec" in f):
            raise line.error(f"the move to {dst} replaces the pointer change")
        if alu != "nop" and dst == f.get("acc"):
            raise line.error(f"the move to {dst} replaces the ALU result")


def _run(load, defines, include_dirs):
    a = Assembler(defines, include_dirs)
    load(a)
    return a.finish()


def assemble_text(text, defines=None, path="<text>", include_dirs=()):
    def load(a):
        lines = [Line(path, i + 1, t) for i, t in enumerate(text.splitlines())]
        if lines:
            a.feed(lines, 0)
    return _run(load, defines, include_dirs)


def assemble_file(path, defines=None, include_dirs=()):
    return _run(lambda a: a.read(path), defines, include_dirs)


def symbols_text(img):
    rows = [f"code {v:04x} {k}" for k, v in img.labels.items()] + [f"data {v:04x} {k}" for k, v in img.data_labels.items()]
    return "".join(r + "\n" for r in sorted(rows))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("-D", action="append", default=[], dest="defines", metavar="NAME[=VALUE]")
    ap.add_argument("-I", action="append", default=[], dest="include_dirs")
    ap.add_argument("--symbols")
    a = ap.parse_args(argv)
    defines = {}
    for d in a.defines:
        name, _, value = d.partition("=")
        defines[name] = int(value or "1", 0)
    try:
        img = assemble_file(a.source, defines, a.include_dirs)
    except AsmError as e:
        print(e, file=sys.stderr)
        return 1
    with open(a.out, "wb") as f:
        f.write(img.to_bytes())
    if a.symbols:
        with open(a.symbols, "w") as f:
            f.write(symbols_text(img))
    print(f"{a.out}: {img.program_used} of {isa.PROGRAM_WORDS} program words, {img.data_used} of {isa.DATA_WORDS} data words")
    return 0


if __name__ == "__main__":
    sys.exit(main())
