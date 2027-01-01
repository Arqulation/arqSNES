/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// Fast mode's GSU recompiler, included by gsu.c. Runs of instructions in the code cache, or in
// the ROM outside it, are compiled to host code that does what the interpreter's loop does,
// instruction by instruction: it stops before an instruction once the GSU is ahead of the S-CPU, steps the clock for each fetch
// with the ROM and RAM buffers, and leaves every register, flag and field as the loop would. A
// block starts with no prefix pending and ends after an instruction that writes R15, or before one
// it doesn't compile, which the interpreter then runs.
//
// Where no code can be made (another CPU, or a system that doesn't allow it), or without gsuJitNative,
// the blocks are rows of small operations instead (gsu_jit/ops/backend.c). They do the same.

#if GSU_NATIVE
#include <sys/mman.h>
#include "codemem.h"
#endif

enum { JIT_CODE_SIZE = 16 << 20, JIT_BLOCK_MAX = 48, JIT_BYTES = 96, JIT_SET_BITS = 13, JIT_TABLE = 4 << JIT_SET_BITS };

bool gsuJitEnabled = true;
bool gsuJitNative = true;
static bool jitOps = !GSU_NATIVE;  // the blocks made so far are operations

static uint8_t* jitCode;
static uint8_t* jitStart;  // past the trampolines
static uint8_t* jitFree;
void (*gsuJitEnter)(const void* code, u64 until);
const uint8_t* gsuJitExit;
const uint8_t* gsuJitExitState;

// What an exit leaves, for one that only names its index: R15, the pipeline, the opcode run before
// (if it was in the block) and the prefix pending.
static struct JitExitInfo {
	u16 pc;
	u16 prefix;  // SFR's B, ALT1 and ALT2 bits
	u8 pipe, last;
	bool hasLast;
	u8 sreg, dreg;
} jitExits[1 << 17];
static u32 jitExitCount;

void gsuJitApplyExit(u32 i) {
	const struct JitExitInfo* x = &jitExits[i];
	gsu.r[15] = x->pc;
	gsu.pipeline = x->pipe;
	if (x->hasLast) {
		gsu.opcode = x->last;
	}
	if (x->prefix | x->sreg | x->dreg) {
		gsu.sfr = (gsu.sfr & ~(1 << SFR_B | 1 << SFR_ALT1 | 1 << SFR_ALT2)) | x->prefix;
		gsu.sreg = x->sreg;
		gsu.dreg = x->dreg;
	}
}

// Blocks by R15 and the pipeline byte they start with, and the clock speed and multiplier they were
// made for. Each keeps the bytes it was made from: it runs while they are in valid lines of the
// cache, wherever CBR has put them, so a cache flushed and filled again finds its blocks.
// Four ways to a set. Blocks time things otherwise than the interpreter, so whether one runs must
// follow from the GSU's state alone: a block is made the first time its start is reached.
static struct JitEntry {
	const void* code;  // NULL: not made yet
	u32 gen;
	u32 checked;  // the cache epoch its bytes were last found in the cache in
	u16 pc;
	u16 count;  // times reached before it was made
	u8 pipe;
	bool clsr, ms0;
	u8 length;  // the program's bytes from pc on that the block fetches
	u8 lines;   // which cache lines it could reach are valid (jitLines); 0 for a block in the ROM
	u8 pbr;     // a block in the ROM: its bank, and where the cache is, which it stops short of
	u16 cbr;
} jitTable[JIT_TABLE];
static u8 jitVictim[1 << JIT_SET_BITS];
static u8 jitBytes[JIT_TABLE][JIT_BYTES];
// A block's code where none can be made: the first instruction is left to the interpreter.
static const u8 jitNone;
// Bumped when the code buffer starts again, which drops every block.
static u32 jitGen = 1;
// Bumped when lines of the cache are flushed, written or filled: until then, bytes found in it stay.
static u32 jitEpoch = 1;
// Bumped when the cache is flushed or moved, or the clock speed or multiplier changes: chains hold
// until then, but one to a block in the cache is dropped when a line the block could reach is filled
// or written (jitLineSlots).
u32 gsuJitChainEpoch = 1;
enum { JIT_LINE_SLOTS = 256 };
static struct JitSlot* jitLineSlots[32][JIT_LINE_SLOTS];
static u32 jitLineSlotCount[32];  // more than JIT_LINE_SLOTS: some weren't kept

static void gsuJitInvalidate(void) {
	jitEpoch++;
	gsuJitChainEpoch++;
	memset(jitLineSlotCount, 0, sizeof(jitLineSlotCount));
}

struct JitSlot* gsuJitLastSlot;

// The registers below R14 whose marks (gsu.modified) were set as blocks were made, which then leave them
// out: nothing clears those marks but power and a state loaded.
static u32 jitMarked;

// Every block dropped: the state they were made against is gone.
static void gsuJitDrop(void) {
	gsuJitInvalidate();
	jitGen++;
	jitMarked = 0;
}

// After a state is loaded. The blocks stay, for run-ahead and rollback, which load one every frame: each
// is for the clock speed, multiplier and banks it was made with, and is held against the cache's bytes
// again before it next runs. They go if a mark they leave out isn't set in the state.
static void gsuJitLoaded(void) {
	gsuJitInvalidate();
	gsuJitLastSlot = NULL;
	for (u32 n = 0; n < 14; ++n) {
		if ((jitMarked >> n & 1) && !gsu.modified[n]) {
			gsuJitDrop();
			break;
		}
	}
}

static struct JitSlot jitSlots[1 << 16];
static u32 jitSlotCount;

static void gsuJitLine(u32 line) {
	jitEpoch++;
	u32 count = jitLineSlotCount[line];
	if (count > JIT_LINE_SLOTS) {
		gsuJitChainEpoch++;
		memset(jitLineSlotCount, 0, sizeof(jitLineSlotCount));
		return;
	}
	for (u32 i = 0; i < count; ++i) {
		jitLineSlots[line][i]->epoch = 0;
	}
	jitLineSlotCount[line] = 0;
}

// A chain made to the block in the cache at offset, dropped with any line the block could reach.
static void jitLinkLines(struct JitSlot* slot, u32 offset) {
	u32 last = offset + JIT_BYTES - 1 < 511 ? offset + JIT_BYTES - 1 : 511;
	for (u32 line = offset >> 4; line <= last >> 4; ++line) {
		u32 n = jitLineSlotCount[line]++;
		if (n < JIT_LINE_SLOTS) {
			jitLineSlots[line][n] = slot;
		}
	}
}

struct Emitter gsuJitE;

// SFR's value register while blocks run; C functions find it in memory.
#define J_SFRV 6

// An instruction a block calls out for, with its state in memory, run as the interpreter runs it.
static void jitOne(u32 opcode) {
	u32 n;
	gsu.opcode = opcode;
	switch (opcode) {
#define GSU_CLOCK gsu.th.clock
#define GSU_PIPELINE gsu.pipeline
#include "gsu_ops.inc"
#undef GSU_CLOCK
#undef GSU_PIPELINE
	}
next:
	if (gsu.modified[14]) {
		gsu.modified[14] = false;
		updateROMBuffer();
	}
}

// What the loop would have at the top of an instruction.
struct JitState {
	u32 pc;      // R15, the address the next byte is fetched from
	u8 pipe;     // the instruction to run
	int last;    // the opcode run before it (-1: none in this block)
	bool b, alt1, alt2;
	u32 sreg, dreg;
};

static struct JitFront {
	struct JitState s;
	bool clsr;
	// Exits waiting to be made: where they branch from and the state they leave.
	struct {
		uint8_t* site;
		struct JitState s;
	} exits[JIT_BLOCK_MAX * 2 + 4];
	u32 exitCount;
	u32 pending;  // clocks not given to the clock and the buffers yet
	u32 start;    // the block's first R15
	u8 startPipe;
	const uint8_t* startCode;
	u32 fetched;  // how many bytes from start on it fetches
	bool rom;     // fetched from the ROM, outside the cache
	bool romIdle; // no ROM buffer read pending: set by a fetch's wait, until R14 is written or jitOne runs
	// A block is made twice: the first time only finds which flags each instruction sets and reads, so
	// the second leaves out the flags no instruction reads before another sets them.
	bool scan;
	u32 index;  // the instruction being made
	u16 sets[JIT_BLOCK_MAX], reads[JIT_BLOCK_MAX], live[JIT_BLOCK_MAX];
} jf;

static u8 jitRomByte(u32 address) {
	u32 rom = gsu.pbr << 16 | (u16) address;
	return romAt(gsu.pbr < 0x40 ? ((rom & 0x3f0000) >> 1) | (rom & 0x7fff) : rom);
}

// A byte of the program, if it is in a valid line of the cache, and no further than a block keeps.
static bool jitByte(u32 address, u8* byte) {
	u32 offset = (u16) (address - gsu.cbr);
	u32 index = (u16) (address - jf.start);
	if (jf.rom) {
		if (offset < 512 || index >= JIT_BYTES) {
			return false;
		}
		*byte = jitRomByte(address);
		return true;
	}
	if (offset >= 512 || !gsu.cacheValid[offset >> 4] || index >= JIT_BYTES || (u16) (jf.start - gsu.cbr) + index >= 512) {
		return false;
	}
	*byte = gsu.cache[offset];
	return true;
}

// A byte the block fetches, counted in what it keeps.
static u8 jitFetch(u32 address) {
	u8 byte = 0;
	jitByte(address, &byte);
	u32 index = (u16) (address - jf.start) + 1;
	jf.fetched = index > jf.fetched ? index : jf.fetched;
	return byte;
}

static bool jitClean(const struct JitState* s) {
	return !s->b && !s->alt1 && !s->alt2 && !s->sreg && !s->dreg;
}

static void jitExitLater(uint8_t* site, const struct JitState* s) {
	jf.exits[jf.exitCount].site = site;
	jf.exits[jf.exitCount].s = *s;
	jf.exitCount++;
}

static void jitStep(u32 clocks) {
	jf.pending += clocks;
}

enum { JIT_FLAGS = 1u << SFR_S | 1u << SFR_Z | 1u << SFR_CY | 1u << SFR_OV };

// Whether flags in mask, which the instruction being made sets, are read before they are set again.
static bool jitFlagsLive(u32 mask) {
	if (jf.scan) {
		jf.sets[jf.index] |= mask;
		return true;
	}
	return (jf.live[jf.index] & mask) != 0;
}

// The flags an instruction reads: the branches, rol, ror, adc and sbc. Those made as a call to C read
// none.
static u32 jitFlagReads(const struct JitState* s) {
	u8 op = s->pipe;
	if (op >= 0x05 && op <= 0x0f) {
		return JIT_FLAGS;
	}
	if (op == 0x04 || op == 0x97 || (op >> 4 == 5 && s->alt1) || (op >> 4 == 6 && s->alt1 && !s->alt2)) {
		return 1u << SFR_CY;
	}
	return 0;
}

// Instructions made as a call to C: plot, rpix, color, cmode, getb, getc, ramb, romb, the RAM loads and
// stores but lm/sm/lms/sms, and sbk. None writes R15 or fetches.
static bool jitCalled(const struct JitState* s) {
	u8 op = s->pipe;
	if (op == 0x4c) {
		return !s->alt1 || s->dreg != 15;
	}
	if (op == 0x4e || op == 0xdf || op == 0x90 || (op >= 0x30 && op <= 0x3b)) {
		return true;
	}
	return (op == 0xef || (op >= 0x40 && op <= 0x4b)) && s->dreg != 15;
}

// Whether an instruction can be compiled, and its operand bytes are in the cache.
static bool jitSupported(const struct JitState* s) {
	u8 op = s->pipe, x;
	u32 n = op & 15;
	if (jitCalled(s)) {
		return true;
	}
	switch (op >> 4) {
	case 0x0:
		if (op == 0x01 || op == 0x03 || op == 0x04) {
			return s->dreg != 15;
		}
		if (op >= 0x05) {
			return jitByte(s->pc + 1, &x);
		}
		return false;
	case 0x1:
		return !s->b || n != 15;
	case 0x2:
		return true;
	case 0x3:
		return op == 0x3c || op >= 0x3d;
	case 0x4:
		return (op == 0x4d || op == 0x4f) && s->dreg != 15;
	case 0x5:
	case 0x6:
		return s->dreg != 15;
	case 0x7:
	case 0xc:
		return s->dreg != 15;
	case 0x8:
		return s->dreg != 15;
	case 0x9:
		if (op >= 0x91 && op <= 0x94) {
			return true;
		}
		if (op >= 0x98 && op <= 0x9d) {
			return !s->alt1;
		}
		return (op == 0x95 || op == 0x96 || op == 0x97 || op == 0x9e || op == 0x9f) && s->dreg != 15 && !(op == 0x9f && s->alt1 && s->dreg == 4);
	case 0xa:
		return n != 15 && jitByte(s->pc + 1, &x);
	case 0xb:
		return !s->b || s->dreg != 15;
	case 0xd:
	case 0xe:
		return n != 15;
	case 0xf:
		return (n != 15 || (!s->alt1 && !s->alt2)) && jitByte(s->pc + 1, &x) && jitByte(s->pc + 2, &x);
	}
	return false;
}

static void jitRegsReset(struct JitState* s) {
	s->b = s->alt1 = s->alt2 = false;
	s->sreg = s->dreg = 0;
}

static void jitColor(u32 v) {
	gsu.colr = color(v);
}

static void jitCmode(u32 v) {
	setPOR(v);
}

// SYNC_ROM_BUFFER's wait, the clock in memory.
static void jitRomWait(void) {
	stepBalanced(gsu.romcl);
}

// lm and lms after their operands: the word at the address (v's low half) in the RAM, into Rn (v >> 16).
static void jitLoad(u32 v) {
	u32 n = v >> 16, address = v & 0xffff;
	if (gsu.ramcl) {
		stepBalanced(gsu.ramcl);
	}
	readBalanced(0x700000 + (gsu.rambr << 16) + address);
	gsu.lo = gsu.result;
	readBalanced(0x700000 + (gsu.rambr << 16) + (address ^ 1));
	gsu.r[n] = (u8) gsu.result << 8 | gsu.lo;
	if (n != 14) {
		gsu.modified[n] = true;
	}
}

// sm and sms after their operands: Rn to the RAM through the buffer, a byte at a time.
static void jitStore(u32 v) {
	u32 n = v >> 16, address = v & 0xffff;
	for (u32 i = 0; i < 2; ++i) {
		if (gsu.ramcl) {
			stepBalanced(gsu.ramcl);
		}
		gsu.ramcl = gsu.clsr ? 5 : 6;
		gsu.ramar = address ^ i;
		gsu.ramdr = gsu.r[n] >> (i * 8);
	}
}

// ldw and ldb (v & 0x100): the word or byte at R[v & 15] in the RAM, into R[v >> 4 & 15].
static void jitLoadAt(u32 v) {
	u32 d = v >> 4 & 15;
	gsu.ramaddr = gsu.r[v & 15];
	if (gsu.ramcl) {
		stepBalanced(gsu.ramcl);
	}
	readBalanced(0x700000 + (gsu.rambr << 16) + gsu.ramaddr);
	u32 value = (u8) gsu.result;
	if (!(v & 0x100)) {
		readBalanced(0x700000 + (gsu.rambr << 16) + (gsu.ramaddr ^ 1));
		value |= (u8) gsu.result << 8;
	}
	gsu.r[d] = value;
	if (d != 14) {
		gsu.modified[d] = true;
	}
}

// stw, stb (v & 0x200) and sbk (v & 16): R[v >> 5 & 15] to the RAM through the buffer, at R[v & 15] or,
// for sbk, where the last access was.
static void jitStoreAt(u32 v) {
	if (!(v & 16)) {
		gsu.ramaddr = gsu.r[v & 15];
	}
	u32 value = gsu.r[v >> 5 & 15];
	for (u32 i = 0; i < (v & 0x200 ? 1u : 2u); ++i) {
		if (gsu.ramcl) {
			stepBalanced(gsu.ramcl);
		}
		gsu.ramcl = gsu.clsr ? 5 : 6;
		gsu.ramar = gsu.ramaddr ^ i;
		gsu.ramdr = value >> (i * 8);
	}
}

// plot when a row of the pixel cache is flushed first, then R1 + 1.
static void jitPlotFlushing(void) {
	plotBalanced(gsu.r[1], gsu.r[2]);
	gsu.r[1]++;
	gsu.modified[1] = true;
}

// A block that is plot then loop back to its own start: the turns that loop back again, run here as
// the block would run them, until the run's end. The block makes the last turn itself.
static u32 jitPlot(void);

static void jitPlotLoop(u32 start) {
	const u32 fetch = gsu.clsr ? 1 : 2;
	const u64 until = runUntil;
	bool turned = false;
	while (gsu.th.clock <= until && gsu.r[12] != 1 && gsu.r[13] == start) {
		stepBalanced(fetch);
		if (jitPlot()) {
			gsu.r[1]++;
			gsu.modified[1] = true;
		} else {
			jitPlotFlushing();
		}
		stepBalanced(fetch);
		gsu.r[12]--;
		gsu.modified[12] = true;
		turned = true;
	}
	if (turned) {
		SET_FLAG(SFR_S, gsu.r[12] & 0x8000);
		SET_FLAG(SFR_Z, 0);
		gsu.opcode = 0x3c;
	}
}

// plot as plotBalanced does it when no row of the pixel cache is flushed; 0, with nothing done, when
// one would be.
static u32 jitPlot(void) {
	u32 x = gsu.r[1] & 0xff, y = gsu.r[2] & 0xff;
	if (!gsu.por.transparent) {
		if (gsu.scmr.md == 3) {
			if (gsu.por.freezehigh ? (gsu.colr & 0x0f) == 0 : gsu.colr == 0) {
				return 1;
			}
		} else if ((gsu.colr & 0x0f) == 0) {
			return 1;
		}
	}
	u32 c = gsu.colr;
	if (gsu.por.dither && gsu.scmr.md != 3) {
		if ((x ^ y) & 1) {
			c >>= 4;
		}
		c &= 0x0f;
	}
	u32 bit = (x & 7) ^ 7;
	if ((u16) ((y << 5) + (x >> 3)) != gsu.pixelcache[0].offset || (gsu.pixelcache[0].bitpend | 1 << bit) == 0xff) {
		return 0;
	}
	gsu.pixelcache[0].data[bit] = c;
	gsu.pixelcache[0].bitpend |= 1 << bit;
	return 1;
}

static const u8 jitBranchBit[16] = { [0x8] = SFR_Z, [0x9] = SFR_Z, [0xa] = SFR_S, [0xb] = SFR_S, [0xc] = SFR_CY, [0xd] = SFR_CY, [0xe] = SFR_OV, [0xf] = SFR_OV };

// Each copy of gsu_jit_make.inc has its own functions, and its backend's under the name gsuEmit....
#define jitSfrOut MADE(jitSfrOut)
#define jitSfrIn MADE(jitSfrIn)
#define jitWritePrefix MADE(jitWritePrefix)
#define jitWriteState MADE(jitWriteState)
#define jitExitStub MADE(jitExitStub)
#define jitExitTo MADE(jitExitTo)
#define jitExitR15 MADE(jitExitR15)
#define jitFetchStep MADE(jitFetchStep)
#define jitFlush MADE(jitFlush)
#define jitReadR MADE(jitReadR)
#define jitMark MADE(jitMark)
#define jitWriteR MADE(jitWriteR)
#define jitSetR MADE(jitSetR)
#define jitEndR14 MADE(jitEndR14)
#define jitSetFlags MADE(jitSetFlags)
#define jitSZ MADE(jitSZ)
#define jitFlagIf MADE(jitFlagIf)
#define jitDR MADE(jitDR)
#define jitPipe MADE(jitPipe)
#define jitOperand MADE(jitOperand)
#define jitGoTo MADE(jitGoTo)
#define jitClocked MADE(jitClocked)
#define jitCallOut MADE(jitCallOut)
#define jitRomDone MADE(jitRomDone)
#define jitTimedCall MADE(jitTimedCall)
#define jitRam MADE(jitRam)
#define jitBranchWhole MADE(jitBranchWhole)
#define jitWhole MADE(jitWhole)
#define jitInstruction MADE(jitInstruction)
#define jitCompile MADE(jitCompile)
#define gsuEmitMov(...) PICK(Mov)(__VA_ARGS__)
#define gsuEmitMovI(...) PICK(MovI)(__VA_ARGS__)
#define gsuEmitLd(...) PICK(Ld)(__VA_ARGS__)
#define gsuEmitSt(...) PICK(St)(__VA_ARGS__)
#define gsuEmitStI(...) PICK(StI)(__VA_ARGS__)
#define gsuEmitAlu(...) PICK(Alu)(__VA_ARGS__)
#define gsuEmitAluI(...) PICK(AluI)(__VA_ARGS__)
#define gsuEmitShift(...) PICK(Shift)(__VA_ARGS__)
#define gsuEmitExt(...) PICK(Ext)(__VA_ARGS__)
#define gsuEmitMul(...) PICK(Mul)(__VA_ARGS__)
#define gsuEmitSetNe0(...) PICK(SetNe0)(__VA_ARGS__)
#define gsuEmitSetEq0(...) PICK(SetEq0)(__VA_ARGS__)
#define gsuEmitBranchZ(...) PICK(BranchZ)(__VA_ARGS__)
#define gsuEmitBranchNZ(...) PICK(BranchNZ)(__VA_ARGS__)
#define gsuEmitPatchHere(...) PICK(PatchHere)(__VA_ARGS__)
#define gsuEmitPatchTo(...) PICK(PatchTo)(__VA_ARGS__)
#define gsuEmitDeadline(...) PICK(Deadline)(__VA_ARGS__)
#define gsuEmitExitInfo(...) PICK(ExitInfo)(__VA_ARGS__)
#define gsuEmitClockAdd(...) PICK(ClockAdd)(__VA_ARGS__)
#define gsuEmitCallI(...) PICK(CallI)(__VA_ARGS__)
#define gsuEmitCallR(...) PICK(CallR)(__VA_ARGS__)
#define gsuEmitCallV(...) PICK(CallV)(__VA_ARGS__)
#define gsuEmitJump(...) PICK(Jump)(__VA_ARGS__)
#define gsuEmitJumpExit(...) PICK(JumpExit)(__VA_ARGS__)
#define gsuEmitJumpTo(...) PICK(JumpTo)(__VA_ARGS__)
#define gsuEmitChain(...) PICK(Chain)(__VA_ARGS__)
#define gsuEmitBranchEqI(...) PICK(BranchEqI)(__VA_ARGS__)
#define gsuEmitClockOut(...) PICK(ClockOut)(__VA_ARGS__)
#define gsuEmitClockIn(...) PICK(ClockIn)(__VA_ARGS__)
#define gsuEmitFlush(...) PICK(Flush)(__VA_ARGS__)

#if GSU_NATIVE
#define OPS 0
#define MADE(name) name##Native
#define PICK(name) gsuEmit##name
#include "gsu_jit_make.inc"
#undef OPS
#undef MADE
#undef PICK
#endif
#define OPS 1
#define MADE(name) name##Ops
#define PICK(name) gsuOps##name
#include "gsu_jit_make.inc"
#undef jitSfrOut
#undef jitSfrIn
#undef jitWritePrefix
#undef jitWriteState
#undef jitExitStub
#undef jitExitTo
#undef jitExitR15
#undef jitFetchStep
#undef jitFlush
#undef jitReadR
#undef jitMark
#undef jitWriteR
#undef jitSetR
#undef jitEndR14
#undef jitSetFlags
#undef jitSZ
#undef jitFlagIf
#undef jitDR
#undef jitPipe
#undef jitOperand
#undef jitGoTo
#undef jitClocked
#undef jitCallOut
#undef jitRomDone
#undef jitTimedCall
#undef jitRam
#undef jitBranchWhole
#undef jitWhole
#undef jitInstruction
#undef jitCompile
#undef gsuEmitMov
#undef gsuEmitMovI
#undef gsuEmitLd
#undef gsuEmitSt
#undef gsuEmitStI
#undef gsuEmitAlu
#undef gsuEmitAluI
#undef gsuEmitShift
#undef gsuEmitExt
#undef gsuEmitMul
#undef gsuEmitSetNe0
#undef gsuEmitSetEq0
#undef gsuEmitBranchZ
#undef gsuEmitBranchNZ
#undef gsuEmitPatchHere
#undef gsuEmitPatchTo
#undef gsuEmitDeadline
#undef gsuEmitExitInfo
#undef gsuEmitClockAdd
#undef gsuEmitCallI
#undef gsuEmitCallR
#undef gsuEmitCallV
#undef gsuEmitJump
#undef gsuEmitJumpExit
#undef gsuEmitJumpTo
#undef gsuEmitChain
#undef gsuEmitBranchEqI
#undef gsuEmitClockOut
#undef gsuEmitClockIn
#undef gsuEmitFlush
#undef OPS
#undef MADE
#undef PICK

// The memory for blocks, when there is none yet. Where the system won't have it run, they are operations.
static bool jitReserve(void) {
	if (jitCode) {
		return true;
	}
#if GSU_NATIVE
	jitOps = !gsuJitNative;
	if (!jitOps) {
		jitCode = mmap(NULL, JIT_CODE_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, CODEMEM_FLAGS, -1, 0);
		if (jitCode == MAP_FAILED) {
			jitCode = NULL;
			jitOps = true;
		}
	}
#endif
	if (jitOps) {
		jitCode = malloc(JIT_CODE_SIZE);
	}
	if (!jitCode) {
		gsuJitEnabled = false;
		return false;
	}
	gsuJitE = (struct Emitter) { jitCode, jitCode, jitCode + JIT_CODE_SIZE };
#if GSU_NATIVE
	if (!jitOps) {
		codeMemWrite();
		gsuEmitTrampolines();
		codeMemRun();
		gsuEmitFlush(jitCode, gsuJitE.p);
	}
#endif
	if (jitOps) {
		gsuOpsTrampolines();
	}
	jitStart = jitCode + (((gsuJitE.p - jitCode) + 15) & ~15);
	jitFree = jitStart;
	return true;
}

// Kept out of the loop that runs the blocks, which is slower with this inside.
static __attribute__((noinline)) const void* jitCompile(u32 pc, u8 pipe) {
	if (!jitReserve()) {
		return NULL;
	}
#if GSU_NATIVE
	if (!jitOps) {
		codeMemWrite();
		const void* code = jitCompileNative(pc, pipe);
		codeMemRun();
		return code;
	}
#endif
	return jitCompileOps(pc, pipe);
}

// Whether the length bytes of the program at pc are in valid lines of the cache, and are these.
static bool jitInCache(u32 pc, u32 length, const u8* bytes) {
	u32 offset = (u16) (pc - gsu.cbr);
	if (offset + length > 512) {
		return false;
	}
	for (u32 line = offset >> 4; line <= (offset + length - 1) >> 4; ++line) {
		if (!gsu.cacheValid[line]) {
			return false;
		}
	}
	return !memcmp(&gsu.cache[offset], bytes, length);
}

// The valid lines among those a block from offset could reach, 0xff if all are. A block stops where
// they do, so blocks are kept for each set: its extent depends only on the state it is entered in.
static u32 jitValid, jitValidEpoch;

static u8 jitLines(u32 offset) {
	if (jitValidEpoch != jitEpoch) {
		jitValidEpoch = jitEpoch;
		jitValid = 0;
		for (u32 line = 0; line < 32; ++line) {
			jitValid |= (u32) gsu.cacheValid[line] << line;
		}
	}
	u32 last = offset + JIT_BYTES - 1 < 511 ? offset + JIT_BYTES - 1 : 511;
	u32 all = (1u << ((last >> 4) - (offset >> 4) + 1)) - 1;
	u32 mask = jitValid >> (offset >> 4) & all;
	return mask == all ? 0xff : (u8) mask;
}

// An instruction the interpreter runs outside the cache: no block comes next for an exit to chain to.
static inline void gsuJitPass(void) {
	gsuJitLastSlot = NULL;
}

// Runs a block for R15 and the pipeline, if there is one or can be; false if not.
static bool gsuJitRun(u32 pc, u8 pipe, u64 until) {
	struct JitSlot* last = gsuJitLastSlot;
	gsuJitLastSlot = NULL;
	u32 offset = (u16) (pc - gsu.cbr);
	bool rom = offset >= 512;
	if (rom ? gsu.pbr > 0x5f : !gsu.cacheValid[offset >> 4]) {
		return false;
	}
	u8 lines = rom ? 0 : jitLines(offset);
	u8 pbr = rom ? gsu.pbr : 0;
	u16 cbr = rom ? gsu.cbr : 0;
	u32 set = (pc * 0x9e3779b1u + pipe * 0x85ebca6bu + (lines | pbr << 8 | cbr << 16) * 0xc2b2ae35u) >> (32 - JIT_SET_BITS);
	u32 index = set * 4;
	struct JitEntry* e = NULL;
	for (u32 way = 0; way < 4; ++way, ++index) {
		struct JitEntry* t = &jitTable[index];
		if (t->gen == jitGen && t->pc == pc && t->pipe == pipe && t->clsr == gsu.clsr && t->ms0 == gsu.cfgr.ms0 && t->lines == lines &&
		    t->pbr == pbr && t->cbr == cbr) {
			e = t;
			break;
		}
	}
	if (!e) {
		index = set * 4 + (jitVictim[set]++ & 3);
		e = &jitTable[index];
		*e = (struct JitEntry) { NULL, jitGen, 0, (u16) pc, 0, pipe, gsu.clsr, gsu.cfgr.ms0, 0, lines, pbr, cbr };
	}
	if (!rom && e->code && e->checked != jitEpoch) {
		if (!jitInCache(pc, e->length, jitBytes[index])) {
			e->code = NULL;
			e->count = 0;
		}
		e->checked = jitEpoch;
	}
	if (!e->code) {
		e->code = jitCompile(pc, pipe);
		if (!e->code) {
			return false;
		}
		// The bytes it fetched: from pc to the furthest one.
		e->length = jf.fetched ? jf.fetched : 1;
		if (!rom) {
			memcpy(jitBytes[index], &gsu.cache[offset], e->length);
		}
		e->checked = jitEpoch;
	}
	if (e->code == &jitNone) {
		return false;
	}
	// The exit that came here named a slot for this block: chain it.
	if (last && (last->pc == pc || last->dynamic) && last->pipe == pipe && e->gen == jitGen) {
		last->pc = pc;
		last->target = e->code;
		last->epoch = gsuJitChainEpoch;
		if (!rom) {
			jitLinkLines(last, offset);
		}
	}
	gsuJitEnter(e->code, until);
	return true;
}
