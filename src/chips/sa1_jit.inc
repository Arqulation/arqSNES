/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// Balanced and Fast mode's SA-1 recompiler, included by sa1.c: a block (see blockMake) becomes host code that does
// what blockRun does for it. Each instruction takes its fetches' steps, leaves the bus and PC as its
// fetches would, and then either runs as host code (the plain loads, stores, ALU and register
// instructions, and the branches that end blocks) or calls sa1BlockInstruction. Its accesses to I-RAM
// read it in place with the steps fastRead takes; any other goes through sa1FastRead or sa1FastWrite.
// Host-code instructions leave lastCycle out: a block runs only while it can't raise an interrupt
// (blockGoOn), which only a call out can change, and after each the block looks again. Between
// instructions it stops where sa1Run would: once the SA-1 is past the S-CPU.

#if defined(__x86_64__) || defined(__aarch64__)
#define SA1_JIT 1

#include <stddef.h>
#include <sys/mman.h>
#include "codemem.h"

// The 65816's register names are macros here; the emitters use some of them.
#pragma push_macro("R")
#undef R
#pragma push_macro("PC")
#undef PC
#pragma push_macro("A")
#undef A
#pragma push_macro("X")
#undef X
#pragma push_macro("Y")
#undef Y
#pragma push_macro("Z")
#undef Z
#pragma push_macro("S")
#undef S
#pragma push_macro("D")
#undef D
#pragma push_macro("B")
#undef B
#pragma push_macro("U")
#undef U
#pragma push_macro("V")
#undef V
#pragma push_macro("W")
#undef W
#pragma push_macro("CF")
#undef CF
#pragma push_macro("ZF")
#undef ZF
#pragma push_macro("IF")
#undef IF
#pragma push_macro("DF")
#undef DF
#pragma push_macro("XF")
#undef XF
#pragma push_macro("MF")
#undef MF
#pragma push_macro("VF")
#undef VF
#pragma push_macro("NF")
#undef NF
#pragma push_macro("EF")
#undef EF

#include "sa1_jit-internal.h"

// Past the shared code, the buffer is in stretches: blocks' code in the first part of one, and in the
// rest what they seldom run (the paths after a call out, decimal mode, a chain still to be found) and the
// bytes they were made from, close enough for any branch between the two.
enum { JIT_CODE_SIZE = 32 << 20, JIT_STRETCH = 1 << 20, JIT_HOT_PART = 704 << 10, JIT_BLOCK_MOST = 64 << 10 };

// The part of the stretch being written, and the other.
struct Emitter sa1JitE, sa1JitAway;

void sa1JitSwap(void) {
	sa1JitStepsOut();
	struct Emitter part = sa1JitE;
	sa1JitE = sa1JitAway;
	sa1JitAway = part;
}

static struct JitCell jitCells[1 << 16];
static u32 jitCellCount;
static u32 jitCellsGeneration;
struct JitCell* sa1JitPending;
u32* const sa1JitLoopLast = &loop.last;
u64* const sa1JitStart = &ahead.start;
const u64* const sa1JitWriteLimit = &writeLimit;
// Whether the code is for Fast mode; Balanced mode's looks at writeLimit.
static bool jitFast;

// Set where an instruction called out on a path it may not take (jGoOnIfCalled after it): kept in w25
// on AArch64.
u8 sa1JitCalled;
static uint8_t* jCode;
static uint8_t* jBlocksStart;  // past the shared code
static uint8_t* jBody;  // where the code jitMake made last starts past its prologue
const uint8_t* sa1JitSyncOut;
const uint8_t* sa1JitSyncIn;
static bool jFailed;

static u32 jitGoOn(void) {
	return blockGoOn();
}

// Steps taken but not yet added to the clock: added where it can be seen (a compare, a call, a jump or
// the place one comes to), so the steps of a stretch of code between them cost one add.
static u32 jStepsDue;

static void jSteps(u32 n) {
	jStepsDue += n;
}

void sa1JitStepsOut(void) {
	if (jStepsDue) {
		sa1EmitStepsAdd(jStepsDue);
		jStepsDue = 0;
	}
}

// Where flags from a compare are used: no steps can be added between.
void sa1JitStepsKept(void) {
	if (jStepsDue) {
		jFailed = true;
	}
}

#pragma pop_macro("R")
#pragma pop_macro("PC")
#pragma pop_macro("A")
#pragma pop_macro("X")
#pragma pop_macro("Y")
#pragma pop_macro("Z")
#pragma pop_macro("S")
#pragma pop_macro("D")
#pragma pop_macro("B")
#pragma pop_macro("U")
#pragma pop_macro("V")
#pragma pop_macro("W")
#pragma pop_macro("CF")
#pragma pop_macro("ZF")
#pragma pop_macro("IF")
#pragma pop_macro("DF")
#pragma pop_macro("XF")
#pragma pop_macro("MF")
#pragma pop_macro("VF")
#pragma pop_macro("NF")
#pragma pop_macro("EF")

// --- Front end ---

#define RO(field) SO(r.field)

// The bus and PC as the last instruction's fetches left them, while they're kept out of memory: they're
// stored only where they can be seen (a call out, an exit, a jump to another block).
static struct JitBus {
	bool kept;
	u32 ad;
	u8 dr;
	u16 pc;
} jBus;

// Set where an instruction calls out (jGoOnIfCalled after it).
static bool jMayCall;

// The C functions a block calls, each through shared code that brings the clock out and back in.
static const void* const jSharedFns[3] = { jitGoOn, sa1FastLastCycle, sa1BlockInstruction };
static const uint8_t* jShared[3];

static void jCallShared(const void* fn) {
	for (int n = 0; n < 3; ++n) {
		if (jSharedFns[n] == fn) {
			sa1EmitCallStub(jShared[n]);
			return;
		}
	}
	sa1EmitCall(fn);
}

static void jBusStore(const struct JitBus* bus) {
	if (bus->kept) {
		sa1EmitStI2(4, RO(ad), RO(mar), bus->ad);
		sa1EmitStI2(1, RO(dr), RO(mdr), bus->dr);
		sa1EmitStI(2, RO(pc), bus->pc);
	}
}

// The bus and PC stored; still kept with keep, on a path that branches off.
static void jBusOut(bool keep) {
	jBusStore(&jBus);
	jBus.kept = jBus.kept && keep;
}

// The start of the instruction run last, as loop.last would be: the block's first until the next starts
// (sa1Run sets it so before the block, and a chained exit enters one at its first).
static u32 jLastPc;

static void jLast(u32 pc) {
	jLastPc = pc;
}

// The block's exits, patched to its end, each with the bus and loop.last as they were there.
static uint8_t* jExits[BLOCK_OPS * 8];
static struct JitBus jExitBus[BLOCK_OPS * 8];
static u32 jExitLast[BLOCK_OPS * 8];
static u32 jExitCount;

static void jExitWith(uint8_t* site, const struct JitBus* bus) {
	if (jExitCount < sizeof(jExits) / sizeof(*jExits)) {
		jExitBus[jExitCount] = *bus;
		jExitLast[jExitCount] = jLastPc;
		jExits[jExitCount++] = site;
	} else {
		jFailed = true;
	}
}

static void jExit(uint8_t* site) {
	jExitWith(site, &jBus);
}

// An exit where the bus is already stored.
static void jExitStored(uint8_t* site) {
	static const struct JitBus none = { false, 0, 0, 0 };
	jExitWith(site, &none);
}

// The key of the block at pc with M and X as given and the rest as now (blockKey).
static u32 jKey(u32 pc, bool m, bool x) {
	return pc | m << 24 | x << 25 | romConflict() << 26 | iramConflict() << 27 | EF << 28 | bwramConflict() << 29;
}

// An exit to pc, further on than the instruction at from: straight to its block once it's known.
static void jChain(u32 pc, u32 from, bool m, bool x) {
	if (pc <= from || jitCellCount >= sizeof(jitCells) / sizeof(*jitCells)) {
		jExitStored(sa1EmitJump());
		return;
	}
	struct JitCell* cell = &jitCells[jitCellCount++];
	cell->target = NULL;
	cell->key = jKey(pc, m, x);
	jExitStored(sa1EmitLate());
	jExitStored(sa1EmitChainJump(cell));
}

// After a call out that can change what the block runs on: on if blockGoOn says so.
static void jGoOn(void) {
	jBusOut(false);
	jMayCall = true;
	jCallShared(jitGoOn);
	sa1EmitCmpI(0, 0);
	jExit(sa1EmitBranch(JC_EQ));
}

// The same once something has called out, in the stretch's other part.
static void jGoOnIfCalled(void) {
	jBusOut(false);
	uint8_t* called = sa1EmitIfCalled();
	sa1JitSwap();
	sa1EmitPatch(called);
	sa1EmitCalledSet(0);
	jGoOn();
	uint8_t* back = sa1EmitJump();
	sa1JitSwap();
	sa1EmitPatch(back);
}

// The cartridge RAM's size less one where it's a power of two (0: none, or not one).
static u32 jRamMask(void) {
	return cart.ramSize && !(cart.ramSize & (cart.ramSize - 1)) ? cart.ramSize - 1 : 0;
}

// Where the address in value 0 reads BW-RAM as plain RAM (the 6000-7fff window outside bitmap mode, or
// 40-5f), its offset in the RAM into value 2; the sites where it doesn't go on in *other (up to 3).
static void jBwram(bool bankZero, uint8_t** other) {
	sa1EmitMov(2, 0);
	sa1EmitAluI(J_AND, 2, bankZero ? 0xe000 : 0x40e000);
	sa1EmitCmpI(2, 0x6000);
	uint8_t* notWindow = sa1EmitBranch(JC_NE);
	sa1EmitLd(1, 3, SO(io.sw46));
	sa1EmitCmpI(3, 0);
	other[0] = sa1EmitBranch(JC_NE);
	sa1EmitLd(1, 2, SO(io.cbm));
	sa1EmitAluI(J_AND, 2, 0x1f);
	sa1EmitShl(2, 13);
	sa1EmitMov(3, 0);
	sa1EmitAluI(J_AND, 3, 0x1fff);
	sa1EmitAlu(J_OR, 2, 3);
	uint8_t* window = sa1EmitJump();
	sa1EmitPatch(notWindow);
	if (bankZero) {
		other[1] = sa1EmitJump();
		other[2] = NULL;
	} else {
		sa1EmitMov(2, 0);
		sa1EmitAluI(J_AND, 2, 0xe00000);
		sa1EmitCmpI(2, 0x400000);
		other[1] = sa1EmitBranch(JC_NE);
		sa1EmitMov(2, 0);
		other[2] = NULL;
	}
	sa1EmitPatch(window);
	sa1EmitAluI(J_AND, 2, jRamMask());
}

// A byte write of value 1 to the address in value 0 (24 bits, or 16 in bank 0), as sa1FastWrite
// makes it: to I-RAM in place while nothing watches the SA-1's writes and no I-RAM is protected
// from it; the rest through sa1FastWrite (sa1JitCalled set where it wrote more than memory).
static void jWriteBody(bool bankZero, u32 iramSteps, u32 bwSteps) {
	sa1EmitSt(4, RO(ad), 0);
	sa1EmitSt(1, RO(dw), 1);
	sa1EmitMov(2, 0);
	sa1EmitAluI(J_AND, 2, bankZero ? 0xf800 : 0x40f800);
	sa1EmitCmpI(2, 0x0000);
	uint8_t* iram1 = sa1EmitBranch(JC_EQ);
	sa1EmitCmpI(2, 0x3000);
	uint8_t* iram2 = sa1EmitBranch(JC_EQ);
	uint8_t* bw[3] = { NULL, NULL, NULL }, * bwGuarded = NULL, * bwWatched = NULL, * bwDone = NULL;
	if (jRamMask()) {
		// BW-RAM as plain RAM while it isn't write-protected: a write to it ends a loop.
		jBwram(bankZero, bw);
		sa1EmitLd(1, 3, SO(io.swen));
		sa1EmitCmpI(3, 0);
		uint8_t* open = sa1EmitBranch(JC_NE);
		sa1EmitLd(1, 3, SO(io.cwen));
		sa1EmitCmpI(3, 0);
		bwGuarded = sa1EmitBranch(JC_EQ);
		sa1EmitPatch(open);
		sa1EmitLdAbs8(3, &ahead.on);
		sa1EmitCmpI(3, 0);
		bwWatched = sa1EmitBranch(JC_NE);
		sa1EmitStAbs8(&loop.valid, 0);
		jSteps(bwSteps);
		sa1EmitSt(4, RO(mar), 0);
		sa1EmitSt(1, RO(mdr), 1);
		sa1EmitStRam(2, 1);
		bwDone = sa1EmitJump();
	}
	uint8_t* other = sa1EmitJump();
	for (int n = 0; n < 3; ++n) {
		if (bw[n]) {
			sa1EmitPatch(bw[n]);
		}
	}
	if (bwGuarded) {
		sa1EmitPatch(bwGuarded);
		sa1EmitPatch(bwWatched);
	}
	uint8_t* other2 = sa1EmitJump();
	sa1EmitPatch(iram1);
	sa1EmitPatch(iram2);
	sa1EmitLdAbs8(2, &ahead.on);
	sa1EmitLd(1, 3, SO(io.ciwp));
	sa1EmitCmpI(3, 0xff);
	uint8_t* guarded = sa1EmitBranch(JC_NE);
	sa1EmitCmpI(2, 0);
	uint8_t* watched = sa1EmitBranch(JC_NE);
	// Writing what's there leaves a loop as it was.
	sa1EmitMov(2, 0);
	sa1EmitAluI(J_AND, 2, 0x7ff);
	sa1EmitLdIram(3, 2);
	sa1EmitCmp(3, 1);
	uint8_t* same = sa1EmitBranch(JC_EQ);
	sa1EmitStAbs8(&loop.valid, 0);
	sa1EmitPatch(same);
	jSteps(iramSteps);
	sa1EmitLd(4, 0, RO(ad));
	sa1EmitLd(1, 1, RO(dw));
	sa1EmitSt(4, RO(mar), 0);
	sa1EmitSt(1, RO(mdr), 1);
	sa1EmitAluI(J_AND, 0, 0x7ff);
	sa1EmitStIram(0, 1);
	uint8_t* done = sa1EmitJump();
	sa1EmitPatch(other);
	sa1EmitPatch(other2);
	sa1EmitPatch(guarded);
	sa1EmitPatch(watched);
	sa1EmitStartStore();
	sa1EmitLd(4, 0, RO(ad));
	sa1EmitLd(1, 1, RO(dw));
	sa1EmitArg(0, 0);
	sa1EmitArg(1, 1);
	sa1EmitCall(sa1FastWrite);
	sa1EmitCmpI(0, 0);
	uint8_t* plain = sa1EmitBranch(JC_NE);
	sa1EmitCalledSet(1);
	sa1EmitPatch(plain);
	sa1EmitPatch(done);
	if (bwDone) {
		sa1EmitPatch(bwDone);
	}
}

// ZF and NF of the value in a, width bytes wide (a is left as it was).
static void jFlagsZN(int a, int width) {
	sa1EmitCmpI(a, 0);
	sa1EmitSetFlag(JC_EQ, RO(zf));
	sa1EmitShrFrom(3, a, width * 8 - 1);
	sa1EmitSt(1, RO(n), 3);
}

// A byte read into value 1 from the address in value 0 (24 bits, or 16 in bank 0): I-RAM in place as
// fastRead reads it, the rest through sa1FastRead (sa1JitCalled set for a register's).
static void jReadBody(bool bankZero, u32 iramSteps, u32 bwSteps) {
	sa1EmitSt(4, RO(ad), 0);
	sa1EmitMov(1, 0);
	sa1EmitAluI(J_AND, 1, bankZero ? 0xf800 : 0x40f800);
	sa1EmitCmpI(1, 0x0000);
	uint8_t* iram1 = sa1EmitBranch(JC_EQ);
	sa1EmitCmpI(1, 0x3000);
	uint8_t* iram2 = sa1EmitBranch(JC_EQ);
	uint8_t* ram = NULL;
	uint8_t* other[3] = { NULL, NULL, NULL };
	if (jRamMask()) {
		jBwram(bankZero, other);
		sa1EmitSt(4, RO(mar), 0);
		jSteps(bwSteps);
		sa1EmitLdRam(1, 2);
		sa1EmitSt(1, RO(dr), 1);
		sa1EmitSt(1, RO(mdr), 1);
		ram = sa1EmitJump();
	}
	for (int n = 0; n < 3; ++n) {
		if (other[n]) {
			sa1EmitPatch(other[n]);
		}
	}
	sa1EmitArg(0, 0);
	sa1EmitCall(sa1FastRead);
	sa1EmitMov(1, 0);
	// Of reads, only a register's can change what the block runs on.
	sa1EmitLd(4, 0, RO(ad));
	sa1EmitAluI(J_AND, 0, 0x40fe00);
	sa1EmitCmpI(0, 0x002200);
	uint8_t* plain = sa1EmitBranch(JC_NE);
	sa1EmitCalledSet(1);
	sa1EmitPatch(plain);
	uint8_t* done = sa1EmitJump();
	sa1EmitPatch(iram1);
	sa1EmitPatch(iram2);
	sa1EmitSt(4, RO(mar), 0);
	jSteps(iramSteps);
	sa1EmitLd(4, 0, RO(ad));
	sa1EmitAluI(J_AND, 0, 0x7ff);
	sa1EmitLdIram(1, 0);
	sa1EmitSt(1, RO(dr), 1);
	sa1EmitSt(1, RO(mdr), 1);
	sa1EmitPatch(done);
	if (ram) {
		sa1EmitPatch(ram);
	}
}

// The reads and writes as shared code, one for each kind of address and the conflicts' steps: a block
// calls them with the address in value 0 and the byte in value 1.
static const uint8_t* jReadStubs[2][2][2];
static const uint8_t* jWriteStubs[2][2][2];

static void jAccessStubsMake(void) {
	for (int n = 0; n < 3; ++n) {
		jShared[n] = sa1JitE.p;
		sa1EmitStubEnter();
		sa1EmitCall(jSharedFns[n]);
		sa1EmitStubLeave();
	}
	for (int zero = 0; zero < 2; ++zero) {
		for (int iramC = 0; iramC < 2; ++iramC) {
			for (int bwC = 0; bwC < 2; ++bwC) {
				jReadStubs[zero][iramC][bwC] = sa1JitE.p;
				sa1EmitStubEnter();
				jReadBody(zero, 1 + 2 * iramC, 2 + 2 * bwC);
				sa1EmitStubLeave();
				jWriteStubs[zero][iramC][bwC] = sa1JitE.p;
				sa1EmitStubEnter();
				jWriteBody(zero, 1 + 2 * iramC, 2 + 2 * bwC);
				sa1EmitStubLeave();
			}
		}
	}
}

static void jRead(bool bankZero, u32 iramSteps) {
	(void) iramSteps;
	jBusOut(false);
	jMayCall = true;
	sa1EmitCallStub(jReadStubs[bankZero][iramConflict()][bwramConflict()]);
}

static void jWrite(bool bankZero, u32 iramSteps) {
	(void) iramSteps;
	jBusOut(false);
	jMayCall = true;
	sa1EmitCallStub(jWriteStubs[bankZero][iramConflict()][bwramConflict()]);
}

enum Form { F_IMM, F_DIRECT, F_DIRECT_X, F_DIRECT_Y, F_ABS, F_ABS_X, F_ABS_Y, F_LONG, F_LONG_X, F_IND_Y, F_INDL, F_INDL_Y };
enum Kind { K_LOAD, K_AND, K_ORA, K_EOR, K_CMP, K_BIT, K_ADC, K_SBC, K_STORE, K_INC, K_DEC, K_ASL, K_LSR, K_ROL, K_ROR, K_TSB, K_TRB };
enum Reg { G_A, G_X, G_Y, G_Z };

static const u32 regOff[4] = { RO(a), RO(x), RO(y), RO(z) };

static const struct JitOp {
	u8 op, form, kind, reg;
} jitOps[] = {
	{ 0xa9, F_IMM, K_LOAD, G_A }, { 0xa2, F_IMM, K_LOAD, G_X }, { 0xa0, F_IMM, K_LOAD, G_Y },
	{ 0xa5, F_DIRECT, K_LOAD, G_A }, { 0xa6, F_DIRECT, K_LOAD, G_X }, { 0xa4, F_DIRECT, K_LOAD, G_Y },
	{ 0xb5, F_DIRECT_X, K_LOAD, G_A }, { 0xb4, F_DIRECT_X, K_LOAD, G_Y }, { 0xb6, F_DIRECT_Y, K_LOAD, G_X },
	{ 0xad, F_ABS, K_LOAD, G_A }, { 0xae, F_ABS, K_LOAD, G_X }, { 0xac, F_ABS, K_LOAD, G_Y },
	{ 0xbd, F_ABS_X, K_LOAD, G_A }, { 0xb9, F_ABS_Y, K_LOAD, G_A }, { 0xbc, F_ABS_X, K_LOAD, G_Y },
	{ 0xbe, F_ABS_Y, K_LOAD, G_X }, { 0xaf, F_LONG, K_LOAD, G_A }, { 0xbf, F_LONG_X, K_LOAD, G_A },
	{ 0xe0, F_IMM, K_CMP, G_X }, { 0xe4, F_DIRECT, K_CMP, G_X }, { 0xec, F_ABS, K_CMP, G_X },
	{ 0xc0, F_IMM, K_CMP, G_Y }, { 0xc4, F_DIRECT, K_CMP, G_Y }, { 0xcc, F_ABS, K_CMP, G_Y },
	{ 0x89, F_IMM, K_BIT, G_A }, { 0x24, F_DIRECT, K_BIT, G_A }, { 0x2c, F_ABS, K_BIT, G_A },
	{ 0x34, F_DIRECT_X, K_BIT, G_A }, { 0x3c, F_ABS_X, K_BIT, G_A },
	{ 0x85, F_DIRECT, K_STORE, G_A }, { 0x95, F_DIRECT_X, K_STORE, G_A }, { 0x8d, F_ABS, K_STORE, G_A },
	{ 0x9d, F_ABS_X, K_STORE, G_A }, { 0x99, F_ABS_Y, K_STORE, G_A }, { 0x8f, F_LONG, K_STORE, G_A },
	{ 0x9f, F_LONG_X, K_STORE, G_A }, { 0x86, F_DIRECT, K_STORE, G_X }, { 0x96, F_DIRECT_Y, K_STORE, G_X },
	{ 0x8e, F_ABS, K_STORE, G_X }, { 0x84, F_DIRECT, K_STORE, G_Y }, { 0x94, F_DIRECT_X, K_STORE, G_Y },
	{ 0x8c, F_ABS, K_STORE, G_Y }, { 0x64, F_DIRECT, K_STORE, G_Z }, { 0x74, F_DIRECT_X, K_STORE, G_Z },
	{ 0x9c, F_ABS, K_STORE, G_Z }, { 0x9e, F_ABS_X, K_STORE, G_Z },
	{ 0xe6, F_DIRECT, K_INC, G_A }, { 0xf6, F_DIRECT_X, K_INC, G_A }, { 0xee, F_ABS, K_INC, G_A },
	{ 0xfe, F_ABS_X, K_INC, G_A }, { 0xc6, F_DIRECT, K_DEC, G_A }, { 0xd6, F_DIRECT_X, K_DEC, G_A },
	{ 0xce, F_ABS, K_DEC, G_A }, { 0xde, F_ABS_X, K_DEC, G_A }, { 0x06, F_DIRECT, K_ASL, G_A },
	{ 0x16, F_DIRECT_X, K_ASL, G_A }, { 0x0e, F_ABS, K_ASL, G_A }, { 0x1e, F_ABS_X, K_ASL, G_A },
	{ 0x46, F_DIRECT, K_LSR, G_A }, { 0x56, F_DIRECT_X, K_LSR, G_A }, { 0x4e, F_ABS, K_LSR, G_A },
	{ 0x5e, F_ABS_X, K_LSR, G_A }, { 0x26, F_DIRECT, K_ROL, G_A }, { 0x36, F_DIRECT_X, K_ROL, G_A },
	{ 0x2e, F_ABS, K_ROL, G_A }, { 0x3e, F_ABS_X, K_ROL, G_A }, { 0x66, F_DIRECT, K_ROR, G_A },
	{ 0x76, F_DIRECT_X, K_ROR, G_A }, { 0x6e, F_ABS, K_ROR, G_A }, { 0x7e, F_ABS_X, K_ROR, G_A },
	{ 0x04, F_DIRECT, K_TSB, G_A }, { 0x0c, F_ABS, K_TSB, G_A }, { 0x14, F_DIRECT, K_TRB, G_A },
	{ 0x1c, F_ABS, K_TRB, G_A }, { 0xb1, F_IND_Y, K_LOAD, G_A }, { 0xa7, F_INDL, K_LOAD, G_A },
	{ 0xb7, F_INDL_Y, K_LOAD, G_A }, { 0x91, F_IND_Y, K_STORE, G_A }, { 0x87, F_INDL, K_STORE, G_A },
	{ 0x97, F_INDL_Y, K_STORE, G_A },
};

static bool jitModifies(enum Kind kind) {
	return kind >= K_INC;
}

// The ALU instructions on A: each kind in its eight forms, the opcode's low bits after the kind's.
static bool jitAluOp(u8 op, struct JitOp* to) {
	static const u8 kinds[8] = { K_ORA, K_AND, K_EOR, K_ADC, 0xff, 0xff, K_CMP, K_SBC };
	static const struct { u8 low, form; } forms[11] = {
		{ 0x09, F_IMM }, { 0x05, F_DIRECT }, { 0x0d, F_ABS }, { 0x1d, F_ABS_X },
		{ 0x19, F_ABS_Y }, { 0x15, F_DIRECT_X }, { 0x0f, F_LONG }, { 0x1f, F_LONG_X },
		{ 0x11, F_IND_Y }, { 0x07, F_INDL }, { 0x17, F_INDL_Y },
	};
	u8 kind = kinds[op >> 5];
	if (kind == 0xff) {
		return false;
	}
	for (int n = 0; n < 11; ++n) {
		if ((op & 0x1f) == forms[n].low) {
			*to = (struct JitOp) { op, forms[n].form, kind, G_A };
			return true;
		}
	}
	return false;
}

static bool jitFind1(u8 op, struct JitOp* to) {
	for (u32 n = 0; n < sizeof(jitOps) / sizeof(*jitOps); ++n) {
		if (jitOps[n].op == op) {
			*to = jitOps[n];
			return true;
		}
	}
	return jitAluOp(op, to);
}

static int jitIndex(enum Form form) {
	return form == F_DIRECT_X || form == F_ABS_X || form == F_LONG_X ? G_X : form == F_DIRECT_Y || form == F_ABS_Y ? G_Y : -1;
}

// The address of byte k of the operand into value 0 (value 2 is used too).
static void jAddress(enum Form form, u32 operand, u32 k) {
	int index = jitIndex(form);
	if (form == F_DIRECT || form == F_DIRECT_X || form == F_DIRECT_Y) {
		sa1EmitLd(2, 0, RO(d));
		sa1EmitAluI(J_ADD, 0, operand + k);
	} else if (form == F_LONG || form == F_LONG_X) {
		sa1EmitMovI(0, operand + k);
	} else {
		sa1EmitLd(1, 0, RO(b));
		sa1EmitShl16Add(0, 0, operand + k);
	}
	if (index >= 0) {
		sa1EmitLd(2, 2, regOff[index]);
		sa1EmitAlu(J_ADD, 0, 2);
	}
	sa1EmitAluI(J_AND, 0, form == F_DIRECT || form == F_DIRECT_X || form == F_DIRECT_Y ? 0xffff : 0xffffff);
}

// lastCycle before an access, where a call out before it could have made it raise an interrupt.
static void jLastCycleIfCalled(void) {
	jBusOut(false);
	jMayCall = true;
	uint8_t* called = sa1EmitIfCalled();
	sa1JitSwap();
	sa1EmitPatch(called);
	jCallShared(sa1FastLastCycle);
	uint8_t* back = sa1EmitJump();
	sa1JitSwap();
	sa1EmitPatch(back);
}

// CF from the compare before.
static void jFlagC(int cond) {
	sa1EmitSetFlag(cond, RO(c));
}

// The ALU part of an instruction on the value in value 1 (width bytes).
static void jAluOp(enum Kind kind, enum Reg reg, int width, bool immediate) {
	u32 mask = width == 1 ? 0xff : 0xffff, sign = width == 1 ? 0x80 : 0x8000;
	switch (kind) {
	case K_LOAD:
		sa1EmitSt(width, regOff[reg], 1);
		jFlagsZN(1, width);
		return;
	case K_CMP:
		sa1EmitLd(width, 2, regOff[reg]);
		sa1EmitCmp(2, 1);
		jFlagC(JC_HS);
		sa1EmitAlu(J_SUB, 2, 1);
		sa1EmitAluI(J_AND, 2, mask);
		jFlagsZN(2, width);
		return;
	case K_BIT:
		sa1EmitLd(width, 2, RO(a));
		sa1EmitAlu(J_AND, 2, 1);
		sa1EmitCmpI(2, 0);
		sa1EmitSetFlag(JC_EQ, RO(zf));
		if (!immediate) {
			sa1EmitMov(2, 1);
			sa1EmitShr(2, width * 8 - 2);
			sa1EmitAluI(J_AND, 2, 1);
			sa1EmitSt(1, RO(vf), 2);
			sa1EmitMov(2, 1);
			sa1EmitShr(2, width * 8 - 1);
			sa1EmitSt(1, RO(n), 2);
		}
		return;
	case K_ADC:
	case K_SBC:
		if (kind == K_SBC) {
			sa1EmitAluI(J_XOR, 1, mask);
		}
		sa1EmitLd(width, 2, RO(a));
		sa1EmitLd(1, 3, RO(c));
		sa1EmitAlu(J_ADD, 3, 2);
		sa1EmitAlu(J_ADD, 3, 1);
		// V: the result's sign unlike both of the operands'.
		sa1EmitMov(0, 2);
		sa1EmitAlu(J_XOR, 0, 3);
		sa1EmitAlu(J_XOR, 1, 3);
		sa1EmitAlu(J_AND, 0, 1);
		sa1EmitAluI(J_AND, 0, sign);
		sa1EmitCmpI(0, 0);
		sa1EmitSetFlag(JC_NE, RO(vf));
		sa1EmitCmpI(3, mask + 1);
		jFlagC(JC_HS);
		sa1EmitAluI(J_AND, 3, mask);
		sa1EmitSt(width, RO(a), 3);
		jFlagsZN(3, width);
		return;
	default:
		sa1EmitLd(width, 2, RO(a));
		sa1EmitAlu(kind == K_AND ? J_AND : kind == K_ORA ? J_OR : J_XOR, 2, 1);
		sa1EmitSt(width, RO(a), 2);
		jFlagsZN(2, width);
		return;
	}
}

// The new value of a read-modify-write on value 1, and its flags.
static void jModify(enum Kind kind, int width) {
	u32 mask = width == 1 ? 0xff : 0xffff, top = width * 8 - 1;
	switch (kind) {
	case K_TSB:
	case K_TRB:
		sa1EmitLd(width, 2, RO(a));
		sa1EmitMov(0, 1);
		sa1EmitAlu(J_AND, 0, 2);
		sa1EmitCmpI(0, 0);
		sa1EmitSetFlag(JC_EQ, RO(zf));
		if (kind == K_TRB) {
			sa1EmitAluI(J_XOR, 2, mask);
			sa1EmitAlu(J_AND, 1, 2);
		} else {
			sa1EmitAlu(J_OR, 1, 2);
		}
		return;
	case K_ASL:
	case K_ROL:
		sa1EmitLd(1, 3, RO(c));
		sa1EmitMov(2, 1);
		sa1EmitShr(2, top);
		sa1EmitShl(1, 1);
		if (kind == K_ROL) {
			sa1EmitAlu(J_OR, 1, 3);
		}
		sa1EmitSt(1, RO(c), 2);
		break;
	case K_LSR:
	case K_ROR:
		sa1EmitLd(1, 3, RO(c));
		sa1EmitMov(2, 1);
		sa1EmitAluI(J_AND, 2, 1);
		sa1EmitShr(1, 1);
		if (kind == K_ROR) {
			sa1EmitShl(3, top);
			sa1EmitAlu(J_OR, 1, 3);
		}
		sa1EmitSt(1, RO(c), 2);
		break;
	default:
		sa1EmitAluI(kind == K_INC ? J_ADD : J_SUB, 1, 1);
		break;
	}
	sa1EmitAluI(J_AND, 1, mask);
	jFlagsZN(1, width);
}

// The address of byte k of the data of (d),Y, [d] or [d],Y into value 0 (value 2 is used too).
static void jIndirectAddress(enum Form form, u32 k) {
	sa1EmitLd(2, 0, RO(v));
	if (form == F_IND_Y) {
		sa1EmitLd(1, 2, RO(b));
	} else {
		sa1EmitLd(1, 2, RO(v) + 2);
	}
	sa1EmitShl(2, 16);
	sa1EmitAlu(J_OR, 0, 2);
	if (form != F_INDL) {
		sa1EmitLd(2, 2, RO(y));
		sa1EmitAlu(J_ADD, 0, 2);
	}
	if (k) {
		sa1EmitAluI(J_ADD, 0, k);
	}
	sa1EmitAluI(J_AND, 0, 0xffffff);
}

// (d),Y, [d] and [d],Y: the pointer read from the direct page, then the data.
static void jitIndirect(const struct BlockOp* o, enum Form form, enum Kind kind, int width, u32 iramSteps) {
	u32 operand = o->bytes[1];
	sa1EmitStI(1, RO(u), operand);
	sa1EmitLd(1, 0, RO(d));
	sa1EmitCmpI(0, 0);
	uint8_t* even = sa1EmitBranch(JC_EQ);
	jSteps(1);
	sa1EmitPatch(even);
	for (u32 k = 0; k < (form == F_IND_Y ? 2u : 3u); ++k) {
		sa1EmitLd(2, 0, RO(d));
		sa1EmitAluI(J_ADD, 0, operand + k);
		sa1EmitAluI(J_AND, 0, 0xffff);
		jRead(true, iramSteps);
		sa1EmitSt(1, RO(v) + k, 1);
	}
	if (form == F_IND_Y) {
		// idle4 for a read, idle for a write.
		if (kind == K_STORE || !XF) {
			jSteps(1);
		} else {
			sa1EmitLd(1, 0, RO(v));
			sa1EmitLd(1, 2, RO(y));
			sa1EmitAlu(J_ADD, 0, 2);
			sa1EmitCmpI(0, 0x100);
			uint8_t* same = sa1EmitBranch(JC_LO);
			jSteps(1);
			sa1EmitPatch(same);
		}
	}
	for (int k = 0; k < width; ++k) {
		if (k == width - 1) {
			jLastCycleIfCalled();
		}
		jIndirectAddress(form, k);
		if (kind == K_STORE) {
			sa1EmitLd(1, 1, RO(a) + k);
			jWrite(false, iramSteps);
		} else {
			jRead(false, iramSteps);
			sa1EmitSt(1, RO(w) + k, 1);
		}
	}
	if (kind != K_STORE) {
		sa1EmitLd(width, 1, RO(w));
		jAluOp(kind, G_A, width, false);
	}
}

// The rest of a host-code instruction after its fetches.
static void jitBody(const struct BlockOp* o, const struct JitOp* j, u32 iramSteps) {
	enum Form form = (enum Form) j->form;
	enum Kind kind = (enum Kind) j->kind;
	enum Reg reg = (enum Reg) j->reg;
	int width = (reg == G_X || reg == G_Y) ? (XF ? 1 : 2) : (MF ? 1 : 2);
	int index = jitIndex(form);
	if (form >= F_IND_Y) {
		jitIndirect(o, form, kind, width, iramSteps);
		return;
	}
	if (form == F_IMM) {
		u32 value = o->bytes[1] | (width == 2 ? o->bytes[2] << 8 : 0);
		// BIT # leaves its operand in U, the rest in W.
		sa1EmitStI(width, kind == K_BIT ? RO(u) : RO(w), value);
		sa1EmitMovI(1, value);
		jAluOp(kind, reg, width, true);
		return;
	}
	u32 operand = o->bytes[1];
	if (form == F_DIRECT || form == F_DIRECT_X || form == F_DIRECT_Y) {
		sa1EmitStI(1, RO(u), operand);
		// idle2: a step more while D's low byte isn't zero; an indexed one idles once more.
		sa1EmitLd(1, 0, RO(d));
		sa1EmitCmpI(0, 0);
		uint8_t* even = sa1EmitBranch(JC_EQ);
		jSteps(1);
		sa1EmitPatch(even);
		if (index >= 0) {
			jSteps(1);
		}
	} else if (form == F_LONG || form == F_LONG_X) {
		operand |= o->bytes[2] << 8 | o->bytes[3] << 16;
		sa1EmitStI(2, RO(v), operand & 0xffff);
		sa1EmitStI(1, RO(v) + 2, operand >> 16);
	} else {
		operand |= o->bytes[2] << 8;
		sa1EmitStI(2, RO(v), operand);
		if (index >= 0 && (kind == K_STORE || jitModifies(kind))) {
			jSteps(1);
		} else if (index >= 0) {
			// idle4: a step more with 16-bit index registers, or across a page.
			if (!XF) {
				jSteps(1);
			} else {
				sa1EmitLd(1, 0, regOff[index]);
				sa1EmitAluI(J_ADD, 0, operand & 0xff);
				sa1EmitCmpI(0, 0x100);
				uint8_t* same = sa1EmitBranch(JC_LO);
				jSteps(1);
				sa1EmitPatch(same);
			}
		}
	}
	bool bankZero = form == F_DIRECT || form == F_DIRECT_X || form == F_DIRECT_Y;
	if (kind == K_STORE) {
		for (int k = 0; k < width; ++k) {
			if (k) {
				jLastCycleIfCalled();
			}
			jAddress(form, operand, k);
			sa1EmitLd(1, 1, regOff[reg] + k);
			jWrite(bankZero, iramSteps);
		}
		return;
	}
	for (int k = 0; k < width; ++k) {
		if (k && !jitModifies(kind)) {
			jLastCycleIfCalled();
		}
		jAddress(form, operand, k);
		jRead(bankZero, iramSteps);
		sa1EmitSt(1, RO(w) + k, 1);
	}
	sa1EmitLd(width, 1, RO(w));
	if (!jitModifies(kind)) {
		jAluOp(kind, reg, width, false);
		return;
	}
	// Read-modify-write: an idle step, the new value, and its bytes written high first.
	jSteps(1);
	sa1EmitLd(width, 1, RO(w));
	jModify(kind, width);
	sa1EmitSt(width, RO(w), 1);
	for (int k = width - 1; k >= 0; --k) {
		if (k == 0) {
			jLastCycleIfCalled();
		}
		jAddress(form, operand, k);
		sa1EmitLd(1, 1, RO(w) + k);
		jWrite(bankZero, iramSteps);
	}
}

// A branch that ends a block: whether it's one made host code, and its condition (flag offset, and
// whether the flag set takes it; ~0 for BRA).
static bool jitBranch(u8 op, u32* flag, bool* when) {
	switch (op) {
	case 0x10: *flag = RO(n); *when = false; return true;
	case 0x30: *flag = RO(n); *when = true; return true;
	case 0x50: *flag = RO(vf); *when = false; return true;
	case 0x70: *flag = RO(vf); *when = true; return true;
	case 0x90: *flag = RO(c); *when = false; return true;
	case 0xb0: *flag = RO(c); *when = true; return true;
	case 0xd0: *flag = RO(zf); *when = false; return true;
	case 0xf0: *flag = RO(zf); *when = true; return true;
	case 0x80: *flag = ~0u; *when = true; return true;
	}
	return false;
}

static bool inRom(u32 address) {
	return (address & 0x408000) == 0x008000 || (address & 0xc00000) == 0xc00000;
}

static void jitBranchBody(const struct BlockOp* o, u32 flag, bool when, u32 romSteps) {
	uint8_t* skip = NULL;
	if (flag != ~0u) {
		sa1EmitLd(1, 0, flag);
		sa1EmitCmpI(0, 0);
		skip = sa1EmitBranch(when ? JC_EQ : JC_NE);
	}
	u32 next = (u16) (o->pc + 2), target = (u16) (next + (s8) o->bytes[1]);
	sa1EmitStI(1, RO(u), o->bytes[1]);
	sa1EmitStI(2, RO(v), target);
	// The idle step, and the penalty of a jump to an odd address in ROM.
	jSteps(1 + ((target & 1) && inRom((o->pc & 0xff0000) | target) ? romSteps : 0));
	jBusOut(true);
	sa1EmitStI(2, RO(pc), target);
	jChain((o->pc & 0xff0000) | target, o->pc, MF, XF);
	if (skip) {
		sa1EmitPatch(skip);
	}
}

// INX, INY, DEX, DEY, INC A, DEC A, TAX, TAY, TXA, TYA, CLC, SEC, ASL, LSR, ROL and ROR A (only
// whether it's one, with ask).
static bool jitImplied(u8 op, bool ask) {
	enum Reg from = G_A, to = G_A;
	int delta = 0, shift = -1;
	switch (op) {
	case 0xe8: to = G_X; delta = 1; break;
	case 0xc8: to = G_Y; delta = 1; break;
	case 0xca: to = G_X; delta = -1; break;
	case 0x88: to = G_Y; delta = -1; break;
	case 0x1a: to = G_A; delta = 1; break;
	case 0x3a: to = G_A; delta = -1; break;
	case 0xaa: from = G_A; to = G_X; break;
	case 0xa8: from = G_A; to = G_Y; break;
	case 0x8a: from = G_X; to = G_A; break;
	case 0x98: from = G_Y; to = G_A; break;
	case 0x0a: case 0x4a: case 0x2a: case 0x6a: shift = op; break;
	case 0x18: case 0x38:
		if (ask) {
			return true;
		}
		jSteps(1);
		sa1EmitStI(1, RO(c), op == 0x38);
		return true;
	default:
		return false;
	}
	if (ask) {
		return true;
	}
	int width = (to == G_X || to == G_Y) ? (XF ? 1 : 2) : (MF ? 1 : 2);
	u32 mask = width == 1 ? 0xff : 0xffff, top = width * 8 - 1;
	// idleIRQ: an idle step, as no interrupt is pending.
	jSteps(1);
	sa1EmitLd(width, 1, regOff[shift >= 0 ? G_A : delta ? to : from]);
	if (shift >= 0) {
		// The bit shifted out goes to CF; ROL and ROR shift the old CF in.
		sa1EmitLd(1, 3, RO(c));
		sa1EmitMov(2, 1);
		if (shift == 0x0a || shift == 0x2a) {
			sa1EmitShr(2, top);
			sa1EmitShl(1, 1);
			if (shift == 0x2a) {
				sa1EmitAlu(J_OR, 1, 3);
			}
		} else {
			sa1EmitAluI(J_AND, 2, 1);
			sa1EmitShr(1, 1);
			if (shift == 0x6a) {
				sa1EmitShl(3, top);
				sa1EmitAlu(J_OR, 1, 3);
			}
		}
		sa1EmitSt(1, RO(c), 2);
		sa1EmitAluI(J_AND, 1, mask);
	} else if (delta) {
		sa1EmitAluI(delta > 0 ? J_ADD : J_SUB, 1, 1);
		sa1EmitAluI(J_AND, 1, mask);
	}
	sa1EmitSt(width, regOff[to], 1);
	jFlagsZN(1, width);
	return true;
}

// SEP and REP, which end a block: W gets the operand, and the flags it names are set or cleared.
static void jitFlags(const struct BlockOp* o, bool set) {
	static const u32 bits[8] = { RO(c), RO(zf), RO(i), RO(df), RO(xf), RO(m), RO(vf), RO(n) };
	u8 mask = o->bytes[1];
	sa1EmitStI(1, RO(w), mask);
	jSteps(1);
	for (int n = 0; n < 8; ++n) {
		if (mask >> n & 1) {
			sa1EmitStI(1, bits[n], set);
		}
	}
	bool x = mask & 0x10 ? set : XF;
	if (x) {
		sa1EmitStI(1, RO(x) + 1, 0);
		sa1EmitStI(1, RO(y) + 1, 0);
	}
}

// JSR a: the return address less one pushed, high byte first; a jump that ends a block.
static void jitCall(const struct BlockOp* o, u32 iramSteps, u32 romSteps) {
	u32 target = o->bytes[1] | o->bytes[2] << 8, back = (u16) (o->pc + 2);
	sa1EmitStI(2, RO(w), target);
	jSteps(1);
	for (int k = 1; k >= 0; --k) {
		if (k == 0) {
			jLastCycleIfCalled();
		}
		sa1EmitLd(2, 0, RO(s));
		sa1EmitMovI(1, back >> (k * 8) & 0xff);
		jWrite(true, iramSteps);
		sa1EmitLd(2, 0, RO(s));
		sa1EmitAluI(J_SUB, 0, 1);
		sa1EmitSt(2, RO(s), 0);
	}
	sa1EmitStI(2, RO(pc), target);
	if (inRom((o->pc & 0xff0000) | target)) {
		jSteps(romSteps);
	}
}

// RTS: the address pulled, plus one; a jump that ends a block.
static void jitReturn(const struct BlockOp* o, u32 iramSteps, u32 romSteps) {
	jSteps(2);
	for (int k = 0; k < 2; ++k) {
		sa1EmitLd(2, 0, RO(s));
		sa1EmitAluI(J_ADD, 0, 1);
		sa1EmitAluI(J_AND, 0, 0xffff);
		sa1EmitSt(2, RO(s), 0);
		jRead(true, iramSteps);
		sa1EmitSt(1, RO(w) + k, 1);
	}
	jLastCycleIfCalled();
	jSteps(1);
	sa1EmitLd(2, 0, RO(w));
	sa1EmitAluI(J_ADD, 0, 1);
	sa1EmitSt(2, RO(pc), 0);
	u32 bank = o->pc >> 16;
	if (bank >= 0xc0) {
		jSteps(romSteps);
	} else if (!(bank & 0x40)) {
		sa1EmitLd(2, 0, RO(pc));
		sa1EmitAluI(J_AND, 0, 0x8000);
		sa1EmitCmpI(0, 0);
		uint8_t* low = sa1EmitBranch(JC_EQ);
		jSteps(romSteps);
		sa1EmitPatch(low);
	}
}

// The steps of idleJump to the address in value 0 (value 2 is used too).
static void jIdleJump(u32 romSteps) {
	sa1EmitMov(2, 0);
	sa1EmitAluI(J_AND, 2, 0x408000);
	sa1EmitCmpI(2, 0x008000);
	uint8_t* rom = sa1EmitBranch(JC_EQ);
	sa1EmitMov(2, 0);
	sa1EmitAluI(J_AND, 2, 0xc00000);
	sa1EmitCmpI(2, 0xc00000);
	uint8_t* other = sa1EmitBranch(JC_NE);
	sa1EmitPatch(rom);
	jSteps(romSteps);
	sa1EmitPatch(other);
}

// A push of value 1's byte.
static void jPush(u32 iramSteps) {
	sa1EmitLd(2, 0, RO(s));
	jWrite(true, iramSteps);
	sa1EmitLd(2, 0, RO(s));
	sa1EmitAluI(J_SUB, 0, 1);
	sa1EmitSt(2, RO(s), 0);
}

// A pull into value 1.
static void jPull(u32 iramSteps) {
	sa1EmitLd(2, 0, RO(s));
	sa1EmitAluI(J_ADD, 0, 1);
	sa1EmitAluI(J_AND, 0, 0xffff);
	sa1EmitSt(2, RO(s), 0);
	jRead(true, iramSteps);
}

// PHA, PHX, PHY, PHB, PHK, PHD and PLA, PLX, PLY, PLB, PLD (only whether it's one, with ask).
static bool jitStack(const struct BlockOp* o, u32 iramSteps, bool ask) {
	u8 op = o->bytes[0];
	u32 reg;
	int width;
	bool push = true;
	switch (op) {
	case 0x48: reg = RO(a); width = MF ? 1 : 2; break;
	case 0xda: reg = RO(x); width = XF ? 1 : 2; break;
	case 0x5a: reg = RO(y); width = XF ? 1 : 2; break;
	case 0x8b: reg = RO(b); width = 1; break;
	case 0x4b: reg = ~0u; width = 1; break;
	case 0x0b: reg = RO(d); width = 2; break;
	case 0x68: reg = RO(a); width = MF ? 1 : 2; push = false; break;
	case 0xfa: reg = RO(x); width = XF ? 1 : 2; push = false; break;
	case 0x7a: reg = RO(y); width = XF ? 1 : 2; push = false; break;
	case 0xab: reg = RO(b); width = 1; push = false; break;
	case 0x2b: reg = RO(d); width = 2; push = false; break;
	default:
		return false;
	}
	if (ask) {
		return true;
	}
	if (push) {
		jSteps(1);
		for (int k = width - 1; k >= 0; --k) {
			if (k == 0) {
				jLastCycleIfCalled();
			}
			if (reg == ~0u) {
				sa1EmitMovI(1, o->pc >> 16);
			} else {
				sa1EmitLd(1, 1, reg + k);
			}
			jPush(iramSteps);
		}
		return true;
	}
	jSteps(2);
	for (int k = 0; k < width; ++k) {
		if (k == width - 1) {
			jLastCycleIfCalled();
		}
		jPull(iramSteps);
		sa1EmitSt(1, reg + k, 1);
	}
	sa1EmitLd(width, 1, reg);
	jFlagsZN(1, width);
	return true;
}

// TXY, TYX, TCD, TDC, TCS, TSC, TSX, TXS and NOP (only whether it's one, with ask).
static bool jitTransfer(u8 op, bool ask) {
	u32 from, to;
	int width = 2;
	bool flags = true;
	switch (op) {
	case 0x9b: from = RO(x); to = RO(y); width = XF ? 1 : 2; break;
	case 0xbb: from = RO(y); to = RO(x); width = XF ? 1 : 2; break;
	case 0x5b: from = RO(a); to = RO(d); break;
	case 0x7b: from = RO(d); to = RO(a); break;
	case 0x1b: from = RO(a); to = RO(s); flags = false; break;
	case 0x3b: from = RO(s); to = RO(a); break;
	case 0xba: from = RO(s); to = RO(x); width = XF ? 1 : 2; break;
	case 0x9a: from = RO(x); to = RO(s); flags = false; break;
	case 0xea: from = to = ~0u; break;
	default:
		return false;
	}
	if (ask) {
		return true;
	}
	jSteps(1);
	if (from == ~0u) {
		return true;
	}
	sa1EmitLd(width, 1, from);
	sa1EmitSt(width, to, 1);
	if (flags) {
		jFlagsZN(1, width);
	}
	return true;
}

// PEA: the operand pushed, high byte first.
static void jitPushAddress(const struct BlockOp* o, u32 iramSteps) {
	sa1EmitStI(2, RO(w), o->bytes[1] | o->bytes[2] << 8);
	sa1EmitMovI(1, o->bytes[2]);
	jPush(iramSteps);
	jLastCycleIfCalled();
	sa1EmitMovI(1, o->bytes[1]);
	jPush(iramSteps);
}

// XBA.
static void jitExchange(void) {
	jSteps(2);
	sa1EmitLd(2, 1, RO(a));
	sa1EmitMov(2, 1);
	sa1EmitShr(2, 8);
	sa1EmitShl(1, 8);
	sa1EmitAlu(J_OR, 1, 2);
	sa1EmitAluI(J_AND, 1, 0xffff);
	sa1EmitSt(2, RO(a), 1);
	sa1EmitAluI(J_AND, 1, 0xff);
	jFlagsZN(1, 1);
}

// JMP a, JML al and BRL: the jump, on to the block there.
static void jitJump(const struct BlockOp* o, u32 romSteps) {
	u8 op = o->bytes[0];
	u32 bank = o->pc & 0xff0000, target;
	if (op == 0x82) {
		u32 offset = o->bytes[1] | o->bytes[2] << 8;
		target = bank | (u16) (o->pc + 3 + (s16) offset);
		sa1EmitStI(2, RO(u), offset);
		sa1EmitStI(2, RO(v), target & 0xffff);
		// The idle step, and idleBranch's penalty at an odd address in ROM.
		jSteps(1 + ((target & 1) && inRom(target) ? romSteps : 0));
	} else if (op == 0x4c) {
		target = bank | o->bytes[1] | o->bytes[2] << 8;
		sa1EmitStI(2, RO(w), target & 0xffff);
		jSteps(inRom(target) ? romSteps : 0);
	} else {
		target = o->bytes[1] | o->bytes[2] << 8 | o->bytes[3] << 16;
		sa1EmitStI(2, RO(v), target & 0xffff);
		sa1EmitStI(1, RO(v) + 2, target >> 16);
		sa1EmitStI(1, RO(pc) + 2, target >> 16);
		jSteps(inRom(target) ? romSteps : 0);
	}
	jBusOut(false);
	sa1EmitStI(2, RO(pc), target & 0xffff);
	jChain(target, o->pc, MF, XF);
}

// JMP (a,X): the address read from the program bank.
static void jitJumpIndexed(const struct BlockOp* o, u32 romSteps) {
	u32 operand = o->bytes[1] | o->bytes[2] << 8, bank = o->pc & 0xff0000;
	sa1EmitStI(2, RO(v), operand);
	jSteps(1);
	for (u32 k = 0; k < 2; ++k) {
		if (k == 1) {
			jLastCycleIfCalled();
		}
		sa1EmitLd(2, 0, RO(x));
		sa1EmitAluI(J_ADD, 0, operand + k);
		sa1EmitAluI(J_AND, 0, 0xffff);
		if (bank) {
			sa1EmitAluI(J_OR, 0, bank);
		}
		jRead(!bank, 0);
		sa1EmitSt(1, RO(w) + k, 1);
	}
	sa1EmitLd(2, 0, RO(w));
	sa1EmitSt(2, RO(pc), 0);
	if (bank) {
		sa1EmitAluI(J_OR, 0, bank);
	}
	jIdleJump(romSteps);
}

// JSL al: the bank pushed before the last fetch, its step taken there; the return address less one.
static void jitCallLong(const struct BlockOp* o, u32 iramSteps, u32 romSteps) {
	u32 target = o->bytes[1] | o->bytes[2] << 8 | o->bytes[3] << 16, back = (u16) (o->pc + 3);
	sa1EmitStI(2, RO(v), target & 0xffff);
	sa1EmitMovI(1, o->pc >> 16);
	jPush(iramSteps);
	jSteps(1 + romSteps);
	sa1EmitStI(1, RO(v) + 2, target >> 16);
	sa1EmitMovI(1, back >> 8);
	jPush(iramSteps);
	jLastCycleIfCalled();
	sa1EmitMovI(1, back & 0xff);
	jPush(iramSteps);
	sa1EmitStI(2, RO(pc), target & 0xffff);
	sa1EmitStI(1, RO(pc) + 2, target >> 16);
	jSteps(inRom(target) ? romSteps : 0);
	jChain(target, o->pc, MF, XF);
}

// RTL: the address pulled, plus one within its bank.
static void jitReturnLong(u32 iramSteps, u32 romSteps) {
	jSteps(2);
	for (int k = 0; k < 3; ++k) {
		if (k == 2) {
			jLastCycleIfCalled();
		}
		jPull(iramSteps);
		sa1EmitSt(1, RO(v) + k, 1);
	}
	sa1EmitLd(2, 0, RO(v));
	sa1EmitAluI(J_ADD, 0, 1);
	sa1EmitSt(2, RO(pc), 0);
	sa1EmitLd(1, 0, RO(v) + 2);
	sa1EmitSt(1, RO(pc) + 2, 0);
	sa1EmitShl(0, 16);
	sa1EmitLd(2, 2, RO(pc));
	sa1EmitAlu(J_OR, 0, 2);
	jIdleJump(romSteps);
}

// Whether the instruction is one made host code.
static bool jitHost(u8 op) {
	struct JitOp j;
	u32 flag;
	bool when;
	return jitFind1(op, &j) || jitImplied(op, true) || jitBranch(op, &flag, &when) || op == 0xc2 || op == 0xe2 ||
	       op == 0x20 || op == 0x60 || op == 0xeb || op == 0x4c || op == 0x5c || op == 0x82 || op == 0x22 ||
	       op == 0x6b || op == 0xf4 || op == 0x7c || jitTransfer(op, true) || jitStack(&(struct BlockOp) { .bytes = { op } }, 0, true);
}

static void jStretch(uint8_t* at) {
	sa1JitE = (struct Emitter) { at, at, at + JIT_HOT_PART };
	sa1JitAway = (struct Emitter) { at + JIT_HOT_PART, at + JIT_HOT_PART, at + JIT_STRETCH };
}

// The plain 65816 for the block's instruction n from its kept bytes; past it, the PC where the next
// instruction is.
static void jPlain(const struct Block* b, const uint8_t* kept, u32 n) {
	jBusOut(false);
	if (opMayWrite(b->ops[n].bytes[0])) {
		sa1EmitStartStore();
	}
	sa1EmitArgP(0, kept + n * 4);
	jCallShared(sa1BlockInstruction);
	jGoOn();
	if (n + 1 < b->count) {
		sa1EmitLd(4, 0, RO(pc));
		sa1EmitAluI(J_AND, 0, 0xffffff);
		sa1EmitCmpI(0, b->ops[n + 1].pc);
		jExit(sa1EmitBranch(JC_NE));
	}
}

// The block's code, or NULL if it couldn't be made.
static void* jitMake(const struct Block* b) {
	if (!jCode) {
		if (jFailed) {
			return NULL;
		}
		jCode = mmap(NULL, JIT_CODE_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, CODEMEM_FLAGS, -1, 0);
		if (jCode == MAP_FAILED) {
			jCode = NULL;
			jFailed = true;
			return NULL;
		}
		// Only now that there is memory: without the right to run made code, the switch itself can end
		// the process.
		codeMemWrite();
		sa1JitE = (struct Emitter) { jCode, jCode, jCode + JIT_CODE_SIZE };
		sa1EmitSyncOutMake();
		sa1EmitSyncInMake();
		jAccessStubsMake();
		sa1EmitFlush(jCode, sa1JitE.p);
		jBlocksStart = jCode + ((sa1JitE.p - jCode + 4095) & ~4095);
		jStretch(jBlocksStart);
	} else {
		codeMemWrite();
	}
	if (sa1JitE.end - sa1JitE.p < JIT_BLOCK_MOST || sa1JitAway.end - sa1JitAway.p < JIT_BLOCK_MOST) {
		uint8_t* next = sa1JitE.start + JIT_STRETCH;
		if (next + JIT_STRETCH > jCode + JIT_CODE_SIZE) {
			// Full: every block is made again.
			next = jBlocksStart;
			blockGeneration++;
			jitCellCount = 0;
			jitCellsGeneration = blockGeneration;
			sa1JitPending = NULL;
		}
		jStretch(next);
	}
	// The instructions' bytes, kept for sa1BlockInstruction.
	uint8_t* awayStart = sa1JitAway.p;
	uint8_t* kept = sa1JitAway.p;
	for (u32 n = 0; n < b->count; ++n) {
		memcpy(sa1JitAway.p, b->ops[n].bytes, 4);
		sa1JitAway.p += 4;
	}
	sa1JitAway.p = kept + ((b->count * 4 + 15) & ~15u);
	sa1JitE.p = sa1JitE.start + ((sa1JitE.p - sa1JitE.start + 15) & ~15);
	uint8_t* start = sa1JitE.p;
	bool failed = jFailed;
	jFailed = false;
	jExitCount = 0;
	u32 romSteps = 1 + romConflict(), iramSteps = 1 + 2 * iramConflict();
	jBus.kept = false;
	jLast(b->ops[0].pc);
	sa1EmitPrologue();
	jBody = sa1JitE.p;
	for (u32 n = 0; n < b->count; ++n) {
		const struct BlockOp* o = &b->ops[n];
		u8 op = o->bytes[0];
		u32 length = opLength[op] + (longerWithM(op) && !MF) + (longerWithX(op) && !XF);
		if (n) {
			jExit(sa1EmitLate());
		}
		// The first too, as another block's end can come here.
		if (!jitFast && opMayWrite(op)) {
			jExit(sa1EmitLateToWrite());
		}
		if (n) {
			jLast(o->pc);
		}
		if (opMayWrite(op)) {
			sa1EmitStartOut();
		}
		// JSL takes its last fetch after a push.
		jSteps(op == 0x22 && !EF ? o->steps - romSteps : o->steps);
		struct JitOp j;
		u32 flag;
		bool when;
		bool host = !EF && jitHost(op);
		bool decimal = host && jitFind1(op, &j) && (j.kind == K_ADC || j.kind == K_SBC);
		if (!host) {
			jPlain(b, kept, n);
			continue;
		}
		uint8_t* skip = NULL;
		if (decimal) {
			// Decimal mode: the plain 65816, in the other part.
			jBusOut(false);
			sa1EmitLd(1, 0, RO(df));
			sa1EmitCmpI(0, 0);
			uint8_t* bcd = sa1EmitBranch(JC_NE);
			sa1JitSwap();
			sa1EmitPatch(bcd);
			jPlain(b, kept, n);
			skip = sa1EmitJump();
			sa1JitSwap();
		}
		// The bus and PC as the fetches leave them.
		jBus = (struct JitBus) { true, (o->pc & 0xff0000) | (u16) (o->pc + length - 1), o->bytes[length - 1],
			                 (u16) (o->pc + length) };
		jMayCall = false;
		if (jitFind1(op, &j)) {
			jitBody(o, &j, iramSteps);
		} else if (op == 0xc2 || op == 0xe2) {
			jitFlags(o, op == 0xe2);
		} else if (op == 0x20) {
			jitCall(o, iramSteps, romSteps);
		} else if (op == 0x60) {
			jitReturn(o, iramSteps, romSteps);
		} else if (op == 0x6b) {
			jitReturnLong(iramSteps, romSteps);
		} else if (op == 0x22) {
			jitCallLong(o, iramSteps, romSteps);
		} else if (op == 0x4c || op == 0x5c || op == 0x82) {
			jitJump(o, romSteps);
		} else if (op == 0xeb) {
			jitExchange();
		} else if (op == 0x7c) {
			jitJumpIndexed(o, romSteps);
		} else if (op == 0xf4) {
			jitPushAddress(o, iramSteps);
		} else if (jitTransfer(op, true)) {
			jitTransfer(op, false);
		} else if (jitStack(o, iramSteps, true)) {
			jitStack(o, iramSteps, false);
		} else if (jitBranch(op, &flag, &when)) {
			jitBranchBody(o, flag, when, romSteps);
		} else {
			jitImplied(op, false);
		}
		if (jMayCall) {
			jGoOnIfCalled();
		}
		if (skip) {
			jBusOut(false);
			sa1EmitPatch(skip);
		}
		if (n + 1 == b->count) {
			// Where the block ends but the program goes on to an address known here.
			u32 next = (o->pc & 0xff0000) | (u16) (o->pc + length);
			jBusOut(true);
			if (op == 0xc2 || op == 0xe2) {
				bool set = op == 0xe2;
				jChain(next, o->pc, o->bytes[1] & 0x20 ? set : MF, o->bytes[1] & 0x10 ? set : XF);
			} else if (op == 0x20) {
				jChain((o->pc & 0xff0000) | o->bytes[1] | o->bytes[2] << 8, o->pc, MF, XF);
			} else if (!endsBlock(op)) {
				jChain(next, o->pc, MF, XF);
			}
		}
	}
	// The block's end, then its exits, each setting loop.last on its way to the epilogue.
	jBusOut(false);
	sa1EmitLastOut(jLastPc);
	uint8_t* end = sa1JitE.p;
	sa1EmitEpilogue();
	for (u32 n = 0; n < jExitCount;) {
		if (jExitBus[n].kept) {
			++n;
			continue;
		}
		u32 last = jExitLast[n];
		for (; n < jExitCount && (jExitBus[n].kept || jExitLast[n] == last); ++n) {
			if (!jExitBus[n].kept) {
				sa1EmitPatch(jExits[n]);
			}
		}
		sa1EmitLastOut(last);
		sa1EmitJumpTo(end);
	}
	// The exits that store the bus on their way.
	for (u32 n = 0; n < jExitCount; ++n) {
		if (jExitBus[n].kept) {
			sa1EmitPatch(jExits[n]);
			jBusStore(&jExitBus[n]);
			sa1EmitLastOut(jExitLast[n]);
			sa1EmitJumpTo(end);
		}
	}
	if (sa1JitE.p > sa1JitE.end || sa1JitAway.p > sa1JitAway.end || jFailed) {
		sa1JitE.p = start;
		sa1JitAway.p = awayStart;
		jFailed = failed;
		codeMemRun();
		return NULL;
	}
	jFailed = failed;
	sa1EmitFlush(start, sa1JitE.p);
	sa1EmitFlush(awayStart, sa1JitAway.p);
	codeMemRun();
	return start;
}

// Blocks by key (blockKey), four ways to a set; one of an older generation is gone. A block is made host
// code once it has run JIT_HOT times; till then blockRun runs it the plain way.
enum { JIT_SETS = 1 << 13, JIT_WAYS = 4, JIT_HOT = 8, JIT_NEVER = ~0u };

static struct JitSlot {
	u32 key;
	u32 generation;
	u32 runs;  // JIT_NEVER: no host code can be made
	void* code;
	void* body;
} jitSlots[JIT_SETS][JIT_WAYS];
static u8 jitVictim[JIT_SETS];
static struct JitSlot jitLast = { ~0u, 0, 0, NULL, NULL };
static struct Block jitScratch;

// The host code of the block at PC once it's hot: NULL where there is none yet.
static void* jitFind(void) {
	if (jitFast != systemFast) {
		jitFast = systemFast;
		blockGeneration++;
	}
	if (jitCellsGeneration != blockGeneration) {
		// Blocks of an older generation are gone, and the exits to them.
		jitCellCount = 0;
		jitCellsGeneration = blockGeneration;
		sa1JitPending = NULL;
	}
	u32 key = blockKey();
	struct JitCell* pending = sa1JitPending;
	sa1JitPending = NULL;
	// The block found last time, again.
	if (key == jitLast.key && jitLast.generation == blockGeneration) {
		if (pending && pending->key == key) {
			pending->target = jitLast.body;
		}
		return jitLast.code;
	}
	u32 index = (key ^ key >> 13 ^ key >> 24) & (JIT_SETS - 1);
	struct JitSlot* set = jitSlots[index];
	struct JitSlot* slot = NULL;
	for (u32 way = 0; way < JIT_WAYS; ++way) {
		if (set[way].key == key && set[way].generation == blockGeneration) {
			slot = &set[way];
			break;
		}
	}
	if (!slot) {
		slot = &set[jitVictim[index]++ % JIT_WAYS];
		*slot = (struct JitSlot) { key, blockGeneration, 0, NULL, NULL };
	}
	if (slot->code) {
		jitLast = *slot;
		if (pending && pending->key == key) {
			pending->target = slot->body;
		}
		return slot->code;
	}
	if (slot->runs == JIT_NEVER || ++slot->runs < JIT_HOT) {
		return NULL;
	}
	u32 generation = blockGeneration;
	const struct Block* b = blockMake(&jitScratch, key, true);
	void* code = b ? jitMake(b) : NULL;
	// Made again after a flush, the slot is of the new generation.
	slot->generation = blockGeneration;
	slot->code = code;
	slot->body = code ? jBody : NULL;
	slot->runs = code ? 0 : JIT_NEVER;
	if (!code) {
		return NULL;
	}
	jitLast = *slot;
	if (pending && pending->key == key && generation == blockGeneration) {
		pending->target = jBody;
	}
	return code;
}

#endif
