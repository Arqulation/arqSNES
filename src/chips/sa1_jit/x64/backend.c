/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The x86-64 backend of the SA-1 recompiler (sa1_jit.inc).
#include "../../sa1_jit-internal.h"

static const int jv[4] = { RAX, RCX, RDX, R8 };
#define JB RBX

void sa1EmitLd(int width, int d, u32 off) {
	if (width == 4) {
		xLoad(&sa1JitE, 4, jv[d], M(JB, off));
	} else {
		xMovzx(&sa1JitE, jv[d], width, M(JB, off));
	}
}

void sa1EmitSt(int width, u32 off, int s) {
	xStore(&sa1JitE, width, M(JB, off), jv[s]);
}

void sa1EmitStI(int width, u32 off, u32 imm) {
	xStoreI(&sa1JitE, width, M(JB, off), imm);
}

void sa1EmitMovI(int d, u32 imm) {
	xMovI(&sa1JitE, jv[d], imm);
}

void sa1EmitMov(int d, int a) {
	xMovRR(&sa1JitE, 4, jv[d], jv[a]);
}

static const int jAluX[5] = { X_ADD, X_SUB, X_AND, X_OR, X_XOR };

void sa1EmitAluI(int op, int d, u32 imm) {
	xAluI(&sa1JitE, jAluX[op], 4, R(jv[d]), (int32_t) imm);
}

void sa1EmitAlu(int op, int d, int s) {
	xAluRR(&sa1JitE, jAluX[op], 4, R(jv[d]), jv[s]);
}

void sa1EmitShr(int d, int n) {
	xShiftI(&sa1JitE, X_SHR, 4, R(jv[d]), n);
}

void sa1EmitShl(int d, int n) {
	xShiftI(&sa1JitE, X_SHL, 4, R(jv[d]), n);
}

static const int jCc[4] = { CC_E, CC_NE, CC_AE, CC_B };

void sa1EmitCmpI(int a, u32 imm) {
	sa1JitStepsOut();
	xAluI(&sa1JitE, X_CMP, 4, R(jv[a]), (int32_t) imm);
}

void sa1EmitCmp(int a, int b) {
	sa1JitStepsOut();
	xAluRR(&sa1JitE, X_CMP, 4, R(jv[a]), jv[b]);
}

// The flag byte at off = the condition of the last compare.
void sa1EmitSetFlag(int cond, u32 off) {
	sa1JitStepsKept();
	xSetcc(&sa1JitE, jCc[cond], M(JB, off));
}

uint8_t* sa1EmitBranch(int cond) {
	sa1JitStepsKept();
	return xJcc(&sa1JitE, jCc[cond], NULL);
}

uint8_t* sa1EmitJump(void) {
	sa1JitStepsOut();
	return xJmp(&sa1JitE, NULL);
}

void sa1EmitJumpTo(const uint8_t* to) {
	sa1JitStepsOut();
	xJmp(&sa1JitE, to);
}

// A branch in either part to here, unless code has been left out of a part that's full.
void sa1EmitPatch(uint8_t* site) {
	sa1JitStepsOut();
	if (sa1JitE.p <= sa1JitE.end && sa1JitAway.p <= sa1JitAway.end) {
		patchRel32(site, sa1JitE.p);
	}
}

void sa1EmitArg(int n, int v) {
	xMovRR(&sa1JitE, 4, n ? RSI : RDI, jv[v]);
}

void sa1EmitArgP(int n, const void* p) {
	xMovI64(&sa1JitE, n ? RSI : RDI, (u64) (uintptr_t) p);
}

// The clock while a block runs: r14 the SA-1's, r15 the S-CPU's, rbp what a step adds (2 x the scalar);
// r13 the steps since the H and V counters were last brought up to date.
// Out: the clock, H and V counters as fastSteps leaves them, r13 starting again at 0.
void sa1EmitSyncOutMake(void) {
	sa1JitSyncOut = sa1JitE.p;
	xStore(&sa1JitE, 8, M(JB, SO(th.clock)), R14);
	xMovzx(&sa1JitE, R9, 2, M(JB, SO(status.hcounter)));
	xAluRR(&sa1JitE, X_ADD, 4, R(R9), R13);
	xAluRR(&sa1JitE, X_ADD, 4, R(R9), R13);
	uint8_t* line = sa1JitE.p;
	xAluI(&sa1JitE, X_CMP, 4, R(R9), 1364);
	uint8_t* same = xJcc(&sa1JitE, CC_B, NULL);
	xAluI(&sa1JitE, X_SUB, 4, R(R9), 1364);
	xMovzx(&sa1JitE, R10, 2, M(JB, SO(status.vcounter)));
	xAluI(&sa1JitE, X_ADD, 4, R(R10), 1);
	xMovzx(&sa1JitE, R11, 2, M(JB, SO(status.scanlines)));
	xAluRR(&sa1JitE, X_CMP, 4, R(R10), R11);
	uint8_t* within = xJcc(&sa1JitE, CC_B, NULL);
	xMovI(&sa1JitE, R10, 0);
	patchHere(&sa1JitE, within);
	xStore(&sa1JitE, 2, M(JB, SO(status.vcounter)), R10);
	xJmp(&sa1JitE, line);
	patchHere(&sa1JitE, same);
	xStore(&sa1JitE, 2, M(JB, SO(status.hcounter)), R9);
	xMovI(&sa1JitE, R13, 0);
	xRet(&sa1JitE);
}

// In: both clocks again.
void sa1EmitSyncInMake(void) {
	sa1JitSyncIn = sa1JitE.p;
	xLoad(&sa1JitE, 8, R14, M(JB, SO(th.clock)));
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &cpu.th.clock);
	xLoad(&sa1JitE, 8, R15, M(R11, 0));
	xRet(&sa1JitE);
}

// A call: the clock out before it and in after; its result is in value 0.
void sa1EmitCall(const void* fn) {
	sa1JitStepsOut();
	xCall(&sa1JitE, sa1JitSyncOut);
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) fn);
	xCallR(&sa1JitE, R11);
	xPush(&sa1JitE, RAX);
	xCall(&sa1JitE, sa1JitSyncIn);
	xPop(&sa1JitE, RAX);
}

// A byte of I-RAM at the address in value a into value d.
void sa1EmitLdIram(int d, int a) {
	xMovzx(&sa1JitE, jv[d], 1, MI(JB, jv[a], 1, SO(iram)));
}

void sa1EmitStIram(int a, int s) {
	xStore(&sa1JitE, 1, MI(JB, jv[a], 1, SO(iram)), jv[s]);
}

// A byte of the cartridge's RAM at the offset in value a: into value d, or from value s.
void sa1EmitLdRam(int d, int a) {
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &cart.ram);
	xLoad(&sa1JitE, 8, R11, M(R11, 0));
	xMovzx(&sa1JitE, jv[d], 1, MI(R11, jv[a], 1, 0));
}

void sa1EmitStRam(int a, int s) {
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &cart.ram);
	xLoad(&sa1JitE, 8, R11, M(R11, 0));
	xStore(&sa1JitE, 1, MI(R11, jv[a], 1, 0), jv[s]);
}

// A byte at an absolute address: loaded into d, or set to imm.
void sa1EmitLdAbs8(int d, const void* p) {
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) p);
	xMovzx(&sa1JitE, jv[d], 1, M(R11, 0));
}

void sa1EmitStAbs8(const void* p, u32 imm) {
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) p);
	xStoreI(&sa1JitE, 1, M(R11, 0), imm);
}

void sa1EmitCalledSet(u32 imm) {
	sa1EmitStAbs8(&sa1JitCalled, imm);
}

// A branch taken once something has called out.
uint8_t* sa1EmitIfCalled(void) {
	sa1JitStepsOut();
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &sa1JitCalled);
	xAluI(&sa1JitE, X_CMP, 1, M(R11, 0), 0);
	return xJcc(&sa1JitE, CC_NE, NULL);
}

// imm stored at two offsets, width bytes each.
void sa1EmitStI2(int width, u32 off1, u32 off2, u32 imm) {
	sa1EmitStI(width, off1, imm);
	sa1EmitStI(width, off2, imm);
}

// Value d = value b << 16, plus imm.
void sa1EmitShl16Add(int d, int b, u32 imm) {
	if (d != b) {
		sa1EmitMov(d, b);
	}
	sa1EmitShl(d, 16);
	sa1EmitAluI(J_ADD, d, imm);
}

// Value d = value a shifted right by n.
void sa1EmitShrFrom(int d, int a, int n) {
	xMovRR(&sa1JitE, 4, jv[d], jv[a]);
	xShiftI(&sa1JitE, X_SHR, 4, R(jv[d]), n);
}

// loop.last on the way out of a block, set in r12 by the exit taken.
void sa1EmitLastOut(u32 pc) {
	xMovI(&sa1JitE, R12, pc);
}

// No register is free for it here: it is put there at once.
void sa1EmitStartOut(void) {
	sa1JitStepsOut();
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) sa1JitStart);
	xStore(&sa1JitE, 8, M(R11, 0), R14);
}

void sa1EmitStartStore(void) {
}

// To the cell's block if there is one; if not, the cell left for blockRun and on to a jump in the other
// part, for the caller to place.
uint8_t* sa1EmitChainJump(struct JitCell* cell) {
	sa1JitStepsOut();
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &cell->target);
	xLoad(&sa1JitE, 8, R11, M(R11, 0));
	xTest(&sa1JitE, 8, R(R11), R11);
	uint8_t* miss = xJcc(&sa1JitE, CC_E, NULL);
	xJmpR(&sa1JitE, R11);
	sa1JitSwap();
	sa1EmitPatch(miss);
	xMovI64(&sa1JitE, R10, (u64) (uintptr_t) cell);
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) &sa1JitPending);
	xStore(&sa1JitE, 8, M(R11, 0), R10);
	uint8_t* on = xJmp(&sa1JitE, NULL);
	sa1JitSwap();
	return on;
}

// Shared code: entered with a call from a block, the stack kept aligned for its calls to C.
void sa1EmitStubEnter(void) {
	xAluI(&sa1JitE, X_SUB, 8, R(RSP), 8);
}

void sa1EmitStubLeave(void) {
	sa1JitStepsOut();
	xAluI(&sa1JitE, X_ADD, 8, R(RSP), 8);
	xRet(&sa1JitE);
}

void sa1EmitCallStub(const uint8_t* stub) {
	sa1JitStepsOut();
	xCall(&sa1JitE, stub);
}

void sa1EmitStepsAdd(u32 n) {
	if (n == 1) {
		xAluRR(&sa1JitE, X_ADD, 8, R(R14), RBP);
	} else {
		xMovI(&sa1JitE, R10, n);
		xMovRR(&sa1JitE, 8, R9, RBP);
		xImul(&sa1JitE, 8, R9, R(R10));
		xAluRR(&sa1JitE, X_ADD, 8, R(R14), R9);
	}
	xAluI(&sa1JitE, X_ADD, 4, R(R13), (int32_t) n);
}

// To the site's target once the SA-1 is past the S-CPU.
uint8_t* sa1EmitLate(void) {
	sa1JitStepsOut();
	xAluRR(&sa1JitE, X_CMP, 8, R(R15), R14);
	return xJcc(&sa1JitE, CC_B, NULL);
}

uint8_t* sa1EmitLateToWrite(void) {
	sa1JitStepsOut();
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) sa1JitWriteLimit);
	xAluRR(&sa1JitE, X_CMP, 8, M(R11, 0), R14);
	return xJcc(&sa1JitE, CC_B, NULL);
}

void sa1EmitPrologue(void) {
	xPush(&sa1JitE, JB);
	xPush(&sa1JitE, RBP);
	xPush(&sa1JitE, R12);
	xPush(&sa1JitE, R13);
	xPush(&sa1JitE, R14);
	xPush(&sa1JitE, R15);
	xAluI(&sa1JitE, X_SUB, 8, R(RSP), 8);
	xMovI64(&sa1JitE, JB, (u64) (uintptr_t) &sa1);
	xMovI(&sa1JitE, R13, 0);
	xLoad(&sa1JitE, 8, RBP, M(JB, SO(th.scalar)));
	xAluRR(&sa1JitE, X_ADD, 8, R(RBP), RBP);
	xCall(&sa1JitE, sa1JitSyncIn);
}

void sa1EmitEpilogue(void) {
	sa1JitStepsOut();
	xCall(&sa1JitE, sa1JitSyncOut);
	xMovI64(&sa1JitE, R11, (u64) (uintptr_t) sa1JitLoopLast);
	xStore(&sa1JitE, 4, M(R11, 0), R12);
	xAluI(&sa1JitE, X_ADD, 8, R(RSP), 8);
	xPop(&sa1JitE, R15);
	xPop(&sa1JitE, R14);
	xPop(&sa1JitE, R13);
	xPop(&sa1JitE, R12);
	xPop(&sa1JitE, RBP);
	xPop(&sa1JitE, JB);
	xRet(&sa1JitE);
}

void sa1EmitFlush(uint8_t* start, uint8_t* end) {
	(void) start;
	(void) end;
}
