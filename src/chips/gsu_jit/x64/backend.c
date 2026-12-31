/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The x86-64 backend of the GSU recompiler (gsu_jit.inc).
#include "../../gsu_jit-internal.h"

// rbx the GSU, r12 its clock, r13 the clock it runs up to; values in eax, ecx, edx, esi, edi, r8d.
// Value 6 is SFR, kept in rbp while blocks run.
static const int jReg[7] = { RAX, RCX, RDX, RSI, RDI, R8, RBP };
#define J_BASE RBX
#define J_CLOCK R12
#define J_UNTIL R13
#define J_EPOCH R14

void gsuEmitMov(int d, int a) {
	xMovRR(&gsuJitE, 4, jReg[d], jReg[a]);
}

void gsuEmitMovI(int d, u32 imm) {
	xMovIKeepFlags(&gsuJitE, jReg[d], imm);
}

void gsuEmitLd(int width, int d, u32 off) {
	if (width == 4) {
		xLoad(&gsuJitE, 4, jReg[d], M(J_BASE, off));
	} else {
		xMovzx(&gsuJitE, jReg[d], width, M(J_BASE, off));
	}
}

void gsuEmitSt(int width, u32 off, int s) {
	xStore(&gsuJitE, width, M(J_BASE, off), jReg[s]);
}

void gsuEmitStI(int width, u32 off, u32 imm) {
	xStoreI(&gsuJitE, width, M(J_BASE, off), imm);
}

static const int jAluX[5] = { X_ADD, X_SUB, X_AND, X_OR, X_XOR };

void gsuEmitAlu(int op, int d, int a, int b) {
	if (d == b && d != a) {
		// d = a op d: only commutative ones come this way.
		xAluRR(&gsuJitE, jAluX[op], 4, R(jReg[d]), jReg[a]);
		return;
	}
	xMovRR(&gsuJitE, 4, jReg[d], jReg[a]);
	xAluRR(&gsuJitE, jAluX[op], 4, R(jReg[d]), jReg[b]);
}

void gsuEmitAluI(int op, int d, int a, u32 imm) {
	xMovRR(&gsuJitE, 4, jReg[d], jReg[a]);
	xAluI(&gsuJitE, jAluX[op], 4, R(jReg[d]), (int32_t) imm);
}

void gsuEmitShift(int op, int d, int a, int amount) {
	static const int x[3] = { X_SHL, X_SHR, X_SAR };
	xMovRR(&gsuJitE, 4, jReg[d], jReg[a]);
	xShiftI(&gsuJitE, x[op], 4, R(jReg[d]), amount);
}

void gsuEmitExt(int kind, int d, int a) {
	if (kind == J_SXTB || kind == J_SXTH) {
		xMovsx(&gsuJitE, jReg[d], kind == J_SXTB ? 1 : 2, R(jReg[a]));
	} else {
		xMovzx(&gsuJitE, jReg[d], kind == J_UXTB ? 1 : 2, R(jReg[a]));
	}
}

void gsuEmitMul(int d, int a, int b) {
	xMovRR(&gsuJitE, 4, jReg[d], jReg[a]);
	xImul(&gsuJitE, 4, jReg[d], R(jReg[b]));
}

// d = (a != 0) or (a == 0).
void gsuEmitSetNe0(int d, int a) {
	xTest(&gsuJitE, 4, R(jReg[a]), jReg[a]);
	xSetcc(&gsuJitE, CC_NE, R(jReg[d]));
	xMovzx(&gsuJitE, jReg[d], 1, R(jReg[d]));
}

void gsuEmitSetEq0(int d, int a) {
	xTest(&gsuJitE, 4, R(jReg[a]), jReg[a]);
	xSetcc(&gsuJitE, CC_E, R(jReg[d]));
	xMovzx(&gsuJitE, jReg[d], 1, R(jReg[d]));
}

// Forward branches, patched with gsuEmitPatchHere.
uint8_t* gsuEmitBranchZ(int a) {
	xTest(&gsuJitE, 4, R(jReg[a]), jReg[a]);
	return xJcc(&gsuJitE, CC_E, NULL);
}

uint8_t* gsuEmitBranchNZ(int a) {
	xTest(&gsuJitE, 4, R(jReg[a]), jReg[a]);
	return xJcc(&gsuJitE, CC_NE, NULL);
}

void gsuEmitPatchHere(uint8_t* site) {
	patchHere(&gsuJitE, site);
}

void gsuEmitPatchTo(uint8_t* site, const void* target) {
	patchRel32(site, target);
}

// To the site's target when the GSU is past the clock it runs up to.
uint8_t* gsuEmitDeadline(void) {
	xAluRR(&gsuJitE, X_CMP, 8, R(J_UNTIL), J_CLOCK);
	return xJcc(&gsuJitE, CC_B, NULL);
}

// An exit that names its JitExitInfo.
void gsuEmitExitInfo(u32 index) {
	xMovIKeepFlags(&gsuJitE, RDI, index);
	xJmp(&gsuJitE, gsuJitExitState);
}

void gsuEmitClockAdd(u64 amount) {
	if (amount < 0x80000000u) {
		xAluI(&gsuJitE, X_ADD, 8, R(J_CLOCK), (int32_t) amount);
	} else {
		xMovI64(&gsuJitE, R9, amount);
		xAluRR(&gsuJitE, X_ADD, 8, R(J_CLOCK), R9);
	}
}

void gsuEmitCallI(const void* fn, u32 imm) {
	xMovIKeepFlags(&gsuJitE, RDI, imm);
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) fn);
	xCallR(&gsuJitE, R11);
}

void gsuEmitCallR(const void* fn, int a) {
	xMovRR(&gsuJitE, 4, RDI, jReg[a]);
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) fn);
	xCallR(&gsuJitE, R11);
}

// A call to a C function that returns a value, into value 0 (eax).
void gsuEmitCallV(const void* fn) {
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) fn);
	xCallR(&gsuJitE, R11);
}

uint8_t* gsuEmitJump(void) {
	return xJmp(&gsuJitE, NULL);
}

void gsuEmitJumpExit(void) {
	xJmp(&gsuJitE, gsuJitExit);
}

void gsuEmitJumpTo(const void* target) {
	xJmp(&gsuJitE, target);
}

// To the slot's block if it was found in this epoch (and for R15 in a, if a >= 0); on, if not, with
// the slot named.
void gsuEmitChain(struct JitSlot* slot, int n, int last) {
	int a = -1;
	if (last >= 0) {
		gsuEmitStI(1, GOFF(opcode), (u32) last);
	}
	if (n >= 0) {
		a = 0;
		gsuEmitLd(2, a, GOFF(r[n]));
	}
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) slot);
	uint8_t* other = NULL;
	if (a >= 0) {
		xAluRM(&gsuJitE, X_CMP, 4, jReg[a], M(R11, offsetof(struct JitSlot, pc)));
		other = xJcc(&gsuJitE, CC_NE, NULL);
	}
	xAluRM(&gsuJitE, X_CMP, 4, J_EPOCH, M(R11, 0));
	uint8_t* miss = xJcc(&gsuJitE, CC_NE, NULL);
	xJmpM(&gsuJitE, M(R11, offsetof(struct JitSlot, target)));
	patchHere(&gsuJitE, miss);
	if (other) {
		patchHere(&gsuJitE, other);
	}
	xMovI64(&gsuJitE, R10, (u64) (uintptr_t) &gsuJitLastSlot);
	xStore(&gsuJitE, 8, M(R10, 0), R11);
}

// To the site's target if a equals imm, or is at most imm (unsigned).
uint8_t* gsuEmitBranchEqI(int a, u32 imm) {
	xAluI(&gsuJitE, X_CMP, 4, R(jReg[a]), (int32_t) imm);
	return xJcc(&gsuJitE, CC_E, NULL);
}

// The clock out to gsu.th.clock for a C function that moves it on, and back.
void gsuEmitClockOut(void) {
	xStore(&gsuJitE, 8, M(J_BASE, GOFF(th.clock)), J_CLOCK);
}

void gsuEmitClockIn(void) {
	xLoad(&gsuJitE, 8, J_CLOCK, M(J_BASE, GOFF(th.clock)));
}

// void enter(code, until): the state's registers loaded, the block jumped to; the exit stores the
// clock back and returns.
void gsuEmitTrampolines(void) {
	gsuJitEnter = (void (*)(const void*, u64)) gsuJitE.p;
	xPush(&gsuJitE, RBX);
	xPush(&gsuJitE, RBP);
	xPush(&gsuJitE, R12);
	xPush(&gsuJitE, R13);
	xPush(&gsuJitE, R14);
	xPush(&gsuJitE, R15);
	xAluI(&gsuJitE, X_SUB, 8, R(RSP), 8);
	xMovI64(&gsuJitE, J_BASE, (u64) (uintptr_t) &gsu);
	xLoad(&gsuJitE, 8, J_CLOCK, M(J_BASE, GOFF(th.clock)));
	xMovRR(&gsuJitE, 8, J_UNTIL, RSI);
	xMovzx(&gsuJitE, RBP, 2, M(J_BASE, GOFF(sfr)));
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) &gsuJitChainEpoch);
	xLoad(&gsuJitE, 4, J_EPOCH, M(R11, 0));
	xJmpR(&gsuJitE, RDI);
	gsuJitExitState = gsuJitE.p;
	xStore(&gsuJitE, 2, M(J_BASE, GOFF(sfr)), RBP);
	xStore(&gsuJitE, 8, M(J_BASE, GOFF(th.clock)), J_CLOCK);
	xMovI64(&gsuJitE, R11, (u64) (uintptr_t) gsuJitApplyExit);
	xCallR(&gsuJitE, R11);
	uint8_t* done = xJmp(&gsuJitE, NULL);
	gsuJitExit = gsuJitE.p;
	xStore(&gsuJitE, 2, M(J_BASE, GOFF(sfr)), RBP);
	xStore(&gsuJitE, 8, M(J_BASE, GOFF(th.clock)), J_CLOCK);
	patchHere(&gsuJitE, done);
	xAluI(&gsuJitE, X_ADD, 8, R(RSP), 8);
	xPop(&gsuJitE, R15);
	xPop(&gsuJitE, R14);
	xPop(&gsuJitE, R13);
	xPop(&gsuJitE, R12);
	xPop(&gsuJitE, RBP);
	xPop(&gsuJitE, RBX);
	xRet(&gsuJitE);
}

void gsuEmitFlush(uint8_t* start, uint8_t* end) {
	(void) start;
	(void) end;
}
