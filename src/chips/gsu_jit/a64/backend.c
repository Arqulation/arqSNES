/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The AArch64 backend of the GSU recompiler (gsu_jit.inc).
#include "../../gsu_jit-internal.h"
#include "codemem.h"

// x19 the GSU, x20 its clock, x21 the clock it runs up to; values in w9-w14; w16 and w17 scratch.
// Value 6 is SFR, kept in w24 while blocks run.
static const int jReg[7] = { 9, 10, 11, 12, 13, 14, 24 };
#define J_BASE 19
#define J_CLOCK 20
#define J_UNTIL 21
#define J_EPOCH 22
#define J_TMP 16
#define J_TMP2 17

void gsuEmitMov(int d, int a) {
	aMov(&gsuJitE, jReg[d], jReg[a]);
}

void gsuEmitMovI(int d, u32 imm) {
	aMovImm(&gsuJitE, jReg[d], imm);
}

void gsuEmitLd(int width, int d, u32 off) {
	if (width == 1) {
		aLdrb(&gsuJitE, jReg[d], J_BASE, off);
	} else if (width == 2) {
		aLdrh(&gsuJitE, jReg[d], J_BASE, off);
	} else {
		aLdr(&gsuJitE, jReg[d], J_BASE, off);
	}
}

void gsuEmitSt(int width, u32 off, int s) {
	if (width == 1) {
		aStrb(&gsuJitE, jReg[s], J_BASE, off);
	} else if (width == 2) {
		aStrh(&gsuJitE, jReg[s], J_BASE, off);
	} else {
		aStr(&gsuJitE, jReg[s], J_BASE, off);
	}
}

void gsuEmitStI(int width, u32 off, u32 imm) {
	int r = ZR;
	if (imm) {
		aMovImm(&gsuJitE, J_TMP, imm);
		r = J_TMP;
	}
	if (width == 1) {
		aStrb(&gsuJitE, r, J_BASE, off);
	} else if (width == 2) {
		aStrh(&gsuJitE, r, J_BASE, off);
	} else {
		aStr(&gsuJitE, r, J_BASE, off);
	}
}

static const uint32_t jAluA[5] = { A_ADD, A_SUB, A_AND, A_ORR, A_EOR };

void gsuEmitAlu(int op, int d, int a, int b) {
	aDp(&gsuJitE, jAluA[op], jReg[d], jReg[a], jReg[b], S_LSL, 0);
}

void gsuEmitAluI(int op, int d, int a, u32 imm) {
	aMovImm(&gsuJitE, J_TMP, imm);
	aDp(&gsuJitE, jAluA[op], jReg[d], jReg[a], J_TMP, S_LSL, 0);
}

void gsuEmitShift(int op, int d, int a, int amount) {
	if (op == J_LSL) {
		aLslImm(&gsuJitE, jReg[d], jReg[a], amount);
	} else if (op == J_LSR) {
		aLsrImm(&gsuJitE, jReg[d], jReg[a], amount);
	} else {
		aAsrImm(&gsuJitE, jReg[d], jReg[a], amount);
	}
}

void gsuEmitExt(int kind, int d, int a) {
	if (kind == J_SXTB) {
		aSxtb(&gsuJitE, jReg[d], jReg[a]);
	} else if (kind == J_SXTH) {
		aSxth(&gsuJitE, jReg[d], jReg[a]);
	} else if (kind == J_UXTB) {
		aUbfx(&gsuJitE, jReg[d], jReg[a], 0, 8);
	} else {
		aUxth(&gsuJitE, jReg[d], jReg[a]);
	}
}

void gsuEmitMul(int d, int a, int b) {
	aMadd(&gsuJitE, jReg[d], jReg[a], jReg[b], ZR);
}

void gsuEmitSetNe0(int d, int a) {
	aDpImm(&gsuJitE, A_SUBS_IMM, ZR, jReg[a], 0);
	aCset(&gsuJitE, jReg[d], C_NE);
}

void gsuEmitSetEq0(int d, int a) {
	aDpImm(&gsuJitE, A_SUBS_IMM, ZR, jReg[a], 0);
	aCset(&gsuJitE, jReg[d], C_EQ);
}

uint8_t* gsuEmitBranchZ(int a) {
	return aCbz(&gsuJitE, jReg[a], NULL);
}

uint8_t* gsuEmitBranchNZ(int a) {
	return aCbnz(&gsuJitE, jReg[a], NULL);
}

void gsuEmitPatchHere(uint8_t* site) {
	patchHere(&gsuJitE, site);
}

void gsuEmitPatchTo(uint8_t* site, const void* target) {
	patchBranch(site, target);
}

uint8_t* gsuEmitDeadline(void) {
	aDp(&gsuJitE, A_SUBS | W64, ZR, J_UNTIL, J_CLOCK, S_LSL, 0);
	return aBcond(&gsuJitE, C_LO, NULL);
}

void gsuEmitExitInfo(u32 index) {
	aMovImm(&gsuJitE, 0, index);
	aB(&gsuJitE, gsuJitExitState);
}

void gsuEmitClockAdd(u64 amount) {
	aMovImm64(&gsuJitE, J_TMP, amount);
	aDp(&gsuJitE, A_ADD | W64, J_CLOCK, J_CLOCK, J_TMP, S_LSL, 0);
}

void gsuEmitCallI(const void* fn, u32 imm) {
	aMovImm(&gsuJitE, 0, imm);
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) fn);
	aBlr(&gsuJitE, J_TMP);
}

void gsuEmitCallR(const void* fn, int a) {
	aMov(&gsuJitE, 0, jReg[a]);
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) fn);
	aBlr(&gsuJitE, J_TMP);
}

void gsuEmitCallV(const void* fn) {
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) fn);
	aBlr(&gsuJitE, J_TMP);
	aMov(&gsuJitE, jReg[0], 0);
}

uint8_t* gsuEmitJump(void) {
	return aB(&gsuJitE, NULL);
}

void gsuEmitJumpExit(void) {
	aB(&gsuJitE, gsuJitExit);
}

void gsuEmitJumpTo(const void* target) {
	aB(&gsuJitE, target);
}

void gsuEmitChain(struct JitSlot* slot, int n, int last) {
	int a = -1;
	if (last >= 0) {
		gsuEmitStI(1, GOFF(opcode), (u32) last);
	}
	if (n >= 0) {
		a = 0;
		gsuEmitLd(2, a, GOFF(r[n]));
	}
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) slot);
	uint8_t* other = NULL;
	if (a >= 0) {
		aLdr(&gsuJitE, J_TMP2, J_TMP, offsetof(struct JitSlot, pc));
		aDp(&gsuJitE, A_SUBS, ZR, J_TMP2, jReg[a], S_LSL, 0);
		other = aBcond(&gsuJitE, C_NE, NULL);
	}
	aLdr(&gsuJitE, J_TMP2, J_TMP, 0);
	aDp(&gsuJitE, A_SUBS, ZR, J_TMP2, J_EPOCH, S_LSL, 0);
	uint8_t* miss = aBcond(&gsuJitE, C_NE, NULL);
	aLdrX(&gsuJitE, J_TMP2, J_TMP, offsetof(struct JitSlot, target));
	aBr(&gsuJitE, J_TMP2);
	patchHere(&gsuJitE, miss);
	if (other) {
		patchHere(&gsuJitE, other);
	}
	aMovImm64(&gsuJitE, J_TMP2, (u64) (uintptr_t) &gsuJitLastSlot);
	aStrX(&gsuJitE, J_TMP, J_TMP2, 0);
}

uint8_t* gsuEmitBranchEqI(int a, u32 imm) {
	aMovImm(&gsuJitE, J_TMP, imm);
	aDp(&gsuJitE, A_SUBS, ZR, jReg[a], J_TMP, S_LSL, 0);
	return aBcond(&gsuJitE, C_EQ, NULL);
}

void gsuEmitClockOut(void) {
	aStrX(&gsuJitE, J_CLOCK, J_BASE, GOFF(th.clock));
}

void gsuEmitClockIn(void) {
	aLdrX(&gsuJitE, J_CLOCK, J_BASE, GOFF(th.clock));
}

void gsuEmitTrampolines(void) {
	gsuJitEnter = (void (*)(const void*, u64)) gsuJitE.p;
	aPush(&gsuJitE, 29, 30, 64);
	aStp(&gsuJitE, 19, 20, 16);
	aStp(&gsuJitE, 21, 22, 32);
	aStp(&gsuJitE, 23, 24, 48);
	aMovImm64(&gsuJitE, J_BASE, (u64) (uintptr_t) &gsu);
	aLdrX(&gsuJitE, J_CLOCK, J_BASE, GOFF(th.clock));
	aMovX(&gsuJitE, J_UNTIL, 1);
	aLdrh(&gsuJitE, 24, J_BASE, GOFF(sfr));
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) &gsuJitChainEpoch);
	aLdr(&gsuJitE, J_EPOCH, J_TMP, 0);
	aBr(&gsuJitE, 0);
	gsuJitExitState = gsuJitE.p;
	aStrh(&gsuJitE, 24, J_BASE, GOFF(sfr));
	aStrX(&gsuJitE, J_CLOCK, J_BASE, GOFF(th.clock));
	aMovImm64(&gsuJitE, J_TMP, (u64) (uintptr_t) gsuJitApplyExit);
	aBlr(&gsuJitE, J_TMP);
	uint8_t* done = aB(&gsuJitE, NULL);
	gsuJitExit = gsuJitE.p;
	aStrh(&gsuJitE, 24, J_BASE, GOFF(sfr));
	aStrX(&gsuJitE, J_CLOCK, J_BASE, GOFF(th.clock));
	patchHere(&gsuJitE, done);
	aLdp(&gsuJitE, 23, 24, 48);
	aLdp(&gsuJitE, 21, 22, 32);
	aLdp(&gsuJitE, 19, 20, 16);
	aPop(&gsuJitE, 29, 30, 64);
	aRet(&gsuJitE);
}

void gsuEmitFlush(uint8_t* start, uint8_t* end) {
	codeMemFlush((char*) start, (char*) end);
}
