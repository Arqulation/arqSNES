/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The AArch64 backend of the SA-1 recompiler (sa1_jit.inc).
#include "../../sa1_jit-internal.h"
#include "codemem.h"

static const int jv[4] = { 9, 10, 11, 12 };
#define JB 19
#define JT 16
#define JT2 17

void sa1EmitLd(int width, int d, u32 off) {
	if (width == 1) {
		aLdrb(&sa1JitE, jv[d], JB, off);
	} else if (width == 2) {
		aLdrh(&sa1JitE, jv[d], JB, off);
	} else {
		aLdr(&sa1JitE, jv[d], JB, off);
	}
}

static void jStR(int width, u32 off, int r) {
	if (width == 1) {
		aStrb(&sa1JitE, r, JB, off);
	} else if (width == 2) {
		aStrh(&sa1JitE, r, JB, off);
	} else {
		aStr(&sa1JitE, r, JB, off);
	}
}

void sa1EmitSt(int width, u32 off, int s) {
	jStR(width, off, jv[s]);
}

void sa1EmitStI(int width, u32 off, u32 imm) {
	if (!imm) {
		jStR(width, off, ZR);
		return;
	}
	aMovImm(&sa1JitE, JT, imm);
	jStR(width, off, JT);
}

void sa1EmitMovI(int d, u32 imm) {
	aMovImm(&sa1JitE, jv[d], imm);
}

void sa1EmitMov(int d, int a) {
	aMov(&sa1JitE, jv[d], jv[a]);
}

static const uint32_t jAluA[5] = { A_ADD, A_SUB, A_AND, A_ORR, A_EOR };

void sa1EmitAluI(int op, int d, u32 imm) {
	if ((op == J_ADD || op == J_SUB) && imm < 4096) {
		aDpImm(&sa1JitE, op == J_ADD ? A_ADD_IMM : A_SUB_IMM, jv[d], jv[d], imm);
		return;
	}
	static const uint32_t logic[5] = { 0, 0, A_AND_IMM, A_ORR_IMM, A_EOR_IMM };
	if (logic[op] && aLogicImm(&sa1JitE, logic[op], jv[d], jv[d], imm)) {
		return;
	}
	aMovImm(&sa1JitE, JT, imm);
	aDp(&sa1JitE, jAluA[op], jv[d], jv[d], JT, S_LSL, 0);
}

void sa1EmitAlu(int op, int d, int s) {
	aDp(&sa1JitE, jAluA[op], jv[d], jv[d], jv[s], S_LSL, 0);
}

void sa1EmitShr(int d, int n) {
	aLsrImm(&sa1JitE, jv[d], jv[d], n);
}

void sa1EmitShl(int d, int n) {
	aLslImm(&sa1JitE, jv[d], jv[d], n);
}

static const int jCc[4] = { C_EQ, C_NE, C_HS, C_LO };

void sa1EmitCmpI(int a, u32 imm) {
	sa1JitStepsOut();
	if (imm < 4096) {
		aDpImm(&sa1JitE, A_SUBS_IMM, ZR, jv[a], imm);
		return;
	}
	aMovImm(&sa1JitE, JT, imm);
	aDp(&sa1JitE, A_SUBS, ZR, jv[a], JT, S_LSL, 0);
}

void sa1EmitCmp(int a, int b) {
	sa1JitStepsOut();
	aDp(&sa1JitE, A_SUBS, ZR, jv[a], jv[b], S_LSL, 0);
}

void sa1EmitSetFlag(int cond, u32 off) {
	sa1JitStepsKept();
	aCset(&sa1JitE, JT, jCc[cond]);
	aStrb(&sa1JitE, JT, JB, off);
}

uint8_t* sa1EmitBranch(int cond) {
	sa1JitStepsKept();
	return aBcond(&sa1JitE, jCc[cond], NULL);
}

uint8_t* sa1EmitJump(void) {
	sa1JitStepsOut();
	return aB(&sa1JitE, NULL);
}

void sa1EmitJumpTo(const uint8_t* to) {
	sa1JitStepsOut();
	aB(&sa1JitE, to);
}

void sa1EmitPatch(uint8_t* site) {
	sa1JitStepsOut();
	if (sa1JitE.p <= sa1JitE.end && sa1JitAway.p <= sa1JitAway.end) {
		patchBranch(site, sa1JitE.p);
	}
}

void sa1EmitArg(int n, int v) {
	aMov(&sa1JitE, n, jv[v]);
}

void sa1EmitArgP(int n, const void* p) {
	aMovImm64(&sa1JitE, n, (u64) (uintptr_t) p);
}

// x22 the SA-1's clock, x23 the S-CPU's, x24 what a step adds; x21 the steps since the H and V counters
// were last brought up to date. Out and in as on x86-64; x15-x17 are theirs.
void sa1EmitSyncOutMake(void) {
	sa1JitSyncOut = sa1JitE.p;
	aStrX(&sa1JitE, 22, JB, SO(th.clock));
	aLdrh(&sa1JitE, JT, JB, SO(status.hcounter));
	aDp(&sa1JitE, A_ADD, JT, JT, 21, S_LSL, 1);
	uint8_t* line = sa1JitE.p;
	aDpImm(&sa1JitE, A_SUBS_IMM, ZR, JT, 1364);
	uint8_t* same = aBcond(&sa1JitE, C_LO, NULL);
	aDpImm(&sa1JitE, A_SUB_IMM, JT, JT, 1364);
	aLdrh(&sa1JitE, JT2, JB, SO(status.vcounter));
	aDpImm(&sa1JitE, A_ADD_IMM, JT2, JT2, 1);
	aLdrh(&sa1JitE, 15, JB, SO(status.scanlines));
	aDp(&sa1JitE, A_SUBS, ZR, JT2, 15, S_LSL, 0);
	uint8_t* within = aBcond(&sa1JitE, C_LO, NULL);
	aMov(&sa1JitE, JT2, ZR);
	patchHere(&sa1JitE, within);
	aStrh(&sa1JitE, JT2, JB, SO(status.vcounter));
	aB(&sa1JitE, line);
	patchHere(&sa1JitE, same);
	aStrh(&sa1JitE, JT, JB, SO(status.hcounter));
	aMovImm(&sa1JitE, 21, 0);
	aRet(&sa1JitE);
}

void sa1EmitSyncInMake(void) {
	sa1JitSyncIn = sa1JitE.p;
	aLdrX(&sa1JitE, 22, JB, SO(th.clock));
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) &cpu.th.clock);
	aLdrX(&sa1JitE, 23, JT, 0);
	aRet(&sa1JitE);
}

void sa1EmitCall(const void* fn) {
	sa1JitStepsOut();
	aBl(&sa1JitE, sa1JitSyncOut);
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) fn);
	aBlr(&sa1JitE, JT);
	aMov(&sa1JitE, jv[0], 0);
	aBl(&sa1JitE, sa1JitSyncIn);
}

void sa1EmitLdIram(int d, int a) {
	aAddImmX(&sa1JitE, JT, JB, SO(iram));
	aLdst(&sa1JitE, L_LDRB, jv[d], JT, jv[a], L_UXTW);
}

void sa1EmitStIram(int a, int s) {
	aAddImmX(&sa1JitE, JT, JB, SO(iram));
	aLdst(&sa1JitE, L_STRB, jv[s], JT, jv[a], L_UXTW);
}

void sa1EmitLdRam(int d, int a) {
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) &cart.ram);
	aLdrX(&sa1JitE, JT, JT, 0);
	aLdst(&sa1JitE, L_LDRB, jv[d], JT, jv[a], L_UXTW);
}

void sa1EmitStRam(int a, int s) {
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) &cart.ram);
	aLdrX(&sa1JitE, JT, JT, 0);
	aLdst(&sa1JitE, L_STRB, jv[s], JT, jv[a], L_UXTW);
}

void sa1EmitLdAbs8(int d, const void* p) {
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) p);
	aLdrb(&sa1JitE, jv[d], JT, 0);
}

void sa1EmitStAbs8(const void* p, u32 imm) {
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) p);
	if (imm) {
		aMovImm(&sa1JitE, JT2, imm);
		aStrb(&sa1JitE, JT2, JT, 0);
	} else {
		aStrb(&sa1JitE, ZR, JT, 0);
	}
}

void sa1EmitCalledSet(u32 imm) {
	aMovImm(&sa1JitE, 25, imm);
}

uint8_t* sa1EmitIfCalled(void) {
	sa1JitStepsOut();
	return aCbnz(&sa1JitE, 25, NULL);
}

void sa1EmitStI2(int width, u32 off1, u32 off2, u32 imm) {
	if (!imm) {
		jStR(width, off1, ZR);
		jStR(width, off2, ZR);
		return;
	}
	aMovImm(&sa1JitE, JT, imm);
	jStR(width, off1, JT);
	jStR(width, off2, JT);
}

void sa1EmitShl16Add(int d, int b, u32 imm) {
	aMovImm(&sa1JitE, JT, imm);
	aDp(&sa1JitE, A_ADD, jv[d], JT, jv[b], S_LSL, 16);
}

void sa1EmitShrFrom(int d, int a, int n) {
	aLsrImm(&sa1JitE, jv[d], jv[a], n);
}

// loop.last on the way out, in w20.
void sa1EmitLastOut(u32 pc) {
	aMovImm(&sa1JitE, 20, pc);
}

void sa1EmitStartOut(void) {
	sa1JitStepsOut();
	aDpImm(&sa1JitE, A_ADD_IMM | W64, 26, 22, 0);
}

void sa1EmitStartStore(void) {
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) sa1JitStart);
	aStrX(&sa1JitE, 26, JT, 0);
}

uint8_t* sa1EmitChainJump(struct JitCell* cell) {
	sa1JitStepsOut();
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) &cell->target);
	aLdrX(&sa1JitE, JT, JT, 0);
	aDpImm(&sa1JitE, A_SUBS_IMM | W64, ZR, JT, 0);
	uint8_t* miss = aBcond(&sa1JitE, C_EQ, NULL);
	aBr(&sa1JitE, JT);
	sa1JitSwap();
	sa1EmitPatch(miss);
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) cell);
	aMovImm64(&sa1JitE, JT2, (u64) (uintptr_t) &sa1JitPending);
	aStrX(&sa1JitE, JT, JT2, 0);
	uint8_t* on = aB(&sa1JitE, NULL);
	sa1JitSwap();
	return on;
}

void sa1EmitStubEnter(void) {
	aPush(&sa1JitE, 29, 30, 16);
}

void sa1EmitStubLeave(void) {
	sa1JitStepsOut();
	aPop(&sa1JitE, 29, 30, 16);
	aRet(&sa1JitE);
}

void sa1EmitCallStub(const uint8_t* stub) {
	sa1JitStepsOut();
	aBl(&sa1JitE, stub);
}

void sa1EmitStepsAdd(u32 n) {
	if (!(n & (n - 1))) {
		aDp(&sa1JitE, A_ADD | W64, 22, 22, 24, S_LSL, __builtin_ctz(n));
	} else {
		aMovImm(&sa1JitE, JT, n);
		// x22 += x24 * x16 (MADD)
		emit32(&sa1JitE, 0x9B000000 | (JT << 16) | (22 << 10) | (24 << 5) | 22);
	}
	aDpImm(&sa1JitE, A_ADD_IMM | W64, 21, 21, n);
}

uint8_t* sa1EmitLate(void) {
	sa1JitStepsOut();
	aDp(&sa1JitE, A_SUBS | W64, ZR, 23, 22, S_LSL, 0);
	return aBcond(&sa1JitE, C_LO, NULL);
}

uint8_t* sa1EmitLateToWrite(void) {
	sa1JitStepsOut();
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) sa1JitWriteLimit);
	aLdrX(&sa1JitE, JT, JT, 0);
	aDp(&sa1JitE, A_SUBS | W64, ZR, JT, 22, S_LSL, 0);
	return aBcond(&sa1JitE, C_LO, NULL);
}

void sa1EmitPrologue(void) {
	aPush(&sa1JitE, 29, 30, 80);
	aStp(&sa1JitE, 19, 20, 16);
	aStp(&sa1JitE, 21, 22, 32);
	aStp(&sa1JitE, 23, 24, 48);
	aStp(&sa1JitE, 25, 26, 64);
	aMovImm(&sa1JitE, 25, 0);
	aMovImm64(&sa1JitE, JB, (u64) (uintptr_t) &sa1);
	aMovImm(&sa1JitE, 21, 0);
	aLdrX(&sa1JitE, 24, JB, SO(th.scalar));
	aDp(&sa1JitE, A_ADD | W64, 24, 24, 24, S_LSL, 0);
	aBl(&sa1JitE, sa1JitSyncIn);
}

void sa1EmitEpilogue(void) {
	sa1JitStepsOut();
	aBl(&sa1JitE, sa1JitSyncOut);
	aMovImm64(&sa1JitE, JT, (u64) (uintptr_t) sa1JitLoopLast);
	aStr(&sa1JitE, 20, JT, 0);
	aLdp(&sa1JitE, 25, 26, 64);
	aLdp(&sa1JitE, 23, 24, 48);
	aLdp(&sa1JitE, 21, 22, 32);
	aLdp(&sa1JitE, 19, 20, 16);
	aPop(&sa1JitE, 29, 30, 80);
	aRet(&sa1JitE);
}

void sa1EmitFlush(uint8_t* start, uint8_t* end) {
	codeMemFlush((char*) start, (char*) end);
}
