/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef SA1_JIT_INTERNAL_H
#define SA1_JIT_INTERNAL_H

// What the SA-1 recompiler's front end (sa1_jit.inc, in sa1.c) and its backends
// (sa1_jit/<arch>/backend.c) share.
#include <stddef.h>
#include "../snes.h"
#if defined(__x86_64__)
#include "x64/emit.h"
#else
#include "a64/emit.h"
#endif

#define SO(field) ((u32) offsetof(struct Sa1, field))

// A block's exit to a known block further on: that block's code once it's been found (blockRun fills it
// in after an exit through it found it empty, jitPending), so the exit goes straight on as sa1Run would.
struct JitCell {
	const void* target;
	u32 key;
};

// The front end's: the part of the stretch being written and the other (swapped), the shared code's
// syncs out and in, the call-out flag, the cell a chain still waits for, and the steps added.
extern struct Emitter sa1JitE, sa1JitAway;
extern const uint8_t* sa1JitSyncOut;
extern const uint8_t* sa1JitSyncIn;
extern u8 sa1JitCalled;
extern struct JitCell* sa1JitPending;
// Where the loop sa1Run watches keeps the last instruction's start, which a block's exit leaves.
extern u32* const sa1JitLoopLast;
// Where a write that something watches finds the start of its instruction (sa1EmitStartOut).
extern u64* const sa1JitStart;
// The latest a write can start (sa1EmitLateToWrite).
extern const u64* const sa1JitWriteLimit;
void sa1JitSwap(void);
void sa1JitStepsOut(void);
void sa1JitStepsKept(void);

// --- Backend: values in four registers, the SA-1 in a fifth; scratch registers besides ---
enum { J_ADD, J_SUB, J_AND, J_OR, J_XOR };
enum { JC_EQ, JC_NE, JC_HS, JC_LO };

void sa1EmitLd(int width, int d, u32 off);
void sa1EmitSt(int width, u32 off, int s);
void sa1EmitStI(int width, u32 off, u32 imm);
void sa1EmitMovI(int d, u32 imm);
void sa1EmitMov(int d, int a);
void sa1EmitAluI(int op, int d, u32 imm);
void sa1EmitAlu(int op, int d, int s);
void sa1EmitShr(int d, int n);
void sa1EmitShl(int d, int n);
void sa1EmitCmpI(int a, u32 imm);
void sa1EmitCmp(int a, int b);
void sa1EmitSetFlag(int cond, u32 off);
uint8_t* sa1EmitBranch(int cond);
uint8_t* sa1EmitJump(void);
void sa1EmitJumpTo(const uint8_t* to);
void sa1EmitPatch(uint8_t* site);
void sa1EmitArg(int n, int v);
void sa1EmitArgP(int n, const void* p);
void sa1EmitSyncOutMake(void);
void sa1EmitSyncInMake(void);
void sa1EmitCall(const void* fn);
void sa1EmitLdIram(int d, int a);
void sa1EmitStIram(int a, int s);
void sa1EmitLdRam(int d, int a);
void sa1EmitStRam(int a, int s);
void sa1EmitLdAbs8(int d, const void* p);
void sa1EmitStAbs8(const void* p, u32 imm);
void sa1EmitCalledSet(u32 imm);
uint8_t* sa1EmitIfCalled(void);
void sa1EmitStI2(int width, u32 off1, u32 off2, u32 imm);
void sa1EmitShl16Add(int d, int b, u32 imm);
void sa1EmitShrFrom(int d, int a, int n);
void sa1EmitLastOut(u32 pc);
// The clock as an instruction that writes starts, kept for sa1JitStart, and put there (sa1EmitStartStore)
// before a call that makes its write.
void sa1EmitStartOut(void);
void sa1EmitStartStore(void);
uint8_t* sa1EmitChainJump(struct JitCell* cell);
void sa1EmitStubEnter(void);
void sa1EmitStubLeave(void);
void sa1EmitCallStub(const uint8_t* stub);
void sa1EmitStepsAdd(u32 n);
uint8_t* sa1EmitLate(void);
uint8_t* sa1EmitLateToWrite(void);
void sa1EmitPrologue(void);
void sa1EmitEpilogue(void);
void sa1EmitFlush(uint8_t* start, uint8_t* end);

#endif
