/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef GSU_JIT_INTERNAL_H
#define GSU_JIT_INTERNAL_H

// What the GSU recompiler's front end (gsu_jit.inc, in gsu.c) and its backends
// (gsu_jit/<arch>/backend.c) share.
#include <stddef.h>
#include "../snes.h"
#if defined(__x86_64__)
#include "x64/emit.h"
#else
#include "a64/emit.h"
#endif

#define GOFF(field) ((u32) offsetof(struct Gsu, field))

// Blocks chained: an exit to a known R15 and pipeline jumps to the block for them, found when the
// loop first went there in the same cache epoch. The exit names its slot as it returns, for the loop
// to fill.
struct JitSlot {
	u32 epoch;
	u32 pc;
	const void* target;
	u8 pipe;
	bool dynamic;  // R15 from a register: pc is the last one found for it
};

// The front end's: the code being written, the way in and the stubs' ways out, the links' epoch, the slot last
// gone through, and an exit's state applied.
extern struct Emitter gsuJitE;
extern void (*gsuJitEnter)(const void* code, u64 until);
extern const uint8_t* gsuJitExit;
extern const uint8_t* gsuJitExitState;
extern u32 gsuJitChainEpoch;
extern struct JitSlot* gsuJitLastSlot;
void gsuJitApplyExit(u32 i);

// The backend's: values in seven registers (6 is SFR), the GSU, its clock and the clock it runs to.
// What gsuEmitAlu, gsuEmitShift and gsuEmitExt do.
enum { J_ADD, J_SUB, J_AND, J_OR, J_XOR };
enum { J_LSL, J_LSR, J_ASR };
enum { J_SXTB, J_SXTH, J_UXTB, J_UXTH };

void gsuEmitMov(int d, int a);
void gsuEmitMovI(int d, u32 imm);
void gsuEmitLd(int width, int d, u32 off);
void gsuEmitSt(int width, u32 off, int s);
void gsuEmitStI(int width, u32 off, u32 imm);
void gsuEmitAlu(int op, int d, int a, int b);
void gsuEmitAluI(int op, int d, int a, u32 imm);
void gsuEmitShift(int op, int d, int a, int amount);
void gsuEmitExt(int kind, int d, int a);
void gsuEmitMul(int d, int a, int b);
void gsuEmitSetNe0(int d, int a);
void gsuEmitSetEq0(int d, int a);
uint8_t* gsuEmitBranchZ(int a);
uint8_t* gsuEmitBranchNZ(int a);
void gsuEmitPatchHere(uint8_t* site);
void gsuEmitPatchTo(uint8_t* site, const void* target);
uint8_t* gsuEmitDeadline(void);
void gsuEmitExitInfo(u32 index);
void gsuEmitClockAdd(u64 amount);
void gsuEmitCallI(const void* fn, u32 imm);
void gsuEmitCallR(const void* fn, int a);
void gsuEmitCallV(const void* fn);
uint8_t* gsuEmitJump(void);
void gsuEmitJumpExit(void);
void gsuEmitJumpTo(const void* target);
void gsuEmitChain(struct JitSlot* slot, int a);
uint8_t* gsuEmitBranchEqI(int a, u32 imm);
void gsuEmitClockOut(void);
void gsuEmitClockIn(void);
void gsuEmitTrampolines(void);
void gsuEmitFlush(uint8_t* start, uint8_t* end);

#endif
