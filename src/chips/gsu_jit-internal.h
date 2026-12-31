/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef GSU_JIT_INTERNAL_H
#define GSU_JIT_INTERNAL_H

// What the GSU recompiler's front end (gsu_jit.inc, in gsu.c) and its backends
// (gsu_jit/<arch>/backend.c, and gsu_jit/ops/backend.c for hosts without one) share.
#include <stddef.h>
#include "../snes.h"
#if defined(__x86_64__)
#define GSU_NATIVE 1
#include "x64/emit.h"
#elif defined(__aarch64__)
#define GSU_NATIVE 1
#include "a64/emit.h"
#else
#define GSU_NATIVE 0
struct Emitter {
	uint8_t *p, *start, *end;
};
#endif

enum { SFR_Z = 1, SFR_CY = 2, SFR_S = 3, SFR_OV = 4, SFR_G = 5, SFR_R = 6, SFR_ALT1 = 8, SFR_ALT2 = 9, SFR_B = 12, SFR_IRQ = 15 };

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

// gsuEmitChain is an exit to the slot's block, the one for Rn when n isn't -1, with last the opcode run (-1:
// none in this block).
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
void gsuEmitChain(struct JitSlot* slot, int n, int last);
uint8_t* gsuEmitBranchEqI(int a, u32 imm);
void gsuEmitClockOut(void);
void gsuEmitClockIn(void);
void gsuEmitTrampolines(void);
void gsuEmitFlush(uint8_t* start, uint8_t* end);

// The same from gsu_jit/ops/backend.c, and what it does whole: a step of the clock and the buffers, a call
// that needs the clock and SFR in memory, a wait for the ROM buffer, plot, a register set (gsuOpsByte and
// gsuOpsWord: by ibt and iwt, with what their operands leave; gsuOpsOperand: only that), the arithmetic
// (gsuOpsTwo: Rd = Ra with Rb or b itself; gsuOpsOne: Rd from Ra), and the branches.
void gsuOpsMov(int d, int a);
void gsuOpsMovI(int d, u32 imm);
void gsuOpsLd(int width, int d, u32 off);
void gsuOpsSt(int width, u32 off, int s);
void gsuOpsStI(int width, u32 off, u32 imm);
void gsuOpsAlu(int op, int d, int a, int b);
void gsuOpsAluI(int op, int d, int a, u32 imm);
void gsuOpsShift(int op, int d, int a, int amount);
void gsuOpsExt(int kind, int d, int a);
void gsuOpsMul(int d, int a, int b);
void gsuOpsSetNe0(int d, int a);
void gsuOpsSetEq0(int d, int a);
uint8_t* gsuOpsBranchZ(int a);
uint8_t* gsuOpsBranchNZ(int a);
void gsuOpsPatchHere(uint8_t* site);
void gsuOpsPatchTo(uint8_t* site, const void* target);
uint8_t* gsuOpsDeadline(void);
void gsuOpsExitInfo(u32 index);
void gsuOpsClockAdd(u64 amount);
void gsuOpsCallI(const void* fn, u32 imm);
void gsuOpsCallR(const void* fn, int a);
void gsuOpsCallV(const void* fn);
uint8_t* gsuOpsJump(void);
void gsuOpsJumpExit(void);
void gsuOpsJumpTo(const void* target);
void gsuOpsChain(struct JitSlot* slot, int n, int last);
uint8_t* gsuOpsBranchEqI(int a, u32 imm);
void gsuOpsClockOut(void);
void gsuOpsClockIn(void);
void gsuOpsTrampolines(void);
void gsuOpsFlush(uint8_t* start, uint8_t* end);
enum { O_ADD, O_ADC, O_SUB, O_SBC, O_AND, O_BIC, O_OR, O_XOR, O_MULT, O_UMULT };
enum { O_MOVE, O_MOVES, O_LSR, O_ROL, O_ASR, O_DIV2, O_ROR, O_SEX, O_LOB, O_HIB, O_SWAP, O_NOT, O_INC, O_DEC, O_FMULT, O_LMULT };
void gsuOpsStep(const void* fn, u32 clocks, u64 amount);
void gsuOpsTimed(const void* fn, u32 imm);
void gsuOpsRomWait(const void* fn);
void gsuOpsPlot(const void* plot, const void* flushing);
void gsuOpsSetR(u32 n, u32 value);
void gsuOpsTwo(int kind, u32 d, u32 a, bool imm, u32 b, bool flags);
void gsuOpsCompare(u32 a, bool imm, u32 b);
void gsuOpsOne(int kind, u32 d, u32 a, bool flags);
void gsuOpsByte(u32 n, u32 operand, u32 value);
void gsuOpsWord(u32 n, u32 value);
void gsuOpsOperand(u32 operand);
uint8_t* gsuOpsLoop(void);
uint8_t* gsuOpsLoopBack(u32 start);
uint8_t* gsuOpsBranchFlag(u32 bit, bool set);
uint8_t* gsuOpsBranchSign(bool differ);

#endif
