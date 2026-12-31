/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The GSU recompiler's backend for hosts where no code can be made (gsu_jit.inc): a block becomes a row of
// small operations, run by gsuOpsRun. The front end's plain steps are one operation each; what GSU programs
// do most (its arithmetic with its flags, a clock step, a plot, a branch) is one for the whole of it.
#include "../../gsu_jit-internal.h"

// One operation, or the pointers or clocks of the one before it.
union Op {
	struct {
		const void* go;  // where gsuOpsRun does it
		u8 d, a, b, c;
		u32 imm;
	};
	struct {
		const void* fn;
		const void* fn2;
	};
	u64 clocks;
};
_Static_assert(sizeof(union Op) == 16, "blocks are aligned to 16 bytes");

#define PLAIN_OPS(X) \
	X(MOV) X(MOVI) X(LD1) X(LD2) X(LD4) X(ST1) X(ST2) X(ST4) X(STI1) X(STI2) X(STI4) \
	X(ADD) X(SUB) X(AND) X(OR) X(XOR) X(ADDI) X(SUBI) X(ANDI) X(ORI) X(XORI) X(LSL) X(LSR) X(ASR) \
	X(SXTB) X(SXTH) X(UXTB) X(UXTH) X(MUL) X(SETNE) X(SETEQ) X(BRZ) X(BRNZ) X(BREQI) X(JUMP) X(DEADLINE) \
	X(FROMSFR) X(SFRANDI) X(SFRORI) X(SFROR) X(SFROUT) X(SFRIN) X(CLOCKADD) X(CLOCKOUT) X(CLOCKIN) \
	X(CALLI) X(CALLR) X(CALLV) X(EXIT) X(EXITINFO) X(CHAIN) X(CHAINR) \
	X(STEP) X(TIMED) X(ROMWAIT) X(PLOT) X(SETR) X(BYTE) X(WORD) X(OPERAND) X(LOOP) X(LOOPBACK) X(BRFLAG) X(BRSIGN) X(CMPR) X(CMPI)
// Rd = Ra op Rb, or op imm: without flags and with.
#define TWO_OPS(X) X(RADD) X(RADC) X(RSUB) X(RSBC) X(RAND) X(RBIC) X(ROR) X(RXOR) X(RMULT) X(RUMULT)
// Rd from Ra.
#define ONE_OPS(X) \
	X(RMOVE) X(RMOVES) X(RLSR) X(RROL) X(RASR) X(RDIV2) X(RROR) X(RSEX) X(RLOB) X(RHIB) X(RSWAP) X(RNOT) X(RINC) X(RDEC) X(RFMULT) X(RLMULT)

enum {
#define X(name) OP_##name,
	PLAIN_OPS(X)
#undef X
#define X(name) OP_##name, OP_##name##_F, OP_##name##_I, OP_##name##_IF,
	TWO_OPS(X)
#undef X
#define X(name) OP_##name, OP_##name##_F,
	ONE_OPS(X)
#undef X
	OP_COUNT
};
// The order of gsuOpsTwo's and gsuOpsOne's kinds (gsu_jit-internal.h).
_Static_assert(OP_RUMULT == OP_RADD + 4 * O_UMULT && OP_RLMULT == OP_RMOVE + 2 * O_LMULT, "the kinds are in the operations' order");

static const void* const* opsAt;

#define NOW ((union Op*) gsuJitE.p)

static void opsPut(union Op op) {
	if (gsuJitE.p + sizeof(op) <= gsuJitE.end) {
		*NOW = op;
	}
	gsuJitE.p += sizeof(op);
}

static uint8_t* opsAdd(int op, int d, int a, int b, u32 imm) {
	uint8_t* site = gsuJitE.p;
	opsPut((union Op) { .go = opsAt[op], .d = (u8) d, .a = (u8) a, .b = (u8) b, .imm = imm });
	return site;
}

static void opsTo(uint8_t* site, const void* target) {
	((union Op*) site)->imm = (u32) (s32) ((const union Op*) target - (union Op*) site);
}

#define SFRV 6

void gsuOpsMov(int d, int a) {
	opsAdd(a == SFRV ? OP_FROMSFR : OP_MOV, d, a, 0, 0);
}

void gsuOpsMovI(int d, u32 imm) {
	opsAdd(OP_MOVI, d, 0, 0, imm);
}

void gsuOpsLd(int width, int d, u32 off) {
	opsAdd(d == SFRV ? OP_SFRIN : width == 1 ? OP_LD1 : width == 2 ? OP_LD2 : OP_LD4, d, 0, 0, off);
}

void gsuOpsSt(int width, u32 off, int s) {
	opsAdd(s == SFRV ? OP_SFROUT : width == 1 ? OP_ST1 : width == 2 ? OP_ST2 : OP_ST4, 0, s, 0, off);
}

// The offset is in the three small fields.
void gsuOpsStI(int width, u32 off, u32 imm) {
	opsAdd(width == 1 ? OP_STI1 : width == 2 ? OP_STI2 : OP_STI4, off & 0xff, off >> 8 & 0xff, off >> 16, imm);
}

// SFR is only ever changed in place.
void gsuOpsAlu(int op, int d, int a, int b) {
	opsAdd(d == SFRV ? OP_SFROR : OP_ADD + op, d, a, b, 0);
}

void gsuOpsAluI(int op, int d, int a, u32 imm) {
	opsAdd(d == SFRV ? op == J_AND ? OP_SFRANDI : OP_SFRORI : OP_ADDI + op, d, a, 0, imm);
}

void gsuOpsShift(int op, int d, int a, int amount) {
	opsAdd(OP_LSL + op, d, a, 0, (u32) amount);
}

void gsuOpsExt(int kind, int d, int a) {
	opsAdd(OP_SXTB + kind, d, a, 0, 0);
}

void gsuOpsMul(int d, int a, int b) {
	opsAdd(OP_MUL, d, a, b, 0);
}

void gsuOpsSetNe0(int d, int a) {
	opsAdd(OP_SETNE, d, a, 0, 0);
}

void gsuOpsSetEq0(int d, int a) {
	opsAdd(OP_SETEQ, d, a, 0, 0);
}

uint8_t* gsuOpsBranchZ(int a) {
	return opsAdd(OP_BRZ, 0, a, 0, 0);
}

uint8_t* gsuOpsBranchNZ(int a) {
	return opsAdd(OP_BRNZ, 0, a, 0, 0);
}

// The value compared with is 16 bits.
uint8_t* gsuOpsBranchEqI(int a, u32 imm) {
	return opsAdd(OP_BREQI, imm & 0xff, a, imm >> 8, 0);
}

uint8_t* gsuOpsJump(void) {
	return opsAdd(OP_JUMP, 0, 0, 0, 0);
}

uint8_t* gsuOpsDeadline(void) {
	return opsAdd(OP_DEADLINE, 0, 0, 0, 0);
}

void gsuOpsPatchTo(uint8_t* site, const void* target) {
	if (site + sizeof(union Op) <= gsuJitE.end) {
		opsTo(site, target);
	}
}

void gsuOpsPatchHere(uint8_t* site) {
	gsuOpsPatchTo(site, gsuJitE.p);
}

void gsuOpsJumpTo(const void* target) {
	gsuOpsPatchTo(gsuOpsJump(), target);
}

void gsuOpsJumpExit(void) {
	opsAdd(OP_EXIT, 0, 0, 0, 0);
}

void gsuOpsExitInfo(u32 index) {
	opsAdd(OP_EXITINFO, 0, 0, 0, index);
}

void gsuOpsClockAdd(u64 amount) {
	opsAdd(OP_CLOCKADD, 0, 0, 0, 0);
	opsPut((union Op) { .clocks = amount });
}

static void opsCall(int op, const void* fn, int a, u32 imm) {
	opsAdd(op, 0, a, 0, imm);
	opsPut((union Op) { .fn = fn });
}

void gsuOpsCallI(const void* fn, u32 imm) {
	opsCall(OP_CALLI, fn, 0, imm);
}

void gsuOpsCallR(const void* fn, int a) {
	opsCall(OP_CALLR, fn, a, 0);
}

void gsuOpsCallV(const void* fn) {
	opsCall(OP_CALLV, fn, 0, 0);
}

void gsuOpsChain(struct JitSlot* slot, int n, int last) {
	// Every block runs an instruction before it ends.
	opsCall(n >= 0 ? OP_CHAINR : OP_CHAIN, slot, n >= 0 ? n : 0, (u32) last & 0xff);
}

void gsuOpsClockOut(void) {
	opsAdd(OP_CLOCKOUT, 0, 0, 0, 0);
}

void gsuOpsClockIn(void) {
	opsAdd(OP_CLOCKIN, 0, 0, 0, 0);
}

void gsuOpsFlush(uint8_t* start, uint8_t* end) {
	(void) start;
	(void) end;
}

// What the front end asks this backend for whole.
void gsuOpsStep(const void* fn, u32 clocks, u64 amount) {
	opsCall(OP_STEP, fn, 0, clocks);
	opsPut((union Op) { .clocks = amount });
}

void gsuOpsTimed(const void* fn, u32 imm) {
	opsCall(OP_TIMED, fn, 0, imm);
}

void gsuOpsRomWait(const void* fn) {
	opsCall(OP_ROMWAIT, fn, 0, 0);
}

void gsuOpsPlot(const void* plot, const void* flushing) {
	opsAdd(OP_PLOT, 0, 0, 0, 0);
	opsPut((union Op) { .fn = plot, .fn2 = flushing });
}

void gsuOpsSetR(u32 n, u32 value) {
	opsAdd(OP_SETR, n, 0, 0, value);
}

void gsuOpsTwo(int kind, u32 d, u32 a, bool imm, u32 b, bool flags) {
	opsAdd(OP_RADD + 4 * kind + 2 * imm + flags, d, a, imm ? 0 : b, imm ? b : 0);
}

void gsuOpsCompare(u32 a, bool imm, u32 b) {
	opsAdd(imm ? OP_CMPI : OP_CMPR, 0, a, imm ? 0 : b, imm ? b : 0);
}

void gsuOpsOne(int kind, u32 d, u32 a, bool flags) {
	opsAdd(OP_RMOVE + 2 * kind + flags, d, a, 0, 0);
}

void gsuOpsByte(u32 n, u32 operand, u32 value) {
	opsAdd(OP_BYTE, n, operand, 0, value);
}

void gsuOpsWord(u32 n, u32 value) {
	opsAdd(OP_WORD, n, value >> 8, 0, value);
}

void gsuOpsOperand(u32 operand) {
	opsAdd(OP_OPERAND, 0, operand, 0, 0);
}

uint8_t* gsuOpsLoopBack(u32 start) {
	return opsAdd(OP_LOOPBACK, start & 0xff, 0, start >> 8, 0);
}

uint8_t* gsuOpsLoop(void) {
	return opsAdd(OP_LOOP, 0, 0, 0, 0);
}

uint8_t* gsuOpsBranchFlag(u32 bit, bool set) {
	return opsAdd(OP_BRFLAG, 0, bit, set, 0);
}

uint8_t* gsuOpsBranchSign(bool differ) {
	return opsAdd(OP_BRSIGN, 0, 0, differ, 0);
}

enum { S_ = 1 << SFR_S, Z_ = 1 << SFR_Z, C_ = 1 << SFR_CY, V_ = 1 << SFR_OV };

// S and Z of a 16-bit result, and of its low byte.
static inline u32 flagsOf(u32 v) {
	return (v >> 15 & 1) << SFR_S | (u32) (v == 0) << SFR_Z;
}

static inline u32 flagsOfByte(u32 v) {
	return (v >> 7 & 1) << SFR_S | (u32) (v == 0) << SFR_Z;
}

static inline u32 flagsOfAdd(u32 a, u32 b, u32 r) {
	return ((~(a ^ b) & (b ^ r)) >> 15 & 1) << SFR_OV | (r >> 16) << SFR_CY | flagsOf(r & 0xffff);
}

static inline u32 flagsOfSub(u32 a, u32 b, u32 r) {
	return (((a ^ b) & (a ^ r)) >> 15 & 1) << SFR_OV | (r >> 31 ^ 1) << SFR_CY | flagsOf(r & 0xffff);
}

// Runs the block at code as a recompiled one runs (the other backends' gsuEmitTrampolines), and the
// blocks it is chained to. With no code it only gives out where each operation is done.
static void gsuOpsRun(const void* code, u64 until) {
	static const void* const at[OP_COUNT] = {
#define X(name) [OP_##name] = &&do_##name,
		PLAIN_OPS(X)
#undef X
#define X(name) [OP_##name] = &&do_##name, [OP_##name##_F] = &&do_##name##_F, [OP_##name##_I] = &&do_##name##_I, [OP_##name##_IF] = &&do_##name##_IF,
		TWO_OPS(X)
#undef X
#define X(name) [OP_##name] = &&do_##name, [OP_##name##_F] = &&do_##name##_F,
		ONE_OPS(X)
#undef X
	};
	if (!code) {
		opsAt = at;
		return;
	}
	const union Op* o = code;
	u8* const base = (u8*) &gsu;
	u16* const r = gsu.r;
	u64 clock = gsu.th.clock;
	u32 sfr = gsu.sfr;
	const u32 epoch = gsuJitChainEpoch;
	u32 v[SFRV];

#define GO() goto *o->go
#define NEXT(n) do { o += (n); GO(); } while (0)
#define OUT() (gsu.th.clock = clock, gsu.sfr = (u16) sfr)
#define IN() (clock = gsu.th.clock, sfr = gsu.sfr)
#define PLAIN_AS(name, ...) do_##name: __VA_ARGS__; NEXT(1);
#define STI_AT (o->d | o->a << 8 | o->b << 16)
	GO();

	PLAIN_AS(MOV, v[o->d] = v[o->a])
	PLAIN_AS(MOVI, v[o->d] = o->imm)
	PLAIN_AS(LD1, v[o->d] = base[o->imm])
	PLAIN_AS(LD2, v[o->d] = *(u16*) (base + o->imm))
	PLAIN_AS(LD4, v[o->d] = *(u32*) (base + o->imm))
	PLAIN_AS(ST1, base[o->imm] = (u8) v[o->a])
	PLAIN_AS(ST2, *(u16*) (base + o->imm) = (u16) v[o->a])
	PLAIN_AS(ST4, *(u32*) (base + o->imm) = v[o->a])
	PLAIN_AS(STI1, base[STI_AT] = (u8) o->imm)
	PLAIN_AS(STI2, *(u16*) (base + STI_AT) = (u16) o->imm)
	PLAIN_AS(STI4, *(u32*) (base + STI_AT) = o->imm)
	PLAIN_AS(ADD, v[o->d] = v[o->a] + v[o->b])
	PLAIN_AS(SUB, v[o->d] = v[o->a] - v[o->b])
	PLAIN_AS(AND, v[o->d] = v[o->a] & v[o->b])
	PLAIN_AS(OR, v[o->d] = v[o->a] | v[o->b])
	PLAIN_AS(XOR, v[o->d] = v[o->a] ^ v[o->b])
	PLAIN_AS(ADDI, v[o->d] = v[o->a] + o->imm)
	PLAIN_AS(SUBI, v[o->d] = v[o->a] - o->imm)
	PLAIN_AS(ANDI, v[o->d] = v[o->a] & o->imm)
	PLAIN_AS(ORI, v[o->d] = v[o->a] | o->imm)
	PLAIN_AS(XORI, v[o->d] = v[o->a] ^ o->imm)
	PLAIN_AS(LSL, v[o->d] = v[o->a] << o->imm)
	PLAIN_AS(LSR, v[o->d] = v[o->a] >> o->imm)
	PLAIN_AS(ASR, v[o->d] = (u32) ((s32) v[o->a] >> o->imm))
	PLAIN_AS(SXTB, v[o->d] = (u32) (s8) v[o->a])
	PLAIN_AS(SXTH, v[o->d] = (u32) (s16) v[o->a])
	PLAIN_AS(UXTB, v[o->d] = (u8) v[o->a])
	PLAIN_AS(UXTH, v[o->d] = (u16) v[o->a])
	PLAIN_AS(MUL, v[o->d] = v[o->a] * v[o->b])
	PLAIN_AS(SETNE, v[o->d] = v[o->a] != 0)
	PLAIN_AS(SETEQ, v[o->d] = v[o->a] == 0)
do_BRZ:
	NEXT(v[o->a] ? 1 : (s32) o->imm);
do_BRNZ:
	NEXT(v[o->a] ? (s32) o->imm : 1);
do_BREQI:
	NEXT(v[o->a] == (u32) (o->d | o->b << 8) ? (s32) o->imm : 1);
do_JUMP:
	NEXT((s32) o->imm);
do_DEADLINE:
	NEXT(until < clock ? (s32) o->imm : 1);
	PLAIN_AS(FROMSFR, v[o->d] = sfr)
	PLAIN_AS(SFRANDI, sfr &= o->imm)
	PLAIN_AS(SFRORI, sfr |= o->imm)
	PLAIN_AS(SFROR, sfr |= v[o->b])
	PLAIN_AS(SFROUT, gsu.sfr = (u16) sfr)
	PLAIN_AS(SFRIN, sfr = gsu.sfr)
do_CLOCKADD:
	clock += o[1].clocks;
	NEXT(2);
	PLAIN_AS(CLOCKOUT, gsu.th.clock = clock)
	PLAIN_AS(CLOCKIN, clock = gsu.th.clock)
do_CALLI:
	((void (*)(u32)) o[1].fn)(o->imm);
	NEXT(2);
do_CALLR:
	((void (*)(u32)) o[1].fn)(v[o->a]);
	NEXT(2);
do_CALLV:
	v[0] = ((u32 (*)(void)) o[1].fn)();
	NEXT(2);
do_EXITINFO:
	OUT();
	gsuJitApplyExit(o->imm);
	return;
do_EXIT:
	OUT();
	return;
do_CHAINR: {
	struct JitSlot* slot = (struct JitSlot*) o[1].fn;
	gsu.opcode = (u8) o->imm;
	if (slot->pc == r[o->a] && slot->epoch == epoch) {
		o = slot->target;
		GO();
	}
	gsuJitLastSlot = slot;
	NEXT(2);
}
do_CHAIN: {
	struct JitSlot* slot = (struct JitSlot*) o[1].fn;
	gsu.opcode = (u8) o->imm;
	if (slot->epoch == epoch) {
		o = slot->target;
		GO();
	}
	gsuJitLastSlot = slot;
	NEXT(2);
}

do_STEP:
	if (gsu.romcl | gsu.ramcl) {
		gsu.sfr = (u16) sfr;
		((void (*)(u32)) o[1].fn)(o->imm);
		sfr = gsu.sfr;
	}
	clock += o[2].clocks;
	NEXT(3);
do_TIMED:
	OUT();
	((void (*)(u32)) o[1].fn)(o->imm);
	IN();
	NEXT(2);
do_ROMWAIT:
	if (gsu.romcl) {
		OUT();
		((void (*)(void)) o[1].fn)();
		IN();
	}
	NEXT(2);
do_PLOT:
	if (((u32 (*)(void)) o[1].fn)()) {
		r[1]++;
	} else {
		OUT();
		((void (*)(void)) o[1].fn2)();
		IN();
	}
	NEXT(2);
	PLAIN_AS(SETR, r[o->d] = (u16) o->imm)
	PLAIN_AS(BYTE, gsu.pipeOut = o->a; gsu.result = o->a; r[o->d] = (u16) o->imm)
	PLAIN_AS(WORD, gsu.lo = (u8) o->imm; gsu.pipeOut = o->a; gsu.result = o->a; r[o->d] = (u16) o->imm)
	PLAIN_AS(OPERAND, gsu.pipeOut = o->a; gsu.result = o->a)
do_LOOP: {
	u32 value = --r[12];
	sfr = (sfr & ~(u32) (S_ | Z_)) | flagsOf(value);
	NEXT(value ? (s32) o->imm : 1);
}
do_LOOPBACK:
	gsu.opcode = 0x3c;
	NEXT(r[13] == (u32) (o->d | o->b << 8) ? (s32) o->imm : 1);
do_BRFLAG:
	NEXT((sfr >> o->a & 1) == o->b ? (s32) o->imm : 1);
do_BRSIGN:
	NEXT(((sfr >> SFR_S ^ sfr >> SFR_OV) & 1) == o->b ? (s32) o->imm : 1);

#define COMPARE(name, operand) \
do_##name: { \
		u32 a = r[o->a], b = (operand), result = a - b; \
		sfr = (sfr & ~(u32) (S_ | Z_ | C_ | V_)) | flagsOfSub(a, b, result); \
		NEXT(1); \
	}
	COMPARE(CMPR, r[o->b])
	COMPARE(CMPI, o->imm)

#define TWO_AS(label, operand, value, set, flags) \
do_##label: { \
		u32 a = r[o->a], b = (operand), result = (value); \
		r[o->d] = (u16) result; \
		if (set) { \
			sfr = (sfr & ~(u32) (set)) | (flags); \
		} \
		(void) a; \
		NEXT(1); \
	}
#define TWO(name, value, set, flags) \
	TWO_AS(name, r[o->b], value, 0, 0) \
	TWO_AS(name##_F, r[o->b], value, set, flags) \
	TWO_AS(name##_I, o->imm, value, 0, 0) \
	TWO_AS(name##_IF, o->imm, value, set, flags)
#define CARRY (sfr >> SFR_CY & 1)
	TWO(RADD, a + b, S_ | Z_ | C_ | V_, flagsOfAdd(a, b, result))
	TWO(RADC, a + b + CARRY, S_ | Z_ | C_ | V_, flagsOfAdd(a, b, result))
	TWO(RSUB, a - b, S_ | Z_ | C_ | V_, flagsOfSub(a, b, result))
	TWO(RSBC, a - b - (CARRY ^ 1), S_ | Z_ | C_ | V_, flagsOfSub(a, b, result))
	TWO(RAND, a & b, S_ | Z_, flagsOf(result))
	TWO(RBIC, a & ~b, S_ | Z_, flagsOf(result))
	TWO(ROR, a | b, S_ | Z_, flagsOf(result))
	TWO(RXOR, a ^ b, S_ | Z_, flagsOf(result))
	TWO(RMULT, (u16) ((s8) a * (s8) b), S_ | Z_, flagsOf(result))
	TWO(RUMULT, (u32) (u8) a * (u8) b, S_ | Z_, flagsOf(result))

#define ONE_AS(label, value, set, flags) \
do_##label: { \
		u32 a = r[o->a], result = (value); \
		r[o->d] = (u16) result; \
		if (set) { \
			sfr = (sfr & ~(u32) (set)) | (flags); \
		} \
		NEXT(1); \
	}
#define ONE(name, value, set, flags) \
	ONE_AS(name, value, 0, 0) \
	ONE_AS(name##_F, value, set, flags)
	ONE(RMOVE, a, S_ | Z_, flagsOf(result))
	ONE(RMOVES, a, V_ | S_ | Z_, (result >> 7 & 1) << SFR_OV | flagsOf(result))
	ONE(RLSR, a >> 1, C_ | S_ | Z_, (a & 1) << SFR_CY | flagsOf(result))
	ONE(RROL, (u16) (a << 1 | CARRY), C_ | S_ | Z_, (a >> 15) << SFR_CY | flagsOf(result))
	ONE(RASR, (u16) ((s16) a >> 1), C_ | S_ | Z_, (a & 1) << SFR_CY | flagsOf(result))
	ONE(RDIV2, (u16) (((s16) a >> 1) + (s32) ((a + 1) >> 16)), C_ | S_ | Z_, (a & 1) << SFR_CY | flagsOf(result))
	ONE(RROR, CARRY << 15 | a >> 1, C_ | S_ | Z_, (a & 1) << SFR_CY | flagsOf(result))
	ONE(RSEX, (u16) (s8) a, S_ | Z_, flagsOf(result))
	ONE(RLOB, a & 0xff, S_ | Z_, flagsOfByte(result))
	ONE(RHIB, a >> 8, S_ | Z_, flagsOfByte(result))
	ONE(RSWAP, (u16) (a >> 8 | a << 8), S_ | Z_, flagsOf(result))
	ONE(RNOT, a ^ 0xffff, S_ | Z_, flagsOf(result))
	ONE(RINC, (u16) (a + 1), S_ | Z_, flagsOf(result))
	ONE(RDEC, (u16) (a - 1), S_ | Z_, flagsOf(result))

	// The product's low half goes to R4 first for lmult, which the front end leaves alone when Rd is R4.
#define PRODUCT ((u32) ((s16) a * (s16) r[6]))
#define FRACTION(label, low, set) \
do_##label: { \
		u32 a = r[o->a], product = PRODUCT, result = product >> 16; \
		if (low) { \
			r[4] = (u16) product; \
		} \
		r[o->d] = (u16) result; \
		if (set) { \
			sfr = (sfr & ~(u32) (S_ | Z_ | C_)) | (product >> 15 & 1) << SFR_CY | flagsOf(result); \
		} \
		NEXT(1); \
	}
	FRACTION(RFMULT, 0, 0)
	FRACTION(RFMULT_F, 0, 1)
	FRACTION(RLMULT, 1, 0)
	FRACTION(RLMULT_F, 1, 1)
}

void gsuOpsTrampolines(void) {
	gsuOpsRun(NULL, 0);
	gsuJitEnter = gsuOpsRun;
}
