/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
// The part of the GSU recompiler's front end that makes blocks, included twice by gsu_jit.inc: with OPS 0 for
// the host's backend, whose functions are gsuEmit..., and with OPS 1 for operations, whose are gsuOps.... MADE
// names each copy's functions.

static void jitSfrOut(void) {
	gsuEmitSt(2, GOFF(sfr), J_SFRV);
}

static void jitSfrIn(void) {
	gsuEmitLd(2, J_SFRV, GOFF(sfr));
}

// The prefix written out as it is at s.
static void jitWritePrefix(const struct JitState* s) {
	gsuEmitAluI(J_AND, J_SFRV, J_SFRV, ~(1u << SFR_B | 1u << SFR_ALT1 | 1u << SFR_ALT2) & 0xffff);
	u32 bits = s->b << SFR_B | s->alt1 << SFR_ALT1 | s->alt2 << SFR_ALT2;
	if (bits) {
		gsuEmitAluI(J_OR, J_SFRV, J_SFRV, bits);
	}
	gsuEmitStI(4, GOFF(sreg), s->sreg);
	gsuEmitStI(4, GOFF(dreg), s->dreg);
}

// The state the loop keeps in memory, written out as it is at s. The prefix in memory is clean
// while a block runs (a block starts with it so, and jitOne leaves it so): only one pending is
// written.
static void jitWriteState(const struct JitState* s) {
	gsuEmitStI(2, GOFF(r[15]), s->pc & 0xffff);
	gsuEmitStI(1, GOFF(pipeline), s->pipe);
	if (s->last >= 0) {
		gsuEmitStI(1, GOFF(opcode), s->last);
	}
	if (!jitClean(s)) {
		jitWritePrefix(s);
	}
}

// An exit leaving the state s, through its JitExitInfo.
static void jitExitStub(const struct JitState* s) {
	struct JitExitInfo* x = &jitExits[jitExitCount];
	*x = (struct JitExitInfo) { (u16) s->pc, (u16) (s->b << SFR_B | s->alt1 << SFR_ALT1 | s->alt2 << SFR_ALT2), s->pipe,
		(u8) (s->last >= 0 ? s->last : 0), s->last >= 0, (u8) s->sreg, (u8) s->dreg };
	gsuEmitExitInfo(jitExitCount++);
}

// The end of a block, to the state out: chained to the block for it when the prefix is clean.
static void jitExitTo(const struct JitState* out) {
	if (jitClean(out) && jitSlotCount < sizeof(jitSlots) / sizeof(*jitSlots)) {
		struct JitSlot* slot = &jitSlots[jitSlotCount++];
		*slot = (struct JitSlot) { 0, out->pc, NULL, out->pipe, false };
		gsuEmitChain(slot, -1, out->last);
	}
	jitExitStub(out);
}

// The end of a block to R15 = Rn, the rest of the state out: chained to the block last found for it.
static void jitExitR15(struct JitState* out, u32 n) {
	if (jitClean(out) && jitSlotCount < sizeof(jitSlots) / sizeof(*jitSlots)) {
		struct JitSlot* slot = &jitSlots[jitSlotCount++];
		*slot = (struct JitSlot) { 0, 0x10000, NULL, out->pipe, true };
		gsuEmitChain(slot, (int) n, out->last);
	}
	out->pc = 0;
	jitWriteState(out);
	gsuEmitLd(2, 0, GOFF(r[n]));
	gsuEmitSt(2, GOFF(r[15]), 0);
	gsuEmitJumpExit();
}

// One fetch: the buffers stepped, then the clock.
// Fast mode's blocks don't step the clock and the ROM and RAM buffers at each fetch: the clocks are
// added up as the block is made, and given to them in one step before anything that sees them (a
// call to jitOne, an R14 written, the block's end). Only the buffers' times move, which nothing in
// between looks at, and the block's runs end at its end instead of an instruction sooner.
// From the ROM, a fetch first waits for a pending ROM buffer read, as readOpcodeBalanced does.
static void jitFlush(void);
static void jitRomDone(void);
static void jitFetchStep(void) {
	if (jf.rom) {
		if (!jf.romIdle) {
			jitFlush();
			jitRomDone();
			jf.romIdle = true;
		}
		jf.pending += jf.clsr ? 5 : 6;
		return;
	}
	jf.pending += jf.clsr ? 1 : 2;
}

static void jitFlush(void) {
	if (!jf.pending) {
		return;
	}
	if (OPS) {
		gsuOpsStep((const void*) stepBuffers, jf.pending, gsu.th.scalar * jf.pending);
		jf.pending = 0;
		return;
	}
	gsuEmitLd(4, 0, GOFF(romcl));
	gsuEmitLd(4, 1, GOFF(ramcl));
	gsuEmitAlu(J_OR, 0, 0, 1);
	uint8_t* skip = gsuEmitBranchZ(0);
	jitSfrOut();
	gsuEmitCallI((const void*) stepBuffers, jf.pending);
	jitSfrIn();
	gsuEmitPatchHere(skip);
	gsuEmitClockAdd(gsu.th.scalar * jf.pending);
	jf.pending = 0;
}

// A register into d: R15 is the compile-time address it holds.
static void jitReadR(int d, u32 n, u32 r15) {
	if (n == 15) {
		gsuEmitMovI(d, r15 & 0xffff);
	} else {
		gsuEmitLd(2, d, GOFF(r[n]));
	}
}

// Rn (n < 15) marked written, as setR does; R14 starts a ROM buffer read at the instruction's end.
static void jitMark(u32 n) {
	// Below R14 a mark set stays so, until power or a state without it (gsuJitLoaded).
	if (n < 14 && gsu.modified[n]) {
		jitMarked |= 1u << n;
	} else if (n != 14) {
		gsuEmitStI(1, GOFF(modified[n]), 1);
	}
}

static void jitWriteR(u32 n, int v) {
	gsuEmitSt(2, GOFF(r[n]), v);
	jitMark(n);
}

static void jitSetR(u32 n, u32 value) {
	if (OPS) {
		gsuOpsSetR(n, value);
		jitMark(n);
		return;
	}
	gsuEmitMovI(0, value);
	jitWriteR(n, 0);
}

static void jitEndR14(void) {
	jf.romIdle = false;
	jitFlush();
	gsuEmitAluI(J_OR, J_SFRV, J_SFRV, 1u << SFR_R);
	gsuEmitStI(4, GOFF(romcl), jf.clsr ? 5 : 6);
	gsuEmitStI(1, GOFF(modified[14]), 0);
}

// The flags in mask set from the bits in register f (already in place).
static void jitSetFlags(u32 mask, int f) {
	gsuEmitAluI(J_AND, J_SFRV, J_SFRV, ~mask & 0xffff);
	gsuEmitAlu(J_OR, J_SFRV, J_SFRV, f);
}

// S and Z from the 16-bit value in v, into f (scratch t).
static void jitSZ(int f, int v, int t) {
	gsuEmitShift(J_LSR, f, v, 15);
	gsuEmitShift(J_LSL, f, f, SFR_S);
	gsuEmitExt(J_UXTH, t, v);
	gsuEmitSetEq0(t, t);
	gsuEmitShift(J_LSL, t, t, SFR_Z);
	gsuEmitAlu(J_OR, f, f, t);
}

// A flag bit from whether v & mask is nonzero, ORed into f (scratch t).
static void jitFlagIf(int f, int v, u32 mask, u32 bit, int t) {
	gsuEmitAluI(J_AND, t, v, mask);
	gsuEmitSetNe0(t, t);
	gsuEmitShift(J_LSL, t, t, bit);
	gsuEmitAlu(J_OR, f, f, t);
}

// The destination written, as SET_DR; false if it is R15, which the block doesn't do.
static bool jitDR(u32 dreg, int v, bool* r14) {
	if (dreg == 15) {
		return false;
	}
	jitWriteR(dreg, v);
	*r14 |= dreg == 14;
	return true;
}

// PIPE: the pipeline's byte is the operand, the next one is fetched. As operations, pipeOut is left to the
// instruction.
static u8 jitPipe(struct JitState* s) {
	u8 operand = s->pipe;
	if (!OPS) {
		gsuEmitStI(1, GOFF(pipeOut), operand);
	}
	s->pc = (u16) (s->pc + 1);
	jitFetchStep();
	s->pipe = jitFetch(s->pc);
	return operand;
}

// What the last operand of an instruction leaves.
static void jitOperand(u32 operand) {
	if (OPS) {
		gsuOpsOperand(operand);
	} else {
		gsuEmitStI(4, GOFF(result), operand);
	}
}

// The block's end to a known R15 after op: back to its own start when it is that, which leaves the
// opcode as the loop would.
static void jitGoTo(const struct JitState* out, u8 op) {
	if (out->pc == jf.start && out->pipe == jf.startPipe && jitClean(out)) {
		gsuEmitStI(1, GOFF(opcode), op);
		gsuEmitJumpTo(jf.startCode);
		return;
	}
	jitExitTo(out);
}

// A C function's call that sees the clock and SFR, and may change them.
static void jitClocked(const void* fn, u32 v) {
	if (OPS) {
		gsuOpsTimed(fn, v);
		return;
	}
	gsuEmitClockOut();
	jitSfrOut();
	gsuEmitCallI(fn, v);
	jitSfrIn();
	gsuEmitClockIn();
}

// What jitOne reads: the prefix, R15, the clock and the buffers.
static void jitCallOut(const struct JitState* s, u8 op) {
	jitFlush();
	if (!jitClean(s)) {
		jitWritePrefix(s);
	}
	gsuEmitStI(2, GOFF(r[15]), s->pc & 0xffff);
	jitClocked((const void*) jitOne, op);
	jf.romIdle = false;
}

static void jitRomDone(void) {
	if (OPS) {
		gsuOpsRomWait((const void*) jitRomWait);
		return;
	}
	gsuEmitLd(4, 0, GOFF(romcl));
	uint8_t* skip = gsuEmitBranchZ(0);
	gsuEmitClockOut();
	jitSfrOut();
	gsuEmitCallV((const void*) jitRomWait);
	jitSfrIn();
	gsuEmitClockIn();
	gsuEmitPatchHere(skip);
}

// A C function's call that steps the clock and the buffers.
static void jitTimedCall(const void* fn, u32 v) {
	jitFlush();
	jitClocked(fn, v);
}

static void jitRam(bool load, u32 n, u32 address) {
	gsuEmitStI(2, GOFF(ramaddr), address);
	jitTimedCall(load ? (const void*) jitLoad : (const void*) jitStore, address | n << 16);
}

// A branch as one operation, to be patched to where it goes when taken.
static uint8_t* jitBranchWhole(u8 op) {
	if (op == 0x05) {
		return gsuOpsJump();
	}
	return op < 0x08 ? gsuOpsBranchSign(op & 1) : gsuOpsBranchFlag(jitBranchBit[op], op & 1);
}

// The arithmetic as one operation each, where jitInstruction makes several values of it. False, with
// nothing done, for the rest and for a source of R15.
static bool jitWhole(struct JitState* s, u8 op, bool* r14) {
	enum { SZ = 1u << SFR_S | 1u << SFR_Z, CSZ = SZ | 1u << SFR_CY, OSZ = SZ | 1u << SFR_OV, ALL = CSZ | 1u << SFR_OV };
	const u32 n = op & 15, sr = s->sreg, dr = s->dreg;
	u32 from = sr, to = dr, set = SZ;
	int one = -1, two = -1;
	bool imm = s->alt2, write = true;
	switch (op >> 4) {
	case 0x0:
		one = op == 0x03 ? O_LSR : op == 0x04 ? O_ROL : -1;
		set = CSZ;
		break;
	case 0x1:
		if (s->b) {
			one = O_MOVE;
			to = n;
			set = 0;
		}
		break;
	case 0x4:
		one = op == 0x4d ? O_SWAP : O_NOT;
		break;
	case 0x5:
		two = s->alt1 ? O_ADC : O_ADD;
		set = ALL;
		break;
	case 0x6:
		imm = s->alt2 && !s->alt1;
		two = !s->alt2 && s->alt1 ? O_SBC : O_SUB;
		write = !s->alt2 || !s->alt1;
		set = ALL;
		break;
	case 0x7:
		two = op == 0x70 ? -1 : s->alt1 ? O_BIC : O_AND;
		break;
	case 0x8:
		two = s->alt1 ? O_UMULT : O_MULT;
		break;
	case 0x9:
		one = op == 0x95 ? O_SEX : op == 0x96 ? s->alt1 ? O_DIV2 : O_ASR : op == 0x97 ? O_ROR : op == 0x9e ? O_LOB : op == 0x9f ? s->alt1 ? O_LMULT : O_FMULT : -1;
		set = op == 0x96 || op == 0x97 || op == 0x9f ? CSZ : SZ;
		break;
	case 0xb:
		if (s->b) {
			one = O_MOVES;
			from = n;
			set = OSZ;
		}
		break;
	case 0xc:
		if (op == 0xc0) {
			one = O_HIB;
		} else {
			two = s->alt1 ? O_XOR : O_OR;
		}
		break;
	case 0xd:
	case 0xe:
		one = op < 0xe0 ? O_INC : O_DEC;
		from = to = n;
		break;
	}
	if ((one < 0 && two < 0) || from == 15) {
		return false;
	}
	bool flags = set && jitFlagsLive(set);
	if (one >= 0) {
		gsuOpsOne(one, to, from, flags);
	} else {
		// R15 read is the address it holds.
		u32 b = !imm && n == 15 ? s->pc & 0xffff : n;
		imm |= n == 15;
		if (write) {
			gsuOpsTwo(two, to, from, imm, b, flags);
		} else if (flags) {
			gsuOpsCompare(from, imm, b);
		}
	}
	if (one == O_LMULT) {
		jitMark(4);
	}
	if (write) {
		jitMark(to);
		*r14 |= to == 14;
	}
	jitRegsReset(s);
	if (op >> 4 == 8 && !gsu.cfgr.ms0) {
		jitStep(jf.clsr ? 1 : 2);
	} else if (op == 0x9f) {
		jitStep((gsu.cfgr.ms0 ? 3 : 7) * (jf.clsr ? 1 : 2));
	}
	return true;
}

// Compiles one instruction at the state s, which it moves on. Returns false when the block ends
// with it (it wrote R15).
static bool jitInstruction(struct JitState* s) {
	u8 op = s->pipe;
	u32 n = op & 15;
	bool r14 = false;
	const u32 sr = s->sreg, dr = s->dreg;
	if (jf.scan) {
		jf.reads[jf.index] = (u16) jitFlagReads(s);
	}
	// The fetch at the top of the loop.
	jitFetchStep();
	s->pipe = jitFetch(s->pc);
	if (op == 0x4c && !s->alt1) {
		// plot, then R1 + 1
		jitFlush();
		if (OPS) {
			gsuOpsPlot((const void*) jitPlot, (const void*) jitPlotFlushing);
			jitMark(1);
		} else {
			gsuEmitCallV((const void*) jitPlot);
			uint8_t* flushes = gsuEmitBranchZ(0);
			gsuEmitLd(2, 0, GOFF(r[1]));
			gsuEmitAluI(J_ADD, 0, 0, 1);
			gsuEmitExt(J_UXTH, 0, 0);
			jitWriteR(1, 0);
			uint8_t* done = gsuEmitJump();
			gsuEmitPatchHere(flushes);
			jitTimedCall((const void*) jitPlotFlushing, 0);
			gsuEmitPatchHere(done);
		}
		jitRegsReset(s);
		s->last = op;
		s->pc = (u16) (s->pc + 1);
		return true;
	}
	if ((op >= 0x30 && op <= 0x3b && sr != 15) || (op == 0x90 && sr != 15) || (op >= 0x40 && op <= 0x4b && dr != 15)) {
		// The RAM's loads and stores
		bool load = op >= 0x40 && op <= 0x4b;
		if (load) {
			jitTimedCall((const void*) jitLoadAt, n | dr << 4 | s->alt1 << 8);
		} else {
			jitTimedCall((const void*) jitStoreAt, (op == 0x90 ? 16 : n) | sr << 5 | (op != 0x90 && s->alt1) << 9);
		}
		jitRegsReset(s);
		if (load && dr == 14) {
			jitEndR14();
		}
		s->last = op;
		s->pc = (u16) (s->pc + 1);
		return true;
	}
	if (op == 0x4e) {
		// color / cmode
		jitReadR(0, sr, s->pc);
		gsuEmitCallR(s->alt1 ? (const void*) jitCmode : (const void*) jitColor, 0);
		jitRegsReset(s);
		s->last = op;
		s->pc = (u16) (s->pc + 1);
		return true;
	}
	if ((op == 0xef && dr != 14 && dr != 15) || (op == 0xdf && (!s->alt2 || s->alt1))) {
		// getb, getc and romb, once a ROM read under way is done.
		jitFlush();
		jitRomDone();
		if (op == 0xdf && s->alt2) {
			jitReadR(0, sr, s->pc);
			gsuEmitAluI(J_AND, 0, 0, 0x7f);
			gsuEmitSt(1, GOFF(rombr), 0);
			jitRegsReset(s);
			s->last = op;
			s->pc = (u16) (s->pc + 1);
			return true;
		}
		gsuEmitLd(1, 1, GOFF(romdr));
		gsuEmitSt(4, GOFF(result), 1);
		if (op == 0xdf) {
			gsuEmitCallR((const void*) jitColor, 1);
		} else {
			if (s->alt1 && !s->alt2) {
				jitReadR(0, sr, s->pc);
				gsuEmitAluI(J_AND, 0, 0, 0xff);
				gsuEmitShift(J_LSL, 1, 1, 8);
				gsuEmitAlu(J_OR, 1, 1, 0);
			} else if (s->alt2 && !s->alt1) {
				jitReadR(0, sr, s->pc);
				gsuEmitAluI(J_AND, 0, 0, 0xff00);
				gsuEmitAlu(J_OR, 1, 1, 0);
			} else if (s->alt1 && s->alt2) {
				gsuEmitExt(J_SXTB, 1, 1);
				gsuEmitExt(J_UXTH, 1, 1);
			}
			jitDR(dr, 1, &r14);
		}
		jitRegsReset(s);
		s->last = op;
		s->pc = (u16) (s->pc + 1);
		return true;
	}
	if (jitCalled(&(struct JitState) { .pipe = op, .alt1 = s->alt1, .dreg = s->dreg })) {
		jitCallOut(s, op);
		jitRegsReset(s);
		s->last = op;
		s->pc = (u16) (s->pc + 1);
		return true;
	}
	// As operations, the arithmetic is one for the instruction; the rest are made below.
	if (!OPS || !jitWhole(s, op, &r14))
	switch (op >> 4) {
	case 0x0:
		if (op == 0x01) {
			jitRegsReset(s);
		} else if (op == 0x03) {
			// lsr
			jitReadR(0, sr, s->pc);
			gsuEmitAluI(J_AND, 2, 0, 1);
			gsuEmitShift(J_LSL, 2, 2, SFR_CY);
			gsuEmitShift(J_LSR, 1, 0, 1);
			jitDR(dr, 1, &r14);
			if (jitFlagsLive(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z)) {
				jitSZ(3, 1, 4);
				gsuEmitAlu(J_OR, 2, 2, 3);
				jitSetFlags(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z, 2);
			}
			jitRegsReset(s);
		} else if (op == 0x04) {
			// rol
			jitReadR(0, sr, s->pc);
			gsuEmitMov(1, J_SFRV);
			gsuEmitShift(J_LSR, 1, 1, SFR_CY);
			gsuEmitAluI(J_AND, 1, 1, 1);
			gsuEmitShift(J_LSL, 2, 0, 1);
			gsuEmitAlu(J_OR, 2, 2, 1);
			gsuEmitExt(J_UXTH, 2, 2);
			jitDR(dr, 2, &r14);
			if (jitFlagsLive(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z)) {
				jitSZ(3, 2, 4);
				jitFlagIf(3, 0, 0x8000, SFR_CY, 4);
				jitSetFlags(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z, 3);
			}
			jitRegsReset(s);
		} else {
			// Branches: the displacement, then R15 + it if taken. The prefix stays.
			u8 disp = jitPipe(s);
			jitOperand(disp);
			u32 after = s->pc;
			jitFlush();
			uint8_t* taken;
			if (OPS) {
				taken = jitBranchWhole(op);
			} else {
				gsuEmitMov(0, J_SFRV);
				switch (op) {
				case 0x05: gsuEmitMovI(1, 1); break;
				case 0x06: case 0x07:
					gsuEmitShift(J_LSR, 1, 0, SFR_S);
					gsuEmitShift(J_LSR, 2, 0, SFR_OV);
					gsuEmitAlu(J_XOR, 1, 1, 2);
					gsuEmitAluI(J_AND, 1, 1, 1);
					if (op == 0x06) {
						gsuEmitAluI(J_XOR, 1, 1, 1);
					}
					break;
				default: {
					gsuEmitShift(J_LSR, 1, 0, jitBranchBit[op]);
					gsuEmitAluI(J_AND, 1, 1, 1);
					if (!(op & 1)) {
						gsuEmitAluI(J_XOR, 1, 1, 1);
					}
				}
				}
				taken = gsuEmitBranchNZ(1);
			}
			struct JitState out = *s;
			out.last = op;
			out.pc = (u16) (after + 1);
			jitExitTo(&out);
			gsuEmitPatchHere(taken);
			out.pc = (u16) (after + (s8) disp);
			jitGoTo(&out, op);
			return false;
		}
		break;
	case 0x1:
		if (!s->b) {
			s->dreg = n;
		} else {
			jitReadR(0, sr, s->pc);
			jitWriteR(n, 0);
			r14 |= n == 14;
			jitRegsReset(s);
		}
		break;
	case 0x2:
		s->sreg = s->dreg = n;
		s->b = true;
		break;
	case 0x3:
		if (op == 0x3c) {
			// loop
			jitFlush();
			uint8_t* again;
			if (OPS) {
				jitMark(12);
				again = gsuOpsLoop();
			} else {
				gsuEmitLd(2, 0, GOFF(r[12]));
				gsuEmitAluI(J_SUB, 0, 0, 1);
				gsuEmitExt(J_UXTH, 0, 0);
				jitWriteR(12, 0);
				jitSZ(1, 0, 2);
				jitSetFlags(1u << SFR_S | 1u << SFR_Z, 1);
				again = gsuEmitBranchNZ(0);
			}
			jitRegsReset(s);
			struct JitState out = *s;
			out.last = op;
			out.pc = (u16) (s->pc + 1);
			jitExitTo(&out);
			gsuEmitPatchHere(again);
			if (OPS && out.pipe == jf.startPipe) {
				gsuEmitPatchTo(gsuOpsLoopBack(jf.start), jf.startCode);
				jitExitR15(&out, 13);
				return false;
			}
			gsuEmitLd(2, 0, GOFF(r[13]));
			if (out.pipe == jf.startPipe) {
				// Back to this block's start when R13 is it, the opcode left as the loop would.
				gsuEmitStI(1, GOFF(opcode), op);
				gsuEmitPatchTo(gsuEmitBranchEqI(0, jf.start), jf.startCode);
			}
			jitExitR15(&out, 13);
			return false;
		}
		// Each sets its own flag and leaves the other.
		s->b = false;
		s->alt1 |= op != 0x3e;
		s->alt2 |= op != 0x3d;
		break;
	case 0x4:
		jitReadR(0, sr, s->pc);
		if (op == 0x4d) {
			gsuEmitShift(J_LSR, 1, 0, 8);
			gsuEmitShift(J_LSL, 2, 0, 8);
			gsuEmitAlu(J_OR, 1, 1, 2);
		} else {
			gsuEmitAluI(J_XOR, 1, 0, 0xffff);
		}
		gsuEmitExt(J_UXTH, 1, 1);
		jitDR(dr, 1, &r14);
		if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
			jitSZ(2, 1, 3);
			jitSetFlags(1u << SFR_S | 1u << SFR_Z, 2);
		}
		jitRegsReset(s);
		break;
	case 0x5:
	case 0x6: {
		bool add = op < 0x60, imm, carry, write = true;
		if (add) {
			imm = s->alt2;
			carry = s->alt1;
		} else {
			imm = s->alt2 && !s->alt1;
			carry = !s->alt2 && s->alt1;
			write = !s->alt2 || !s->alt1;
		}
		jitReadR(0, sr, s->pc);
		if (imm) {
			gsuEmitMovI(1, n);
		} else {
			jitReadR(1, n, s->pc);
		}
		// r = SR +- n (+- carry), as 32 bits.
		gsuEmitAlu(add ? J_ADD : J_SUB, 2, 0, 1);
		if (carry) {
			gsuEmitMov(3, J_SFRV);
			gsuEmitShift(J_LSR, 3, 3, SFR_CY);
			gsuEmitAluI(J_AND, 3, 3, 1);
			if (add) {
				gsuEmitAlu(J_ADD, 2, 2, 3);
			} else {
				gsuEmitAluI(J_XOR, 3, 3, 1);
				gsuEmitAlu(J_SUB, 2, 2, 3);
			}
		}
		bool flags = jitFlagsLive(1u << SFR_OV | 1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z);
		if (flags) {
			// OV: add ~(SR ^ n) & (n ^ r), sub (SR ^ n) & (SR ^ r); bit 15.
			gsuEmitAlu(J_XOR, 3, 0, 1);
			if (add) {
				gsuEmitAluI(J_XOR, 3, 3, 0xffffffff);
				gsuEmitAlu(J_XOR, 4, 1, 2);
			} else {
				gsuEmitAlu(J_XOR, 4, 0, 2);
			}
			gsuEmitAlu(J_AND, 3, 3, 4);
			gsuEmitShift(J_LSR, 3, 3, 15);
			gsuEmitAluI(J_AND, 3, 3, 1);
			gsuEmitShift(J_LSL, 3, 3, SFR_OV);
			// CY: add r >= 0x10000, sub r >= 0 (signed).
			if (add) {
				gsuEmitShift(J_LSR, 4, 2, 16);
				gsuEmitSetNe0(4, 4);
			} else {
				gsuEmitShift(J_LSR, 4, 2, 31);
				gsuEmitAluI(J_XOR, 4, 4, 1);
			}
			gsuEmitShift(J_LSL, 4, 4, SFR_CY);
			gsuEmitAlu(J_OR, 3, 3, 4);
		}
		gsuEmitExt(J_UXTH, 2, 2);
		if (flags) {
			jitSZ(4, 2, 1);
			gsuEmitAlu(J_OR, 3, 3, 4);
		}
		if (write) {
			jitDR(dr, 2, &r14);
		}
		if (flags) {
			jitSetFlags(1u << SFR_OV | 1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z, 3);
		}
		jitRegsReset(s);
		break;
	}
	case 0x7:
	case 0xc:
		jitReadR(0, sr, s->pc);
		if (op == 0x70) {
			// merge
			gsuEmitLd(2, 0, GOFF(r[7]));
			gsuEmitAluI(J_AND, 0, 0, 0xff00);
			gsuEmitLd(2, 1, GOFF(r[8]));
			gsuEmitShift(J_LSR, 1, 1, 8);
			gsuEmitAlu(J_OR, 1, 0, 1);
			jitDR(dr, 1, &r14);
			if (jitFlagsLive(1u << SFR_OV | 1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z)) {
				gsuEmitMovI(2, 0);
				jitFlagIf(2, 1, 0xc0c0, SFR_OV, 3);
				jitFlagIf(2, 1, 0x8080, SFR_S, 3);
				jitFlagIf(2, 1, 0xe0e0, SFR_CY, 3);
				jitFlagIf(2, 1, 0xf0f0, SFR_Z, 3);
				jitSetFlags(1u << SFR_OV | 1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z, 2);
			}
		} else if (op == 0xc0) {
			// hib
			gsuEmitShift(J_LSR, 1, 0, 8);
			jitDR(dr, 1, &r14);
			if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
				gsuEmitMovI(2, 0);
				jitFlagIf(2, 1, 0x80, SFR_S, 3);
				gsuEmitSetEq0(3, 1);
				gsuEmitShift(J_LSL, 3, 3, SFR_Z);
				gsuEmitAlu(J_OR, 2, 2, 3);
				jitSetFlags(1u << SFR_S | 1u << SFR_Z, 2);
			}
		} else {
			if (s->alt2) {
				gsuEmitMovI(1, n);
			} else {
				jitReadR(1, n, s->pc);
			}
			if (op < 0x80) {
				if (s->alt1) {
					gsuEmitAluI(J_XOR, 1, 1, 0xffffffff);
				}
				gsuEmitAlu(J_AND, 2, 0, 1);
			} else {
				gsuEmitAlu(s->alt1 ? J_XOR : J_OR, 2, 0, 1);
			}
			gsuEmitExt(J_UXTH, 2, 2);
			jitDR(dr, 2, &r14);
			if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
				jitSZ(3, 2, 4);
				jitSetFlags(1u << SFR_S | 1u << SFR_Z, 3);
			}
		}
		jitRegsReset(s);
		break;
	case 0x8:
		// mult / umult
		jitReadR(0, sr, s->pc);
		if (s->alt2) {
			gsuEmitMovI(1, n);
		} else {
			jitReadR(1, n, s->pc);
		}
		gsuEmitExt(s->alt1 ? J_UXTB : J_SXTB, 0, 0);
		gsuEmitExt(s->alt1 ? J_UXTB : J_SXTB, 1, 1);
		gsuEmitMul(2, 0, 1);
		gsuEmitExt(J_UXTH, 2, 2);
		jitDR(dr, 2, &r14);
		if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
			jitSZ(3, 2, 4);
			jitSetFlags(1u << SFR_S | 1u << SFR_Z, 3);
		}
		jitRegsReset(s);
		if (!gsu.cfgr.ms0) {
			jitStep(jf.clsr ? 1 : 2);
		}
		break;
	case 0x9:
		if (op >= 0x91 && op <= 0x94) {
			// link
			jitSetR(11, (s->pc + n) & 0xffff);
			jitRegsReset(s);
			break;
		}
		if (op >= 0x98 && op <= 0x9d) {
			// jmp
			jitFlush();
			jitRegsReset(s);
			struct JitState out = *s;
			out.last = op;
			jitExitR15(&out, n);
			return false;
		}
		jitReadR(0, sr, s->pc);
		if (op == 0x95) {
			gsuEmitExt(J_SXTB, 1, 0);
		} else if (op == 0x96) {
			// asr / div2
			gsuEmitExt(J_SXTH, 1, 0);
			gsuEmitShift(J_ASR, 1, 1, 1);
			if (s->alt1) {
				gsuEmitAluI(J_ADD, 2, 0, 1);
				gsuEmitShift(J_LSR, 2, 2, 16);
				gsuEmitAlu(J_ADD, 1, 1, 2);
			}
		} else if (op == 0x97) {
			// ror
			gsuEmitMov(1, J_SFRV);
			gsuEmitShift(J_LSR, 1, 1, SFR_CY);
			gsuEmitAluI(J_AND, 1, 1, 1);
			gsuEmitShift(J_LSL, 1, 1, 15);
			gsuEmitShift(J_LSR, 2, 0, 1);
			gsuEmitAlu(J_OR, 1, 1, 2);
		} else if (op == 0x9e) {
			gsuEmitAluI(J_AND, 1, 0, 0xff);
		} else {
			// fmult / lmult: (s16) SR * (s16) R6
			gsuEmitExt(J_SXTH, 1, 0);
			gsuEmitLd(2, 2, GOFF(r[6]));
			gsuEmitExt(J_SXTH, 2, 2);
			gsuEmitMul(3, 1, 2);
			if (s->alt1) {
				gsuEmitExt(J_UXTH, 1, 3);
				jitWriteR(4, 1);
			}
			gsuEmitShift(J_LSR, 1, 3, 16);
			gsuEmitExt(J_UXTH, 1, 1);
			jitDR(dr, 1, &r14);
			if (jitFlagsLive(1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z)) {
				jitSZ(2, 1, 4);
				jitFlagIf(2, 3, 0x8000, SFR_CY, 4);
				jitSetFlags(1u << SFR_S | 1u << SFR_CY | 1u << SFR_Z, 2);
			}
			jitRegsReset(s);
			jitStep((gsu.cfgr.ms0 ? 3 : 7) * (jf.clsr ? 1 : 2));
			break;
		}
		gsuEmitExt(J_UXTH, 1, 1);
		jitDR(dr, 1, &r14);
		if (op == 0x9e) {
			if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
				gsuEmitMovI(2, 0);
				jitFlagIf(2, 1, 0x80, SFR_S, 3);
				gsuEmitSetEq0(3, 1);
				gsuEmitShift(J_LSL, 3, 3, SFR_Z);
				gsuEmitAlu(J_OR, 2, 2, 3);
				jitSetFlags(1u << SFR_S | 1u << SFR_Z, 2);
			}
		} else if (op == 0x96 || op == 0x97) {
			if (jitFlagsLive(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z)) {
				jitSZ(2, 1, 3);
				jitFlagIf(2, 0, 1, SFR_CY, 3);
				jitSetFlags(1u << SFR_CY | 1u << SFR_S | 1u << SFR_Z, 2);
			}
		} else if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
			jitSZ(2, 1, 3);
			jitSetFlags(1u << SFR_S | 1u << SFR_Z, 2);
		}
		jitRegsReset(s);
		break;
	case 0xa: {
		u8 v = jitPipe(s);
		if (OPS && !s->alt1 && !s->alt2) {
			gsuOpsByte(n, v, (u16) (s8) v);
			jitMark(n);
			r14 |= n == 14;
			jitRegsReset(s);
			break;
		}
		jitOperand(v);
		if (s->alt1 || s->alt2) {
			// lms / sms
			jitRam(s->alt1, n, v << 1);
			r14 |= s->alt1 && n == 14;
			jitRegsReset(s);
			break;
		}
		// ibt
		jitSetR(n, (u16) (s8) v);
		r14 |= n == 14;
		jitRegsReset(s);
		break;
	}
	case 0xb:
		if (!s->b) {
			s->sreg = n;
		} else {
			// moves
			jitReadR(0, n, s->pc);
			jitDR(dr, 0, &r14);
			if (jitFlagsLive(1u << SFR_OV | 1u << SFR_S | 1u << SFR_Z)) {
				gsuEmitMovI(2, 0);
				jitFlagIf(2, 0, 0x80, SFR_OV, 3);
				jitSZ(3, 0, 4);
				gsuEmitAlu(J_OR, 2, 2, 3);
				jitSetFlags(1u << SFR_OV | 1u << SFR_S | 1u << SFR_Z, 2);
			}
			jitRegsReset(s);
		}
		break;
	case 0xd:
	case 0xe:
		gsuEmitLd(2, 0, GOFF(r[n]));
		gsuEmitAluI(op < 0xe0 ? J_ADD : J_SUB, 0, 0, 1);
		gsuEmitExt(J_UXTH, 0, 0);
		jitWriteR(n, 0);
		r14 |= n == 14;
		if (jitFlagsLive(1u << SFR_S | 1u << SFR_Z)) {
			jitSZ(1, 0, 2);
			jitSetFlags(1u << SFR_S | 1u << SFR_Z, 1);
		}
		jitRegsReset(s);
		break;
	case 0xf: {
		u8 lo = jitPipe(s);
		u8 hi = jitPipe(s);
		if (OPS && !s->alt1 && !s->alt2 && n != 15) {
			gsuOpsWord(n, hi << 8 | lo);
			jitMark(n);
			r14 |= n == 14;
			jitRegsReset(s);
			break;
		}
		jitOperand(hi);
		if (s->alt1 || s->alt2) {
			// lm / sm
			jitRam(s->alt1, n, hi << 8 | lo);
			r14 |= s->alt1 && n == 14;
			jitRegsReset(s);
			break;
		}
		// iwt
		gsuEmitStI(1, GOFF(lo), lo);
		if (n == 15) {
			jitFlush();
			jitRegsReset(s);
			struct JitState out = *s;
			out.last = op;
			out.pc = hi << 8 | lo;
			jitGoTo(&out, op);
			return false;
		}
		jitSetR(n, hi << 8 | lo);
		r14 |= n == 14;
		jitRegsReset(s);
		break;
	}
	}
	if (r14) {
		jitEndR14();
	}
	s->last = op;
	s->pc = (u16) (s->pc + 1);
	return true;
}

static const void* jitCompile(u32 pc, u8 pipe) {
	// Room for a block, or a fresh start.
	if (jitFree + 64 * 1024 > jitCode + JIT_CODE_SIZE || jitSlotCount + 4 * JIT_BLOCK_MAX > sizeof(jitSlots) / sizeof(*jitSlots) ||
	    jitExitCount + 4 * JIT_BLOCK_MAX > sizeof(jitExits) / sizeof(*jitExits)) {
		jitFree = jitStart;
		jitSlotCount = 0;
		jitExitCount = 0;
		jitGen++;
	}
	gsuJitE = (struct Emitter) { jitFree, jitFree, jitCode + JIT_CODE_SIZE };
	jf.clsr = gsu.clsr;
	jf.exitCount = 0;
	jf.pending = 0;
	jf.start = pc;
	jf.startPipe = pipe;
	jf.fetched = 0;
	jf.rom = (u16) (pc - gsu.cbr) >= 512;
	jf.romIdle = false;
	struct JitState s = { .pc = pc, .pipe = pipe, .last = -1 };
	u8 x;
	if (!jitByte(pc, &x) || !jitSupported(&s)) {
		return &jitNone;
	}
	const uint8_t* start = gsuJitE.p;
	jf.startCode = start;
	const struct JitState first = s;
	const u32 slots = jitSlotCount, exits = jitExitCount;
	for (u32 pass = 0; pass < 2; ++pass) {
		jf.scan = pass == 0;
		if (!jf.scan) {
			// What each instruction sets that the rest of the block sets again before reading it. At the
			// block's end all are kept.
			u32 live = JIT_FLAGS;
			for (u32 i = jf.index; i-- > 0;) {
				jf.live[i] = (u16) live;
				live = (live & ~jf.sets[i]) | jf.reads[i];
			}
			gsuJitE.p = (uint8_t*) start;
			jitSlotCount = slots;
			jitExitCount = exits;
			jf.exitCount = 0;
			jf.pending = 0;
			jf.fetched = 0;
			jf.romIdle = false;
			s = first;
		}
		jf.index = 0;
		// plot, loop and plot again, from the cache with no prefix: the loop to here runs in C.
		if (!jf.rom && pipe == 0x4c && jitByte(pc, &x) && x == 0x3c && jitByte(pc + 1, &x) && x == 0x4c) {
			jitClocked((const void*) jitPlotLoop, pc);
		}
		for (u32 count = 0;; count++) {
			if (count == JIT_BLOCK_MAX || !jitByte(s.pc, &x) || !jitSupported(&s)) {
				jitFlush();
				jitExitTo(&s);
				break;
			}
			if (!count) {
				jitExitLater(gsuEmitDeadline(), &s);
			}
			if (jf.scan) {
				jf.sets[count] = jf.reads[count] = 0;
			}
			bool more = jitInstruction(&s);
			jf.index = count + 1;
			if (!more) {
				break;
			}
		}
		for (u32 i = 0; i < jf.exitCount; ++i) {
			gsuEmitPatchTo(jf.exits[i].site, gsuJitE.p);
			jitExitStub(&jf.exits[i].s);
		}
		if (gsuJitE.p > gsuJitE.end) {
			jitFree = gsuJitE.end;
			return NULL;
		}
	}
	gsuEmitFlush((uint8_t*) start, gsuJitE.p);
	jitFree = gsuJitE.p;
	while ((uintptr_t) jitFree & 15) {
		jitFree++;
	}
	return start;
}
