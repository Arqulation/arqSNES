/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "snes.h"
#include "fastppu.h"
#include "chips/sgb.h"

#include <stdlib.h>

// A saved state is the machine and nothing else: the processors' structs as they are, the cartridge's
// RAM, the part of the next frame already drawn, and a header that says which build's layout they are
// in. Every struct starts out zeroed and
// only its fields are ever written, so its padding is always zero and the same machine makes the same
// state on any CPU.
//
// A state is taken between frames. The canvas is usually clear then, but not after a DMA that ran on
// into the next frame.

enum { STATE_MAGIC = 0x534e5341, STATE_VERSION = 16 };

struct StateHeader {
	u32 magic;
	u32 version;
	u32 sizes[23];
	u32 ramSize;
	// The BS-X cartridge's PSRAM and flash pack together.
	u32 extraSize;
};

static void layout(u32 sizes[23]) {
	sizes[0] = sizeof(sys);
	sizes[1] = sizeof(cpu);
	sizes[2] = sizeof(smp);
	sizes[3] = sizeof(dsp);
	sizes[4] = sizeof(ppu);
	sizes[5] = sizeof(input);
	sizes[6] = sizeof(necdsp);
	sizes[7] = sizeof(sa1);
	sizes[8] = sizeof(gsu);
	sizes[9] = sizeof(sdd1);
	sizes[10] = sizeof(obc1);
	sizes[11] = sizeof(cx4);
	sizes[12] = sizeof(spc7110);
	sizes[13] = sizeof(epsonRtc);
	sizes[14] = sizeof(sharpRtc);
	sizes[15] = sizeof(st018);
	sizes[16] = sizeof(mcc);
	sizes[17] = sizeof(bsmemory);
	sizes[18] = sizeof(icd);
	sizes[19] = sizeof(msu1);
	sizes[20] = sizeof(competition);
	sizes[21] = sizeof(pirate);
	sizes[22] = sizeof(satellaview);
}

// A part the cartridge may not have: none is no memory and no bytes, which memcpy isn't given.
static void copyPart(void* to, const void* from, size_t size) {
	if (size) {
		memcpy(to, from, size);
	}
}

// What a BS-X cartridge adds: its PSRAM, and a flash pack's contents. Then the Sufami Turbo
// cartridges' save RAM, and the Super Game Boy's Game Boy.
static u32 extraSize(void) {
	u32 psram = 0, pack = 0, a, b;
	if (cart.mcc) {
		mccPsram(&psram);
	}
	bsData(&pack);
	sufamiRam(0, &a);
	sufamiRam(1, &b);
	return psram + pack + a + b + sgbStateSize();
}

static u8* putExtra(u8* out) {
	u32 size = 0;
	u8* data;
	if (cart.mcc) {
		data = mccPsram(&size);
		memcpy(out, data, size);
		out += size;
	}
	data = bsData(&size);
	copyPart(out, data, size);
	out += size;
	for (int slot = 0; slot < 2; slot++) {
		data = sufamiRam(slot, &size);
		copyPart(out, data, size);
		out += size;
	}
	if (sgbStateSize()) {
		sgbStateSave(out);
		out += sgbStateSize();
	}
	return out;
}

// The Super Game Boy's part is loaded before the rest (stateLoad), and passed over here.
static const u8* getExtra(const u8* in) {
	u32 size = 0;
	u8* data;
	if (cart.mcc) {
		data = mccPsram(&size);
		memcpy(data, in, size);
		in += size;
	}
	data = bsData(&size);
	copyPart(data, in, size);
	in += size;
	for (int slot = 0; slot < 2; slot++) {
		data = sufamiRam(slot, &size);
		copyPart(data, in, size);
		in += size;
	}
	in += sgbStateSize();
	return in;
}

static size_t statePayloadSize(void) {
	return sizeof(struct StateHeader) + sizeof(sys) + sizeof(cpu) + sizeof(smp) + sizeof(dsp) + sizeof(ppu) + sizeof(input) +
		sizeof(necdsp) + sizeof(sa1) + sizeof(gsu) + sizeof(sdd1) + sizeof(obc1) + sizeof(cx4) + sizeof(spc7110) + sizeof(epsonRtc) +
		sizeof(sharpRtc) + sizeof(st018) + sizeof(mcc) + sizeof(bsmemory) + sizeof(icd) + sizeof(msu1) + sizeof(competition) + sizeof(pirate) + sizeof(satellaview) + cart.ramSize + extraSize() + sizeof(ppuCanvas);
}

size_t stateSize(void) {
	return statePayloadSize() + sizeof(cart.necdspDigest);
}

size_t stateTrailerOffset(const void* loadedState) {
	struct StateHeader header;
	memcpy(&header, loadedState, sizeof(header));
	// The libretro keypad trailer existed in version 15 before the firmware digest.
	return header.version == 15 ? statePayloadSize() : stateSize();
}

// Version 16 appends the selected NEC DSP firmware's digest to the existing
// layout. A zero digest is the identity for a cartridge without an NEC DSP.
bool stateFirmwareMismatch(const void* data, size_t size) {
	if (size < sizeof(struct StateHeader)) {
		return false;
	}
	struct StateHeader header;
	memcpy(&header, data, sizeof(header));
	return header.magic == STATE_MAGIC && header.version == STATE_VERSION && size >= stateSize() &&
	       memcmp((const u8*) data + statePayloadSize(), cart.necdspDigest, sizeof(cart.necdspDigest));
}

#define PUT(object) \
	do { \
		memcpy(out, &(object), sizeof(object)); \
		out += sizeof(object); \
	} while (0)
#define GET(object) \
	do { \
		memcpy(&(object), in, sizeof(object)); \
		in += sizeof(object); \
	} while (0)

bool stateSave(void* data, size_t size) {
	fastPpuFence();
	smpDrain();
	gsuSettle();
	st018Settle();
	if (size < stateSize()) {
		return false;
	}
	struct StateHeader header = { .magic = STATE_MAGIC, .version = STATE_VERSION, .ramSize = cart.ramSize, .extraSize = extraSize() };
	layout(header.sizes);

	u8* out = data;
	PUT(header);
	PUT(sys);
	PUT(cpu);
	PUT(smp);
	PUT(dsp);
	PUT(ppu);
	PUT(input);
	PUT(necdsp);
	PUT(sa1);
	PUT(gsu);
	PUT(sdd1);
	PUT(obc1);
	PUT(cx4);
	PUT(spc7110);
	PUT(epsonRtc);
	PUT(sharpRtc);
	PUT(st018);
	PUT(mcc);
	PUT(bsmemory);
	PUT(icd);
	PUT(msu1);
	PUT(competition);
	PUT(pirate);
	PUT(satellaview);
	copyPart(out, cart.ram, cart.ramSize);
	out += cart.ramSize;
	out = putExtra(out);
	memcpy(out, ppuCanvas, ppu.drawnTo * sizeof(u32));
	out += ppu.drawnTo * sizeof(u32);
	memset(out, 0, size - (out - (u8*) data));
	memcpy((u8*) data + statePayloadSize(), cart.necdspDigest, sizeof(cart.necdspDigest));
	return true;
}

bool stateLoad(const void* data, size_t size) {
	if (stateFirmwareMismatch(data, size)) {
		return false;
	}
	fastPpuFence();
	smpDrain();
	gsuSettle();
	st018Settle();
	cpuFastReplan();
	struct StateHeader header;
	if (size < sizeof(header)) {
		return false;
	}
	memcpy(&header, data, sizeof(header));

	// Version 14 is this one with the controllers' state as it was before the first port took a Super
	// Multitap, which comes first in the new; 13 also without ppu.framePending, the PPU's last field.
	struct OldInput {
		struct Pad pad[5];
		struct Mouse mouse[2];
		struct Gun gun;
		bool tapLatched;
	};
	u32 sizes[23];
	layout(sizes);
	const bool v13 = header.version == 13, old = v13 || header.version == 14;
	const bool legacy = old || header.version == 15;
	const size_t ppuSize = v13 ? offsetof(struct Ppu, framePending) : sizeof(ppu);
	const size_t inputSize = old ? sizeof(struct OldInput) : sizeof(input);
	sizes[4] = (u32) ppuSize;
	sizes[5] = (u32) inputSize;
	// A Super Game Boy state from a 32-bit build up to 1.1 (and the nightlies after it) has the Game
	// Boy's part a few bytes short (sgbNarrowShortfall), and that part comes last before the canvas:
	// widened, it loads as one from now.
	const size_t shortfall = sgbNarrowShortfall();
	if (shortfall && header.magic == STATE_MAGIC && legacy && !memcmp(header.sizes, sizes, sizeof(sizes)) &&
	    header.ramSize == cart.ramSize && header.extraSize == extraSize() - shortfall) {
		const size_t at = statePayloadSize() - sizeof(ppuCanvas) - (sizeof(ppu) - ppuSize) - (sizeof(input) - inputSize) - shortfall;
		if (size < at) {
			return false;
		}
		u8* wide = calloc(1, size + shortfall);
		if (!wide) {
			return false;
		}
		memcpy(wide, data, at);
		memcpy(wide + at + shortfall, (const u8*) data + at, size - at);
		header.extraSize = extraSize();
		memcpy(wide, &header, sizeof(header));
		const bool loaded = stateLoad(wide, size + shortfall);
		free(wide);
		return loaded;
	}
	if (header.magic != STATE_MAGIC || (header.version != STATE_VERSION && !legacy) || memcmp(header.sizes, sizes, sizeof(sizes)) ||
	    header.ramSize != cart.ramSize || header.extraSize != extraSize() ||
	    size < (legacy ? statePayloadSize() : stateSize()) - (sizeof(ppu) - ppuSize) - (sizeof(input) - inputSize)) {
		return false;
	}

	// The Super Game Boy's Game Boy checks its part before taking it (arqGB's gbLoadState) and refuses
	// one for another cartridge or model, leaving the Game Boy as it was: it goes first, so nothing of
	// the rest has been taken then. Its part is the last before the canvas.
	if (sgbStateSize()) {
		const size_t at = statePayloadSize() - sizeof(ppuCanvas) - (sizeof(ppu) - ppuSize) - (sizeof(input) - inputSize) - sgbStateSize();
		if (!sgbStateLoad((const u8*) data + at, sgbStateSize())) {
			return false;
		}
	}

	// What comes from the cartridge, the console's crystals and the options, which a state can't
	// change: whether the machine is PAL and its two crystals' frequencies, every part's clock step
	// (a divisor, and their loops' step: at 0 they never stop), the NEC DSP's chip and clock, the
	// Super Game Boy's oscillator and whether a memory pack is mask ROM. The Game Boy's own step is
	// the divider's the state has (icdLoaded).
	struct Thread* const threads[] = { &cpu.th, &smp.th, &dsp.th, &ppu.th, &necdsp.th, &sa1.th, &gsu.th, &cx4.th,
		&spc7110.th, &epsonRtc.th, &sharpRtc.th, &st018.th, &bsmemory.th, &icd.th, &competition.th, &msu1.th };
	enum { THREADS = sizeof(threads) / sizeof(threads[0]) };
	u64 steps[THREADS];
	for (int n = 0; n < THREADS; ++n) {
		steps[n] = threads[n]->scalar;
	}
	const struct System host = sys;
	const u32 necFrequency = necdsp.frequency, icdFrequency = icd.frequency;
	const bool uPD96050 = necdsp.uPD96050, packRom = bsmemory.rom;

	const u8* in = (const u8*) data + sizeof(header);
	GET(sys);
	GET(cpu);
	GET(smp);
	GET(dsp);
	memcpy(&ppu, in, ppuSize);
	in += ppuSize;
	if (v13) {
		// The frame is waiting if this one passed line 240 without being given out.
		ppu.framePending = systemFrameAtTop && ppu.counter.vcounter >= 240 && ppu.counter.vcounter < ppu.counter.vperiod - 1u &&
			ppu.drawnTo > 0;
	}
	if (old) {
		memset(&input, 0, sizeof(input));
	}
	memcpy(&input, in, inputSize);
	in += inputSize;
	GET(necdsp);
	GET(sa1);
	GET(gsu);
	GET(sdd1);
	GET(obc1);
	GET(cx4);
	GET(spc7110);
	GET(epsonRtc);
	GET(sharpRtc);
	GET(st018);
	GET(mcc);
	GET(bsmemory);
	GET(icd);
	mixerLoaded(&icd.sound);
	GET(msu1);
	GET(competition);
	GET(pirate);
	GET(satellaview);
	// The host's again, before the extra part, whose size depends on whether the pack is mask ROM.
	for (int n = 0; n < THREADS; ++n) {
		threads[n]->scalar = steps[n];
	}
	sys.pal = host.pal;
	sys.cpuFrequency = host.cpuFrequency;
	sys.apuFrequency = host.apuFrequency;
	stateBool(&sys.frameEvent);
	necdsp.frequency = necFrequency;
	necdsp.uPD96050 = uPD96050;
	icd.frequency = icdFrequency;
	bsmemory.rom = packRom;
	copyPart(cart.ram, in, cart.ramSize);
	in += cart.ramSize;
	in = getExtra(in);
	if (cart.msu1) {
		msu1Reopen();
	}
	cpuLoaded();
	smpLoaded();
	dspLoaded();
	necdspLoaded();
	smpClocksMoved();
	ppuLoaded();
	gsuLoaded();
	if (cart.sa1) {
		sa1Loaded();
	}
	if (cart.cx4) {
		cx4Loaded();
	}
	if (cart.mcc) {
		mccLoaded();
	}
	if (bsRunning()) {
		bsLoaded();
	}
	if (cart.icd) {
		icdLoaded();
	}
	if (cart.sdd1) {
		sdd1Loaded();
	}
	if (cart.spc7110) {
		spc7110Loaded();
	}
	if (cart.epsonRtc) {
		epsonRtcLoaded();
	}
	if (cart.st018) {
		st018Loaded();
	}

	if (ppu.drawnTo > CANVAS_WIDTH * CANVAS_HEIGHT) {
		ppu.drawnTo = 0;
	}
	memset(ppuCanvas, 0, sizeof(ppuCanvas));
	memcpy(ppuCanvas, in, ppu.drawnTo * sizeof(u32));
	return true;
}
