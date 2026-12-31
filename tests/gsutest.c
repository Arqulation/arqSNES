/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "snes.h"

#include <stdio.h>
#include <stdlib.h>

// gsutest first count [steady]: runs count random Super FX programs from seed first on, in Fast mode, and prints two
// hashes for each. The first is of everything the GSU has, taken after every short run: it is the same with the
// recompiler (GSUJIT=1), with its blocks as operations (GSUJIT=2) and on every CPU. The second is of the
// registers and the RAM of a program that has stopped, or "runs": the interpreter (GSUJIT=0), which times
// things otherwise, has that one the same with steady, which leaves out the S-CPU's writes to the code cache
// while a program runs: they come at other instructions of it there.

static u8 rom[1 << 18], ram[1 << 16];
static u64 seed;

static u32 rnd(void) {
	seed ^= seed << 13;
	seed ^= seed >> 7;
	seed ^= seed << 17;
	return (u32) (seed >> 24);
}

static u64 hash;

static void add(const void* data, size_t size) {
	const u8* p = data;
	for (size_t n = 0; n < size; ++n) {
		hash = (hash ^ p[n]) * 1099511628211ull;
	}
}

static u32 next;  // the bytes to come after the last one

static u8 programByte(void) {
	if (next) {
		u8 byte = next;
		next >>= 8;
		return byte;
	}
	u32 k = rnd() % 130;
	if (k >= 100) {
		// Arithmetic on its own registers: a prefix or two, sometimes R15 as the source or where it goes.
		static const u8 kinds[] = { 0x50, 0x60, 0x70, 0x80, 0xc0, 0x90, 0x90, 0xd0, 0x00 };
		u32 op = kinds[rnd() % sizeof(kinds)] | (rnd() & 15);
		if ((op & 0xf0) == 0x90) {
			static const u8 ones[] = { 0x95, 0x96, 0x97, 0x9e, 0x9f, 0x9f, 0x90 };
			op = ones[rnd() % sizeof(ones)];
		} else if (op < 0x10) {
			op = op & 1 ? 0x03 : 0x04;
		}
		next = k < 120 ? op : op << 8 | (0x3d + rnd() % 3);
		return k < 115 ? 0x3d + rnd() % 3 : (rnd() % 3 == 0 ? 0xb0 : rnd() % 2 ? 0x10 : 0x20) | (rnd() % 4 ? rnd() % 15 : 15);
	}
	if (k < 1) {
		return 0x00;  // stop
	} else if (k < 3) {
		return 0x02;  // cache
	} else if (k < 7) {
		return 0x3c;  // loop
	} else if (k < 11) {
		return 0x4c;  // plot
	} else if (k < 19) {
		return 0x3d + rnd() % 3;  // the ALT prefixes
	} else if (k < 26) {
		return 0x05 + rnd() % 11;  // a branch
	} else if (k < 32) {
		return 0xa0 + rnd() % 15;
	} else if (k < 36) {
		return 0xf0 + rnd() % 15;
	} else if (k < 40) {
		return rnd() % 24;  // a short way, after a branch
	}
	u8 byte = rnd();
	return byte ? byte : 0x01;
}

static void write(u32 address, u32 data) {
	gsuWriteIO(address, (u8) data);
}

static void everything(void) {
#define ADD(field) add(&gsu.field, sizeof(gsu.field))
	ADD(th.clock); ADD(result); ADD(opcode); ADD(pipeOut); ADD(lo); ADD(r); ADD(modified); ADD(sfr); ADD(pipeline); ADD(ramaddr);
	ADD(pbr); ADD(rombr); ADD(rambr); ADD(cbr); ADD(colr); ADD(por); ADD(romcl); ADD(romdr); ADD(ramcl); ADD(ramar); ADD(ramdr);
	ADD(sreg); ADD(dreg); ADD(cache); ADD(cacheValid);
	for (u32 n = 0; n < 2; ++n) {
		ADD(pixelcache[n].offset); ADD(pixelcache[n].bitpend); ADD(pixelcache[n].data);
	}
}

int main(int argc, char** argv) {
	u32 first = argc > 1 ? (u32) atoi(argv[1]) : 1, count = argc > 2 ? (u32) atoi(argv[2]) : 100;
	const bool steady = argc > 3;
	if (getenv("GSUJIT")) {
		gsuJitEnabled = atoi(getenv("GSUJIT")) != 0;
		gsuJitNative = atoi(getenv("GSUJIT")) != 2;
	}
	systemBalanced = systemFast = true;
	systemSoundThread = false;
	cart.rom = rom;
	cart.romSize = sizeof(rom);
	cart.ram = ram;
	cart.ramSize = sizeof(ram);
	cart.gsu = true;
	for (u32 test = first; test < first + count; ++test) {
		seed = test * 0x9e3779b97f4a7c15ull;
		next = 0;
		for (u32 n = 0; n < sizeof(rom); ++n) {
			rom[n] = programByte();
		}
		for (u32 n = 0; n < sizeof(ram); ++n) {
			ram[n] = programByte();
		}
		cpu.th.clock = 0;
		gsu.th.clock = 0;
		gsuPower();
		write(0x3037, rnd() & 0xa0);  // CFGR
		write(0x3038, rnd() & 0x1f);  // SCBR
		write(0x3039, rnd());         // CLSR
		write(0x303a, 0x18 | (rnd() & 0x27));  // SCMR, with the ROM and the RAM
		static const u8 banks[4] = { 0x00, 0x01, 0x40, 0x70 };
		write(0x3034, banks[rnd() & 3]);
		u32 pc = 0x8000 | (rnd() & 0x7fff);
		for (u32 n = 0; n < 15; ++n) {
			u32 value = n == 12 ? 1 + rnd() % 40 : n == 13 ? pc + rnd() % 48 : n < 3 ? rnd() & 0xff : rnd();
			write(0x3000 + n * 2, value);
			write(0x3001 + n * 2, value >> 8);
		}
		write(0x301e, pc);
		write(0x301f, pc >> 8);
		hash = 14695981039346656037ull;
		u32 runs = 0;
		for (; runs < 400 && (gsu.sfr & 0x20); ++runs) {
			cpu.th.clock += gsu.th.scalar * (1 + rnd() % 1500);
			gsuRunTo(cpu.th.clock);
			everything();
			if (rnd() % 16 == 0) {
				gsuLoaded();  // as a state of this moment
			}
			if (rnd() % 64 == 0) {
				// The S-CPU writes a byte of the code cache.
				u32 at = rnd() & 0x1ff;
				u8 byte = programByte();
				if (!steady) {
					write(0x3100 + at, byte);
				}
			}
		}
		add(ram, sizeof(ram));
		u64 all = hash;
		hash = 14695981039346656037ull;
		add(gsu.r, sizeof(gsu.r));
		add(ram, sizeof(ram));
		if (gsu.sfr & 0x20) {
			printf("%u %016llx runs\n", test, (unsigned long long) all);
		} else {
			printf("%u %016llx %016llx\n", test, (unsigned long long) all, (unsigned long long) hash);
		}
	}
	return 0;
}
