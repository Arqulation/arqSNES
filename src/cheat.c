/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "snes.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Cheat codes, as the cartridges that held them worked: a Game Genie code gives a value for a read
// of its address (a cartridge address, in either half of the banks), and a Pro Action Replay code
// writes its value to the work RAM, or to the SA-1's BW-RAM or I-RAM, as each frame begins (anywhere
// else, it gives the value for reads as a Game Genie code does). The SA-1 and the Super FX read their
// cartridge's ROM without the S-CPU's bus, where no such cartridge could change it: a code for that ROM
// changes its byte instead, as the codes made for emulators expect. "address:value" and "address=value"
// are taken as Pro Action Replay codes, and several codes can be joined by '+'.

struct Cheat {
	u32 address;
	u8 value;
	bool everyFrame;
	bool inRom;
	// The next code on the same page, plus one.
	u16 next;
};

static struct Cheat cheats[CHEATS_MAX];
static int cheatCount;
// A code found the list full.
static bool leftOut;

// The codes that give a value for reads, by the page they are on (in either half of the banks): its first
// and last, plus one, so a read looks only at its own page's.
static struct {
	u16 first, last;
} onPage[0x8000];

// The ROM's bytes changed by codes, as they were.
static struct {
	u32 place;
	u8 was;
} patched[CHEATS_MAX];
static int patchedCount;

// The ROM is the frontend's copy (retro_load_game), so it can be written.
static u8* romBytes(void) {
	return (u8*) cart.rom;
}

static void romRestore(void) {
	while (patchedCount) {
		--patchedCount;
		romBytes()[patched[patchedCount].place] = patched[patchedCount].was;
	}
}

// Whether an address is in ROM an SA-1 or a Super FX reads too, and where: ~0 while nothing of it is there.
static bool sharedRom(u32 address, u32* place) {
	BusReader reader = busReaderAt(address, place);
	if (cart.sa1 && reader == sa1ReadRomCPU) {
		*place = sa1RomPlace(*place);
		return true;
	}
	return reader == gsuReadRomCPU;
}

static void romPatch(const struct Cheat* c) {
	u32 place;
	if (!sharedRom(c->address, &place) || place >= cart.romSize || patchedCount == CHEATS_MAX) {
		return;
	}
	for (int i = 0; i < patchedCount; ++i) {
		if (patched[i].place == place) {
			return;
		}
	}
	patched[patchedCount].place = place;
	patched[patchedCount++].was = romBytes()[place];
	romBytes()[place] = c->value;
}

// What was compiled from the ROM is made again.
static void romChanged(void) {
	if (cart.sa1) {
		sa1RomChanged();
	} else {
		gsuRomChanged();
	}
}

void cheatRomMoved(void) {
	romRestore();
	for (int i = 0; i < cheatCount; ++i) {
		if (cheats[i].inRom) {
			romPatch(&cheats[i]);
		}
	}
}

bool cheatsLeftOut(void) {
	return leftOut;
}

void cheatReset(void) {
	if (patchedCount) {
		romRestore();
		romChanged();
	}
	if (cheatCount) {
		memset(onPage, 0, sizeof(onPage));
	}
	cheatCount = 0;
	leftOut = false;
	busCheatsOff();
}

static int hexDigit(char c) {
	const char* digits = "0123456789ABCDEF";
	const char* at = strchr(digits, toupper((unsigned char) c));
	return c && at ? (int) (at - digits) : -1;
}

// The Game Genie's letters stand for the digits in this order, and its address bits are shuffled.
static bool gameGenie(const char* code, u32* address, u8* value) {
	static const char letters[] = "DF4709156BC8A23E";
	u32 data = 0;
	for (int i = 0; i < 8; ++i) {
		const char* at = strchr(letters, toupper((unsigned char) code[i]));
		if (!code[i] || !at) {
			return false;
		}
		data = data << 4 | (u32) (at - letters);
	}
	u32 a = data & 0xffffff;
	*value = data >> 24;
	*address = (a & 0x003c00) << 10 | (a & 0x00003c) << 14 | (a & 0xf00000) >> 8 | (a & 0x000003) << 10 | (a & 0x00c000) >> 6 |
	           (a & 0x0f0000) >> 12 | (a & 0x0003c0) >> 6;
	return true;
}

static bool hexNumber(const char* text, int digits, u32* number) {
	*number = 0;
	for (int i = 0; i < digits; ++i) {
		int d = hexDigit(text[i]);
		if (d < 0) {
			return false;
		}
		*number = *number << 4 | (u32) d;
	}
	return true;
}

static bool workRam(u32 address) {
	return (address & 0xfe0000) == 0x7e0000 || !(address & 0x40e000);
}

// The memories an SA-1 cartridge's two CPUs share. The SA-1 reads them past the S-CPU's bus, so a value
// given for the S-CPU's reads alone would miss a game that runs on it.
static bool sa1Bwram(u32 address) {
	return cart.sa1 && (address & 0xf00000) == 0x400000;
}

static bool sa1Iram(u32 address) {
	return cart.sa1 && (address & 0x40f800) == 0x003000;
}

static void add(u32 address, u8 value, bool actionReplay) {
	if (cheatCount == CHEATS_MAX) {
		leftOut = true;
		return;
	}
	address &= 0xffffff;
	bool everyFrame = actionReplay && (workRam(address) || sa1Bwram(address) || sa1Iram(address));
	u32 place;
	bool inRom = !everyFrame && sharedRom(address, &place);
	cheats[cheatCount++] = (struct Cheat) { address, value, everyFrame, inRom, 0 };
	if (inRom) {
		romPatch(&cheats[cheatCount - 1]);
		romChanged();
	} else if (!everyFrame) {
		u32 page = address >> 8 & 0x7fff;
		if (onPage[page].last) {
			cheats[onPage[page].last - 1].next = (u16) cheatCount;
		} else {
			onPage[page].first = (u16) cheatCount;
		}
		onPage[page].last = (u16) cheatCount;
		// A cartridge address reads the same in either half of the banks.
		busCheat(address >> 8);
		busCheat((address ^ 0x800000) >> 8);
	}
}

void cheatHook(void) {
	for (int i = 0; i < cheatCount; ++i) {
		if (!cheats[i].everyFrame && !cheats[i].inRom) {
			busCheat(cheats[i].address >> 8);
			busCheat((cheats[i].address ^ 0x800000) >> 8);
		}
	}
}

// One code, spaces taken out; false if it isn't one. A Game Genie code has a dash after its fourth
// letter, a Pro Action Replay code is eight digits.
static bool addCode(const char* code) {
	u32 address, value;
	u8 byte;
	size_t length = strlen(code);
	if (length == 9 && code[4] == '-') {
		char letters[9];
		memcpy(letters, code, 4);
		memcpy(letters + 4, code + 5, 5);
		if (gameGenie(letters, &address, &byte)) {
			add(address, byte, false);
			return true;
		}
		return false;
	}
	if (length == 8 && hexNumber(code, 8, &value)) {
		add(value >> 8, value, true);
		return true;
	}
	const char* split = strpbrk(code, ":=");
	if (split && split - code >= 1 && split - code <= 6 && strlen(split + 1) >= 1 && strlen(split + 1) <= 2 &&
	    hexNumber(code, (int) (split - code), &address) && hexNumber(split + 1, (int) strlen(split + 1), &value)) {
		add(address, value, true);
		return true;
	}
	return false;
}

static bool allOf(const char* text, size_t length, const char* digits) {
	return strlen(text) == length && strspn(text, digits) == length;
}

static bool isHex(const char* text, size_t length) {
	return allOf(text, length, "0123456789ABCDEFabcdef");
}

// Codes lists carry in a form of their own: a code split by '+' where its dash or nothing belongs ("DFC3+170F",
// "7F4568+80"), which is two parts, and a Pro Action Replay code for the ROM without the zeros it starts with
// ("1803104"). Puts the code in whole, and returns how many parts it took, 0 if it's none of these.
static int oddCode(const char* part, const char* next, char whole[32]) {
	if (isHex(part, 4) && next && isHex(next, 4)) {
		snprintf(whole, 32, "%s-%s", part, next);
		return 2;
	}
	if (isHex(part, 6) && next && isHex(next, 2)) {
		snprintf(whole, 32, "%s%s", part, next);
		return 2;
	}
	u32 number;
	int length = (int) strlen(part);
	// Not a work RAM address with digits missing.
	if ((isHex(part, 6) || isHex(part, 7)) && strncmp(part, "7E", 2) && strncmp(part, "7F", 2) && strncmp(part, "7e", 2) &&
	    strncmp(part, "7f", 2) && hexNumber(part, length, &number) && (number >> 8 & 0x8000)) {
		snprintf(whole, 32, "%08X", (unsigned) number);
		return 1;
	}
	return 0;
}

// The next part of a list joined by '+', spaces taken out; false at its end.
static bool nextPart(const char** text, char part[32]) {
	const char* p = *text;
	size_t n = 0;
	if (!*p) {
		return false;
	}
	for (; *p && *p != '+'; ++p) {
		if (*p != ' ' && *p != '\t' && n < 31) {
			part[n++] = *p;
		}
	}
	part[n] = 0;
	*text = *p ? p + 1 : p;
	return true;
}

bool cheatAdd(const char* text) {
	bool any = false;
	char part[32], next[32], whole[32];
	while (nextPart(&text, part)) {
		if (addCode(part)) {
			any = true;
			continue;
		}
		const char* after = text;
		int parts = oddCode(part, nextPart(&after, next) ? next : NULL, whole);
		if (parts && addCode(whole)) {
			any = true;
			text = parts == 2 ? after : text;
		}
	}
	return any;
}

u8 cheatRead(u32 address, u8 data) {
	for (u32 n = onPage[address >> 8 & 0x7fff].first; n; n = cheats[n - 1].next) {
		if (!((cheats[n - 1].address ^ address) & 0x7fffff)) {
			return cheats[n - 1].value;
		}
	}
	return data;
}

void cheatFrame(void) {
	for (int i = 0; i < cheatCount; ++i) {
		const struct Cheat* c = &cheats[i];
		if (c->everyFrame) {
			u32 a = c->address;
			if (sa1Bwram(a)) {
				sa1WriteBwramCPU(a, c->value);
				continue;
			}
			if (sa1Iram(a)) {
				sa1WriteIramCPU(a & 0x7ff, c->value);
				continue;
			}
			cpu.wram[(a & 0xfe0000) == 0x7e0000 ? a & 0x1ffff : a & 0x1fff] = c->value;
		}
	}
}
