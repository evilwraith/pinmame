// license:BSD-3-Clause

// PinMAME Spike 2 subsystem - what an lcdnode screen (Batman 66's Villain Vision, node 24) shows,
// from the game's commands. See spike2_devices.cpp, tv_command(). The board
// holds its stills itself, by number; the game sends it, inside 0xf2, command 0x98 (sub-screen 0):
//   98 [verb]                                    1: the next run loops, 2: it plays once and holds its
//                                                last still, 3 and 4: hold where it is, 5: carry on
//   98 [flags][still, u32]                       show that still (the game sends 00 for the flags)
//   98 [flags][first, u32][last, u32][code, u16] run first..last, a still each `code` 1280ths of a second
// and answers its status poll (90) with the still it shows (a u32, first of the 12 bytes).
// Batman 1.14.0's own program (our analysis of it, 2026-11-16): a verb goes before every still and run,
// 1 when the caller asks for a loop, else 2; the code comes from its table {43, 53, 64, 80, 84, 106, 128,
// 160} (0x711840: 30 to 8 stills a second); "play first..last and wait" (0x4988e4) waits until the polled
// still leaves [first, last). Every one of its 19 calls plays once, and nothing calls the senders of 3, 4
// and 5. The verbs' meanings, the run's speed unit and the poll's still: found by PAD (Pinball Asset
// Decryptor, https://github.com/davidvanderburgh/pinball-asset-decryptor, MIT, Copyright (c) 2026 David
// Vanderburgh), tools/spike2_emu padlcd.h:191-203, hwshim.c:12716-12800 and 15437-15452 at e161080e;
// confirmed in our harness and our own analysis of the 1.14 program

#pragma once

#include <cstdint>

struct spike2_tv_playback
{
	uint32_t first = 0, last = 0;     // the run, first..last; a still is a run of one
	uint16_t code = 0;                // a still each code / 1280 s
	uint64_t start_ns = 0;            // when the run's first still showed
	bool loop = false;                // this run starts over after its last still (else it holds it)
	bool next_loop = false;           // what the next run does (the verb before it)
	bool held = false;                // held at held_still (verbs 3 and 4) until verb 5
	uint32_t held_still = 0;
	bool shown = false;               // a still or a run has come

	static uint64_t period_ns(uint16_t code) { return uint64_t(code) * 1000000000ull / 1280; }

	// the still on the screen at now_ns
	uint32_t still(uint64_t now_ns) const
	{
		if (held) return held_still;
		const uint64_t p = period_ns(code);
		if (last <= first || !p || now_ns <= start_ns) return first;
		const uint64_t k = (now_ns - start_ns) / p, n = uint64_t(last - first) + 1;
		if (loop) return first + uint32_t(k % n);
		return k >= n - 1 ? last : first + uint32_t(k);
	}

	void verb(uint8_t v, uint64_t now_ns)
	{
		switch (v) {
		case 1: next_loop = true; break;
		case 2: next_loop = false; break;
		case 3: case 4:
			if (!held) { held_still = still(now_ns); held = true; }
			break;
		case 5:
			if (held) {
				// carry on from the still it held
				held = false;
				if (held_still >= first && held_still <= last) start_ns = now_ns - (held_still - first) * period_ns(code);
			}
			break;
		default: break;
		}
	}

	// a run (a still: first == last). A still comes twice, ~250 ms apart: the same run again does not
	// start it over
	void run(uint32_t f, uint32_t l, uint16_t c, uint64_t now_ns)
	{
		if (l < f) l = f;
		if (shown && !held && f == first && l == last && c == code && next_loop == loop) return;
		first = f;
		last = l;
		code = c;
		loop = next_loop;
		start_ns = now_ns;
		held = false;
		shown = true;
	}
};
