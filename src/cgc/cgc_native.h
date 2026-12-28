// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem, native form - the memory libpinmame and its helper cgc-run share
//
// The library makes the file, the helper maps it: the board's outputs one way, switches the other, the
// sound as a ring. Counters are 32 bit and wrap; a ring's index is its counter modulo its size.

#pragma once

#include <atomic>
#include <cstdint>

struct cgc_native_block
{
	static constexpr uint64_t DUMB_SIZE = 64ull << 24; // the DRM buffers, each at its handle << 24
	static constexpr uint32_t MAGIC = 0x43474338; // "CGC8": the layout's version
	static constexpr uint32_t SWITCHES = 80, SWITCH_RING = 1024, FRAM = 262144, AUDIO_FRAMES = 48000, LEVELS = 146,
		WATCHES = 256, WATCH_SIZE = 0x1b, FAST_SWITCHES = 128, FAST_DRIVERS = 64, FAST_LEDS = 640, KIT_DOOR = 96,
		TOTAN_FRAM = 8192, TOTAN_NV = TOTAN_FRAM + 64; // fram.bin, then BIOS.bin
	static constexpr uint64_t HOLD = 34000000; // ns, two frames of a host at 60 a second: some coil pulses are 2 ms
	enum : uint32_t { STARTING = 0, RUNNING = 1, STOPPED = 2 };

	uint32_t magic, size;
	std::atomic<uint32_t> status;      // the helper's
	std::atomic<uint32_t> stop;        // the host's: 1 ends the run
	std::atomic<int32_t> game_pid;     // for process_vm_readv; 0 before the program runs
	std::atomic<uint32_t> packets;     // controller packets answered (about 1000 a second)
	uint32_t program_crc;              // cgc_pf_program.h
	char reason[256];                  // with STOPPED

	// Pulp Fiction's outputs, written between two increments of out_seq (odd: being written)
	std::atomic<uint32_t> out_seq;
	uint8_t image[39];                 // with each output held on for HOLD from the moment it came on
	uint8_t bbox[3], pwm[80], levels[LEVELS];
	int32_t briefcase;
	uint32_t digits[6][7];             // displays 1-5
	uint8_t closed[SWITCHES];          // the board's switches as they are now

	// switch changes, host to helper: index | closed << 8
	std::atomic<uint32_t> sw_head, sw_tail;
	uint16_t sw_ring[SWITCH_RING];

	// sound, helper to host: 16-bit stereo
	std::atomic<uint32_t> audio_rate, audio_head, audio_tail;
	int16_t audio[2 * AUDIO_FRAMES];

	// the WPC remakes' switches, host to helper: the matrix's columns and the two system banks, raw (cgc_public.h)
	std::atomic<uint8_t> matrix[8], system[2];
	// ... and their outputs: the emulator's emuio, a copy a packet (about 1050 a second), the newest at watch_head - 1
	uint32_t watched;                  // its address in the program
	std::atomic<uint32_t> watch_head;
	uint8_t watch[WATCHES][WATCH_SIZE];
	// Cactus Canyon's, here: its packet (24 bytes), the cabinet's lamps with it (2) and the J8 LED (1); its switches, by
	// its own numbers, host to helper; and what its board was last told, helper to host (cgc_public.h; a command's
	// argument + 1, 0 before the first)
	std::atomic<uint8_t> contacts[92];
	std::atomic<uint8_t> saloon[14], rgb[112], j118[3];
	std::atomic<int16_t> command[256];
	// The remakes' and Cactus Canyon's picture last shown: a buffer in the memory given as the helper's dumb=, at handle << 24
	struct shown { uint32_t handle, width, height, pitch, bpp; };
	std::atomic<uint32_t> pictures, picture_seq; // how many so far; odd: `picture` is being written
	shown picture;

	// Arabian Nights', whose boards are in the program's own process (cgc_totan_board.cpp). The switches, host to
	// board: changes so far << 1 | closed. The rest board to host: a driver's last 32 states, one a packet, the
	// newest in bit 0; an LED's 0xRRGGBB; when the last packet came (CLOCK_MONOTONIC); where the program is loaded
	std::atomic<uint32_t> fast_switch[FAST_SWITCHES], driver[FAST_DRIVERS], led[FAST_LEDS], shaker, flippers, longest_gap;
	std::atomic<uint64_t> packet_ns, program_at;

	// FunHouse 2.0's, by the kit's own numbers. `fast_switch`, roster number - 1, as above; `driver` n is 1 while it is on,
	// | 2 while it is held on | 4 x its pulses so far; `flippers` their relay; kit_lamps the matrix's columns; kit_classic 1
	// while the 1990 game's board has the playfield, and all of these with it: its GI strings go from 0 to 8, not to 255
	std::atomic<uint8_t> kit_lamps[8], kit_gi[8], kit_classic;
	// Whirlwind: Total Chaos' beside them: its `flippers` is driver 0x1e held; its auxiliary latch; 1 while the program is in its
	// service menu. From KIT_DOOR on, behind the roster, `fast_switch` has the coin door's four buttons in the 1990 game: back, down, up, enter
	std::atomic<uint8_t> kit_aux, kit_menu;

	// the FRAM: the host's before the start (fram_valid), the helper's from there on
	uint32_t fram_valid;
	std::atomic<uint32_t> fram_seq;
	uint8_t fram[FRAM];                // Pulp Fiction's is the first 8 KB; Arabian Nights' two files are the first TOTAN_NV;
	                                   // FunHouse 2.0's are packed as VPMU's cgc_vfs has them, after 4 bytes with their length

	template <typename F> void read_outputs(F f) const
	{
		for (int tries = 0; tries < 1000; tries++) {
			const uint32_t a = out_seq.load(std::memory_order_acquire);
			if (a & 1) continue;
			f();
			std::atomic_thread_fence(std::memory_order_acquire);
			if (out_seq.load(std::memory_order_relaxed) == a) return;
		}
	}
};
