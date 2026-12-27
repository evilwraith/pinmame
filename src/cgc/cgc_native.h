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
	static constexpr uint32_t MAGIC = 0x43474333; // "CGC3": the layout's version
	static constexpr uint32_t SWITCHES = 80, SWITCH_RING = 1024, FRAM = 8192, AUDIO_FRAMES = 48000, LEVELS = 146;
	static constexpr uint64_t HOLD = 34000000; // ns, two frames of a host at 60 a second: some coil pulses are 2 ms
	enum : uint32_t { STARTING = 0, RUNNING = 1, STOPPED = 2 };

	uint32_t magic, size;
	std::atomic<uint32_t> status;      // the helper's
	std::atomic<uint32_t> stop;        // the host's: 1 ends the run
	std::atomic<int32_t> game_pid;     // for process_vm_readv; 0 before the program runs
	std::atomic<uint32_t> packets;     // controller packets answered (about 1000 a second)
	uint32_t program_crc;              // cgc_pf_program.h
	char reason[256];                  // with STOPPED

	// the outputs, written between two increments of out_seq (odd: being written)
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

	// the FRAM: the host's before the start (fram_valid), the helper's from there on
	uint32_t fram_valid;
	std::atomic<uint32_t> fram_seq;
	uint8_t fram[FRAM];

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
