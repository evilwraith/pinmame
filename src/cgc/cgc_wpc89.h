// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Williams WPC-89 CPU board (alphanumeric) as a board of its own
//
// FunHouse 2.0's kit plays the 1990 game on a second computer: a board that emulates the WPC-89 CPU
// board with the Williams ROM (FunHouse L-9) and drives the playfield in the Raspberry Pi's place
// while the Pi's program only mirrors its display. This is that board for PinMAME: a 6809
// (cgc_m6809.h) with the WPC chip as src/wpc/wpc.c models it for the alphanumeric generation - the
// banked ROM, the protected RAM, the switch matrix, the lamp matrix, the solenoid and GI latches, the
// two rows of sixteen 16-segment characters, the periodic interrupt, the zero cross, the high
// resolution timer, the clock - and the sound board's port, whose commands go to whoever plays them
// (the kit's PinSound board; the WPC sound board itself is not there, only its boot and version
// replies).
//
// It runs on emulated time: run() advances it, in step with the program that shows its display.
// Numbers are WPC's: switches and lamps column x 10 + row (11-88), solenoids 1-28, GI strings 0-4.

#pragma once

#include "cgc_m6809.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

class cgc_wpc89 final : private cgc_m6809::bus
{
public:
	static constexpr size_t RAM_SIZE = 0x2000; // the battery-backed part, as PinMAME keeps it for this generation
	static constexpr int SOLENOIDS = 28;
	static constexpr int GIS = 5;
	static constexpr int CHARS = 32;          // two rows of sixteen

	cgc_wpc89() : m_cpu(*this) {}

	// the game ROM: 128 KB, 256 KB, 512 KB or 1 MB of 16 KB pages, the last two fixed at 0x8000
	bool load(const uint8_t *rom, size_t size);
	bool loaded() const { return !m_rom.empty(); }
	// power: with the battery RAM a machine kept (RAM_SIZE bytes), or as a new machine
	void power_on(const uint8_t *ram = nullptr, size_t ram_size = 0);
	void power_off() { m_on = false; }
	bool on() const { return m_on; }
	void run(uint64_t ns);
	uint64_t now_ns() const { return m_now; }

	// ---- the playfield and the cabinet
	// a matrix switch by its number (11-88), at the level the ROM reads: an opto is the other way round
	void set_switch(int no, bool active);
	bool switch_active(int no) const;
	// the coin door column: bits 0-3 the coins, 4 Escape, 5 Down, 6 Up, 7 Enter
	void set_cabinet(uint8_t bits) { m_sw[0] = bits; }
	void set_dip(uint8_t v) { m_dip = v; }
	// a solenoid (1-28): its latch, held on over the gaps of a pulsed hold
	bool solenoid(int no) const;
	// a lamp column (0-7 for columns 1-8): bit r is row r + 1, as the matrix was strobed lately
	uint8_t lamp_column(int col) const { return col >= 0 && col < 8 ? m_lamps[col] : 0; }
	bool lamp(int no) const { return no >= 11 && no <= 88 && no % 10 >= 1 && no % 10 <= 8 && ((m_lamps[no / 10 - 1] >> (no % 10 - 1)) & 1); }
	// a GI string's brightness, 0-8 (the triac's part of the half wave), and the relay on the GI
	// latch's top bit that powers the flippers of a machine without Fliptronics
	int gi(int n) const { return n >= 0 && n < GIS ? m_gi[n] : 0; }
	bool flipper_relay() const { return (m_reg[0x36] & 0x80) != 0; }
	bool led() const { return m_led; }

	// ---- the display: 32 masks, the top row first, bit 0 the top segment round to 15 the comma (the
	// words the ROM writes); frames() counts the refreshes handed over
	const uint16_t *display() const { return m_display; }
	uint32_t frames() const { return m_frames; }

	// ---- the sound board's port: each command byte the ROM writes
	std::function<void (uint8_t)> on_sound;

	// ---- the battery RAM, for the next power-on
	const uint8_t *ram() const { return m_ram; }

	uint16_t pc() const { return m_cpu.pc; }

private:
	uint8_t read(uint16_t addr) override;
	void write(uint16_t addr, uint8_t data) override;
	uint8_t reg_read(int offset);
	void reg_write(int offset, uint8_t data);
	void zero_cross();
	void frame();
	const uint8_t *bank() const { return m_rom.data() + size_t(m_bank) * 0x4000; }

	cgc_m6809 m_cpu;
	std::vector<uint8_t> m_rom;
	uint8_t m_ram[0x4000] = {};     // 0x0000-0x3FAF; the first RAM_SIZE bytes are the battery's
	uint8_t m_reg[0x50] = {};       // 0x3FB0-0x3FFF
	int m_page_mask = 0, m_bank = 0;
	uint16_t m_prot_mask = 0;
	bool m_on = false;

	// time: nanoseconds since power on; the CPU's cycles are 500 ns (2 MHz)
	uint64_t m_now = 0, m_target = 0;
	uint64_t m_next_irq = 0, m_next_zc = 0, m_next_frame = 0, m_highres_at = 0, m_reply_at = 0;
	uint64_t m_last_zc = 0;
	uint32_t m_frame_count = 0;
	bool m_zc = false, m_timer_firq = false;

	uint8_t m_sw[10] = {};          // column 0 the coin door, 1-8 the matrix
	uint8_t m_dip = 0x03;
	uint64_t m_sol_seen[SOLENOIDS] = {}; // when each latch bit was last on, + 1 (0: never)
	uint8_t m_lamp_acc[8] = {}, m_lamps[8] = {};
	uint64_t m_gi_on[GIS] = {};
	int m_gi[GIS] = {};
	uint16_t m_seg_acc[CHARS] = {}, m_display[CHARS] = {};
	uint32_t m_frames = 0;
	bool m_led = false, m_led_acc = false;
	uint8_t m_reply = 0, m_reply_next = 0;
	bool m_reply_avail = false;
};
