// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Williams System 11B CPU board as a board of its own
//
// Whirlwind: Total Chaos's kit plays the 1990 game on a second computer: a board that emulates the
// System 11B CPU board with the Williams ROMs (Whirlwind L-3) and drives the playfield in the
// Raspberry Pi's place while the Pi's program only mirrors its display. This is that board for
// PinMAME: a 6808 (cgc_m6808.h) at 1 MHz with the six PIAs, the solenoid latch and the battery RAM,
// as src/wpc/s11.c models them - the switch and lamp matrices, the solenoids with the A/C select
// relay's two sides, the special solenoids, the two rows of sixteen 16-segment characters, the
// auxiliary latch on the sound bus (the overlay board's), the coin door's buttons. The sounds are not
// made here: their commands go to whoever plays them (the kit's PinSound board). The music board is
// here all the same, silent, because the game listens to it (cgc_s11cs.h).
//
// It runs on emulated time: run() advances it, in step with the program that shows its display.
// Numbers are System 11's: switches and lamps 1-64, column by column; solenoids 1-16, the special
// ones 17-22, 23 the game-on relay, 25-32 the A/C select's C side, 37-41 the auxiliary latch.

#pragma once

#include "cgc_m6808.h"
#include "cgc_s11cs.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

class cgc_s11b final : private cgc_m6808::bus
{
public:
	static constexpr size_t U26_SIZE = 0x4000, U27_SIZE = 0x8000; // at 0x4000 and 0x8000
	static constexpr size_t RAM_SIZE = 0x0800; // the battery-backed part, as PinMAME keeps it
	static constexpr int SOLENOIDS = 41;
	static constexpr int CHARS = 32;           // two rows of sixteen
	enum cabinet : uint8_t { ADVANCE = 1, UP_DOWN = 2, CPU_DIAG = 4 };

	cgc_s11b();

	// the game's two ROMs; mux the solenoid that works the A/C select relay, mux_switch the matrix
	// switch that follows it (0: none)
	bool load(const uint8_t *u26, size_t u26_size, const uint8_t *u27, size_t u27_size, int mux, int mux_switch);
	// the music board's, as cgc_s11cs::load; without them the board hears no answers
	bool load_music(const uint8_t *u4, const uint8_t *u19, const uint8_t *u20) { return m_music.load(u4, u19, u20); }
	bool loaded() const { return !m_rom.empty(); }
	// power: with the battery RAM a machine kept (RAM_SIZE bytes), or as a new machine
	void power_on(const uint8_t *ram = nullptr, size_t ram_size = 0);
	void power_off() { m_on = false; }
	bool on() const { return m_on; }
	void run(uint64_t ns);
	uint64_t now_ns() const { return m_now; }

	// ---- the playfield and the cabinet
	void set_switch(int no, bool closed); // 1-64
	bool switch_closed(int no) const;
	// the coin door's buttons (enum cabinet): Advance, Up/Down (down: auto-up), CPU diagnostic
	void set_cabinet(uint8_t bits) { m_cabinet = bits; }
	// the country jumper, W7: cut is the German game
	void set_jumper(bool w7) { m_w7 = w7; }
	// a solenoid, held on over the gaps of a pulsed hold
	bool solenoid(int no) const;
	bool game_on() const { return m_game_on; }
	// a lamp column (0-7): bit r is lamp column x 8 + r + 1, as the matrix was strobed lately
	uint8_t lamp_column(int col) const { return col >= 0 && col < 8 ? m_lamps[col] : 0; }

	// ---- the display: 32 masks, the top row first, bit 0 the top segment round to 15 the comma, as
	// cgc_wpc89's (the two boards wire the dot and the comma the other way round): a whole pass
	// over the digits, dark while the board makes none. frames() counts the refreshes handed over
	const uint16_t *display() const { return m_display; }
	uint32_t frames() const { return m_frames; }

	// ---- the sound boards' commands: bus 0 the CPU board's own sound, 1 the board beside it
	std::function<void (int bus, uint8_t command)> on_sound;

	// ---- the battery RAM, for the next power-on
	const uint8_t *ram() const { return m_ram; }

	uint16_t pc() const { return m_cpu.pc; }

private:
	enum port { PA, PB, CA2, CB2 };
	// a 6821: its two sides, 0 A and 1 B
	struct side
	{
		uint8_t in = 0, out = 0, ddr = 0, ctl = 0;
		bool c1 = false, c2 = false, irq1 = false, irq2 = false;
		bool irq() const { return (irq1 && (ctl & 0x01)) || (irq2 && (ctl & 0x08)); }
	};
	struct pia { side s[2]; };

	uint8_t read(uint16_t addr) override;
	void write(uint16_t addr, uint8_t data) override;
	uint8_t pia_read(int n, int reg);
	void pia_write(int n, int reg, uint8_t data);
	void pia_c1(int n, int which, bool level);
	void pia_irq();                               // the PIAs' shared interrupt line, after a change
	uint8_t pia_in(int n, int which);             // what a port's pins carry from outside
	void pia_out(int n, port p, uint8_t data);    // and what the board does with what it puts out
	void irq_line(bool on);
	void set_solenoids(uint64_t on);
	void update_solenoids();
	void special_solenoid(int index, bool low);
	void segments(int row, uint16_t mask, uint16_t data);
	void segments_flush();
	void digit(int no);
	void frame();

	cgc_m6808 m_cpu;
	cgc_s11cs m_music;
	std::vector<uint8_t> m_rom;                   // 0x4000-0xFFFF
	uint8_t m_ram[0x2000] = {};
	pia m_pia[6];
	int m_mux = 0, m_mux_switch = 0;
	bool m_on = false, m_w7 = false;

	// time: nanoseconds since power on; the CPU's cycles are 1000 ns (1 MHz)
	uint64_t m_now = 0, m_target = 0;
	uint64_t m_next_irq = 0, m_irq_off = 0, m_next_frame = 0;
	uint32_t m_frame_count = 0;
	bool m_pia_irq = false;

	uint8_t m_sw[8] = {}, m_sw_col = 0;
	uint8_t m_cabinet = 0;
	bool m_diag = false;
	uint8_t m_sol1 = 0, m_sol2 = 0;               // the latch's 1-8, PIA 0's 9-16
	uint64_t m_sols = 0;                          // what is on, bit n - 1
	uint64_t m_sol_seen[SOLENOIDS] = {};          // when each was last on, + 1 (0: never)
	bool m_game_on = false;
	uint8_t m_special = 0;                        // the special solenoids' lines, 17 + n, as the game drives them
	uint8_t m_sound_b = 0;
	uint8_t m_lamp_row = 0, m_lamp_col = 0, m_lamp_acc[8] = {}, m_lamps[8] = {};
	int m_digit = 0;
	uint16_t m_seg[2] = {};                       // what the two rows' segment lines are lighting
	uint64_t m_seg_at = 0;                        // and since when
	uint32_t m_seg_ns[CHARS][16] = {};            // how long each was lit in this pass over the digits
	uint16_t m_pass[CHARS] = {}, m_shown[CHARS] = {}; // the last pass, and the last that was a whole text
	uint64_t m_pass_at = 0, m_shown_at = 0;
	uint16_t m_display[CHARS] = {};               // that one, as it is handed over
	uint32_t m_frames = 0;
};
