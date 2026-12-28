// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the System 11C music board (D-11581), for its answers
//
// Whirlwind's 1990 game (cgc_s11b.h) has a music board beside the CPU board, and the two talk both
// ways: the game sends a command, and while a tune plays the board sends marks back, at its beats and
// where its parts begin. The game times its shows by them, and keeps a "music error" for its test
// report when a tune sends none. The kit plays its own recordings instead (cgc_fh2_sound), which send
// nothing. So the board itself runs here, as src/wpc/wmssnd.c models it (its S11C part): a 6809 at
// 2 MHz, 8 KB of RAM, a PIA and, of the YM2151, its two timers, which are the board's clock. It makes
// no sound: the notes, the DAC and the speech chip go nowhere.
//
// It runs on emulated time, in step with the CPU board.

#pragma once

#include "cgc_m6809.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

class cgc_s11cs final : private cgc_m6809::bus
{
public:
	static constexpr size_t ROM_SIZE = 0x8000;
	static constexpr int ROMS = 3;                // sockets U4, U19 and U20, a bank each at 0x8000

	cgc_s11cs();

	// the board's ROMs, ROM_SIZE bytes each; one that is not there (null) is a socket without its
	// music: the part every one of them has in common, and nothing more. U4 has to be there
	bool load(const uint8_t *u4, const uint8_t *u19, const uint8_t *u20);
	bool loaded() const { return !m_rom.empty(); }
	void power_on();                              // at time 0
	void run_to(uint64_t ns);

	// ---- the CPU board's side of the cable
	void command(uint8_t data) { m_command = data; }
	void strobe(bool level) { pia_c1(1, level); } // a command is there
	uint8_t answer() const { return m_answer; }
	std::function<void (bool level)> on_strobe;   // and an answer

	uint16_t pc() const { return m_cpu.pc; }

private:
	struct side // of its 6821: 0 A, 1 B
	{
		uint8_t out = 0, ddr = 0, ctl = 0;
		bool c1 = false, c2 = false, irq1 = false;
		bool irq() const { return irq1 && (ctl & 0x01); }
	};
	struct timer { uint64_t at = 0; };            // when it runs out; 0: it stands

	uint8_t read(uint16_t addr) override;
	void write(uint16_t addr, uint8_t data) override;
	uint8_t pia_read(int reg);
	void pia_write(int reg, uint8_t data);
	void pia_c1(int which, bool level);
	void pia_c2(int which, bool level);
	void pia_irq();
	void ym_write(uint8_t data);
	void ym_reset();
	void ym_irq();
	uint64_t period(int which) const;

	cgc_m6809 m_cpu;
	std::vector<uint8_t> m_rom;                   // the banks, one after the other
	size_t m_bank = 0;
	uint8_t m_ram[0x2000] = {};
	side m_pia[2];
	bool m_nmi = false;
	uint64_t m_now = 0;
	uint8_t m_command = 0, m_answer = 0;
	uint8_t m_ym_reg = 0, m_ym_status = 0, m_ym_irq_on = 0;
	uint16_t m_ym_a = 0;                          // timer A's and B's counts
	uint8_t m_ym_b = 0;
	uint64_t m_ym_busy = 0;
	timer m_timer[2];
};
