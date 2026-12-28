// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Williams System 11B CPU board. See cgc_s11b.h
//
// What each PIA line does, and the board's ways, follow src/wpc/s11.c (its Williams part), which is
// where the reasons are.

#include "cgc_s11b.h"

#include <algorithm>
#include <cstring>

namespace {
constexpr uint64_t CYCLE_NS = 1000;             // 1 MHz
constexpr uint64_t IRQ_NS = 928 * CYCLE_NS;     // jumper W14: 896 cycles, and the 32 the line is held
constexpr uint64_t IRQ_HELD_NS = 32 * CYCLE_NS;
constexpr uint64_t FRAME_NS = 16666667;         // the 60 Hz the outputs are looked at
constexpr uint64_t SOLENOID_HOLD_NS = 34000000; // a pulsed hold's gaps: two looks
constexpr uint32_t SEGMENT_NS = 64 * CYCLE_NS;  // lit for less in a pass, a segment is not seen: a digit has about 1 ms
constexpr uint64_t MOVING_NS = 40000000;        // a text that changes with every pass is shown as it is after this
constexpr uint64_t DARK_NS = 60000000;          // no pass over the digits for this long: the board is not driving them
constexpr int SPECIAL = 17, GAME_ON = 23, AUXILIARY = 37;

constexpr uint16_t COMMA = 0x0080;              // a segment line of its own for each row, with the fifteen

constexpr uint64_t bit_of(int solenoid) { return uint64_t(1) << (solenoid - 1); }
} // anonymous namespace

cgc_s11b::cgc_s11b() : m_cpu(*this)
{
	m_music.on_strobe = [this](bool level) { pia_c1(5, 1, level); };
}

bool cgc_s11b::load(const uint8_t *u26, size_t u26_size, const uint8_t *u27, size_t u27_size, int mux, int mux_switch)
{
	if (!u26 || !u27 || u26_size != U26_SIZE || u27_size != U27_SIZE) return false;
	m_rom.assign(u26, u26 + U26_SIZE);
	m_rom.insert(m_rom.end(), u27, u27 + U27_SIZE);
	m_mux = mux;
	m_mux_switch = mux_switch;
	return true;
}

void cgc_s11b::power_on(const uint8_t *ram, size_t ram_size)
{
	if (m_rom.empty()) return;
	std::memset(m_ram, 0, sizeof(m_ram));
	if (ram && ram_size == RAM_SIZE) std::memcpy(m_ram, ram, RAM_SIZE);
	else std::memset(m_ram, 0xff, RAM_SIZE); // a new machine's, as PinMAME starts one
	for (auto &p : m_pia) p = pia();
	for (auto &p : m_pia) { p.s[0].in = 0xff; p.s[0].c1 = p.s[0].c2 = true; } // port A's inputs pull up
	m_pia[2].s[0].c1 = false; // the coin door's buttons, open
	m_now = m_target = 0;
	m_next_irq = IRQ_NS;
	m_irq_off = 0;
	m_next_frame = FRAME_NS;
	m_frame_count = 0;
	m_pia_irq = false;
	m_sw_col = 0;
	m_diag = false;
	m_sol1 = m_sol2 = 0;
	m_sols = 0;
	std::memset(m_sol_seen, 0, sizeof(m_sol_seen));
	m_game_on = false;
	m_special = 0;
	m_sound_b = 0;
	m_lamp_row = m_lamp_col = 0;
	std::memset(m_lamp_acc, 0, sizeof(m_lamp_acc));
	std::memset(m_lamps, 0, sizeof(m_lamps));
	m_digit = 0;
	m_seg[0] = m_seg[1] = 0;
	m_seg_at = m_pass_at = m_shown_at = 0;
	std::memset(m_seg_ns, 0, sizeof(m_seg_ns));
	std::memset(m_pass, 0, sizeof(m_pass));
	std::memset(m_shown, 0, sizeof(m_shown));
	std::memset(m_display, 0, sizeof(m_display));
	m_frames = 0;
	m_cpu.reset();
	m_music.power_on();
	m_on = true;
}

void cgc_s11b::set_switch(int no, bool closed)
{
	if (no < 1 || no > 64) return;
	const uint8_t bit = uint8_t(1u << ((no - 1) & 7));
	if (closed) m_sw[(no - 1) >> 3] |= bit; else m_sw[(no - 1) >> 3] &= uint8_t(~bit);
}

bool cgc_s11b::switch_closed(int no) const
{
	return no >= 1 && no <= 64 && ((m_sw[(no - 1) >> 3] >> ((no - 1) & 7)) & 1);
}

bool cgc_s11b::solenoid(int no) const
{
	if (no < 1 || no > SOLENOIDS) return false;
	if (m_sols & bit_of(no)) return true;
	const uint64_t seen = m_sol_seen[no - 1];
	return seen && m_now + 1 - seen < SOLENOID_HOLD_NS;
}

void cgc_s11b::run(uint64_t ns)
{
	if (!m_on) return;
	m_target += ns;
	while (m_now < m_target) {
		uint64_t next = std::min({ m_target, m_next_irq, m_next_frame });
		if (m_irq_off) next = std::min(next, m_irq_off);
		while (m_now < next) {
			const int cycles = m_cpu.step();
			if (!cycles) { m_now = next; break; } // waiting for an interrupt
			m_now += uint64_t(cycles) * CYCLE_NS;
			m_music.run_to(m_now);
		}
		m_music.run_to(m_now);
		if (m_irq_off && m_now >= m_irq_off) { m_irq_off = 0; irq_line(false); }
		if (m_now >= m_next_irq) { m_next_irq += IRQ_NS; m_irq_off = m_now + IRQ_HELD_NS; irq_line(true); }
		if (m_now >= m_next_frame) { frame(); m_next_frame += FRAME_NS; }
	}
}

// The interrupt line: the timer's and the PIAs'. While it is asserted the coin door's two buttons
// reach PIA 2, which interrupts again for one that is closed: that is how the game reads them
void cgc_s11b::irq_line(bool on)
{
	if (on) {
		m_cpu.set_irq(true);
		pia_c1(2, 0, (m_cabinet & ADVANCE) != 0);
		pia_c1(2, 1, (m_cabinet & UP_DOWN) != 0);
	} else if (!m_pia_irq) {
		m_cpu.set_irq(false);
		pia_c1(2, 0, false);
		pia_c1(2, 1, false);
	}
}

// 60 times a second. The lamp matrix is strobed a column at a time: what was lit over two looks is
// what shows. The display is a whole pass over its digits (digit())
void cgc_s11b::frame()
{
	const bool diag = (m_cabinet & CPU_DIAG) != 0;
	if (diag && !m_diag) m_cpu.nmi();
	m_diag = diag;
	if (m_mux && m_mux_switch) set_switch(m_mux_switch, solenoid(m_mux));
	if (++m_frame_count & 1) return;
	std::memcpy(m_lamps, m_lamp_acc, sizeof(m_lamps));
	std::memset(m_lamp_acc, 0, sizeof(m_lamp_acc));
	if (m_now - m_pass_at > DARK_NS) { std::memset(m_pass, 0, sizeof(m_pass)); std::memset(m_shown, 0, sizeof(m_shown)); }
	std::memcpy(m_display, m_shown, sizeof(m_display));
	m_frames++;
}

uint8_t cgc_s11b::read(uint16_t addr)
{
	if (addr >= 0x4000) return m_rom[addr - 0x4000];
	if (addr < 0x2000) return m_ram[addr];
	switch (addr & 0xfffc) {
	case 0x2100: return pia_read(0, addr & 3);
	case 0x2400: return pia_read(1, addr & 3);
	case 0x2800: return pia_read(2, addr & 3);
	case 0x2c00: return pia_read(3, addr & 3);
	case 0x3000: return pia_read(4, addr & 3);
	case 0x3400: return pia_read(5, addr & 3);
	default: return 0;
	}
}

void cgc_s11b::write(uint16_t addr, uint8_t data)
{
	if (addr < 0x2000) { m_ram[addr] = data; return; }
	if (addr == 0x2200) { if (data != m_sol1) { m_sol1 = data; update_solenoids(); } return; }
	switch (addr & 0xfffc) {
	case 0x2100: pia_write(0, addr & 3, data); break;
	case 0x2400: pia_write(1, addr & 3, data); break;
	case 0x2800: pia_write(2, addr & 3, data); break;
	case 0x2c00: pia_write(3, addr & 3, data); break;
	case 0x3000: pia_write(4, addr & 3, data); break;
	case 0x3400: pia_write(5, addr & 3, data); break;
	default: break;
	}
}

// ---- the PIAs. A register: 0 and 2 the ports (or their directions), 1 and 3 the controls
uint8_t cgc_s11b::pia_read(int n, int reg)
{
	const int which = reg >> 1;
	side &s = m_pia[n].s[which];
	if (reg & 1) return uint8_t(s.ctl | (s.irq1 ? 0x80 : 0) | (s.irq2 && !(s.ctl & 0x20) ? 0x40 : 0));
	if (!(s.ctl & 0x04)) return s.ddr;
	s.in = pia_in(n, which);
	const uint8_t v = uint8_t((s.out & s.ddr) | (s.in & ~s.ddr));
	s.irq1 = s.irq2 = false;
	pia_irq();
	if (which == 0 && (s.ctl & 0x30) == 0x20) { // port A's read strobe, on CA2
		if (s.c2) pia_out(n, CA2, 0);
		s.c2 = false;
		if (s.ctl & 0x08) { pia_out(n, CA2, 1); s.c2 = true; }
	}
	return v;
}

void cgc_s11b::pia_write(int n, int reg, uint8_t data)
{
	const int which = reg >> 1;
	side &s = m_pia[n].s[which];
	const port data_port = which ? PB : PA, c2_port = which ? CB2 : CA2;
	if (reg & 1) {
		data &= 0x3f;
		if (data & 0x20) { // C2 is an output: its level
			const bool level = (data & 0x08) != 0;
			if (s.c2 != level) pia_out(n, c2_port, level);
			s.c2 = level;
		}
		s.ctl = data;
		pia_irq();
	} else if (!(s.ctl & 0x04)) {
		if (s.ddr != data) { s.ddr = data; if (data) pia_out(n, data_port, s.out & data); }
	} else {
		s.out = data;
		if (s.ddr) pia_out(n, data_port, s.out & s.ddr);
		if (which == 1 && (s.ctl & 0x30) == 0x20) { // port B's write strobe, on CB2
			if (s.c2) pia_out(n, CB2, 0);
			s.c2 = false;
			if (s.ctl & 0x08) { pia_out(n, CB2, 1); s.c2 = true; }
		}
	}
}

void cgc_s11b::pia_c1(int n, int which, bool level)
{
	side &s = m_pia[n].s[which];
	if (s.c1 == level) return;
	s.c1 = level;
	if (level != ((s.ctl & 0x02) != 0)) return; // not the edge it looks for
	s.irq1 = true;
	pia_irq();
}

void cgc_s11b::pia_irq()
{
	bool on = false;
	for (const auto &p : m_pia) on = on || p.s[0].irq() || p.s[1].irq();
	if (on == m_pia_irq) return;
	m_pia_irq = on;
	irq_line(on);
}

uint8_t cgc_s11b::pia_in(int n, int which)
{
	if (n == 2 && which == 0) return m_w7 ? 0x80 : 0x00;
	if (n == 4 && which == 0) { // the rows of the column that is strobed
		for (int c = 0; c < 8; c++) if ((m_sw_col >> c) & 1) return m_sw[c];
		return m_sw[0];
	}
	if (n == 5) return which ? m_music.answer() : 0;
	return which ? 0x00 : 0xff;
}

void cgc_s11b::pia_out(int n, port p, uint8_t data)
{
	switch (n * 4 + p) {
	// 0x2100: the CPU board's sound, solenoids 9-16, the flippers and the special solenoids
	case 0 * 4 + PB: if (data != m_sol2) { m_sol2 = data; update_solenoids(); } break;
	case 0 * 4 + CA2: if (!data && on_sound) on_sound(0, m_pia[0].s[0].out); break;
	case 0 * 4 + CB2:
		m_game_on = !data;
		update_solenoids();
		break;
	// 0x2400: the lamp matrix, its rows low to light
	case 1 * 4 + PA: case 1 * 4 + PB:
		if (p == PA) m_lamp_row = uint8_t(~data); else m_lamp_col = data;
		for (int c = 0; c < 8; c++) if ((m_lamp_col >> c) & 1) m_lamp_acc[c] |= m_lamp_row;
		break;
	case 1 * 4 + CA2: special_solenoid(5, !data); break;
	case 1 * 4 + CB2: special_solenoid(4, !data); break;
	// 0x2800: the digit, the bottom row's low segments, the dots and commas
	case 2 * 4 + PA: digit(data & 0x0f); break;
	case 2 * 4 + PB: segments(1, 0x00ff, uint8_t(~data)); break;
	case 2 * 4 + CA2: segments(1, COMMA, data ? COMMA : 0); break;
	case 2 * 4 + CB2: segments(0, COMMA, data ? COMMA : 0); break;
	// 0x2c00: the top row
	case 3 * 4 + PA: segments(0, 0xff00, uint16_t(uint8_t(~data) << 8)); break;
	case 3 * 4 + PB: segments(0, 0x00ff, uint8_t(~data)); break;
	case 3 * 4 + CA2: special_solenoid(1, !data); break;
	case 3 * 4 + CB2: special_solenoid(2, !data); break;
	// 0x3000: the switch matrix
	case 4 * 4 + PB: m_sw_col = data; break;
	case 4 * 4 + CA2: special_solenoid(0, !data); break;
	case 4 * 4 + CB2: special_solenoid(3, !data); break;
	// 0x3400: the bottom row's high segments, and the sound bus with the auxiliary latch on it: what
	// its top three bits leave clear is the latch's, low to light
	case 5 * 4 + PA: segments(1, 0xff00, uint16_t(uint8_t(~data) << 8)); break;
	case 5 * 4 + PB: m_sound_b = data; m_music.command(data); break;
	case 5 * 4 + CB2:
		if (m_sound_b & 0xe0) m_music.strobe(data != 0);
		if (data) break;
		if (m_sound_b & 0xe0) { if (on_sound) on_sound(1, m_sound_b); }
		else set_solenoids((m_sols & ~(uint64_t(0x1f) << (AUXILIARY - 1))) | uint64_t(~m_sound_b & 0x1f) << (AUXILIARY - 1));
		break;
	default: break;
	}
}

// ---- the solenoids
void cgc_s11b::set_solenoids(uint64_t on)
{
	const uint64_t lit = m_sols | on;
	for (int i = 0; i < SOLENOIDS; i++) if ((lit >> i) & 1) m_sol_seen[i] = m_now + 1;
	m_sols = on;
}

// With the A/C select relay on, the drivers of 1-8 reach 25-32. The special solenoids' drivers are
// enabled with the flippers
void cgc_s11b::update_solenoids()
{
	uint64_t on = m_sols & ~uint64_t(0xffffffff);
	on |= uint64_t(m_sol2) << 8;
	if (m_game_on) on |= bit_of(GAME_ON) | uint64_t(m_special) << (SPECIAL - 1);
	on |= m_mux && (on & bit_of(m_mux)) ? uint64_t(m_sol1) << 24 : uint64_t(m_sol1);
	set_solenoids(on);
}

void cgc_s11b::special_solenoid(int index, bool low)
{
	const uint8_t bit = uint8_t(1u << index);
	if (low) m_special |= bit; else m_special &= uint8_t(~bit);
	update_solenoids();
}

// ---- the display
// Both rows' segments are lines of the board, and the digit that is selected lights them. The program
// blanks the lines, selects the next digit and sets them, about a thousand times a second: what counts
// is how long each was lit. A whole character, which some games light for the instructions before they
// blank it, or a comma still on as the digit changes is gone too soon to be seen. A pass over the
// sixteen digits (15 ms) is one text: two of them together would show the old text through the new
// one. A pass the program wrote into has part of each: one counts when the next is the same
void cgc_s11b::segments(int row, uint16_t mask, uint16_t data)
{
	const uint16_t now = uint16_t((m_seg[row] & ~mask) | (data & mask));
	if (now == m_seg[row]) return;
	segments_flush();
	m_seg[row] = now;
}

void cgc_s11b::segments_flush()
{
	const uint32_t ns = uint32_t(std::min<uint64_t>(m_now - m_seg_at, FRAME_NS));
	m_seg_at = m_now;
	if (!ns) return;
	for (int row = 0; row < 2; row++)
		for (unsigned v = m_seg[row], i = 0; v; v >>= 1, i++)
			if (v & 1) m_seg_ns[row * 16 + m_digit][i] += ns;
}

void cgc_s11b::digit(int no)
{
	if (no == m_digit) return;
	segments_flush();
	const bool whole = no < m_digit; // the first digit again
	m_digit = no;
	if (!whole) return;
	const bool first = m_now - m_pass_at > DARK_NS; // nothing to compare it with
	bool same = true;
	for (int c = 0; c < CHARS; c++) {
		uint16_t v = 0;
		for (int i = 0; i < 16; i++) if (m_seg_ns[c][i] >= SEGMENT_NS) v |= uint16_t(1u << i);
		v = uint16_t((v & 0x7f7f) | (v & COMMA) << 8 | (v & 0x8000) >> 8); // the dot is bit 15 here
		same = same && v == m_pass[c];
		m_pass[c] = v;
	}
	std::memset(m_seg_ns, 0, sizeof(m_seg_ns));
	m_pass_at = m_now;
	if (first) m_shown_at = m_now;
	if (first || (!same && m_now - m_shown_at < MOVING_NS)) return;
	std::memcpy(m_shown, m_pass, sizeof(m_shown));
	m_shown_at = m_now;
}
