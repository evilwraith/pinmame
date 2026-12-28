// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the System 11C music board. See cgc_s11cs.h

#include "cgc_s11cs.h"

#include <algorithm>
#include <cstring>

namespace {
constexpr uint64_t CYCLE_NS = 500;              // 2 MHz
constexpr uint64_t YM_HZ = 3579545;
constexpr uint64_t ym_ns(uint64_t clocks) { return clocks * 1000000000 / YM_HZ; }
// what the three ROMs have in common: the interrupt handlers and the way from one bank to another at
// the start, and the vectors, which are the same in U19 and U20
constexpr size_t COMMON_START = 0x00d8, COMMON_END = 0x7f58;
} // anonymous namespace

cgc_s11cs::cgc_s11cs() : m_cpu(*this) {}

bool cgc_s11cs::load(const uint8_t *u4, const uint8_t *u19, const uint8_t *u20)
{
	if (!u4) return false;
	const uint8_t *const roms[ROMS] = { u4, u19, u20 };
	const uint8_t *const vectors = u19 ? u19 : u20 ? u20 : u4;
	m_rom.assign(ROMS * ROM_SIZE, 0x00);
	for (int i = 0; i < ROMS; i++) {
		uint8_t *const bank = m_rom.data() + i * ROM_SIZE;
		if (roms[i]) { std::memcpy(bank, roms[i], ROM_SIZE); continue; }
		std::memcpy(bank, u4, COMMON_START);
		std::memcpy(bank + COMMON_END, vectors + COMMON_END, ROM_SIZE - COMMON_END);
	}
	return true;
}

void cgc_s11cs::power_on()
{
	if (m_rom.empty()) return;
	m_bank = 0;
	std::memset(m_ram, 0, sizeof(m_ram));
	for (auto &s : m_pia) s = side();
	m_pia[0].c1 = true;
	m_nmi = false;
	m_now = 0;
	m_command = m_answer = 0;
	ym_reset();
	m_cpu.reset();
}

void cgc_s11cs::run_to(uint64_t ns)
{
	if (m_rom.empty()) return;
	while (m_now < ns) {
		m_cpu.set_firq(m_pia[0].irq()); // the line is held until the handler has read the port
		const int cycles = m_cpu.step();
		if (cycles) m_now += uint64_t(cycles) * CYCLE_NS;
		else { // it waits for an interrupt: the next is a timer's, or the CPU board's, after ns
			m_now = ns;
			for (const auto &t : m_timer) if (t.at) m_now = std::min(m_now, t.at);
		}
		for (int i = 0; i < 2; i++) {
			if (!m_timer[i].at || m_timer[i].at > m_now) continue;
			m_timer[i].at += period(i);
			if (m_ym_irq_on & (1 << i)) { m_ym_status |= uint8_t(1 << i); ym_irq(); }
		}
	}
}

uint8_t cgc_s11cs::read(uint16_t addr)
{
	if (addr >= 0x8000) return m_rom[m_bank + addr - 0x8000];
	if (addr < 0x2000) return m_ram[addr];
	if (addr < 0x3000) return (addr & 1) ? uint8_t(m_ym_status | (m_now < m_ym_busy ? 0x80 : 0)) : 0;
	if (addr >= 0x4000 && addr < 0x5000) return pia_read(addr & 3);
	return 0;
}

void cgc_s11cs::write(uint16_t addr, uint8_t data)
{
	if (addr < 0x2000) m_ram[addr] = data;
	else if (addr < 0x3000) { if (addr & 1) ym_write(data); else m_ym_reg = data; }
	else if (addr >= 0x4000 && addr < 0x5000) pia_write(addr & 3, data);
	else if (addr >= 0x7800 && addr < 0x8000) m_bank = size_t(std::min(data & 3, ROMS - 1)) * ROM_SIZE; // 2 and 3 select a half of a 64 KB ROM
}

// ---- the PIA: port A the DAC, its C1 the YM2151's interrupt and C2 that chip's reset; port B the
// cable to the CPU board, C1 a command's strobe and C2 an answer's. A interrupts by FIRQ, B by NMI
uint8_t cgc_s11cs::pia_read(int reg)
{
	const int which = reg >> 1;
	side &s = m_pia[which];
	if (reg & 1) return uint8_t(s.ctl | (s.irq1 ? 0x80 : 0));
	if (!(s.ctl & 0x04)) return s.ddr;
	s.irq1 = false;
	pia_irq();
	if (which == 0 && (s.ctl & 0x30) == 0x20) { // port A's read strobe
		pia_c2(0, false);
		if (s.ctl & 0x08) pia_c2(0, true);
	}
	return uint8_t((s.out & s.ddr) | ((which ? m_command : 0x00) & ~s.ddr));
}

void cgc_s11cs::pia_write(int reg, uint8_t data)
{
	const int which = reg >> 1;
	side &s = m_pia[which];
	if (reg & 1) {
		s.ctl = data & 0x3f;
		if (s.ctl & 0x20) pia_c2(which, (s.ctl & 0x08) != 0);
		pia_irq();
		return;
	}
	if (!(s.ctl & 0x04)) s.ddr = data;
	else s.out = data;
	if (which == 0) return;
	if (s.ddr) m_answer = uint8_t(s.out & s.ddr);
	if ((s.ctl & 0x34) == 0x24) { // port B's write strobe
		pia_c2(1, false);
		if (s.ctl & 0x08) pia_c2(1, true);
	}
}

void cgc_s11cs::pia_c1(int which, bool level)
{
	side &s = m_pia[which];
	if (s.c1 == level) return;
	s.c1 = level;
	if (level != ((s.ctl & 0x02) != 0)) return; // not the edge it looks for
	s.irq1 = true;
	if (which == 1 && (s.ctl & 0x38) == 0x20) pia_c2(1, true); // the end of a handshake
	pia_irq();
}

void cgc_s11cs::pia_c2(int which, bool level)
{
	side &s = m_pia[which];
	if (s.c2 == level) return;
	s.c2 = level;
	if (which == 0) { if (!level) ym_reset(); }
	else if (on_strobe) on_strobe(level);
}

void cgc_s11cs::pia_irq()
{
	const bool nmi = m_pia[1].irq();
	if (nmi && !m_nmi) m_cpu.nmi();
	m_nmi = nmi;
}

// ---- the YM2151's timers: A counts 64 clocks at a time from its count to 1024, B 1024 from its
// own to 256
uint64_t cgc_s11cs::period(int which) const
{
	return which ? ym_ns(1024 * uint64_t(256 - m_ym_b)) : ym_ns(64 * uint64_t(1024 - m_ym_a));
}

void cgc_s11cs::ym_reset()
{
	m_ym_reg = m_ym_status = m_ym_irq_on = m_ym_b = 0;
	m_ym_a = 0;
	m_ym_busy = 0;
	m_timer[0] = m_timer[1] = timer();
	ym_irq();
}

void cgc_s11cs::ym_write(uint8_t data)
{
	m_ym_busy = m_now + ym_ns(64);
	switch (m_ym_reg) {
	case 0x10: m_ym_a = uint16_t((m_ym_a & 0x003) | data << 2); break;
	case 0x11: m_ym_a = uint16_t((m_ym_a & 0x3fc) | (data & 3)); break;
	case 0x12: m_ym_b = data; break;
	case 0x14:
		m_ym_irq_on = uint8_t((data >> 2) & 3);
		m_ym_status &= uint8_t(~((data >> 4) & 3));
		for (int i = 0; i < 2; i++) {
			if (!((data >> i) & 1)) m_timer[i].at = 0;
			else if (!m_timer[i].at) m_timer[i].at = m_now + period(i);
		}
		ym_irq();
		break;
	default: break;
	}
}

void cgc_s11cs::ym_irq() { pia_c1(0, m_ym_status == 0); }
