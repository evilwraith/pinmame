// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Motorola 6809 for a board a title carries
//
// FunHouse 2.0's kit has a second computer beside the Raspberry Pi: a board that runs the 1990
// Williams game on an emulated WPC-89 (cgc_wpc89.h). This is that board's CPU, on its own: it is not
// one of PinMAME's machine CPUs (the machine has one, the ARM program's), so it can run only while
// the game has the board switched on, in step with the emulated time of the program that mirrors its
// display.
//
// The whole documented instruction set, with the cycle counts of the MC6809E. The interrupt inputs
// are held requests: set_irq / set_firq assert one, and taking it releases it (the board asserts
// again for the next).

#pragma once

#include <cstdint>

class cgc_m6809
{
public:
	struct bus
	{
		virtual ~bus() = default;
		virtual uint8_t read(uint16_t addr) = 0;
		virtual void write(uint16_t addr, uint8_t data) = 0;
	};

	explicit cgc_m6809(bus &b) : m_bus(b) {}

	void reset();
	// one instruction, or the entry to an interrupt: the cycles it took; 0 while the CPU waits for an
	// interrupt (SYNC, CWAI) and none is due
	int step();
	void set_irq(bool on) { m_irq = on; }
	void set_firq(bool on) { m_firq = on; }
	void nmi() { m_nmi = true; }
	bool irq() const { return m_irq; }
	bool firq() const { return m_firq; }

	uint16_t pc = 0, x = 0, y = 0, u = 0, s = 0;
	uint8_t a = 0, b = 0, dp = 0, cc = 0;

private:
	enum wait { RUNNING, SYNC, CWAI };

	uint8_t rd(uint16_t addr) { return m_bus.read(addr); }
	void wr(uint16_t addr, uint8_t v) { m_bus.write(addr, v); }
	uint16_t rd16(uint16_t addr) { const uint8_t hi = rd(addr); return uint16_t(hi << 8 | rd(uint16_t(addr + 1))); }
	void wr16(uint16_t addr, uint16_t v) { wr(addr, uint8_t(v >> 8)); wr(uint16_t(addr + 1), uint8_t(v)); }
	uint8_t imm8() { return rd(pc++); }
	uint16_t imm16() { const uint16_t v = rd16(pc); pc = uint16_t(pc + 2); return v; }
	uint16_t d() const { return uint16_t(a << 8 | b); }
	void set_d(uint16_t v) { a = uint8_t(v >> 8); b = uint8_t(v); }
	void push8(uint16_t &sp, uint8_t v) { wr(--sp, v); }
	void push16(uint16_t &sp, uint16_t v) { wr(--sp, uint8_t(v)); wr(--sp, uint8_t(v >> 8)); }
	uint8_t pull8(uint16_t &sp) { return rd(sp++); }
	uint16_t pull16(uint16_t &sp) { const uint8_t hi = rd(sp++); return uint16_t(hi << 8 | rd(sp++)); }
	void push_all();
	uint16_t ea_direct() { return uint16_t(dp << 8 | imm8()); }
	uint16_t ea_indexed();
	bool cond(uint8_t n) const;
	void nz8(uint8_t v);
	void nz16(uint16_t v);
	uint8_t add8(uint8_t p, uint8_t q, bool carry);
	uint8_t sub8(uint8_t p, uint8_t q, bool borrow);
	uint16_t add16(uint16_t p, uint16_t q);
	uint16_t sub16(uint16_t p, uint16_t q);
	uint8_t rmw(uint8_t op, uint8_t v, bool &store);
	uint16_t reg16(uint8_t code) const;
	void set_reg(uint8_t code, uint16_t v);
	void psh(uint16_t &sp, uint16_t other, uint8_t mask);
	void pul(uint16_t &sp, uint16_t &other, uint8_t mask);
	int page2();
	int page3();

	bus &m_bus;
	bool m_irq = false, m_firq = false, m_nmi = false, m_nmi_armed = false;
	wait m_wait = RUNNING;
	int m_extra = 0; // cycles the addressing mode adds
};
