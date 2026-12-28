// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Motorola 6808 (the 6800's instruction set) for a board a title carries
//
// Whirlwind: Total Chaos's kit has a second computer beside the Raspberry Pi: a board that runs the
// 1990 Williams game on an emulated System 11B CPU board (cgc_s11b.h). This is that board's CPU, on
// its own for the same reasons as FunHouse 2.0's (cgc_m6809.h): it runs only while the game has the
// board switched on, in step with the emulated time of the program that mirrors its display.
//
// The whole documented instruction set, with the cycle counts of the MC6802/6808 data sheet. IRQ is a
// level (set_irq holds the line), NMI an edge.

#pragma once

#include <cstdint>

class cgc_m6808
{
public:
	struct bus
	{
		virtual ~bus() = default;
		virtual uint8_t read(uint16_t addr) = 0;
		virtual void write(uint16_t addr, uint8_t data) = 0;
	};

	explicit cgc_m6808(bus &b) : m_bus(b) {}

	void reset();
	// one instruction, or the entry to an interrupt: the cycles it took; 0 while the CPU waits for an
	// interrupt (WAI) and none is due
	int step();
	void set_irq(bool on) { m_irq = on; }
	void nmi() { m_nmi = true; }

	uint16_t pc = 0, x = 0, s = 0;
	uint8_t a = 0, b = 0, cc = 0xc0;

private:
	uint8_t rd(uint16_t addr) { return m_bus.read(addr); }
	void wr(uint16_t addr, uint8_t v) { m_bus.write(addr, v); }
	uint16_t rd16(uint16_t addr) { const uint8_t hi = rd(addr); return uint16_t(hi << 8 | rd(uint16_t(addr + 1))); }
	void wr16(uint16_t addr, uint16_t v) { wr(addr, uint8_t(v >> 8)); wr(uint16_t(addr + 1), uint8_t(v)); }
	uint8_t imm8() { return rd(pc++); }
	uint16_t imm16() { const uint16_t v = rd16(pc); pc = uint16_t(pc + 2); return v; }
	// the stack pointer is at the next free byte
	void push8(uint8_t v) { wr(s--, v); }
	void push16(uint16_t v) { push8(uint8_t(v)); push8(uint8_t(v >> 8)); }
	uint8_t pull8() { return rd(++s); }
	uint16_t pull16() { const uint8_t hi = pull8(); return uint16_t(hi << 8 | pull8()); }
	void push_all();
	int interrupt(uint16_t vector);
	bool cond(uint8_t n) const;
	void nz8(uint8_t v);
	void nz16(uint16_t v);
	uint8_t add8(uint8_t p, uint8_t q, bool carry);
	uint8_t sub8(uint8_t p, uint8_t q, bool borrow);
	uint8_t rmw(uint8_t op, uint8_t v, bool &store);

	bus &m_bus;
	bool m_irq = false, m_nmi = false;
	bool m_wait = false; // WAI: the state is on the stack already
	bool m_hold = false; // the instruction after CLI or TAP runs before an interrupt is taken
};
