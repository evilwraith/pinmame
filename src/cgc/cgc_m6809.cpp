// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Motorola 6809 for a board a title carries. See cgc_m6809.h

#include "cgc_m6809.h"

namespace {
enum : uint8_t { C = 0x01, V = 0x02, Z = 0x04, N = 0x08, I = 0x10, H = 0x20, F = 0x40, E = 0x80 };

// the cycles of the first-page instructions (MC6809E data sheet); an indexed one adds its mode's, a
// push or pull one a byte, RTI nine more for the whole state
const uint8_t CYCLES[256] = {
	6, 2, 2, 6, 6, 2, 6, 6, 6, 6, 6, 2, 6, 6, 3, 6, // 0x: direct
	0, 0, 2, 4, 2, 2, 5, 9, 2, 2, 3, 2, 3, 2, 8, 6, // 1x
	3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, // 2x: branches
	4, 4, 4, 4, 5, 5, 5, 5, 2, 5, 3, 6, 20, 11, 2, 19, // 3x
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, // 4x: A
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, // 5x: B
	6, 2, 2, 6, 6, 2, 6, 6, 6, 6, 6, 2, 6, 6, 3, 6, // 6x: indexed
	7, 2, 2, 7, 7, 2, 7, 7, 7, 7, 7, 2, 7, 7, 4, 7, // 7x: extended
	2, 2, 2, 4, 2, 2, 2, 2, 2, 2, 2, 2, 4, 7, 3, 2, // 8x: immediate
	4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 6, 7, 5, 5, // 9x: direct
	4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 6, 7, 5, 5, // ax: indexed
	5, 5, 5, 7, 5, 5, 5, 5, 5, 5, 5, 5, 7, 8, 6, 6, // bx: extended
	2, 2, 2, 4, 2, 2, 2, 2, 2, 2, 2, 2, 3, 2, 3, 2, // cx
	4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, // dx
	4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, // ex
	5, 5, 5, 7, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, // fx
};
} // anonymous namespace

void cgc_m6809::reset()
{
	a = b = dp = 0;
	x = y = u = s = 0;
	cc = I | F;
	m_irq = m_firq = m_nmi = m_nmi_armed = false;
	m_wait = RUNNING;
	pc = rd16(0xfffe);
}

void cgc_m6809::nz8(uint8_t v) { cc = uint8_t((cc & ~(N | Z)) | (v & 0x80 ? N : 0) | (v ? 0 : Z)); }
void cgc_m6809::nz16(uint16_t v) { cc = uint8_t((cc & ~(N | Z)) | (v & 0x8000 ? N : 0) | (v ? 0 : Z)); }

uint8_t cgc_m6809::add8(uint8_t p, uint8_t q, bool carry)
{
	const unsigned r = unsigned(p) + q + (carry ? 1 : 0);
	cc &= uint8_t(~(H | V | C));
	if ((p ^ q ^ r) & 0x10) cc |= H;
	if ((p ^ q ^ r ^ (r >> 1)) & 0x80) cc |= V;
	if (r & 0x100) cc |= C;
	nz8(uint8_t(r));
	return uint8_t(r);
}

uint8_t cgc_m6809::sub8(uint8_t p, uint8_t q, bool borrow)
{
	const unsigned r = unsigned(p) - q - (borrow ? 1 : 0);
	cc &= uint8_t(~(V | C));
	if ((p ^ q ^ r ^ (r >> 1)) & 0x80) cc |= V;
	if (r & 0x100) cc |= C;
	nz8(uint8_t(r));
	return uint8_t(r);
}

uint16_t cgc_m6809::add16(uint16_t p, uint16_t q)
{
	const unsigned r = unsigned(p) + q;
	cc &= uint8_t(~(V | C));
	if ((p ^ q ^ r ^ (r >> 1)) & 0x8000) cc |= V;
	if (r & 0x10000) cc |= C;
	nz16(uint16_t(r));
	return uint16_t(r);
}

uint16_t cgc_m6809::sub16(uint16_t p, uint16_t q)
{
	const unsigned r = unsigned(p) - q;
	cc &= uint8_t(~(V | C));
	if ((p ^ q ^ r ^ (r >> 1)) & 0x8000) cc |= V;
	if (r & 0x10000) cc |= C;
	nz16(uint16_t(r));
	return uint16_t(r);
}

// The operations of the 0x, 4x, 5x, 6x and 7x columns, by the instruction's low four bits
uint8_t cgc_m6809::rmw(uint8_t op, uint8_t v, bool &store)
{
	store = true;
	switch (op) {
	case 0x0: return sub8(0, v, false); // NEG
	case 0x3: v = uint8_t(~v); cc &= uint8_t(~V); nz8(v); cc |= C; return v; // COM
	case 0x4: cc = uint8_t((cc & ~C) | (v & 1 ? C : 0)); v >>= 1; nz8(v); return v; // LSR
	case 0x6: { // ROR
		const uint8_t r = uint8_t((cc & C ? 0x80 : 0) | (v >> 1));
		cc = uint8_t((cc & ~C) | (v & 1 ? C : 0));
		nz8(r);
		return r;
	}
	case 0x7: cc = uint8_t((cc & ~C) | (v & 1 ? C : 0)); v = uint8_t((v & 0x80) | (v >> 1)); nz8(v); return v; // ASR
	case 0x8: case 0x9: { // ASL, ROL
		const unsigned r = (unsigned(v) << 1) | (op == 0x9 && (cc & C) ? 1 : 0);
		cc &= uint8_t(~(V | C));
		if ((r ^ (r >> 1)) & 0x80) cc |= V;
		if (r & 0x100) cc |= C;
		nz8(uint8_t(r));
		return uint8_t(r);
	}
	case 0xa: --v; cc &= uint8_t(~V); if (v == 0x7f) cc |= V; nz8(v); return v; // DEC
	case 0xc: ++v; cc &= uint8_t(~V); if (v == 0x80) cc |= V; nz8(v); return v; // INC
	case 0xd: cc &= uint8_t(~V); nz8(v); store = false; return v; // TST
	case 0xf: cc = uint8_t((cc & ~(N | V | C)) | Z); return 0; // CLR
	default: store = false; return v; // not an instruction
	}
}

bool cgc_m6809::cond(uint8_t n) const
{
	const bool c = cc & C, v = cc & V, z = cc & Z, neg = cc & N;
	switch (n) {
	case 0x0: return true;
	case 0x1: return false;
	case 0x2: return !(c || z);   // HI
	case 0x3: return c || z;      // LS
	case 0x4: return !c;          // CC
	case 0x5: return c;           // CS
	case 0x6: return !z;          // NE
	case 0x7: return z;           // EQ
	case 0x8: return !v;          // VC
	case 0x9: return v;           // VS
	case 0xa: return !neg;        // PL
	case 0xb: return neg;         // MI
	case 0xc: return neg == v;    // GE
	case 0xd: return neg != v;    // LT
	case 0xe: return !z && neg == v; // GT
	default:  return z || neg != v;  // LE
	}
}

uint16_t cgc_m6809::ea_indexed()
{
	const uint8_t pb = imm8();
	uint16_t &r = ((pb >> 5) & 3) == 0 ? x : ((pb >> 5) & 3) == 1 ? y : ((pb >> 5) & 3) == 2 ? u : s;
	if (!(pb & 0x80)) { // a five-bit offset
		m_extra += 1;
		return uint16_t(r + ((pb & 0x10) ? int(pb & 0x1f) - 0x20 : int(pb & 0x1f)));
	}
	uint16_t ea = 0;
	switch (pb & 0x0f) {
	case 0x0: ea = r; r = uint16_t(r + 1); m_extra += 2; break;
	case 0x1: ea = r; r = uint16_t(r + 2); m_extra += 3; break;
	case 0x2: r = uint16_t(r - 1); ea = r; m_extra += 2; break;
	case 0x3: r = uint16_t(r - 2); ea = r; m_extra += 3; break;
	case 0x4: ea = r; break;
	case 0x5: ea = uint16_t(r + int8_t(b)); m_extra += 1; break;
	case 0x6: ea = uint16_t(r + int8_t(a)); m_extra += 1; break;
	case 0x8: ea = uint16_t(r + int8_t(imm8())); m_extra += 1; break;
	case 0x9: ea = uint16_t(r + imm16()); m_extra += 4; break;
	case 0xb: ea = uint16_t(r + d()); m_extra += 4; break;
	case 0xc: { const int8_t o = int8_t(imm8()); ea = uint16_t(pc + o); m_extra += 1; break; }
	case 0xd: { const uint16_t o = imm16(); ea = uint16_t(pc + o); m_extra += 5; break; }
	case 0xf: ea = imm16(); m_extra += 2; break;
	default: break;
	}
	if (pb & 0x10) { ea = rd16(ea); m_extra += 3; }
	return ea;
}

uint16_t cgc_m6809::reg16(uint8_t code) const
{
	switch (code) {
	case 0x0: return d();
	case 0x1: return x;
	case 0x2: return y;
	case 0x3: return u;
	case 0x4: return s;
	case 0x5: return pc;
	case 0x8: return a;
	case 0x9: return b;
	case 0xa: return cc;
	case 0xb: return dp;
	default: return code & 0x8 ? 0xff : 0xffff;
	}
}

void cgc_m6809::set_reg(uint8_t code, uint16_t v)
{
	switch (code) {
	case 0x0: set_d(v); break;
	case 0x1: x = v; break;
	case 0x2: y = v; break;
	case 0x3: u = v; break;
	case 0x4: s = v; m_nmi_armed = true; break;
	case 0x5: pc = v; break;
	case 0x8: a = uint8_t(v); break;
	case 0x9: b = uint8_t(v); break;
	case 0xa: cc = uint8_t(v); break;
	case 0xb: dp = uint8_t(v); break;
	default: break;
	}
}

void cgc_m6809::push_all()
{
	push16(s, pc); push16(s, u); push16(s, y); push16(s, x);
	push8(s, dp); push8(s, b); push8(s, a); push8(s, cc);
}

void cgc_m6809::psh(uint16_t &sp, uint16_t other, uint8_t mask)
{
	if (mask & 0x80) { push16(sp, pc); m_extra += 2; }
	if (mask & 0x40) { push16(sp, other); m_extra += 2; }
	if (mask & 0x20) { push16(sp, y); m_extra += 2; }
	if (mask & 0x10) { push16(sp, x); m_extra += 2; }
	if (mask & 0x08) { push8(sp, dp); m_extra += 1; }
	if (mask & 0x04) { push8(sp, b); m_extra += 1; }
	if (mask & 0x02) { push8(sp, a); m_extra += 1; }
	if (mask & 0x01) { push8(sp, cc); m_extra += 1; }
}

void cgc_m6809::pul(uint16_t &sp, uint16_t &other, uint8_t mask)
{
	if (mask & 0x01) { cc = pull8(sp); m_extra += 1; }
	if (mask & 0x02) { a = pull8(sp); m_extra += 1; }
	if (mask & 0x04) { b = pull8(sp); m_extra += 1; }
	if (mask & 0x08) { dp = pull8(sp); m_extra += 1; }
	if (mask & 0x10) { x = pull16(sp); m_extra += 2; }
	if (mask & 0x20) { y = pull16(sp); m_extra += 2; }
	if (mask & 0x40) { other = pull16(sp); m_extra += 2; }
	if (mask & 0x80) { pc = pull16(sp); m_extra += 2; }
}

int cgc_m6809::step()
{
	// the interrupt inputs, by priority. After CWAI the state is on the stack already
	if (m_nmi && m_nmi_armed) {
		m_nmi = false;
		if (m_wait != CWAI) { cc |= E; push_all(); }
		m_wait = RUNNING;
		cc |= I | F;
		pc = rd16(0xfffc);
		return 19;
	}
	if (m_firq && !(cc & F)) {
		m_firq = false;
		if (m_wait != CWAI) { cc &= uint8_t(~E); push16(s, pc); push8(s, cc); }
		m_wait = RUNNING;
		cc |= I | F;
		pc = rd16(0xfff6);
		return 10;
	}
	if (m_irq && !(cc & I)) {
		m_irq = false;
		if (m_wait != CWAI) { cc |= E; push_all(); }
		m_wait = RUNNING;
		cc |= I;
		pc = rd16(0xfff8);
		return 19;
	}
	if (m_wait == SYNC) {
		if (!m_irq && !m_firq && !m_nmi) return 0;
		m_wait = RUNNING; // a masked one: the program goes on
	} else if (m_wait == CWAI)
		return 0;

	m_extra = 0;
	const uint8_t op = imm8();
	int cycles = CYCLES[op];
	switch (op >> 4) {
	case 0x0: case 0x6: case 0x7: { // memory: direct, indexed, extended
		const uint16_t ea = (op >> 4) == 0x0 ? ea_direct() : (op >> 4) == 0x6 ? ea_indexed() : imm16();
		const uint8_t n = op & 0x0f;
		bool store;
		if (n == 0x0e) pc = ea; // JMP
		else if (n == 0x0f) wr(ea, rmw(n, 0, store)); // CLR
		else if (n != 0x1 && n != 0x2 && n != 0x5 && n != 0xb) {
			const uint8_t v = rmw(n, rd(ea), store);
			if (store) wr(ea, v);
		}
		break;
	}
	case 0x1:
		switch (op) {
		case 0x10: return page2();
		case 0x11: return page3();
		case 0x13: m_wait = SYNC; break;
		case 0x16: { const uint16_t o = imm16(); pc = uint16_t(pc + o); break; } // LBRA
		case 0x17: { const uint16_t o = imm16(); push16(s, pc); pc = uint16_t(pc + o); break; } // LBSR
		case 0x19: { // DAA
			const uint8_t msn = a & 0xf0, lsn = a & 0x0f;
			unsigned cf = 0;
			if (lsn > 0x09 || (cc & H)) cf |= 0x06;
			if (msn > 0x80 && lsn > 0x09) cf |= 0x60;
			if (msn > 0x90 || (cc & C)) cf |= 0x60;
			const unsigned t = cf + a;
			cc &= uint8_t(~V);
			nz8(uint8_t(t));
			if (t & 0x100) cc |= C; // the carry of the addition before stays
			a = uint8_t(t);
			break;
		}
		case 0x1a: cc |= imm8(); break; // ORCC
		case 0x1c: cc &= imm8(); break; // ANDCC
		case 0x1d: a = (b & 0x80) ? 0xff : 0x00; nz16(d()); break; // SEX
		case 0x1e: { // EXG
			const uint8_t tb = imm8();
			const bool mixed = ((tb ^ (tb >> 4)) & 0x08) != 0;
			const uint16_t t1 = mixed ? 0xff : reg16(tb >> 4), t2 = mixed ? 0xff : reg16(tb & 0x0f);
			set_reg(tb >> 4, t2);
			set_reg(tb & 0x0f, t1);
			break;
		}
		case 0x1f: { // TFR
			const uint8_t tb = imm8();
			set_reg(tb & 0x0f, ((tb ^ (tb >> 4)) & 0x08) ? 0xff : reg16(tb >> 4));
			break;
		}
		default: break; // NOP and the undocumented
		}
		break;
	case 0x2: { // the short branches
		const int8_t o = int8_t(imm8());
		if (cond(op & 0x0f)) pc = uint16_t(pc + o);
		break;
	}
	case 0x3:
		switch (op) {
		case 0x30: x = ea_indexed(); cc = uint8_t((cc & ~Z) | (x ? 0 : Z)); break; // LEAX
		case 0x31: y = ea_indexed(); cc = uint8_t((cc & ~Z) | (y ? 0 : Z)); break; // LEAY
		case 0x32: s = ea_indexed(); m_nmi_armed = true; break; // LEAS
		case 0x33: u = ea_indexed(); break; // LEAU
		case 0x34: { const uint8_t m = imm8(); psh(s, u, m); break; }
		case 0x35: { const uint8_t m = imm8(); pul(s, u, m); break; }
		case 0x36: { const uint8_t m = imm8(); psh(u, s, m); break; }
		case 0x37: { const uint8_t m = imm8(); pul(u, s, m); break; }
		case 0x39: pc = pull16(s); break; // RTS
		case 0x3a: x = uint16_t(x + b); break; // ABX
		case 0x3b: // RTI
			cc = pull8(s);
			if (cc & E) { a = pull8(s); b = pull8(s); dp = pull8(s); x = pull16(s); y = pull16(s); u = pull16(s); cycles = 15; }
			pc = pull16(s);
			break;
		case 0x3c: cc &= imm8(); cc |= E; push_all(); m_wait = CWAI; break; // CWAI
		case 0x3d: { // MUL
			const uint16_t t = uint16_t(a * b);
			cc &= uint8_t(~(Z | C));
			if (!t) cc |= Z;
			if (t & 0x80) cc |= C;
			set_d(t);
			break;
		}
		case 0x3f: cc |= E; push_all(); cc |= I | F; pc = rd16(0xfffa); break; // SWI
		default: break;
		}
		break;
	case 0x4: case 0x5: { // A, B
		uint8_t &r = (op & 0x10) ? b : a;
		const uint8_t n = op & 0x0f;
		if (n != 0x1 && n != 0x2 && n != 0x5 && n != 0xb && n != 0xe) {
			bool store;
			const uint8_t v = rmw(n, r, store);
			if (store) r = v;
		}
		break;
	}
	default: { // 8x-fx: the accumulator and index columns, immediate / direct / indexed / extended
		const bool bcol = (op & 0x40) != 0;
		const int mode = (op >> 4) & 3;
		uint8_t &r = bcol ? b : a;
		auto ea = [&]() -> uint16_t { return mode == 1 ? ea_direct() : mode == 2 ? ea_indexed() : imm16(); };
		auto v8 = [&]() -> uint8_t { return mode == 0 ? imm8() : rd(ea()); };
		auto v16 = [&]() -> uint16_t { return mode == 0 ? imm16() : rd16(ea()); };
		switch (op & 0x0f) {
		case 0x0: { const uint8_t q = v8(); r = sub8(r, q, false); break; }               // SUB
		case 0x1: { const uint8_t q = v8(); sub8(r, q, false); break; }                   // CMP
		case 0x2: { const uint8_t q = v8(); r = sub8(r, q, (cc & C) != 0); break; }       // SBC
		case 0x3: { const uint16_t q = v16(); set_d(bcol ? add16(d(), q) : sub16(d(), q)); break; } // SUBD, ADDD
		case 0x4: { const uint8_t q = v8(); r &= q; nz8(r); cc &= uint8_t(~V); break; }   // AND
		case 0x5: { const uint8_t q = v8(); nz8(r & q); cc &= uint8_t(~V); break; }       // BIT
		case 0x6: r = v8(); nz8(r); cc &= uint8_t(~V); break;                             // LD
		case 0x7: if (mode) { const uint16_t e = ea(); nz8(r); cc &= uint8_t(~V); wr(e, r); } break; // ST
		case 0x8: { const uint8_t q = v8(); r ^= q; nz8(r); cc &= uint8_t(~V); break; }   // EOR
		case 0x9: { const uint8_t q = v8(); r = add8(r, q, (cc & C) != 0); break; }       // ADC
		case 0xa: { const uint8_t q = v8(); r |= q; nz8(r); cc &= uint8_t(~V); break; }   // OR
		case 0xb: { const uint8_t q = v8(); r = add8(r, q, false); break; }               // ADD
		case 0xc: { // CMPX, LDD
			const uint16_t q = v16();
			if (bcol) { set_d(q); nz16(q); cc &= uint8_t(~V); } else sub16(x, q);
			break;
		}
		case 0xd: // BSR / JSR, STD
			if (bcol) { if (mode) { const uint16_t e = ea(); nz16(d()); cc &= uint8_t(~V); wr16(e, d()); } }
			else if (mode == 0) { const int8_t o = int8_t(imm8()); push16(s, pc); pc = uint16_t(pc + o); }
			else { const uint16_t e = ea(); push16(s, pc); pc = e; }
			break;
		case 0xe: { const uint16_t q = v16(); (bcol ? u : x) = q; nz16(q); cc &= uint8_t(~V); break; } // LDX, LDU
		default: if (mode) { const uint16_t e = ea(); const uint16_t q = bcol ? u : x; nz16(q); cc &= uint8_t(~V); wr16(e, q); } break; // STX, STU
		}
		break;
	}
	}
	return cycles + m_extra;
}

// 10 xx: the long branches, SWI2, and D, Y and S in the index column
int cgc_m6809::page2()
{
	const uint8_t op = imm8();
	if (op >= 0x21 && op <= 0x2f) {
		const uint16_t o = imm16();
		if (!cond(op & 0x0f)) return 5;
		pc = uint16_t(pc + o);
		return 6;
	}
	if (op == 0x3f) { cc |= E; push_all(); pc = rd16(0xfff4); return 20; } // SWI2
	const int mode = (op >> 4) & 3;
	auto ea = [&]() -> uint16_t { return mode == 1 ? ea_direct() : mode == 2 ? ea_indexed() : imm16(); };
	auto v16 = [&]() -> uint16_t { return mode == 0 ? imm16() : rd16(ea()); };
	const int cmp = mode == 0 ? 5 : mode == 3 ? 8 : 7, ld = mode == 0 ? 4 : mode == 3 ? 7 : 6;
	switch (op & 0xcf) {
	case 0x83: { const uint16_t q = v16(); sub16(d(), q); return cmp + m_extra; }              // CMPD
	case 0x8c: { const uint16_t q = v16(); sub16(y, q); return cmp + m_extra; }                // CMPY
	case 0x8e: y = v16(); nz16(y); cc &= uint8_t(~V); return ld + m_extra;                     // LDY
	case 0x8f: if (!mode) return 2; { const uint16_t e = ea(); nz16(y); cc &= uint8_t(~V); wr16(e, y); } return ld + m_extra; // STY
	case 0xce: s = v16(); nz16(s); cc &= uint8_t(~V); m_nmi_armed = true; return ld + m_extra;  // LDS
	case 0xcf: if (!mode) return 2; { const uint16_t e = ea(); nz16(s); cc &= uint8_t(~V); wr16(e, s); } return ld + m_extra; // STS
	default: return 2;
	}
}

// 11 xx: SWI3, and U and S compared
int cgc_m6809::page3()
{
	const uint8_t op = imm8();
	if (op == 0x3f) { cc |= E; push_all(); pc = rd16(0xfff2); return 20; } // SWI3
	const int mode = (op >> 4) & 3;
	auto ea = [&]() -> uint16_t { return mode == 1 ? ea_direct() : mode == 2 ? ea_indexed() : imm16(); };
	auto v16 = [&]() -> uint16_t { return mode == 0 ? imm16() : rd16(ea()); };
	const int cmp = mode == 0 ? 5 : mode == 3 ? 8 : 7;
	switch (op & 0xcf) {
	case 0x83: { const uint16_t q = v16(); sub16(u, q); return cmp + m_extra; } // CMPU
	case 0x8c: { const uint16_t q = v16(); sub16(s, q); return cmp + m_extra; } // CMPS
	default: return 2;
	}
}
