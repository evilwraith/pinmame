// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Motorola 6808 for a board a title carries. See cgc_m6808.h

#include "cgc_m6808.h"

namespace {
enum : uint8_t { C = 0x01, V = 0x02, Z = 0x04, N = 0x08, I = 0x10, H = 0x20 };

// the cycles of the instructions (MC6802 data sheet); a code that is none takes two
const uint8_t CYCLES[256] = {
	2, 2, 2, 2, 2, 2, 2, 2, 4, 4, 2, 2, 2, 2, 2, 2, // 0x: inherent
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, // 1x
	4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, // 2x: branches
	4, 4, 4, 4, 4, 4, 4, 4, 2, 5, 2, 10, 2, 2, 9, 12, // 3x: the stack
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, // 4x: A
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, // 5x: B
	7, 2, 2, 7, 7, 2, 7, 7, 7, 7, 7, 2, 7, 7, 4, 7, // 6x: indexed
	6, 2, 2, 6, 6, 2, 6, 6, 6, 6, 6, 2, 6, 6, 3, 6, // 7x: extended
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 8, 3, 2, // 8x: immediate
	3, 3, 3, 2, 3, 3, 3, 4, 3, 3, 3, 3, 4, 2, 4, 5, // 9x: direct
	5, 5, 5, 2, 5, 5, 5, 6, 5, 5, 5, 5, 6, 8, 6, 7, // ax: indexed
	4, 4, 4, 2, 4, 4, 4, 5, 4, 4, 4, 4, 5, 9, 5, 6, // bx: extended
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 2, // cx
	3, 3, 3, 2, 3, 3, 3, 4, 3, 3, 3, 3, 2, 2, 4, 5, // dx
	5, 5, 5, 2, 5, 5, 5, 6, 5, 5, 5, 5, 2, 2, 6, 7, // ex
	4, 4, 4, 2, 4, 4, 4, 5, 4, 4, 4, 4, 2, 2, 5, 6, // fx
};
} // anonymous namespace

void cgc_m6808::reset()
{
	a = b = 0;
	x = s = 0;
	cc = 0xc0 | I;
	m_irq = m_nmi = m_wait = m_hold = false;
	pc = rd16(0xfffe);
}

void cgc_m6808::nz8(uint8_t v) { cc = uint8_t((cc & ~(N | Z)) | (v & 0x80 ? N : 0) | (v ? 0 : Z)); }
void cgc_m6808::nz16(uint16_t v) { cc = uint8_t((cc & ~(N | Z)) | (v & 0x8000 ? N : 0) | (v ? 0 : Z)); }

uint8_t cgc_m6808::add8(uint8_t p, uint8_t q, bool carry)
{
	const unsigned r = unsigned(p) + q + (carry ? 1 : 0);
	cc &= uint8_t(~(H | V | C));
	if ((p ^ q ^ r) & 0x10) cc |= H;
	if ((p ^ q ^ r ^ (r >> 1)) & 0x80) cc |= V;
	if (r & 0x100) cc |= C;
	nz8(uint8_t(r));
	return uint8_t(r);
}

uint8_t cgc_m6808::sub8(uint8_t p, uint8_t q, bool borrow)
{
	const unsigned r = unsigned(p) - q - (borrow ? 1 : 0);
	cc &= uint8_t(~(V | C));
	if ((p ^ q ^ r ^ (r >> 1)) & 0x80) cc |= V;
	if (r & 0x100) cc |= C;
	nz8(uint8_t(r));
	return uint8_t(r);
}

// The operations of the 4x, 5x, 6x and 7x columns, by the instruction's low four bits. Unlike the
// 6809's, a shift sets V (N xor C) and TST clears C
uint8_t cgc_m6808::rmw(uint8_t op, uint8_t v, bool &store)
{
	store = true;
	uint8_t r;
	bool out;
	switch (op) {
	case 0x0: return sub8(0, v, false); // NEG
	case 0x3: v = uint8_t(~v); cc &= uint8_t(~V); nz8(v); cc |= C; return v; // COM
	case 0x4: out = v & 1; r = uint8_t(v >> 1); break; // LSR
	case 0x6: out = v & 1; r = uint8_t((cc & C ? 0x80 : 0) | (v >> 1)); break; // ROR
	case 0x7: out = v & 1; r = uint8_t((v & 0x80) | (v >> 1)); break; // ASR
	case 0x8: out = (v & 0x80) != 0; r = uint8_t(v << 1); break; // ASL
	case 0x9: out = (v & 0x80) != 0; r = uint8_t((v << 1) | (cc & C ? 1 : 0)); break; // ROL
	case 0xa: --v; cc &= uint8_t(~V); if (v == 0x7f) cc |= V; nz8(v); return v; // DEC
	case 0xc: ++v; cc &= uint8_t(~V); if (v == 0x80) cc |= V; nz8(v); return v; // INC
	case 0xd: cc &= uint8_t(~(V | C)); nz8(v); store = false; return v; // TST
	case 0xf: cc = uint8_t((cc & ~(N | V | C)) | Z); return 0; // CLR
	default: store = false; return v; // not an instruction
	}
	cc &= uint8_t(~(V | C));
	nz8(r);
	if (out) cc |= C;
	if (((cc & N) != 0) != out) cc |= V;
	return r;
}

bool cgc_m6808::cond(uint8_t n) const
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

void cgc_m6808::push_all() { push16(pc); push16(x); push8(a); push8(b); push8(cc); }

// After WAI the state is on the stack already, and the entry takes only the vector's cycles
int cgc_m6808::interrupt(uint16_t vector)
{
	const bool waited = m_wait;
	if (!waited) push_all();
	m_wait = false;
	cc |= I;
	pc = rd16(vector);
	return waited ? 4 : 12;
}

int cgc_m6808::step()
{
	if (m_hold) m_hold = false;
	else if (m_nmi) { m_nmi = false; return interrupt(0xfffc); }
	else if (m_irq && !(cc & I)) return interrupt(0xfff8);
	if (m_wait) return 0;

	const uint8_t op = imm8();
	const int cycles = CYCLES[op];
	switch (op >> 4) {
	case 0x0:
		switch (op) {
		case 0x06: cc = uint8_t(a | 0xc0); m_hold = true; break; // TAP
		case 0x07: a = uint8_t(cc | 0xc0); break; // TPA
		case 0x08: x++; cc = uint8_t((cc & ~Z) | (x ? 0 : Z)); break; // INX
		case 0x09: x--; cc = uint8_t((cc & ~Z) | (x ? 0 : Z)); break; // DEX
		case 0x0a: cc &= uint8_t(~V); break; // CLV
		case 0x0b: cc |= V; break; // SEV
		case 0x0c: cc &= uint8_t(~C); break; // CLC
		case 0x0d: cc |= C; break; // SEC
		case 0x0e: if (cc & I) m_hold = true; cc &= uint8_t(~I); break; // CLI
		case 0x0f: cc |= I; break; // SEI
		default: break; // NOP
		}
		break;
	case 0x1:
		switch (op) {
		case 0x10: a = sub8(a, b, false); break; // SBA
		case 0x11: sub8(a, b, false); break; // CBA
		case 0x16: b = a; nz8(b); cc &= uint8_t(~V); break; // TAB
		case 0x17: a = b; nz8(a); cc &= uint8_t(~V); break; // TBA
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
		case 0x1b: a = add8(a, b, false); break; // ABA
		default: break;
		}
		break;
	case 0x2: { // the branches
		const int8_t o = int8_t(imm8());
		if (cond(op & 0x0f)) pc = uint16_t(pc + o);
		break;
	}
	case 0x3:
		switch (op) {
		case 0x30: x = uint16_t(s + 1); break; // TSX
		case 0x31: s++; break; // INS
		case 0x32: a = pull8(); break; // PULA
		case 0x33: b = pull8(); break; // PULB
		case 0x34: s--; break; // DES
		case 0x35: s = uint16_t(x - 1); break; // TXS
		case 0x36: push8(a); break; // PSHA
		case 0x37: push8(b); break; // PSHB
		case 0x39: pc = pull16(); break; // RTS
		case 0x3b: cc = uint8_t(pull8() | 0xc0); b = pull8(); a = pull8(); x = pull16(); pc = pull16(); break; // RTI
		case 0x3e: push_all(); m_wait = true; break; // WAI
		case 0x3f: push_all(); cc |= I; pc = rd16(0xfffa); break; // SWI
		default: break;
		}
		break;
	case 0x4: case 0x5: { // A, B
		uint8_t &r = (op & 0x10) ? b : a;
		bool store;
		const uint8_t v = (op & 0x0f) == 0xe ? (store = false, r) : rmw(op & 0x0f, r, store);
		if (store) r = v;
		break;
	}
	case 0x6: case 0x7: { // memory: indexed, extended
		const uint16_t ea = (op >> 4) == 0x6 ? uint16_t(x + imm8()) : imm16();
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
	default: { // 8x-fx: the accumulator and index columns, immediate / direct / indexed / extended
		const bool bcol = (op & 0x40) != 0;
		const int mode = (op >> 4) & 3;
		uint8_t &r = bcol ? b : a;
		auto ea = [&]() -> uint16_t { return mode == 1 ? imm8() : mode == 2 ? uint16_t(x + imm8()) : imm16(); };
		auto v8 = [&]() -> uint8_t { return mode == 0 ? imm8() : rd(ea()); };
		auto v16 = [&]() -> uint16_t { return mode == 0 ? imm16() : rd16(ea()); };
		switch (op & 0x0f) {
		case 0x0: { const uint8_t q = v8(); r = sub8(r, q, false); break; }               // SUB
		case 0x1: { const uint8_t q = v8(); sub8(r, q, false); break; }                   // CMP
		case 0x2: { const uint8_t q = v8(); r = sub8(r, q, (cc & C) != 0); break; }       // SBC
		case 0x4: { const uint8_t q = v8(); r &= q; nz8(r); cc &= uint8_t(~V); break; }   // AND
		case 0x5: { const uint8_t q = v8(); nz8(r & q); cc &= uint8_t(~V); break; }       // BIT
		case 0x6: r = v8(); nz8(r); cc &= uint8_t(~V); break;                             // LDA
		case 0x7: if (mode) { const uint16_t e = ea(); nz8(r); cc &= uint8_t(~V); wr(e, r); } break; // STA
		case 0x8: { const uint8_t q = v8(); r ^= q; nz8(r); cc &= uint8_t(~V); break; }   // EOR
		case 0x9: { const uint8_t q = v8(); r = add8(r, q, (cc & C) != 0); break; }       // ADC
		case 0xa: { const uint8_t q = v8(); r |= q; nz8(r); cc &= uint8_t(~V); break; }   // ORA
		case 0xb: { const uint8_t q = v8(); r = add8(r, q, false); break; }               // ADD
		case 0xc: // CPX: Z from all of it, N and V from the high bytes alone, C as it was
			if (!bcol) {
				const uint16_t q = v16();
				const uint8_t c = cc & C;
				sub8(uint8_t(x >> 8), uint8_t(q >> 8), false);
				cc = uint8_t((cc & ~(Z | C)) | c | (x == q ? Z : 0));
			}
			break;
		case 0xd: // BSR, JSR
			if (bcol || mode == 1) break;
			if (mode == 0) { const int8_t o = int8_t(imm8()); push16(pc); pc = uint16_t(pc + o); }
			else { const uint16_t e = ea(); push16(pc); pc = e; }
			break;
		case 0xe: { const uint16_t q = v16(); (bcol ? x : s) = q; nz16(q); cc &= uint8_t(~V); break; } // LDS, LDX
		case 0xf: if (mode) { const uint16_t e = ea(); const uint16_t q = bcol ? x : s; nz16(q); cc &= uint8_t(~V); wr16(e, q); } break; // STS, STX
		default: break;
		}
		break;
	}
	}
	return cycles;
}
