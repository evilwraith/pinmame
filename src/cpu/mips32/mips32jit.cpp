// license:BSD-3-Clause

// Translates runs of MIPS32 instructions to AArch64 code with asmjit. Each block does exactly what fast_run() in
// mips32.c does for the same instructions, one cycle each (two for MUL); what fast_run leaves to the careful path (a
// load or store outside the direct memory, an instruction that can trap) a block leaves too, by stopping before it.
#include "mips32jit.h"
#include <cstddef>

#if defined(__aarch64__) || defined(_M_ARM64)
#include <asmjit/a64.h>
#include <cstdlib>
#include <new>
#include <vector>

using namespace asmjit;

namespace {

struct MJit {
	JitRuntime rt;
	std::vector<mips32_jblk *> blocks;
};

typedef a64::Assembler Asm;
// x0 the register set, x1 the state; w2 rs, w3 rt, w4 the result, w5 to w9 scratch; w10 a branch's condition and
// w11 a register jump's target, which live across the delay slot. A block calls nothing and keeps no frame.
const a64::Gp R = a64::x0, S = a64::x1, RS_ = a64::w2, RT_ = a64::w3, V = a64::w4, VX = a64::x4, T5 = a64::w5, T6 = a64::w6, T6X = a64::x6,
              T7 = a64::w7, T8X = a64::x8, T9 = a64::w9, CND = a64::w10, TGT = a64::w11, TGTX = a64::x11, WZR = a64::wzr;

#define MAX_INS 48

inline unsigned rs(uint32_t op) { return (op >> 21) & 31; }
inline unsigned rt(uint32_t op) { return (op >> 16) & 31; }
inline unsigned rd(uint32_t op) { return (op >> 11) & 31; }
inline unsigned sa(uint32_t op) { return (op >> 6) & 31; }
inline unsigned funct(uint32_t op) { return op & 63; }
inline uint32_t simm(uint32_t op) { return (uint32_t)(int32_t)(int16_t)(op & 0xFFFF); }
inline uint32_t uimm(uint32_t op) { return op & 0xFFFFu; }

void movi32(Asm &a, const a64::Gp &w, uint32_t v)
{
	if (v <= 0xFFFFu) a.movz(w, v);
	else if (!(v & 0xFFFFu)) a.movz(w, v >> 16, 16);
	else if (~v <= 0xFFFFu) a.movn(w, ~v);
	else { a.movz(w, v & 0xFFFFu); a.movk(w, v >> 16, 16); }
}
void movi64(Asm &a, const a64::Gp &x, uint64_t v)
{
	bool first = true;
	for (unsigned s = 0; s < 64; s += 16) {
		uint64_t part = (v >> s) & 0xFFFF;
		if (!part) continue;
		if (first) a.movz(x, part, s); else a.movk(x, part, s);
		first = false;
	}
	if (first) a.movz(x, 0);
}
// w = register n ($zero reads as 0)
void ld(Asm &a, const a64::Gp &w, unsigned n)
{
	if (n) a.ldr(w, a64::ptr(R, (int)(n * 4)));
	else a.mov(w, WZR);
}
// register n = w ($zero stays 0)
void st(Asm &a, unsigned n, const a64::Gp &w)
{
	if (n) a.str(w, a64::ptr(R, (int)(n * 4)));
}
// d = s + v (32-bit); T9 when v does not fit an immediate
void addi(Asm &a, const a64::Gp &d, const a64::Gp &s, uint32_t v)
{
	if (v < 4096) a.add(d, s, v);
	else if (0u - v < 4096) a.sub(d, s, 0u - v);
	else { movi32(a, T9, v); a.add(d, s, T9); }
}
// d = s op m for a 16-bit m; T9 when m is no logical immediate
void logi(Asm &a, unsigned kind, const a64::Gp &d, const a64::Gp &s, uint32_t m)
{
	if (m && arm::Utils::is_logical_imm(m, 32)) {
		if (kind == 0) a.and_(d, s, m); else if (kind == 1) a.orr(d, s, m); else a.eor(d, s, m);
		return;
	}
	movi32(a, T9, m);
	if (kind == 0) a.and_(d, s, T9); else if (kind == 1) a.orr(d, s, T9); else a.eor(d, s, T9);
}

enum { K_NONE, K_PLAIN, K_MEM, K_BRANCH };

// what an instruction is to the translator; the registers it reads and writes besides, for a delay slot
struct Info { int kind; uint32_t reads, writes; unsigned cyc; };

Info classify(uint32_t op)
{
	Info i = { K_NONE, 0, 0, 1 };
	const uint32_t RSB = 1u << rs(op), RTB = 1u << rt(op), RDB = 1u << rd(op);
	switch (op >> 26) {
	case 0x00:
		if (!op) { i.kind = K_PLAIN; return i; }
		switch (funct(op)) {
		case 0x00: case 0x02: case 0x03: i.kind = K_PLAIN; i.reads = RTB; i.writes = RDB; return i;
		case 0x04: case 0x06: case 0x07: i.kind = K_PLAIN; i.reads = RSB | RTB; i.writes = RDB; return i;
		case 0x08: i.kind = K_BRANCH; i.reads = RSB; return i;
		case 0x09: i.kind = K_BRANCH; i.reads = RSB; i.writes = RDB; return i;
		case 0x0A: case 0x0B: i.kind = K_PLAIN; i.reads = RSB | RTB | RDB; i.writes = RDB; return i;
		case 0x0F: i.kind = K_PLAIN; return i;
		case 0x10: case 0x12: i.kind = K_PLAIN; i.writes = RDB; return i;
		case 0x11: case 0x13: i.kind = K_PLAIN; i.reads = RSB; return i;
		case 0x18: case 0x19: i.kind = K_PLAIN; i.reads = RSB | RTB; return i;
		case 0x21: case 0x23: case 0x24: case 0x25: case 0x26: case 0x27: case 0x2A: case 0x2B:
			i.kind = K_PLAIN; i.reads = RSB | RTB; i.writes = RDB; return i;
		}
		return i;
	case 0x01:
		if (rt(op) == 0x00 || rt(op) == 0x01) { i.kind = K_BRANCH; i.reads = RSB; return i; }
		if (rt(op) == 0x10 || rt(op) == 0x11) { i.kind = K_BRANCH; i.reads = RSB; i.writes = 1u << 31; return i; }
		return i;
	case 0x02: i.kind = K_BRANCH; return i;
	case 0x03: i.kind = K_BRANCH; i.writes = 1u << 31; return i;
	case 0x04: case 0x05: case 0x14: case 0x15: i.kind = K_BRANCH; i.reads = RSB | RTB; return i;
	case 0x06: case 0x07: case 0x16: case 0x17: i.kind = K_BRANCH; i.reads = RSB; return i;
	case 0x09: case 0x0A: case 0x0B: case 0x0C: case 0x0D: case 0x0E: i.kind = K_PLAIN; i.reads = RSB; i.writes = RTB; return i;
	case 0x0F: i.kind = K_PLAIN; i.writes = RTB; return i;
	case 0x1C:
		if (funct(op) == 0x02) { i.kind = K_PLAIN; i.reads = RSB | RTB; i.writes = RDB; i.cyc = 2; return i; }
		if (funct(op) == 0x20 || funct(op) == 0x21) { i.kind = K_PLAIN; i.reads = RSB; i.writes = RDB; return i; }
		return i;
	case 0x1F:
		if (funct(op) == 0x00 && sa(op) + rd(op) + 1 <= 32) { i.kind = K_PLAIN; i.reads = RSB; i.writes = RTB; return i; }
		if (funct(op) == 0x04 && rd(op) >= sa(op)) { i.kind = K_PLAIN; i.reads = RSB | RTB; i.writes = RTB; return i; }
		if (funct(op) == 0x20 && (sa(op) == 0x02 || sa(op) == 0x10 || sa(op) == 0x18)) { i.kind = K_PLAIN; i.reads = RTB; i.writes = RDB; return i; }
		return i;
	case 0x20: case 0x21: case 0x23: case 0x24: case 0x25: i.kind = K_MEM; i.reads = RSB; i.writes = RTB; return i;
	case 0x28: case 0x29: case 0x2B: i.kind = K_MEM; i.reads = RSB | RTB; return i;
	case 0x2F: case 0x33: i.kind = K_PLAIN; return i;
	}
	return i;
}

// an instruction that touches registers only
void plain(Asm &a, uint32_t op)
{
	if (!op) return;
	switch (op >> 26) {
	case 0x00:
		switch (funct(op)) {
		case 0x00: ld(a, RT_, rt(op)); a.lsl(V, RT_, sa(op)); st(a, rd(op), V); return;
		case 0x02: ld(a, RT_, rt(op)); if (op & (1u << 21)) a.ror(V, RT_, sa(op)); else a.lsr(V, RT_, sa(op)); st(a, rd(op), V); return;
		case 0x03: ld(a, RT_, rt(op)); a.asr(V, RT_, sa(op)); st(a, rd(op), V); return;
		case 0x04: ld(a, RS_, rs(op)); ld(a, RT_, rt(op)); a.lslv(V, RT_, RS_); st(a, rd(op), V); return;
		case 0x06: ld(a, RS_, rs(op)); ld(a, RT_, rt(op)); if (op & (1u << 6)) a.rorv(V, RT_, RS_); else a.lsrv(V, RT_, RS_); st(a, rd(op), V); return;
		case 0x07: ld(a, RS_, rs(op)); ld(a, RT_, rt(op)); a.asrv(V, RT_, RS_); st(a, rd(op), V); return;
		case 0x0A: case 0x0B:
			if (!rd(op)) return;
			ld(a, RS_, rs(op)); ld(a, RT_, rt(op)); ld(a, V, rd(op));
			a.cmp(RT_, 0);
			a.csel(V, RS_, V, funct(op) == 0x0A ? a64::CondCode::kEQ : a64::CondCode::kNE);
			st(a, rd(op), V);
			return;
		case 0x0F: return;
		case 0x10: a.ldr(V, a64::ptr(S, (int)offsetof(mips32_state, hi))); st(a, rd(op), V); return;
		case 0x11: ld(a, RS_, rs(op)); a.str(RS_, a64::ptr(S, (int)offsetof(mips32_state, hi))); return;
		case 0x12: a.ldr(V, a64::ptr(S, (int)offsetof(mips32_state, lo))); st(a, rd(op), V); return;
		case 0x13: ld(a, RS_, rs(op)); a.str(RS_, a64::ptr(S, (int)offsetof(mips32_state, lo))); return;
		case 0x18: case 0x19:
			ld(a, RS_, rs(op)); ld(a, RT_, rt(op));
			if (funct(op) == 0x18) a.smull(VX, RS_, RT_); else a.umull(VX, RS_, RT_);
			a.str(V, a64::ptr(S, (int)offsetof(mips32_state, lo)));
			a.lsr(VX, VX, 32);
			a.str(V, a64::ptr(S, (int)offsetof(mips32_state, hi)));
			return;
		}
		ld(a, RS_, rs(op)); ld(a, RT_, rt(op));
		switch (funct(op)) {
		case 0x21: a.add(V, RS_, RT_); break;
		case 0x23: a.sub(V, RS_, RT_); break;
		case 0x24: a.and_(V, RS_, RT_); break;
		case 0x25: a.orr(V, RS_, RT_); break;
		case 0x26: a.eor(V, RS_, RT_); break;
		case 0x27: a.orr(V, RS_, RT_); a.mvn(V, V); break;
		case 0x2A: a.cmp(RS_, RT_); a.cset(V, a64::CondCode::kLT); break;
		case 0x2B: a.cmp(RS_, RT_); a.cset(V, a64::CondCode::kLO); break;
		}
		st(a, rd(op), V);
		return;
	case 0x09: ld(a, RS_, rs(op)); addi(a, V, RS_, simm(op)); st(a, rt(op), V); return;
	case 0x0A: case 0x0B:
		ld(a, RS_, rs(op));
		movi32(a, T9, simm(op));
		a.cmp(RS_, T9);
		a.cset(V, (op >> 26) == 0x0A ? a64::CondCode::kLT : a64::CondCode::kLO);
		st(a, rt(op), V);
		return;
	case 0x0C: ld(a, RS_, rs(op)); logi(a, 0, V, RS_, uimm(op)); st(a, rt(op), V); return;
	case 0x0D: ld(a, RS_, rs(op)); logi(a, 1, V, RS_, uimm(op)); st(a, rt(op), V); return;
	case 0x0E: ld(a, RS_, rs(op)); logi(a, 2, V, RS_, uimm(op)); st(a, rt(op), V); return;
	case 0x0F: movi32(a, V, uimm(op) << 16); st(a, rt(op), V); return;
	case 0x1C:
		ld(a, RS_, rs(op));
		if (funct(op) == 0x02) { ld(a, RT_, rt(op)); a.mul(V, RS_, RT_); }
		else if (funct(op) == 0x20) a.clz(V, RS_);
		else { a.mvn(T5, RS_); a.clz(V, T5); }
		st(a, rd(op), V);
		return;
	case 0x1F:
		if (funct(op) == 0x00) { ld(a, RS_, rs(op)); a.ubfx(V, RS_, sa(op), rd(op) + 1); st(a, rt(op), V); return; }
		if (funct(op) == 0x04) {
			if (!rt(op)) return;
			ld(a, RS_, rs(op)); ld(a, RT_, rt(op));
			a.bfi(RT_, RS_, sa(op), rd(op) - sa(op) + 1);
			st(a, rt(op), RT_);
			return;
		}
		ld(a, RT_, rt(op));
		if (sa(op) == 0x02) a.rev16(V, RT_); else if (sa(op) == 0x10) a.sxtb(V, RT_); else a.sxth(V, RT_);
		st(a, rd(op), V);
		return;
	}
}

// A load or store in direct memory (kseg0 / kseg1 addresses in kernel mode: the RAM, and for loads the program flash),
// as fast_run makes it; anything else goes to `out` with nothing done.
void mem(Asm &a, uint32_t op, const mips32_jit_mem &m, const Label &out)
{
	const unsigned k = op >> 26;
	const bool store = k >= 0x28;
	const unsigned sz = (k == 0x23 || k == 0x2B) ? 4 : (k == 0x21 || k == 0x25 || k == 0x29) ? 2 : 1;
	Label ram = a.new_label(), done = a.new_label();
	ld(a, RS_, rs(op));
	addi(a, T5, RS_, simm(op));
	if (sz > 1) { a.tst(T5, sz - 1); a.b_ne(out); }
	a.lsr(T6, T5, 30);
	a.cmp(T6, 2);
	a.b_ne(out);
	a.and_(T6, T5, 0x1FFFFFFFu);
	movi32(a, T7, m.ram_size - sz + 1);
	a.cmp(T6, T7);
	if (store) {
		a.b_hs(out);
		ld(a, RT_, rt(op));
		a.ldr(T8X, a64::ptr(S, (int)offsetof(mips32_state, jram)));
		if (sz == 4) a.str(RT_, a64::ptr(T8X, T6X));
		else if (sz == 2) a.strh(RT_, a64::ptr(T8X, T6X));
		else a.strb(RT_, a64::ptr(T8X, T6X));
		return;
	}
	a.b_lo(ram);
	movi32(a, T7, m.flash_pa);
	a.sub(T6, T6, T7);
	movi32(a, T7, m.flash_size - sz + 1);
	a.cmp(T6, T7);
	a.b_hs(out);
	a.ldr(T8X, a64::ptr(S, (int)offsetof(mips32_state, jflash)));
	a.b(done);
	a.bind(ram);
	a.ldr(T8X, a64::ptr(S, (int)offsetof(mips32_state, jram)));
	a.bind(done);
	switch (k) {
	case 0x20: a.ldrsb(V, a64::ptr(T8X, T6X)); break;
	case 0x21: a.ldrsh(V, a64::ptr(T8X, T6X)); break;
	case 0x23: a.ldr(V, a64::ptr(T8X, T6X)); break;
	case 0x24: a.ldrb(V, a64::ptr(T8X, T6X)); break;
	default: a.ldrh(V, a64::ptr(T8X, T6X)); break;
	}
	st(a, rt(op), V);
}

// the code that leaves the block: x0 = cycles run << 32 | next pc
void leave(Asm &a, unsigned cyc, uint32_t pc)
{
	movi64(a, a64::x0, (uint64_t)cyc << 32 | pc);
	a.ret(a64::x30);
}

mips32_jblk *none(MJit *j)
{
	mips32_jblk *b = new (std::nothrow) mips32_jblk;
	if (!b) return NULL;
	b->fn = NULL;
	b->cyc = 0;
	j->blocks.push_back(b);
	return b;
}

}

extern "C" void *mips32_jit_new(void)
{
	return new (std::nothrow) MJit;
}

extern "C" void mips32_jit_free(void *jit)
{
	MJit *j = (MJit *)jit;
	if (!j) return;
	for (size_t k = 0; k < j->blocks.size(); k++) {
		if (j->blocks[k]->fn) j->rt.release(j->blocks[k]->fn);
		delete j->blocks[k];
	}
	delete j;
}

extern "C" const mips32_jblk *mips32_jit_build(void *jit, uint32_t pc, const uint8_t *code, uint32_t nwords, const mips32_jit_mem *m)
{
	MJit *j = (MJit *)jit;
	CodeHolder holder;
	holder.init(j->rt.environment());
	Asm a(&holder);
	unsigned cyc = 0, k = 0, n = 0;
	struct Out { Label l; unsigned cyc; uint32_t pc; };
	std::vector<Out> outs;
	bool open = true; // the code runs on into the block's end

	auto word = [&](unsigned i) { return (uint32_t)code[4 * i] | (uint32_t)code[4 * i + 1] << 8 | (uint32_t)code[4 * i + 2] << 16 | (uint32_t)code[4 * i + 3] << 24; };
	auto out_to = [&](unsigned c, uint32_t p) -> Label { Out o = { a.new_label(), c, p }; outs.push_back(o); return o.l; };

	for (; k < nwords && n < MAX_INS; k++) {
		const uint32_t op = word(k), at = pc + 4 * k;
		const Info i = classify(op);
		if (i.kind == K_NONE) break;
		if (i.kind == K_PLAIN) { plain(a, op); cyc += i.cyc; n++; continue; }
		if (i.kind == K_MEM) { mem(a, op, *m, out_to(cyc, at)); cyc++; n++; continue; }
		{
			// a branch or jump and its delay slot, both or neither
			const unsigned o = op >> 26;
			const bool likely = o >= 0x14 && o <= 0x17;
			const bool reg = o == 0 && (funct(op) == 0x08 || funct(op) == 0x09);
			const bool uncond = reg || o == 0x02 || o == 0x03;
			const unsigned link = (o == 0x03 || (o == 0x01 && rt(op) >= 0x10)) ? 31 : (o == 0 && funct(op) == 0x09) ? rd(op) : 0;
			uint32_t target = 0, dop;
			Info d;
			if (k + 1 >= nwords) break;
			dop = word(k + 1);
			d = classify(dop);
			if (d.kind != K_PLAIN && d.kind != K_MEM) break;
			// a delay slot that can leave the block does so with the branch undone: it must not meet the link register
			if (d.kind == K_MEM && link && ((d.reads | d.writes) >> link & 1)) break;
			// JALR's link register is written before its target is read back: rd = rs is left alone
			if (reg && link && link == rs(op)) break;
			if (o == 0x02 || o == 0x03) target = ((at + 4) & 0xF0000000u) | ((op & 0x03FFFFFFu) << 2);
			else if (!reg) target = at + 4 + (simm(op) << 2);
			// the condition, and a register target, before the delay slot runs
			if (reg) ld(a, TGT, rs(op));
			else if (!uncond) {
				ld(a, RS_, rs(op));
				if (o == 0x04 || o == 0x05 || o == 0x14 || o == 0x15) {
					ld(a, RT_, rt(op));
					a.cmp(RS_, RT_);
					a.cset(CND, (o == 0x04 || o == 0x14) ? a64::CondCode::kEQ : a64::CondCode::kNE);
				} else {
					a.cmp(RS_, 0);
					if (o == 0x06 || o == 0x16) a.cset(CND, a64::CondCode::kLE);
					else if (o == 0x07 || o == 0x17) a.cset(CND, a64::CondCode::kGT);
					else a.cset(CND, (rt(op) & 1) ? a64::CondCode::kGE : a64::CondCode::kLT);
				}
			}
			Label skip = a.new_label();
			if (likely) a.cbz(CND, skip);
			// the link register first when the slot may use it; after a slot that may leave, which does not
			if (link && d.kind == K_PLAIN) { movi32(a, V, at + 8); st(a, link, V); }
			if (d.kind == K_PLAIN) plain(a, dop);
			else mem(a, dop, *m, out_to(cyc, at));
			if (link && d.kind == K_MEM) { movi32(a, V, at + 8); st(a, link, V); }
			if (reg) {
				movi64(a, a64::x0, (uint64_t)(cyc + 1 + d.cyc) << 32);
				a.orr(a64::x0, a64::x0, TGTX);
			} else if (uncond)
				movi64(a, a64::x0, (uint64_t)(cyc + 1 + d.cyc) << 32 | target);
			else if (likely)
				movi64(a, a64::x0, (uint64_t)(cyc + 1 + d.cyc) << 32 | target);
			else {
				movi64(a, a64::x0, (uint64_t)(cyc + 1 + d.cyc) << 32 | target);
				movi64(a, a64::x2, (uint64_t)(cyc + 1 + d.cyc) << 32 | (at + 8));
				a.cmp(CND, 0);
				a.csel(a64::x0, a64::x0, a64::x2, a64::CondCode::kNE);
			}
			a.ret(a64::x30);
			if (likely) {
				// not taken: the delay slot is skipped
				a.bind(skip);
				leave(a, cyc + 1, at + 8);
			}
			cyc += 1 + d.cyc;
			n += 2;
			open = false;
			break;
		}
	}
	if (!n) return none(j);
	if (open) leave(a, cyc, pc + 4 * k);
	for (size_t q = 0; q < outs.size(); q++) {
		a.bind(outs[q].l);
		leave(a, outs[q].cyc, outs[q].pc);
	}
	void *fn = NULL;
	if (j->rt.add(&fn, &holder) != kErrorOk) return none(j);
	mips32_jblk *b = new (std::nothrow) mips32_jblk;
	if (!b) { j->rt.release(fn); return NULL; }
	b->fn = (mips32_jfn)fn;
	b->cyc = cyc;
	j->blocks.push_back(b);
	return b;
}

#else

extern "C" void *mips32_jit_new(void) { return NULL; }
extern "C" void mips32_jit_free(void *jit) { (void)jit; }
extern "C" const mips32_jblk *mips32_jit_build(void *jit, uint32_t pc, const uint8_t *code, uint32_t nwords, const mips32_jit_mem *m)
{
	(void)jit; (void)pc; (void)code; (void)nwords; (void)m;
	return NULL;
}

#endif
