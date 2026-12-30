// license:BSD-3-Clause

// Translates runs of a cog's local instructions to x86-64 or AArch64 code with asmjit; each does exactly what run_local() does.
#include "p8x32ajit.h"
#include <cstddef>

#if defined(__x86_64__) || defined(_M_X64)
#define P8JIT_X86 1
#elif defined(__aarch64__) || defined(_M_ARM64)
#define P8JIT_A64 1
#endif

#if defined(P8JIT_X86) || defined(P8JIT_A64)
#ifdef P8JIT_X86
#include <asmjit/x86.h>
#else
#include <asmjit/a64.h>
#endif
#include <cstdlib>
#include <new>
#include <vector>

using namespace asmjit;

namespace {

struct P8Jit {
	JitRuntime rt;
	std::vector<p8x32a_jblk *> blocks;
	uint64_t tail, tail_ret; // block exit, and its return to run_local
	uint64_t ltail, ltail_ret; // the same for a lazy cog
	uint64_t edge; // loop_edge search step (called)
};

enum { OP_ROR = 0x08, OP_ROL, OP_SHR, OP_SHL, OP_RCR, OP_RCL, OP_SAR, OP_MOVS = 0x14, OP_MOVD, OP_MOVI, OP_JMP,
       OP_AND, OP_ANDN, OP_OR, OP_XOR, OP_MUXC, OP_MUXNC, OP_MUXZ, OP_MUXNZ, OP_ADD, OP_SUB, OP_MOV = 0x28,
       OP_CMPS = 0x30, OP_DJNZ = 0x39, OP_TJNZ, OP_TJZ };

inline unsigned op_of(uint32_t i) { return i >> 26; }
inline unsigned dst_of(uint32_t i) { return (i >> 9) & 511; }
inline unsigned src_of(uint32_t i) { return i & 511; }
inline bool fim(uint32_t i) { return (i >> 22) & 1; }
inline bool fwr(uint32_t i) { return (i >> 23) & 1; }
inline bool fwc(uint32_t i) { return (i >> 24) & 1; }
inline bool fwz(uint32_t i) { return (i >> 25) & 1; }
inline unsigned cond_of(uint32_t i) { return (i >> 18) & 15; }

bool op_ok(unsigned op)
{
	return (op >= OP_ROR && op <= OP_SAR) || (op >= OP_MOVS && op <= OP_SUB) || op == OP_MOV || op == OP_CMPS ||
	       (op >= OP_DJNZ && op <= OP_TJZ);
}

inline bool is_jump(unsigned op) { return op == OP_JMP || op >= OP_DJNZ; }

// a word run_local() runs as local; with outa also OUTA writes and hub reads without WC
bool supported(uint32_t i, int outa)
{
	unsigned op = op_of(i);
	if (outa && op <= 2) return fwr(i) && !fwc(i) && dst_of(i) < 0x1F0 && (fim(i) || src_of(i) < 0x1F0);
	// a hub op that may end a block (run_local's dec jh)
	if (op <= 2) return !fwc(i) && (fim(i) || src_of(i) <= 0x1F0) && (!fwr(i) || dst_of(i) < 0x1F0);
	if (!op_ok(op)) return false;
#ifdef P8JIT_A64
	// an unconditional read of INA: the block asks st.inafn (AArch64 emitter only)
	if (!fim(i) && src_of(i) == 0x1F2 && !outa && cond_of(i) == 15 && !is_jump(op) && !(fwr(i) && dst_of(i) >= 0x1F0)) return true;
#endif
	if (!fim(i) && src_of(i) >= 0x1F0 && (src_of(i) > 0x1F1 || is_jump(op))) return false;
	if (fwr(i) && dst_of(i) >= 0x1F0) {
		const bool plain = (op >= OP_ROR && op <= OP_SAR) || (op >= OP_MOVS && op <= OP_MOVI) || (op >= OP_AND && op <= OP_SUB) || op == OP_MOV;
#ifdef P8JIT_A64
		// a write to a counter or pin register: the block asks st.evfn and st.spwfn (AArch64 emitter only)
		if (!outa) return plain && dst_of(i) >= 0x1F4 && (fim(i) || src_of(i) < 0x1F0);
#endif
		return outa && dst_of(i) == 0x1F4 && plain;
	}
	return true;
}

// the link table's index is the address shifted left by 5
static_assert(sizeof(p8x32a_jlink) == 32, "p8x32a_jlink must be 32 bytes");

#ifdef P8JIT_X86
// registers: r10 st, r9 ram, r8d fl, ecx s, edx d, eax result, r11d carry, esi/edi scratch, ebx next word,
// r12d this word, r13d its D address, r14 block start time, r15d budget, ebp instructions run
const x86::Gp ST = x86::r10, RAM = x86::r9, FL = x86::r8d, NEXTW = x86::ebx, CURW = x86::r12d, DADR = x86::r13d,
              T2 = x86::r14, BUDGET = x86::r15d, TOTAL = x86::ebp;

// blocks and the tail share one frame so a block can continue in another
void make_frame(FuncDetail &func, FuncFrame &frame, const Environment &env)
{
	func.init(FuncSignature::build<uint32_t, p8x32a_jst *>(), env);
	frame.init(func);
	frame.add_dirty_regs(x86::rax, x86::rcx, x86::rdx, x86::rsi, x86::rdi, x86::r8, x86::r9, x86::r10, x86::r11,
	                     x86::rbx, x86::rbp, x86::r12, x86::r13, x86::r14, x86::r15);
}

x86::Mem cog(unsigned a) { return x86::dword_ptr(RAM, (int)(a * 4)); }
x86::Mem stf(size_t off) { return x86::dword_ptr(ST, (int)off); }
x86::Mem cogr(const x86::Gp &r) { return x86::dword_ptr(RAM, r.r64(), 2); }

void parity_to_r11(x86::Assembler &a)
{
	a.mov(x86::esi, x86::eax);
	a.shr(x86::esi, 16);
	a.xor_(x86::esi, x86::eax);
	a.mov(x86::edi, x86::esi);
	a.shr(x86::edi, 8);
	a.xor_(x86::esi, x86::edi);
	a.xor_(x86::r11d, x86::r11d);
	a.test(x86::sil, x86::sil);
	a.setnp(x86::r11b);
}

struct Emit {
	x86::Assembler &a;
	const FuncFrame &frame;
	const FuncDetail &func;
	unsigned base;
	uint64_t tail, tail_ret;
	bool outa;
	Label res; // resume entry
	uint64_t edge;
	bool writes; // writes cog RAM

	// end a run of cnt instructions and continue in the next block (pxc, or ecx when -1) if it fits, else go to slow
	void chain(unsigned cnt, int pxc, bool backward, const x86::Gp *word, Label slow)
	{
		a.add(TOTAL, cnt);
		a.lea(T2, x86::ptr(T2, (int)(4 * cnt)));
		a.sub(BUDGET, cnt);
		a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
		a.add(x86::word_ptr(x86::rdi, (int)offsetof(p8x32a_loop, nins)), cnt);
		if (pxc >= 0) a.mov(x86::ecx, pxc);
		if (backward) {
			Label fwd = a.new_label();
			if (pxc < 0) {
				a.cmp(x86::ecx, (base + cnt) & 511);
				a.jae(fwd);
			}
			a.mov(x86::rsi, edge);
			a.call(x86::rsi);
			a.test(x86::eax, x86::eax);
			a.jnz(slow);
			a.bind(fwd);
		}
		if (writes) {
			a.cmp(stf(offsetof(p8x32a_jst, inv)), 0);
			a.jne(slow);
		}
		if (pxc < 0) {
			a.cmp(x86::ecx, 511);
			a.je(slow);
		} else if (pxc == 511) {
			a.jmp(slow);
			return;
		}
		a.shl(x86::ecx, 5);
		a.add(x86::rcx, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, link)));
		a.mov(x86::eax, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, len)));
		a.cmp(x86::eax, BUDGET);
		a.ja(slow);
		if (word) a.mov(x86::eax, *word);
		else a.mov(x86::eax, stf(offsetof(p8x32a_jst, nix)));
		a.mov(x86::edx, x86::eax);
		a.xor_(x86::edx, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, word)));
		a.and_(x86::edx, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, mask)));
		a.jnz(slow);
		a.mov(stf(offsetof(p8x32a_jst, ix)), x86::eax);
		a.jmp(x86::qword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, body)));
	}
	// a run ending with a sequential fetch of next: continue in its block, else return to run_local
	void seq_exit(unsigned cnt, unsigned next, const x86::Gp &wreg)
	{
		Label slow = a.new_label();
		chain(cnt, (int)next, false, &wreg, slow);
		a.bind(slow);
		a.mov(stf(offsetof(p8x32a_jst, pc)), next);
		a.mov(stf(offsetof(p8x32a_jst, px)), next);
		a.mov(stf(offsetof(p8x32a_jst, nix)), wreg);
		a.mov(stf(offsetof(p8x32a_jst, jmp)), 0);
		a.mov(stf(offsetof(p8x32a_jst, jc)), 0);
		a.mov(x86::rsi, tail_ret);
		a.jmp(x86::rsi);
	}

	// after hub op k of the run, the next instruction starts at st.latch + 7
	void after_hub(unsigned k)
	{
		Label fit = a.new_label();
		a.mov(x86::rax, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, latch)));
		a.lea(x86::rsi, x86::ptr(x86::rax, 7));
		a.lea(T2, x86::ptr(x86::rax, (int)(7 - 4 * (k + 1))));
		a.mov(BUDGET, k + 1);
		a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, tl)));
		a.cmp(x86::rsi, x86::rdi);
		a.ja(fit);
		a.sub(x86::rdi, x86::rsi);
		a.shr(x86::rdi, 2);
		a.lea(BUDGET, x86::ptr(x86::rdi, (int)(k + 2)));
		a.bind(fit);
	}
	// hub op i at st.latch + 2 as event_run runs it; reads inline, writes through st.hubfn
	void hub_access(uint32_t i)
	{
		if (fwr(i)) {
			unsigned op = op_of(i), sz = op == 2 ? 4 : op == 1 ? 2 : 1, dst = dst_of(i);
			Label same = a.new_label(), first = a.new_label(), nochk = a.new_label();
			a.lea(x86::rsi, x86::ptr(x86::rax, 2));
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, pnow)));
			a.mov(x86::qword_ptr(x86::rdi), x86::rsi);
			a.and_(x86::ecx, 0x10000 - sz);
			// test builds: time-order check
			a.cmp(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, chkfn)), 0);
			a.je(nochk);
			a.mov(stf(offsetof(p8x32a_jst, ca)), x86::ecx);
			a.mov(stf(offsetof(p8x32a_jst, csz)), sz);
			a.mov(stf(offsetof(p8x32a_jst, fl)), FL);
			ccall(offsetof(p8x32a_jst, chkfn));
			a.mov(x86::ecx, stf(offsetof(p8x32a_jst, ca)));
			a.bind(nochk);
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, hub)));
			if (op == 0) a.movzx(x86::eax, x86::byte_ptr(x86::rdi, x86::rcx));
			else if (op == 1) a.movzx(x86::eax, x86::word_ptr(x86::rdi, x86::rcx));
			else a.mov(x86::eax, x86::dword_ptr(x86::rdi, x86::rcx));
			// write D
			a.cmp(cog(dst), x86::eax);
			a.je(same);
			a.mov(x86::esi, cog(dst));
			a.mov(cog(dst), x86::eax);
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
			a.mov(x86::byte_ptr(x86::rdi, (int)offsetof(p8x32a_loop, dirty)), 1); // DIRTY_IO
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, code)));
			a.bt(x86::dword_ptr(x86::rdi, (int)((dst >> 5) * 4)), dst & 31);
			a.jnc(same);
			a.cmp(stf(offsetof(p8x32a_jst, inv)), 0);
			a.je(first);
			a.mov(stf(offsetof(p8x32a_jst, inv)), -1);
			a.jmp(same);
			a.bind(first);
			a.mov(stf(offsetof(p8x32a_jst, inv_old)), x86::esi);
			a.mov(stf(offsetof(p8x32a_jst, inv)), dst + 1);
			a.bind(same);
			if (fwz(i)) {
				a.xor_(x86::esi, x86::esi);
				a.test(x86::eax, x86::eax);
				a.sete(x86::sil);
				a.and_(FL, ~1u);
				a.or_(FL, x86::esi);
			}
			return;
		}
		hub_call(i);
	}
	// hubfn for i, result flags in FL
	void hub_call(uint32_t i)
	{
		a.mov(stf(offsetof(p8x32a_jst, hs)), x86::ecx);
		a.mov(stf(offsetof(p8x32a_jst, hd)), x86::edx);
		a.mov(stf(offsetof(p8x32a_jst, hi)), i);
		a.mov(stf(offsetof(p8x32a_jst, fl)), FL);
		ccall(offsetof(p8x32a_jst, hubfn));
		a.mov(FL, x86::eax);
	}
	// call the C function at st + off with st as its argument; ST, RAM and FL preserved
	void ccall(size_t off)
	{
		// bytes pushed since the aligned point: return address, frame, ST
		uint32_t below = 8 + frame.push_pop_save_size() + frame.stack_adjustment() + 8;
		uint32_t room = func.call_conv().spill_zone_size() + (16 - below % 16) % 16;
		a.push(ST);
		if (room) a.sub(x86::rsp, room);
		a.mov(x86::gpq(func.arg(0).reg_id()), ST);
		a.call(x86::qword_ptr(ST, (int)off));
		if (room) a.add(x86::rsp, room);
		a.pop(ST);
		a.mov(RAM, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, ram)));
		a.mov(FL, stf(offsetof(p8x32a_jst, fl)));
	}
	// k instructions ran; exit state is in st
	void leave(unsigned k)
	{
		a.mov(x86::eax, k);
		a.mov(x86::rsi, tail);
		a.jmp(x86::rsi);
	}
	// stop before slot k: return to run_local if ret, else go through the tail
	void stop_before(unsigned k, const x86::Gp &word, bool ret = false)
	{
		if (!outa && !ret && k && (word == NEXTW || word == CURW)) {
			seq_exit(k, (base + k) & 511, word);
			return;
		}
		a.mov(stf(offsetof(p8x32a_jst, pc)), (base + k) & 511);
		a.mov(stf(offsetof(p8x32a_jst, px)), (base + k) & 511);
		a.mov(stf(offsetof(p8x32a_jst, nix)), word);
		a.mov(stf(offsetof(p8x32a_jst, jmp)), 0);
		a.mov(stf(offsetof(p8x32a_jst, jc)), 0);
		if (!ret) {
			leave(k);
			return;
		}
		// count a run without a jump, then return
		a.add(TOTAL, k);
		a.lea(T2, x86::ptr(T2, (int)(4 * k)));
		a.sub(BUDGET, k);
		a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
		a.add(x86::word_ptr(x86::rdi, (int)offsetof(p8x32a_loop, nins)), k);
		a.mov(x86::rsi, tail_ret);
		a.jmp(x86::rsi);
	}

	// slot k with word i (S/D read from CURW when dyn); next_dyn: fetch slot k+1 into NEXTW before this one writes
	void insn(unsigned k, uint32_t i, bool dyn, bool last, bool prefetch_next)
	{
		unsigned op = op_of(i), cond = cond_of(i), addr = base + k, pc = (addr + 1) & 511;
		bool imm = fim(i), jump = is_jump(op);
		Label skip = a.new_label(), before = a.new_label();

		if (dyn) {
			// this slot's word: ix for slot 0, else fetched by the previous slot
			if (k == 0) a.mov(CURW, stf(offsetof(p8x32a_jst, ix)));
			else a.mov(CURW, NEXTW);
			a.mov(x86::eax, CURW);
			a.and_(x86::eax, ~P8X32A_JDYN);
			a.cmp(x86::eax, i & ~P8X32A_JDYN);
			a.jne(before);
			if (!imm) {
				a.mov(x86::esi, CURW);
				a.and_(x86::esi, 511);
				a.cmp(x86::esi, 0x1F0);
				a.jae(before);
			}
			a.mov(DADR, CURW);
			a.shr(DADR, 9);
			a.and_(DADR, 511);
			if (fwr(i)) {
				a.cmp(DADR, 0x1F0);
				a.jae(before);
			}
		}
		if (prefetch_next) a.mov(NEXTW, cog(pc));
		if (!dyn && !imm && src_of(i) == 0x1F1) {
			// a CNT source keeps the loop from idling
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
			a.mov(x86::byte_ptr(x86::rdi, (int)offsetof(p8x32a_loop, dirty)), 1); // DIRTY_IO
		}
		if (cond == 0) goto end;
		if (cond != 15) {
			a.mov(x86::eax, cond);
			a.bt(x86::eax, FL);
			a.jnc(skip);
		}
		if (dyn) {
			if (imm) { a.mov(x86::ecx, CURW); a.and_(x86::ecx, 511); }
			else a.mov(x86::ecx, cogr(x86::esi));
			a.mov(x86::edx, cogr(DADR));
		} else {
			if (imm) a.mov(x86::ecx, src_of(i));
			else if (src_of(i) == 0x1F0) a.mov(x86::ecx, stf(offsetof(p8x32a_jst, par)));
			else if (src_of(i) == 0x1F1) {
				// CNT: this instruction's time
				a.lea(x86::rax, x86::ptr(T2, (int)(4 * k)));
				a.mov(x86::ecx, x86::eax);
			} else a.mov(x86::ecx, cog(src_of(i)));
			a.mov(x86::edx, cog(dst_of(i)));
		}
		if (op <= 2 && !outa && cond != 0) {
			// a hub op ending the block: find its slot
			Label sb = a.new_label(), got = a.new_label(), wait = a.new_label();
			a.lea(x86::rax, x86::ptr(T2, (int)(4 * k + 1)));
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, slot)));
			a.cmp(x86::rax, x86::rdi);
			a.jbe(sb);
			a.sub(x86::rax, x86::rdi);
			a.add(x86::rax, 15);
			a.and_(x86::rax, -16);
			a.add(x86::rax, x86::rdi);
			a.jmp(got);
			a.bind(sb);
			a.mov(x86::rax, x86::rdi);
			a.bind(got);
			// run it now if event_run would
			a.lea(x86::rsi, x86::ptr(x86::rax, 2));
			a.cmp(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, t)));
			a.ja(wait);
			a.shl(x86::rsi, 4);
			a.mov(x86::edi, stf(offsetof(p8x32a_jst, n)));
			a.or_(x86::rsi, x86::rdi);
			a.cmp(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, lim)));
			a.jae(wait);
			a.lea(x86::rsi, x86::ptr(x86::rax, 5));
			a.cmp(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, dis)));
			a.jae(wait);
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, pgen)));
			a.mov(x86::esi, x86::dword_ptr(x86::rdi));
			a.cmp(x86::esi, stf(offsetof(p8x32a_jst, gen)));
			a.jne(wait);
			a.mov(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, latch)), x86::rax);
			hub_access(i);
			after_hub(k);
			a.jmp(skip);
			a.bind(wait);
			// it waits: the block stops before it
			a.mov(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, hlatch)), x86::rax);
			a.mov(stf(offsetof(p8x32a_jst, hs)), x86::ecx);
			a.mov(stf(offsetof(p8x32a_jst, hd)), x86::edx);
			a.mov(stf(offsetof(p8x32a_jst, hiss)), 1);
			a.lea(x86::rax, x86::ptr(res));
			a.mov(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, hres)), x86::rax);
			a.mov(x86::esi, i);
			stop_before(k, x86::esi, true);
			a.bind(skip);
			goto end;
		}
		switch (op) {
		case 0: case 1: case 2: {
			// a lazy cog's hub read: its slot must come by st.tl
			Label late = a.new_label(), sb = a.new_label(), got = a.new_label(), on = a.new_label();
			a.lea(x86::rax, x86::ptr(T2, (int)(4 * k + 1)));
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, slot)));
			a.cmp(x86::rax, x86::rdi);
			a.jbe(sb);
			a.sub(x86::rax, x86::rdi);
			a.add(x86::rax, 15);
			a.and_(x86::rax, -16);
			a.add(x86::rax, x86::rdi);
			a.jmp(got);
			a.bind(sb);
			a.mov(x86::rax, x86::rdi);
			a.bind(got);
			a.lea(x86::rdi, x86::ptr(x86::rax, 2));
			a.cmp(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, tl)));
			a.jbe(on);
			a.bind(late);
			a.mov(x86::esi, i);
			stop_before(k, x86::esi);
			a.bind(on);
			// a journalled long: left to the interpreter
			a.mov(x86::esi, x86::ecx);
			a.and_(x86::esi, 0xFFFF);
			a.shr(x86::esi, 2);
			a.mov(x86::r11, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, jmap)));
			a.bt(x86::dword_ptr(x86::r11), x86::esi);
			a.jc(late);
			// the next instruction starts at latch + 7
			a.mov(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, latch)), x86::rax);
			a.lea(T2, x86::ptr(x86::rax, (int)(7 - 4 * (k + 1))));
			a.and_(x86::ecx, 0xFFFF);
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, hub)));
			if (op == 0) a.movzx(x86::eax, x86::byte_ptr(x86::rdi, x86::rcx));
			else if (op == 1) { a.and_(x86::ecx, 0xFFFE); a.movzx(x86::eax, x86::word_ptr(x86::rdi, x86::rcx)); }
			else { a.and_(x86::ecx, 0xFFFC); a.mov(x86::eax, x86::dword_ptr(x86::rdi, x86::rcx)); }
			break;
		}
		case OP_ROR: a.mov(x86::eax, x86::edx); a.ror(x86::eax, x86::cl); a.mov(x86::r11d, x86::edx); a.and_(x86::r11d, 1); break;
		case OP_ROL: a.mov(x86::eax, x86::edx); a.rol(x86::eax, x86::cl); a.mov(x86::r11d, x86::edx); a.shr(x86::r11d, 31); break;
		case OP_SHR: a.mov(x86::eax, x86::edx); a.shr(x86::eax, x86::cl); a.mov(x86::r11d, x86::edx); a.and_(x86::r11d, 1); break;
		case OP_SHL: a.mov(x86::eax, x86::edx); a.shl(x86::eax, x86::cl); a.mov(x86::r11d, x86::edx); a.shr(x86::r11d, 31); break;
		case OP_SAR: a.mov(x86::eax, x86::edx); a.sar(x86::eax, x86::cl); a.mov(x86::r11d, x86::edx); a.and_(x86::r11d, 1); break;
		case OP_RCR: case OP_RCL:
			a.mov(x86::esi, -1);
			if (op == OP_RCR) a.shr(x86::esi, x86::cl); else a.shl(x86::esi, x86::cl);
			a.not_(x86::esi);
			a.bt(FL, 1);
			a.sbb(x86::edi, x86::edi);
			a.and_(x86::esi, x86::edi);
			a.mov(x86::eax, x86::edx);
			if (op == OP_RCR) a.shr(x86::eax, x86::cl); else a.shl(x86::eax, x86::cl);
			a.or_(x86::eax, x86::esi);
			a.mov(x86::r11d, x86::edx);
			if (op == OP_RCR) a.and_(x86::r11d, 1); else a.shr(x86::r11d, 31);
			break;
		case OP_MOVS: case OP_MOVD: case OP_MOVI: case OP_JMP:
			a.mov(x86::eax, x86::ecx);
			if (op == OP_MOVS) { a.and_(x86::eax, 511); a.mov(x86::esi, x86::edx); a.and_(x86::esi, 0xFFFFFE00); }
			else if (op == OP_MOVD) { a.and_(x86::eax, 511); a.shl(x86::eax, 9); a.mov(x86::esi, x86::edx); a.and_(x86::esi, 0xFFFC01FF); }
			else if (op == OP_MOVI) { a.shl(x86::eax, 23); a.mov(x86::esi, x86::edx); a.and_(x86::esi, 0x007FFFFF); }
			else { a.mov(x86::eax, pc); a.mov(x86::esi, x86::edx); a.and_(x86::esi, 0xFFFFFE00); }
			a.or_(x86::eax, x86::esi);
			a.xor_(x86::r11d, x86::r11d);
			a.cmp(x86::edx, x86::ecx);
			a.setb(x86::r11b);
			break;
		case OP_AND: a.mov(x86::eax, x86::edx); a.and_(x86::eax, x86::ecx); break;
		case OP_ANDN: a.mov(x86::eax, x86::ecx); a.not_(x86::eax); a.and_(x86::eax, x86::edx); break;
		case OP_OR: a.mov(x86::eax, x86::edx); a.or_(x86::eax, x86::ecx); break;
		case OP_XOR: a.mov(x86::eax, x86::edx); a.xor_(x86::eax, x86::ecx); break;
		case OP_MUXC: case OP_MUXNC: case OP_MUXZ: case OP_MUXNZ:
			a.mov(x86::eax, x86::edx);
			a.or_(x86::eax, x86::ecx);
			a.mov(x86::esi, x86::ecx);
			a.not_(x86::esi);
			a.and_(x86::esi, x86::edx);
			a.bt(FL, (op == OP_MUXC || op == OP_MUXNC) ? 1 : 0);
			if (op == OP_MUXC || op == OP_MUXZ) a.cmovnc(x86::eax, x86::esi); else a.cmovc(x86::eax, x86::esi);
			break;
		case OP_ADD: a.xor_(x86::r11d, x86::r11d); a.mov(x86::eax, x86::edx); a.add(x86::eax, x86::ecx); a.setc(x86::r11b); break;
		case OP_SUB: a.xor_(x86::r11d, x86::r11d); a.mov(x86::eax, x86::edx); a.sub(x86::eax, x86::ecx); a.setc(x86::r11b); break;
		case OP_CMPS: a.xor_(x86::r11d, x86::r11d); a.mov(x86::eax, x86::edx); a.cmp(x86::edx, x86::ecx); a.setl(x86::r11b); a.sub(x86::eax, x86::ecx); break;
		case OP_MOV: a.mov(x86::eax, x86::ecx); a.mov(x86::r11d, x86::ecx); a.shr(x86::r11d, 31); break;
		case OP_DJNZ: a.xor_(x86::r11d, x86::r11d); a.test(x86::edx, x86::edx); a.sete(x86::r11b); a.lea(x86::eax, x86::ptr(x86::rdx, -1)); break;
		case OP_TJNZ: case OP_TJZ: a.xor_(x86::r11d, x86::r11d); a.mov(x86::eax, x86::edx); break;
		}
		if (op >= OP_AND && op <= OP_MUXNZ && fwc(i)) parity_to_r11(a);
		if (jump && !outa) {
			// the word at the target is fetched before the write; the rest of the exit state after it
			a.mov(x86::esi, x86::ecx);
			a.and_(x86::esi, 511);
			a.mov(x86::esi, cogr(x86::esi));
			a.mov(stf(offsetof(p8x32a_jst, nix)), x86::esi);
		} else if (jump) {
			// the word at the target is fetched before the write
			a.mov(stf(offsetof(p8x32a_jst, s)), x86::ecx);
			a.mov(stf(offsetof(p8x32a_jst, d)), x86::edx);
			a.mov(x86::esi, x86::ecx);
			a.and_(x86::esi, 511);
			a.mov(stf(offsetof(p8x32a_jst, px)), x86::esi);
			a.mov(x86::esi, cogr(x86::esi));
			a.mov(stf(offsetof(p8x32a_jst, nix)), x86::esi);
			a.xor_(x86::esi, x86::esi);
			if (op == OP_DJNZ) { a.cmp(x86::edx, 1); a.sete(x86::sil); }
			else if (op == OP_TJNZ) { a.test(x86::edx, x86::edx); a.sete(x86::sil); }
			else if (op == OP_TJZ) { a.test(x86::edx, x86::edx); a.setne(x86::sil); }
			a.mov(stf(offsetof(p8x32a_jst, jc)), x86::esi);
			a.mov(stf(offsetof(p8x32a_jst, jmp)), 1);
			a.mov(stf(offsetof(p8x32a_jst, pc)), pc);
			if (dyn) a.mov(stf(offsetof(p8x32a_jst, w)), CURW);
			else a.mov(stf(offsetof(p8x32a_jst, w)), i);
		}
		if (fwr(i)) {
			Label same = a.new_label(), first = a.new_label();
			x86::Mem m = dyn ? cogr(DADR) : cog(dst_of(i));
			a.cmp(m, x86::eax);
			a.je(same);
			a.mov(x86::esi, m);
			a.mov(m, x86::eax);
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
			a.mov(x86::byte_ptr(x86::rdi, (int)offsetof(p8x32a_loop, dirty)), 1); // DIRTY_IO
			// a fixed code slot changed: report it
			a.mov(x86::rdi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, code)));
			if (dyn) a.bt(x86::dword_ptr(x86::rdi), DADR);
			else a.bt(x86::dword_ptr(x86::rdi, (int)((dst_of(i) >> 5) * 4)), dst_of(i) & 31);
			a.jnc(same);
			a.cmp(stf(offsetof(p8x32a_jst, inv)), 0);
			a.je(first);
			a.mov(stf(offsetof(p8x32a_jst, inv)), -1);
			a.jmp(same);
			a.bind(first);
			a.mov(stf(offsetof(p8x32a_jst, inv_old)), x86::esi);
			if (dyn) { a.lea(x86::esi, x86::ptr(DADR.r64(), 1)); a.mov(stf(offsetof(p8x32a_jst, inv)), x86::esi); }
			else a.mov(stf(offsetof(p8x32a_jst, inv)), dst_of(i) + 1);
			a.bind(same);
		}
		if (fwz(i)) {
			a.xor_(x86::esi, x86::esi);
			a.test(x86::eax, x86::eax);
			a.sete(x86::sil);
			a.and_(FL, ~1u);
			a.or_(FL, x86::esi);
		}
		if (fwc(i)) {
			a.and_(FL, ~2u);
			a.mov(x86::esi, x86::r11d);
			a.add(x86::esi, x86::esi);
			a.or_(FL, x86::esi);
		}
		if (!dyn && fwr(i) && dst_of(i) == 0x1F4) {
			// a lazy cog's OUTA write: record time + 2 and value
			a.mov(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, ot)));
			a.mov(x86::edi, stf(offsetof(p8x32a_jst, on)));
			a.lea(x86::r11, x86::ptr(T2, (int)(4 * k + 2)));
			a.mov(x86::qword_ptr(x86::rsi, x86::rdi, 3), x86::r11);
			a.mov(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, ov)));
			a.mov(x86::dword_ptr(x86::rsi, x86::rdi, 2), x86::eax);
			a.inc(stf(offsetof(p8x32a_jst, on)));
		}
		if (jump && !outa) {
			Label slow = a.new_label(), go = a.new_label();
			unsigned pc = (base + k + 1) & 511;
			bool fixed = imm && !dyn;
			// a jump not taken: exit through the tail (the next instruction is cancelled)
			if (op != OP_JMP) {
				if (op == OP_DJNZ) a.cmp(x86::edx, 1);
				else a.test(x86::edx, x86::edx);
				if (op == OP_TJZ) a.je(go);
				else a.jne(go);
				a.mov(stf(offsetof(p8x32a_jst, s)), x86::ecx);
				a.mov(stf(offsetof(p8x32a_jst, d)), x86::edx);
				a.mov(x86::esi, x86::ecx);
				a.and_(x86::esi, 511);
				a.mov(stf(offsetof(p8x32a_jst, px)), x86::esi);
				a.mov(stf(offsetof(p8x32a_jst, jc)), 1);
				a.mov(stf(offsetof(p8x32a_jst, jmp)), 1);
				a.mov(stf(offsetof(p8x32a_jst, pc)), pc);
				if (dyn) a.mov(stf(offsetof(p8x32a_jst, w)), CURW);
				else a.mov(stf(offsetof(p8x32a_jst, w)), i);
				leave(k + 1);
				a.bind(go);
			}
			// s and d kept for the slow path
			a.mov(stf(offsetof(p8x32a_jst, s)), x86::ecx);
			a.mov(stf(offsetof(p8x32a_jst, d)), x86::edx);
			if (!fixed) a.and_(x86::ecx, 511);
			chain(k + 1, fixed ? (int)(src_of(i) & 511) : -1, !fixed || (src_of(i) & 511) < pc, NULL, slow);
			a.bind(slow);
			a.mov(x86::esi, stf(offsetof(p8x32a_jst, s)));
			a.and_(x86::esi, 511);
			a.mov(stf(offsetof(p8x32a_jst, px)), x86::esi);
			a.mov(stf(offsetof(p8x32a_jst, pc)), pc);
			if (dyn) a.mov(stf(offsetof(p8x32a_jst, w)), CURW);
			else a.mov(stf(offsetof(p8x32a_jst, w)), i);
			a.mov(stf(offsetof(p8x32a_jst, jmp)), 1);
			a.mov(stf(offsetof(p8x32a_jst, jc)), 0);
			a.mov(x86::rsi, tail_ret);
			a.jmp(x86::rsi);
		} else if (jump) leave(k + 1);
		a.bind(skip);
	end:
		if (last) stop_before(k + 1, NEXTW);
		if (dyn) {
			Label over = a.new_label();
			a.jmp(over);
			a.bind(before);
			if (k == 0) {
				// entry from another block's exit
				a.mov(stf(offsetof(p8x32a_jst, pc)), base);
				a.mov(stf(offsetof(p8x32a_jst, px)), base);
				a.mov(stf(offsetof(p8x32a_jst, nix)), CURW);
				a.mov(stf(offsetof(p8x32a_jst, jmp)), 0);
				a.mov(stf(offsetof(p8x32a_jst, jc)), 0);
				a.mov(x86::rsi, tail_ret);
				a.jmp(x86::rsi);
			} else
				stop_before(k, CURW);
			a.bind(over);
		}
	}
};

// After a block: count its eax instructions, step loop_edge on a backward jump, continue in the next block.
bool build_tail(P8Jit *j, bool lazy)
{
	CodeHolder code;
	code.init(j->rt.environment());
	x86::Assembler a(&code);
	FuncDetail func;
	FuncFrame frame;
	make_frame(func, frame, code.environment());
	frame.finalize();
	Label ret = a.new_label(), no_edge = a.new_label(), diff = a.new_label(), reset = a.new_label();
	const x86::Gp L = x86::rdi;

	a.add(TOTAL, x86::eax);
	a.lea(T2, x86::ptr(T2, x86::rax, 2));
	a.sub(BUDGET, x86::eax);
	if (lazy) {
		// stopped before its first slot
		a.test(x86::eax, x86::eax);
		a.jz(ret);
	}
	a.mov(L, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
	a.add(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), x86::ax);
	// a backward jump: loop_edge search
	a.cmp(stf(offsetof(p8x32a_jst, jmp)), 0);
	a.je(no_edge);
	a.cmp(stf(offsetof(p8x32a_jst, jc)), 0);
	a.jne(no_edge);
	a.mov(x86::ecx, stf(offsetof(p8x32a_jst, px)));
	a.cmp(x86::ecx, stf(offsetof(p8x32a_jst, pc)));
	a.jae(no_edge);
	a.movzx(x86::edx, x86::word_ptr(L, (int)offsetof(p8x32a_loop, head)));
	a.lea(x86::rax, x86::ptr(T2, -3));
	a.cmp(x86::ecx, x86::edx);
	a.jne(diff);
	a.cmp(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.jne(reset);
	a.cmp(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), P8X32A_PAT / 2);
	a.ja(reset);
	a.cmp(x86::rax, x86::qword_ptr(L, (int)offsetof(p8x32a_loop, head_t)));
	a.jbe(reset);
	a.mov(stf(offsetof(p8x32a_jst, edge)), 1);
	a.jmp(ret);
	a.bind(diff);
	a.cmp(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.jne(reset);
	a.cmp(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), P8X32A_PAT / 2);
	a.ja(reset);
	a.cmp(x86::edx, 0xFFFF);
	a.jne(no_edge);
	a.bind(reset);
	a.mov(x86::word_ptr(L, (int)offsetof(p8x32a_loop, head)), x86::cx);
	a.mov(x86::qword_ptr(L, (int)offsetof(p8x32a_loop, head_t)), x86::rax);
	a.mov(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.mov(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, hub)), 0);
	a.mov(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), 0);
	a.bind(no_edge);
	// continue unless code changed, the next instruction is cancelled or the next block does not fit
	a.cmp(stf(offsetof(p8x32a_jst, inv)), 0);
	a.jne(ret);
	a.cmp(stf(offsetof(p8x32a_jst, jc)), 0);
	a.jne(ret);
	if (lazy) {
		a.cmp(stf(offsetof(p8x32a_jst, on)), P8X32A_JOUT - P8X32A_JMAX);
		a.jae(ret);
	}
	a.mov(x86::ecx, stf(offsetof(p8x32a_jst, px)));
	a.cmp(x86::ecx, 511);
	a.je(ret);
	a.shl(x86::ecx, 5);
	a.add(x86::rcx, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, link)));
	a.mov(x86::eax, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, len)));
	a.cmp(x86::eax, BUDGET);
	a.ja(ret);
	a.mov(x86::edx, stf(offsetof(p8x32a_jst, nix)));
	a.mov(x86::eax, x86::edx);
	a.xor_(x86::edx, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, word)));
	a.and_(x86::edx, x86::dword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, mask)));
	a.jnz(ret);
	a.mov(stf(offsetof(p8x32a_jst, ix)), x86::eax);
	a.jmp(x86::qword_ptr(x86::rcx, (int)offsetof(p8x32a_jlink, body)));
	a.bind(ret);
	a.mov(stf(offsetof(p8x32a_jst, fl)), FL);
	a.mov(x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, t2)), T2);
	a.mov(stf(offsetof(p8x32a_jst, budget)), BUDGET);
	a.mov(x86::eax, TOTAL);
	a.emit_epilog(frame);
	void *fn = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return false;
	if (lazy) {
		j->ltail = (uint64_t)(uintptr_t)fn;
		j->ltail_ret = j->ltail + code.label_offset(ret);
	} else {
		j->tail = (uint64_t)(uintptr_t)fn;
		j->tail_ret = j->tail + code.label_offset(ret);
	}
	return true;
}

// loop_edge search step for a backward jump to ecx; eax = 1 (st.edge = 1) when run_local must call loop_edge
bool build_edge(P8Jit *j)
{
	CodeHolder code;
	code.init(j->rt.environment());
	x86::Assembler a(&code);
	Label ret = a.new_label(), diff = a.new_label(), reset = a.new_label(), edge = a.new_label();
	const x86::Gp L = x86::rdi;
	a.mov(L, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, loop)));
	a.movzx(x86::edx, x86::word_ptr(L, (int)offsetof(p8x32a_loop, head)));
	a.lea(x86::rax, x86::ptr(T2, -3));
	a.cmp(x86::ecx, x86::edx);
	a.jne(diff);
	a.cmp(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.jne(reset);
	a.cmp(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), P8X32A_PAT / 2);
	a.ja(reset);
	a.cmp(x86::rax, x86::qword_ptr(L, (int)offsetof(p8x32a_loop, head_t)));
	a.jbe(reset);
	a.jmp(edge);
	a.bind(diff);
	a.cmp(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.jne(reset);
	a.cmp(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), P8X32A_PAT / 2);
	a.ja(reset);
	a.cmp(x86::edx, 0xFFFF);
	a.jne(ret);
	a.bind(reset);
	a.mov(x86::word_ptr(L, (int)offsetof(p8x32a_loop, head)), x86::cx);
	a.mov(x86::qword_ptr(L, (int)offsetof(p8x32a_loop, head_t)), x86::rax);
	a.mov(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, dirty)), 0);
	a.mov(x86::byte_ptr(L, (int)offsetof(p8x32a_loop, hub)), 0);
	a.mov(x86::word_ptr(L, (int)offsetof(p8x32a_loop, nins)), 0);
	a.bind(ret);
	a.xor_(x86::eax, x86::eax);
	a.ret();
	a.bind(edge);
	a.mov(stf(offsetof(p8x32a_jst, edge)), 1);
	a.mov(x86::eax, 1);
	a.ret();
	void *fn = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return false;
	j->edge = (uint64_t)(uintptr_t)fn;
	return true;
}

// the run of len words b holds, at cog address a, as code: sets b's fn, body and len if it fits
void emit_block(P8Jit *j, p8x32a_jblk *b, unsigned a, unsigned len, int outa)
{
	unsigned k;
	CodeHolder code;
	code.init(j->rt.environment());
	x86::Assembler as(&code);
	FuncDetail func;
	FuncFrame frame;
	make_frame(func, frame, code.environment());
	FuncArgsAssignment args(&func);
	args.assign_all(ST);
	args.update_func_frame(frame);
	frame.finalize();
	Label body = as.new_label();
	as.emit_prolog(frame);
	as.emit_args_assignment(frame, args);
	as.mov(RAM, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, ram)));
	as.mov(FL, stf(offsetof(p8x32a_jst, fl)));
	as.mov(T2, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, t2)));
	as.mov(BUDGET, stf(offsetof(p8x32a_jst, budget)));
	as.xor_(TOTAL, TOTAL);
	as.bind(body);
	Label res = as.new_label();
	bool writes = false;
	for (k = 0; k < len; k++) writes = writes || fwr(b->words[k]) || (b->dyn >> k & 1);
	Emit e = { as, frame, func, a, outa ? j->ltail : j->tail, outa ? j->ltail_ret : j->tail_ret, outa != 0, res, j->edge, writes };
	for (k = 0; k < len; k++) {
		bool last = k + 1 == len, next_dyn = !last && (b->dyn >> (k + 1) & 1);
		if (outa) {
			// a lazy cog's block runs until st.tl
			Label go = as.new_label();
			as.lea(x86::rsi, x86::ptr(T2, (int)(4 * k)));
			as.cmp(x86::rsi, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, tl)));
			as.jbe(go);
			if (b->dyn >> k & 1) e.stop_before(k, NEXTW);
			else {
				as.mov(x86::esi, b->words[k]);
				e.stop_before(k, x86::esi);
			}
			as.bind(go);
		}
		e.insn(k, b->words[k], (b->dyn >> k & 1) != 0, last, last || next_dyn);
	}
	// a block ending with a hub op: resume entry that completes it (EV_HUB)
	k = len - 1;
	bool hub = !outa && !(b->dyn >> k & 1) && op_of(b->words[k]) <= 2 && cond_of(b->words[k]) != 0;
	if (hub) {
		as.bind(res);
		as.emit_prolog(frame);
		as.emit_args_assignment(frame, args);
		as.mov(RAM, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, ram)));
		as.mov(FL, stf(offsetof(p8x32a_jst, fl)));
		as.xor_(TOTAL, TOTAL);
		as.mov(NEXTW, stf(offsetof(p8x32a_jst, nix)));
		as.mov(x86::ecx, stf(offsetof(p8x32a_jst, hs)));
		as.mov(x86::edx, stf(offsetof(p8x32a_jst, hd)));
		as.mov(x86::rax, x86::qword_ptr(ST, (int)offsetof(p8x32a_jst, latch)));
		e.hub_access(b->words[k]);
		// counts as one instruction
		e.after_hub(0);
		e.seq_exit(1, (a + len) & 511, NEXTW);
	}
	uint32_t (*fn)(p8x32a_jst *) = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return;
	b->fn = fn;
	b->body = (const void *)((uintptr_t)fn + code.label_offset(body));
	b->len = len;
}
#else // P8JIT_A64
// AArch64: the same code, instruction for instruction, as the x86-64 emitter above. Its scratch registers keep the
// names of the x86-64 registers they stand for, so the two can be read side by side:
//   x19 st, x20 ram, w21 fl, w22 next word, w23 this word, w24 its D address, x25 block start time, w26 budget,
//   w27 instructions run (all callee-saved: a C call keeps them); w0 result (eax), w1 s (ecx), w2 d (edx),
//   w3/w4 scratch (esi/edi), w5 carry (r11d); w6/w7 for what x86-64 does on memory or with an immediate; x16 jumps
typedef a64::Assembler Asm;
const a64::Gp ST = a64::x19, RAM = a64::x20, FL = a64::w21, NEXTW = a64::w22, CURW = a64::w23, DADR = a64::w24, DADRX = a64::x24,
              T2 = a64::x25, BUDGET = a64::w26, TOTAL = a64::w27;
const a64::Gp EAX = a64::w0, RAX = a64::x0, ECX = a64::w1, RCX = a64::x1, EDX = a64::w2, ESI = a64::w3, RSI = a64::x3,
              EDI = a64::w4, RDI = a64::x4, R11D = a64::w5, R11 = a64::x5, TA = a64::w6, TAX = a64::x6, TB = a64::w7, TBX = a64::x7,
              IP0 = a64::x16, WZR = a64::wzr, LR = a64::x30;

// blocks and the tail share one frame so a block can continue in another
void make_frame(FuncDetail &func, FuncFrame &frame, const Environment &env)
{
	func.init(FuncSignature::build<uint32_t, p8x32a_jst *>(), env);
	frame.init(func);
	frame.add_dirty_regs(a64::x19, a64::x20, a64::x21, a64::x22, a64::x23, a64::x24, a64::x25, a64::x26, a64::x27, a64::x30);
}

a64::Mem cog(unsigned a) { return a64::ptr(RAM, (int)(a * 4)); }
a64::Mem stf(size_t off) { return a64::ptr(ST, (int)off); }
a64::Mem cogr(const a64::Gp &x) { return a64::ptr(RAM, x, a64::lsl(2)); } // x: a 64-bit register with a cog address
a64::Mem at(const a64::Gp &base, size_t off) { return a64::ptr(base, (int)off); }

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
// d = s & m (32-bit); TB when m is no logical immediate
void andi(Asm &a, const a64::Gp &d, const a64::Gp &s, uint32_t m)
{
	if (arm::Utils::is_logical_imm(m, 32)) a.and_(d, s, m);
	else { movi32(a, TB, m); a.and_(d, s, TB); }
}
// compare a 32-bit register with v; TB when v does not fit
void cmpi(Asm &a, const a64::Gp &w, uint32_t v)
{
	if (v < 4096) a.cmp(w, v);
	else { movi32(a, TB, v); a.cmp(w, TB); }
}
// d = s + v, both 64-bit or both 32-bit, v small
void addi(Asm &a, const a64::Gp &d, const a64::Gp &s, int v)
{
	if (v >= 0) a.add(d, s, v);
	else a.sub(d, s, -v);
}
// st.field = v
void sti(Asm &a, size_t off, uint32_t v)
{
	if (!v) { a.str(WZR, stf(off)); return; }
	movi32(a, TA, v);
	a.str(TA, stf(off));
}
// loop.dirty = 1 (DIRTY_IO); RDI = st.loop
void set_dirty(Asm &a)
{
	a.ldr(RDI, stf(offsetof(p8x32a_jst, loop)));
	a.movz(TA, 1);
	a.strb(TA, at(RDI, offsetof(p8x32a_loop, dirty)));
}
// loop.nins += cnt (16 bits); RDI = st.loop
void add_nins(Asm &a, unsigned cnt)
{
	a.ldr(RDI, stf(offsetof(p8x32a_jst, loop)));
	a.ldrh(TA, at(RDI, offsetof(p8x32a_loop, nins)));
	a.add(TA, TA, cnt);
	a.strh(TA, at(RDI, offsetof(p8x32a_loop, nins)));
}
void jump_to(Asm &a, uint64_t target)
{
	movi64(a, IP0, target);
	a.br(IP0);
}
// RAX = the hub slot at or after T2 + 4k + 1 (clobbers RDI)
void hub_slot(Asm &a, unsigned k)
{
	Label sb = a.new_label(), got = a.new_label();
	addi(a, RAX, T2, (int)(4 * k + 1));
	a.ldr(RDI, stf(offsetof(p8x32a_jst, slot)));
	a.cmp(RAX, RDI);
	a.b_ls(sb);
	a.sub(RAX, RAX, RDI);
	a.add(RAX, RAX, 15);
	a.and_(RAX, RAX, ~(uint64_t)15);
	a.add(RAX, RAX, RDI);
	a.b(got);
	a.bind(sb);
	a.mov(RAX, RDI);
	a.bind(got);
}
// the bit at index (a 32-bit register) of the bytes at RDI or R11: its byte shifted so the bit is bit 0 of TA
void bit_at(Asm &a, const a64::Gp &basex, const a64::Gp &index)
{
	a.lsr(TA, index, 3);
	a.ldrb(TA, a64::ptr(basex, TAX));
	a.and_(TB, index, 7);
	a.lsrv(TA, TA, TB);
}

void parity_to_r11(Asm &a)
{
	a.lsr(TA, EAX, 16);
	a.eor(ESI, EAX, TA);
	a.lsr(TA, ESI, 8);
	a.eor(ESI, ESI, TA);
	a.lsr(TA, ESI, 4);
	a.eor(ESI, ESI, TA);
	a.lsr(TA, ESI, 2);
	a.eor(ESI, ESI, TA);
	a.lsr(TA, ESI, 1);
	a.eor(ESI, ESI, TA);
	a.and_(R11D, ESI, 1);
}

struct Emit {
	Asm &a;
	unsigned base;
	uint64_t tail, tail_ret;
	bool outa;
	Label res; // resume entry
	uint64_t edge;
	bool writes; // writes cog RAM

	// end a run of cnt instructions and continue in the next block (pxc, or ecx when -1) if it fits, else go to slow
	void chain(unsigned cnt, int pxc, bool backward, const a64::Gp *word, Label slow)
	{
		a.add(TOTAL, TOTAL, cnt);
		a.add(T2, T2, 4 * cnt);
		a.sub(BUDGET, BUDGET, cnt);
		add_nins(a, cnt);
		if (pxc >= 0) movi32(a, ECX, (uint32_t)pxc);
		if (backward) {
			Label fwd = a.new_label();
			if (pxc < 0) {
				cmpi(a, ECX, (base + cnt) & 511);
				a.b_hs(fwd);
			}
			movi64(a, IP0, edge);
			a.blr(IP0);
			a.cbnz(EAX, slow);
			a.bind(fwd);
		}
		if (writes) {
			a.ldr(TA, stf(offsetof(p8x32a_jst, inv)));
			a.cbnz(TA, slow);
		}
		if (pxc < 0) {
			cmpi(a, ECX, 511);
			a.b_eq(slow);
		} else if (pxc == 511) {
			a.b(slow);
			return;
		}
		a.ldr(TAX, stf(offsetof(p8x32a_jst, link)));
		a.add(RCX, TAX, RCX, a64::lsl(5));
		a.ldr(EAX, at(RCX, offsetof(p8x32a_jlink, len)));
		a.cmp(EAX, BUDGET);
		a.b_hi(slow);
		if (word) a.mov(EAX, *word);
		else a.ldr(EAX, stf(offsetof(p8x32a_jst, nix)));
		a.ldr(TA, at(RCX, offsetof(p8x32a_jlink, word)));
		a.eor(EDX, EAX, TA);
		a.ldr(TA, at(RCX, offsetof(p8x32a_jlink, mask)));
		a.tst(EDX, TA);
		a.b_ne(slow);
		a.str(EAX, stf(offsetof(p8x32a_jst, ix)));
		a.ldr(IP0, at(RCX, offsetof(p8x32a_jlink, body)));
		a.br(IP0);
	}
	// a run ending with a sequential fetch of next: continue in its block, else return to run_local
	void seq_exit(unsigned cnt, unsigned next, const a64::Gp &wreg)
	{
		Label slow = a.new_label();
		chain(cnt, (int)next, false, &wreg, slow);
		a.bind(slow);
		sti(a, offsetof(p8x32a_jst, pc), next);
		sti(a, offsetof(p8x32a_jst, px), next);
		a.str(wreg, stf(offsetof(p8x32a_jst, nix)));
		sti(a, offsetof(p8x32a_jst, jmp), 0);
		sti(a, offsetof(p8x32a_jst, jc), 0);
		jump_to(a, tail_ret);
	}

	// after hub op k of the run, the next instruction starts at st.latch + 7
	void after_hub(unsigned k)
	{
		Label fit = a.new_label();
		a.ldr(RAX, stf(offsetof(p8x32a_jst, latch)));
		a.add(RSI, RAX, 7);
		addi(a, T2, RAX, 7 - 4 * ((int)k + 1));
		movi32(a, BUDGET, k + 1);
		a.ldr(RDI, stf(offsetof(p8x32a_jst, tl)));
		a.cmp(RSI, RDI);
		a.b_hi(fit);
		a.sub(RDI, RDI, RSI);
		a.lsr(RDI, RDI, 2);
		a.add(BUDGET, EDI, k + 2);
		a.bind(fit);
	}
	// hub op i at st.latch + 2 as event_run runs it; reads inline, writes through st.hubfn
	void hub_access(uint32_t i)
	{
		if (fwr(i)) {
			unsigned op = op_of(i), sz = op == 2 ? 4 : op == 1 ? 2 : 1, dst = dst_of(i);
			Label same = a.new_label(), first = a.new_label(), nochk = a.new_label();
			a.add(RSI, RAX, 2);
			a.ldr(RDI, stf(offsetof(p8x32a_jst, pnow)));
			a.str(RSI, a64::ptr(RDI));
			andi(a, ECX, ECX, 0x10000 - sz);
			// test builds: time-order check
			a.ldr(TAX, stf(offsetof(p8x32a_jst, chkfn)));
			a.cbz(TAX, nochk);
			a.str(ECX, stf(offsetof(p8x32a_jst, ca)));
			sti(a, offsetof(p8x32a_jst, csz), sz);
			a.str(FL, stf(offsetof(p8x32a_jst, fl)));
			ccall(offsetof(p8x32a_jst, chkfn));
			a.ldr(ECX, stf(offsetof(p8x32a_jst, ca)));
			a.bind(nochk);
			a.ldr(RDI, stf(offsetof(p8x32a_jst, hub)));
			if (op == 0) a.ldrb(EAX, a64::ptr(RDI, RCX));
			else if (op == 1) a.ldrh(EAX, a64::ptr(RDI, RCX));
			else a.ldr(EAX, a64::ptr(RDI, RCX));
			// write D
			a.ldr(ESI, cog(dst));
			a.cmp(ESI, EAX);
			a.b_eq(same);
			a.str(EAX, cog(dst));
			set_dirty(a);
			a.ldr(RDI, stf(offsetof(p8x32a_jst, code)));
			a.ldrb(TA, at(RDI, dst >> 3));
			a.tbz(TA, dst & 7, same);
			a.ldr(TA, stf(offsetof(p8x32a_jst, inv)));
			a.cbz(TA, first);
			sti(a, offsetof(p8x32a_jst, inv), ~0u);
			a.b(same);
			a.bind(first);
			a.str(ESI, stf(offsetof(p8x32a_jst, inv_old)));
			sti(a, offsetof(p8x32a_jst, inv), dst + 1);
			a.bind(same);
			if (fwz(i)) {
				a.cmp(EAX, 0);
				a.cset(ESI, a64::CondCode::kEQ);
				andi(a, FL, FL, ~1u);
				a.orr(FL, FL, ESI);
			}
			return;
		}
		hub_call(i);
	}
	// hubfn for i, result flags in FL
	void hub_call(uint32_t i)
	{
		a.str(ECX, stf(offsetof(p8x32a_jst, hs)));
		a.str(EDX, stf(offsetof(p8x32a_jst, hd)));
		sti(a, offsetof(p8x32a_jst, hi), i);
		a.str(FL, stf(offsetof(p8x32a_jst, fl)));
		ccall(offsetof(p8x32a_jst, hubfn));
		a.mov(FL, EAX);
	}
	// call the C function at st + off with st as its argument; RAM and FL are read back from st
	void ccall(size_t off)
	{
		a.mov(RAX, ST);
		a.ldr(IP0, stf(off));
		a.blr(IP0);
		a.ldr(RAM, stf(offsetof(p8x32a_jst, ram)));
		a.ldr(FL, stf(offsetof(p8x32a_jst, fl)));
	}
	// k instructions ran; exit state is in st
	void leave(unsigned k)
	{
		movi32(a, EAX, k);
		jump_to(a, tail);
	}
	// stop before slot k: return to run_local if ret, else go through the tail
	void stop_before(unsigned k, const a64::Gp &word, bool ret = false)
	{
		if (!outa && !ret && k && (word == NEXTW || word == CURW)) {
			seq_exit(k, (base + k) & 511, word);
			return;
		}
		sti(a, offsetof(p8x32a_jst, pc), (base + k) & 511);
		sti(a, offsetof(p8x32a_jst, px), (base + k) & 511);
		a.str(word, stf(offsetof(p8x32a_jst, nix)));
		sti(a, offsetof(p8x32a_jst, jmp), 0);
		sti(a, offsetof(p8x32a_jst, jc), 0);
		if (!ret) {
			leave(k);
			return;
		}
		// count a run without a jump, then return
		a.add(TOTAL, TOTAL, k);
		a.add(T2, T2, 4 * k);
		a.sub(BUDGET, BUDGET, k);
		add_nins(a, k);
		jump_to(a, tail_ret);
	}

	// slot k with word i (S/D read from CURW when dyn); next_dyn: fetch slot k+1 into NEXTW before this one writes
	void insn(unsigned k, uint32_t i, bool dyn, bool last, bool prefetch_next)
	{
		unsigned op = op_of(i), cond = cond_of(i), addr = base + k, pc = (addr + 1) & 511;
		bool imm = fim(i), jump = is_jump(op);
		Label skip = a.new_label(), before = a.new_label();

		if (dyn) {
			// this slot's word: ix for slot 0, else fetched by the previous slot
			if (k == 0) a.ldr(CURW, stf(offsetof(p8x32a_jst, ix)));
			else a.mov(CURW, NEXTW);
			andi(a, EAX, CURW, ~P8X32A_JDYN);
			movi32(a, TB, i & ~P8X32A_JDYN);
			a.cmp(EAX, TB);
			a.b_ne(before);
			if (!imm) {
				andi(a, ESI, CURW, 511);
				cmpi(a, ESI, 0x1F0);
				a.b_hs(before);
			}
			a.ubfx(DADR, CURW, 9, 9);
			if (fwr(i)) {
				cmpi(a, DADR, 0x1F0);
				a.b_hs(before);
			}
		}
		if (prefetch_next) a.ldr(NEXTW, cog(pc));
		if (!dyn && !imm && src_of(i) == 0x1F1) set_dirty(a); // a CNT source keeps the loop from idling
		if (cond == 0) goto end;
		if (cond != 15) {
			movi32(a, EAX, cond);
			a.lsrv(EAX, EAX, FL);
			a.tbz(EAX, 0, skip);
		}
		if (dyn) {
			if (imm) andi(a, ECX, CURW, 511);
			else a.ldr(ECX, cogr(RSI));
			a.ldr(EDX, cogr(DADRX));
		} else {
			if (!outa && fwr(i) && dst_of(i) >= 0x1F4) {
				// a counter or pin register written: now if event_run would, else the block stops before this slot
				Label go = a.new_label();
				a.add(RAX, T2, 4 * k);
				a.str(RAX, stf(offsetof(p8x32a_jst, hlatch)));
				a.str(FL, stf(offsetof(p8x32a_jst, fl)));
				ccall(offsetof(p8x32a_jst, evfn));
				a.cbnz(EAX, go);
				movi32(a, ESI, i);
				stop_before(k, ESI, true);
				a.bind(go);
			}
			if (imm) movi32(a, ECX, src_of(i));
			else if (src_of(i) == 0x1F0) a.ldr(ECX, stf(offsetof(p8x32a_jst, par)));
			else if (src_of(i) == 0x1F1) {
				// CNT: this instruction's time
				a.add(RAX, T2, 4 * k);
				a.mov(ECX, EAX);
			} else if (src_of(i) == 0x1F2) {
				// INA at this instruction's time, through D for a test: st.inafn reads it as event_run would,
				// or says it must wait and the block stops before this slot
				Label got = a.new_label();
				a.add(RAX, T2, 4 * k);
				a.str(RAX, stf(offsetof(p8x32a_jst, hlatch)));
				if (op == 0x18 || op == 0x19) {
					a.ldr(EDX, cog(dst_of(i)));
					a.str(EDX, stf(offsetof(p8x32a_jst, hd)));
				} else
					sti(a, offsetof(p8x32a_jst, hd), ~0u);
				a.str(FL, stf(offsetof(p8x32a_jst, fl)));
				ccall(offsetof(p8x32a_jst, inafn));
				a.cbnz(EAX, got);
				movi32(a, ESI, i);
				stop_before(k, ESI, true);
				a.bind(got);
				a.ldr(ECX, stf(offsetof(p8x32a_jst, hs)));
			} else a.ldr(ECX, cog(src_of(i)));
			a.ldr(EDX, cog(dst_of(i)));
		}
		if (op <= 2 && !outa && cond != 0) {
			// a hub op ending the block: find its slot
			Label wait = a.new_label();
			hub_slot(a, k);
			// run it now if event_run would
			a.add(RSI, RAX, 2);
			a.ldr(TAX, stf(offsetof(p8x32a_jst, t)));
			a.cmp(RSI, TAX);
			a.b_hi(wait);
			a.lsl(RSI, RSI, 4);
			a.ldr(EDI, stf(offsetof(p8x32a_jst, n)));
			a.orr(RSI, RSI, RDI);
			a.ldr(TAX, stf(offsetof(p8x32a_jst, lim)));
			a.cmp(RSI, TAX);
			a.b_hs(wait);
			a.add(RSI, RAX, 5);
			a.ldr(TAX, stf(offsetof(p8x32a_jst, dis)));
			a.cmp(RSI, TAX);
			a.b_hs(wait);
			a.ldr(RDI, stf(offsetof(p8x32a_jst, pgen)));
			a.ldr(ESI, a64::ptr(RDI));
			a.ldr(TA, stf(offsetof(p8x32a_jst, gen)));
			a.cmp(ESI, TA);
			a.b_ne(wait);
			a.str(RAX, stf(offsetof(p8x32a_jst, latch)));
			hub_access(i);
			after_hub(k);
			a.b(skip);
			a.bind(wait);
			// it waits: the block stops before it
			a.str(RAX, stf(offsetof(p8x32a_jst, hlatch)));
			a.str(ECX, stf(offsetof(p8x32a_jst, hs)));
			a.str(EDX, stf(offsetof(p8x32a_jst, hd)));
			sti(a, offsetof(p8x32a_jst, hiss), 1);
			a.adr(RAX, res);
			a.str(RAX, stf(offsetof(p8x32a_jst, hres)));
			movi32(a, ESI, i);
			stop_before(k, ESI, true);
			a.bind(skip);
			goto end;
		}
		switch (op) {
		case 0: case 1: case 2: {
			// a lazy cog's hub read: its slot must come by st.tl
			Label late = a.new_label(), on = a.new_label();
			hub_slot(a, k);
			a.add(RDI, RAX, 2);
			a.ldr(TAX, stf(offsetof(p8x32a_jst, tl)));
			a.cmp(RDI, TAX);
			a.b_ls(on);
			a.bind(late);
			movi32(a, ESI, i);
			stop_before(k, ESI);
			a.bind(on);
			// a journalled long: left to the interpreter
			andi(a, ESI, ECX, 0xFFFF);
			a.lsr(ESI, ESI, 2);
			a.ldr(R11, stf(offsetof(p8x32a_jst, jmap)));
			bit_at(a, R11, ESI);
			a.tbnz(TA, 0, late);
			// the next instruction starts at latch + 7
			a.str(RAX, stf(offsetof(p8x32a_jst, latch)));
			addi(a, T2, RAX, 7 - 4 * ((int)k + 1));
			andi(a, ECX, ECX, 0xFFFF);
			a.ldr(RDI, stf(offsetof(p8x32a_jst, hub)));
			if (op == 0) a.ldrb(EAX, a64::ptr(RDI, RCX));
			else if (op == 1) { andi(a, ECX, ECX, 0xFFFE); a.ldrh(EAX, a64::ptr(RDI, RCX)); }
			else { andi(a, ECX, ECX, 0xFFFC); a.ldr(EAX, a64::ptr(RDI, RCX)); }
			break;
		}
		case OP_ROR: a.rorv(EAX, EDX, ECX); a.and_(R11D, EDX, 1); break;
		case OP_ROL: a.neg(TA, ECX); a.rorv(EAX, EDX, TA); a.lsr(R11D, EDX, 31); break;
		case OP_SHR: a.lsrv(EAX, EDX, ECX); a.and_(R11D, EDX, 1); break;
		case OP_SHL: a.lslv(EAX, EDX, ECX); a.lsr(R11D, EDX, 31); break;
		case OP_SAR: a.asrv(EAX, EDX, ECX); a.and_(R11D, EDX, 1); break;
		case OP_RCR: case OP_RCL:
			// the bits shifted in are C
			a.movn(ESI, 0);
			if (op == OP_RCR) a.lsrv(ESI, ESI, ECX); else a.lslv(ESI, ESI, ECX);
			a.mvn(ESI, ESI);
			a.ubfx(EDI, FL, 1, 1);
			a.neg(EDI, EDI);
			a.and_(ESI, ESI, EDI);
			if (op == OP_RCR) a.lsrv(EAX, EDX, ECX); else a.lslv(EAX, EDX, ECX);
			a.orr(EAX, EAX, ESI);
			if (op == OP_RCR) a.and_(R11D, EDX, 1); else a.lsr(R11D, EDX, 31);
			break;
		case OP_MOVS: case OP_MOVD: case OP_MOVI: case OP_JMP:
			if (op == OP_MOVS) { andi(a, EAX, ECX, 511); andi(a, ESI, EDX, 0xFFFFFE00); }
			else if (op == OP_MOVD) { andi(a, EAX, ECX, 511); a.lsl(EAX, EAX, 9); andi(a, ESI, EDX, 0xFFFC01FF); }
			else if (op == OP_MOVI) { a.lsl(EAX, ECX, 23); andi(a, ESI, EDX, 0x007FFFFF); }
			else { movi32(a, EAX, pc); andi(a, ESI, EDX, 0xFFFFFE00); }
			a.orr(EAX, EAX, ESI);
			a.cmp(EDX, ECX);
			a.cset(R11D, a64::CondCode::kLO);
			break;
		case OP_AND: a.and_(EAX, EDX, ECX); break;
		case OP_ANDN: a.bic(EAX, EDX, ECX); break;
		case OP_OR: a.orr(EAX, EDX, ECX); break;
		case OP_XOR: a.eor(EAX, EDX, ECX); break;
		case OP_MUXC: case OP_MUXNC: case OP_MUXZ: case OP_MUXNZ:
			a.orr(EAX, EDX, ECX);
			a.bic(ESI, EDX, ECX);
			a.tst(FL, (op == OP_MUXC || op == OP_MUXNC) ? 2 : 1);
			if (op == OP_MUXC || op == OP_MUXZ) a.csel(EAX, ESI, EAX, a64::CondCode::kEQ);
			else a.csel(EAX, ESI, EAX, a64::CondCode::kNE);
			break;
		case OP_ADD: a.adds(EAX, EDX, ECX); a.cset(R11D, a64::CondCode::kCS); break;
		case OP_SUB: a.subs(EAX, EDX, ECX); a.cset(R11D, a64::CondCode::kCC); break; // AArch64's C is "no borrow"
		case OP_CMPS: a.cmp(EDX, ECX); a.cset(R11D, a64::CondCode::kLT); a.sub(EAX, EDX, ECX); break;
		case OP_MOV: a.mov(EAX, ECX); a.lsr(R11D, ECX, 31); break;
		case OP_DJNZ: a.cmp(EDX, 0); a.cset(R11D, a64::CondCode::kEQ); a.sub(EAX, EDX, 1); break;
		case OP_TJNZ: case OP_TJZ: a.movz(R11D, 0); a.mov(EAX, EDX); break;
		}
		if (op >= OP_AND && op <= OP_MUXNZ && fwc(i)) parity_to_r11(a);
		if (jump && !outa) {
			// the word at the target is fetched before the write; the rest of the exit state after it
			andi(a, ESI, ECX, 511);
			a.ldr(ESI, cogr(RSI));
			a.str(ESI, stf(offsetof(p8x32a_jst, nix)));
		} else if (jump) {
			// the word at the target is fetched before the write
			a.str(ECX, stf(offsetof(p8x32a_jst, s)));
			a.str(EDX, stf(offsetof(p8x32a_jst, d)));
			andi(a, ESI, ECX, 511);
			a.str(ESI, stf(offsetof(p8x32a_jst, px)));
			a.ldr(ESI, cogr(RSI));
			a.str(ESI, stf(offsetof(p8x32a_jst, nix)));
			if (op == OP_DJNZ) { a.cmp(EDX, 1); a.cset(ESI, a64::CondCode::kEQ); }
			else if (op == OP_TJNZ) { a.cmp(EDX, 0); a.cset(ESI, a64::CondCode::kEQ); }
			else if (op == OP_TJZ) { a.cmp(EDX, 0); a.cset(ESI, a64::CondCode::kNE); }
			else a.movz(ESI, 0);
			a.str(ESI, stf(offsetof(p8x32a_jst, jc)));
			sti(a, offsetof(p8x32a_jst, jmp), 1);
			sti(a, offsetof(p8x32a_jst, pc), pc);
			if (dyn) a.str(CURW, stf(offsetof(p8x32a_jst, w)));
			else sti(a, offsetof(p8x32a_jst, w), i);
		}
		if (fwr(i)) {
			Label same = a.new_label(), first = a.new_label();
			a64::Mem m = dyn ? cogr(DADRX) : cog(dst_of(i));
			a.ldr(ESI, m);
			a.cmp(ESI, EAX);
			a.b_eq(same);
			a.str(EAX, m);
			set_dirty(a);
			// a fixed code slot changed: report it
			a.ldr(RDI, stf(offsetof(p8x32a_jst, code)));
			if (dyn) { bit_at(a, RDI, DADR); a.tbz(TA, 0, same); }
			else { a.ldrb(TA, at(RDI, dst_of(i) >> 3)); a.tbz(TA, dst_of(i) & 7, same); }
			a.ldr(TA, stf(offsetof(p8x32a_jst, inv)));
			a.cbz(TA, first);
			sti(a, offsetof(p8x32a_jst, inv), ~0u);
			a.b(same);
			a.bind(first);
			a.str(ESI, stf(offsetof(p8x32a_jst, inv_old)));
			if (dyn) { a.add(ESI, DADR, 1); a.str(ESI, stf(offsetof(p8x32a_jst, inv))); }
			else sti(a, offsetof(p8x32a_jst, inv), dst_of(i) + 1);
			a.bind(same);
		}
		if (fwz(i)) {
			a.cmp(EAX, 0);
			a.cset(ESI, a64::CondCode::kEQ);
			andi(a, FL, FL, ~1u);
			a.orr(FL, FL, ESI);
		}
		if (fwc(i)) {
			andi(a, FL, FL, ~2u);
			a.lsl(ESI, R11D, 1);
			a.orr(FL, FL, ESI);
		}
		if (!dyn && !outa && fwr(i) && dst_of(i) >= 0x1F4) {
			// the register takes the value (special_write)
			a.str(EAX, stf(offsetof(p8x32a_jst, hs)));
			sti(a, offsetof(p8x32a_jst, hd), dst_of(i));
			a.str(FL, stf(offsetof(p8x32a_jst, fl)));
			ccall(offsetof(p8x32a_jst, spwfn));
		} else if (!dyn && fwr(i) && dst_of(i) == 0x1F4) {
			// a lazy cog's OUTA write: record time + 2 and value
			a.ldr(RSI, stf(offsetof(p8x32a_jst, ot)));
			a.ldr(EDI, stf(offsetof(p8x32a_jst, on)));
			a.add(R11, T2, 4 * k + 2);
			a.str(R11, a64::ptr(RSI, RDI, a64::lsl(3)));
			a.ldr(RSI, stf(offsetof(p8x32a_jst, ov)));
			a.str(EAX, a64::ptr(RSI, RDI, a64::lsl(2)));
			a.add(EDI, EDI, 1);
			a.str(EDI, stf(offsetof(p8x32a_jst, on)));
		}
		if (jump && !outa) {
			Label slow = a.new_label(), go = a.new_label();
			unsigned pc = (base + k + 1) & 511;
			bool fixed = imm && !dyn;
			// a jump not taken: exit through the tail (the next instruction is cancelled)
			if (op != OP_JMP) {
				if (op == OP_DJNZ) a.cmp(EDX, 1);
				else a.cmp(EDX, 0);
				if (op == OP_TJZ) a.b_eq(go);
				else a.b_ne(go);
				a.str(ECX, stf(offsetof(p8x32a_jst, s)));
				a.str(EDX, stf(offsetof(p8x32a_jst, d)));
				andi(a, ESI, ECX, 511);
				a.str(ESI, stf(offsetof(p8x32a_jst, px)));
				sti(a, offsetof(p8x32a_jst, jc), 1);
				sti(a, offsetof(p8x32a_jst, jmp), 1);
				sti(a, offsetof(p8x32a_jst, pc), pc);
				if (dyn) a.str(CURW, stf(offsetof(p8x32a_jst, w)));
				else sti(a, offsetof(p8x32a_jst, w), i);
				leave(k + 1);
				a.bind(go);
			}
			// s and d kept for the slow path
			a.str(ECX, stf(offsetof(p8x32a_jst, s)));
			a.str(EDX, stf(offsetof(p8x32a_jst, d)));
			if (!fixed) andi(a, ECX, ECX, 511);
			chain(k + 1, fixed ? (int)(src_of(i) & 511) : -1, !fixed || (src_of(i) & 511) < pc, NULL, slow);
			a.bind(slow);
			a.ldr(ESI, stf(offsetof(p8x32a_jst, s)));
			andi(a, ESI, ESI, 511);
			a.str(ESI, stf(offsetof(p8x32a_jst, px)));
			sti(a, offsetof(p8x32a_jst, pc), pc);
			if (dyn) a.str(CURW, stf(offsetof(p8x32a_jst, w)));
			else sti(a, offsetof(p8x32a_jst, w), i);
			sti(a, offsetof(p8x32a_jst, jmp), 1);
			sti(a, offsetof(p8x32a_jst, jc), 0);
			jump_to(a, tail_ret);
		} else if (jump) leave(k + 1);
		a.bind(skip);
	end:
		if (last) stop_before(k + 1, NEXTW);
		if (dyn) {
			Label over = a.new_label();
			a.b(over);
			a.bind(before);
			if (k == 0) {
				// entry from another block's exit
				sti(a, offsetof(p8x32a_jst, pc), base);
				sti(a, offsetof(p8x32a_jst, px), base);
				a.str(CURW, stf(offsetof(p8x32a_jst, nix)));
				sti(a, offsetof(p8x32a_jst, jmp), 0);
				sti(a, offsetof(p8x32a_jst, jc), 0);
				jump_to(a, tail_ret);
			} else
				stop_before(k, CURW);
			a.bind(over);
		}
	}
};

// the loop_edge search step for a backward jump to ECX at T2 - 3 (RAX): falls out at no_edge with nothing found,
// goes to edge when run_local must call loop_edge. Clobbers EDX, RDI, TA, TB.
void edge_search(Asm &a, Label edge, Label no_edge)
{
	Label diff = a.new_label(), reset = a.new_label();
	const a64::Gp L = RDI;
	a.ldrh(EDX, at(L, offsetof(p8x32a_loop, head)));
	a.sub(RAX, T2, 3);
	a.cmp(ECX, EDX);
	a.b_ne(diff);
	a.ldrb(TA, at(L, offsetof(p8x32a_loop, dirty)));
	a.cbnz(TA, reset);
	a.ldrh(TA, at(L, offsetof(p8x32a_loop, nins)));
	cmpi(a, TA, P8X32A_PAT / 2);
	a.b_hi(reset);
	a.ldr(TAX, at(L, offsetof(p8x32a_loop, head_t)));
	a.cmp(RAX, TAX);
	a.b_ls(reset);
	a.b(edge);
	a.bind(diff);
	a.ldrb(TA, at(L, offsetof(p8x32a_loop, dirty)));
	a.cbnz(TA, reset);
	a.ldrh(TA, at(L, offsetof(p8x32a_loop, nins)));
	cmpi(a, TA, P8X32A_PAT / 2);
	a.b_hi(reset);
	cmpi(a, EDX, 0xFFFF);
	a.b_ne(no_edge);
	a.bind(reset);
	a.strh(ECX, at(L, offsetof(p8x32a_loop, head)));
	a.str(RAX, at(L, offsetof(p8x32a_loop, head_t)));
	a.strb(WZR, at(L, offsetof(p8x32a_loop, dirty)));
	a.strb(WZR, at(L, offsetof(p8x32a_loop, hub)));
	a.strh(WZR, at(L, offsetof(p8x32a_loop, nins)));
}

// After a block: count its EAX instructions, step loop_edge on a backward jump, continue in the next block.
bool build_tail(P8Jit *j, bool lazy)
{
	CodeHolder code;
	code.init(j->rt.environment());
	Asm a(&code);
	FuncDetail func;
	FuncFrame frame;
	make_frame(func, frame, code.environment());
	FuncArgsAssignment args(&func);
	args.assign_all(ST);
	args.update_func_frame(frame);
	frame.finalize();
	Label ret = a.new_label(), no_edge = a.new_label(), edge = a.new_label();

	a.add(TOTAL, TOTAL, EAX);
	a.add(T2, T2, RAX, a64::lsl(2));
	a.sub(BUDGET, BUDGET, EAX);
	if (lazy) a.cbz(EAX, ret); // stopped before its first slot
	a.ldr(RDI, stf(offsetof(p8x32a_jst, loop)));
	a.ldrh(TA, at(RDI, offsetof(p8x32a_loop, nins)));
	a.add(TA, TA, EAX);
	a.strh(TA, at(RDI, offsetof(p8x32a_loop, nins)));
	// a backward jump: loop_edge search
	a.ldr(TA, stf(offsetof(p8x32a_jst, jmp)));
	a.cbz(TA, no_edge);
	a.ldr(TA, stf(offsetof(p8x32a_jst, jc)));
	a.cbnz(TA, no_edge);
	a.ldr(ECX, stf(offsetof(p8x32a_jst, px)));
	a.ldr(TA, stf(offsetof(p8x32a_jst, pc)));
	a.cmp(ECX, TA);
	a.b_hs(no_edge);
	edge_search(a, edge, no_edge);
	a.bind(no_edge);
	// continue unless code changed, the next instruction is cancelled or the next block does not fit
	a.ldr(TA, stf(offsetof(p8x32a_jst, inv)));
	a.cbnz(TA, ret);
	a.ldr(TA, stf(offsetof(p8x32a_jst, jc)));
	a.cbnz(TA, ret);
	if (lazy) {
		a.ldr(TA, stf(offsetof(p8x32a_jst, on)));
		cmpi(a, TA, P8X32A_JOUT - P8X32A_JMAX);
		a.b_hs(ret);
	}
	a.ldr(ECX, stf(offsetof(p8x32a_jst, px)));
	cmpi(a, ECX, 511);
	a.b_eq(ret);
	a.ldr(TAX, stf(offsetof(p8x32a_jst, link)));
	a.add(RCX, TAX, RCX, a64::lsl(5));
	a.ldr(EAX, at(RCX, offsetof(p8x32a_jlink, len)));
	a.cmp(EAX, BUDGET);
	a.b_hi(ret);
	a.ldr(EAX, stf(offsetof(p8x32a_jst, nix)));
	a.ldr(TA, at(RCX, offsetof(p8x32a_jlink, word)));
	a.eor(EDX, EAX, TA);
	a.ldr(TA, at(RCX, offsetof(p8x32a_jlink, mask)));
	a.tst(EDX, TA);
	a.b_ne(ret);
	a.str(EAX, stf(offsetof(p8x32a_jst, ix)));
	a.ldr(IP0, at(RCX, offsetof(p8x32a_jlink, body)));
	a.br(IP0);
	a.bind(edge);
	sti(a, offsetof(p8x32a_jst, edge), 1);
	a.bind(ret);
	a.str(FL, stf(offsetof(p8x32a_jst, fl)));
	a.str(T2, stf(offsetof(p8x32a_jst, t2)));
	a.str(BUDGET, stf(offsetof(p8x32a_jst, budget)));
	a.mov(EAX, TOTAL);
	a.emit_epilog(frame);
	void *fn = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return false;
	if (lazy) {
		j->ltail = (uint64_t)(uintptr_t)fn;
		j->ltail_ret = j->ltail + code.label_offset(ret);
	} else {
		j->tail = (uint64_t)(uintptr_t)fn;
		j->tail_ret = j->tail + code.label_offset(ret);
	}
	return true;
}

// loop_edge search step for a backward jump to ECX; EAX = 1 (st.edge = 1) when run_local must call loop_edge.
// Called from a block: keeps ECX and everything callee-saved, returns through x30.
bool build_edge(P8Jit *j)
{
	CodeHolder code;
	code.init(j->rt.environment());
	Asm a(&code);
	Label ret = a.new_label(), edge = a.new_label();
	a.ldr(RDI, stf(offsetof(p8x32a_jst, loop)));
	edge_search(a, edge, ret);
	a.bind(ret);
	a.movz(EAX, 0);
	a.ret(LR);
	a.bind(edge);
	sti(a, offsetof(p8x32a_jst, edge), 1);
	a.movz(EAX, 1);
	a.ret(LR);
	void *fn = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return false;
	j->edge = (uint64_t)(uintptr_t)fn;
	return true;
}

// the run of len words b holds, at cog address a, as code: sets b's fn, body and len if it fits
void emit_block(P8Jit *j, p8x32a_jblk *b, unsigned a, unsigned len, int outa)
{
	unsigned k;
	CodeHolder code;
	code.init(j->rt.environment());
	Asm as(&code);
	FuncDetail func;
	FuncFrame frame;
	make_frame(func, frame, code.environment());
	FuncArgsAssignment args(&func);
	args.assign_all(ST);
	args.update_func_frame(frame);
	frame.finalize();
	Label body = as.new_label();
	as.emit_prolog(frame);
	as.emit_args_assignment(frame, args);
	as.ldr(RAM, stf(offsetof(p8x32a_jst, ram)));
	as.ldr(FL, stf(offsetof(p8x32a_jst, fl)));
	as.ldr(T2, stf(offsetof(p8x32a_jst, t2)));
	as.ldr(BUDGET, stf(offsetof(p8x32a_jst, budget)));
	as.movz(TOTAL, 0);
	as.bind(body);
	Label res = as.new_label();
	bool writes = false;
	for (k = 0; k < len; k++) writes = writes || fwr(b->words[k]) || (b->dyn >> k & 1);
	Emit e = { as, a, outa ? j->ltail : j->tail, outa ? j->ltail_ret : j->tail_ret, outa != 0, res, j->edge, writes };
	for (k = 0; k < len; k++) {
		bool last = k + 1 == len, next_dyn = !last && (b->dyn >> (k + 1) & 1);
		if (outa) {
			// a lazy cog's block runs until st.tl
			Label go = as.new_label();
			as.add(RSI, T2, 4 * k);
			as.ldr(TAX, stf(offsetof(p8x32a_jst, tl)));
			as.cmp(RSI, TAX);
			as.b_ls(go);
			if (b->dyn >> k & 1) e.stop_before(k, NEXTW);
			else {
				movi32(as, ESI, b->words[k]);
				e.stop_before(k, ESI);
			}
			as.bind(go);
		}
		e.insn(k, b->words[k], (b->dyn >> k & 1) != 0, last, last || next_dyn);
	}
	// a block ending with a hub op: resume entry that completes it (EV_HUB)
	k = len - 1;
	bool hub = !outa && !(b->dyn >> k & 1) && op_of(b->words[k]) <= 2 && cond_of(b->words[k]) != 0;
	if (hub) {
		as.bind(res);
		as.emit_prolog(frame);
		as.emit_args_assignment(frame, args);
		as.ldr(RAM, stf(offsetof(p8x32a_jst, ram)));
		as.ldr(FL, stf(offsetof(p8x32a_jst, fl)));
		as.movz(TOTAL, 0);
		as.ldr(NEXTW, stf(offsetof(p8x32a_jst, nix)));
		as.ldr(ECX, stf(offsetof(p8x32a_jst, hs)));
		as.ldr(EDX, stf(offsetof(p8x32a_jst, hd)));
		as.ldr(RAX, stf(offsetof(p8x32a_jst, latch)));
		e.hub_access(b->words[k]);
		// counts as one instruction
		e.after_hub(0);
		e.seq_exit(1, (a + len) & 511, NEXTW);
	}
	uint32_t (*fn)(p8x32a_jst *) = NULL;
	if (j->rt.add(&fn, &code) != kErrorOk) return;
	b->fn = fn;
	b->body = (const void *)((uintptr_t)fn + code.label_offset(body));
	b->len = len;
}
#endif

} // namespace

extern "C" void *p8x32a_jit_new(void)
{
	P8Jit *j = new (std::nothrow) P8Jit();
	if (j && (!build_tail(j, false) || !build_tail(j, true) || !build_edge(j))) { delete j; j = NULL; }
	return j;
}

extern "C" void p8x32a_jit_free(void *jit)
{
	P8Jit *j = (P8Jit *)jit;
	if (!j) return;
	for (size_t k = 0; k < j->blocks.size(); k++) {
		if (j->blocks[k]->fn) j->rt.release(j->blocks[k]->fn);
		free(j->blocks[k]);
	}
	delete j;
}

extern "C" p8x32a_jblk *p8x32a_jit_build(void *jit, p8x32a_jblk *old, unsigned a, uint32_t ix, const uint32_t *ram, const uint32_t *var, int outa)
{
	P8Jit *j = (P8Jit *)jit;
	p8x32a_jblk *b = old;
	unsigned len = 0, k;
	bool hubslot;

	if (!b) {
		b = (p8x32a_jblk *)calloc(1, sizeof(*b));
		if (!b) return NULL;
		// out of memory: no block; nothing throws into C
		try {
			j->blocks.push_back(b);
		} catch (...) {
			free(b);
			return NULL;
		}
	} else if (b->fn) {
		j->rt.release(b->fn);
	}
	b->fn = NULL;
	b->len = 0;
	b->valid = 1;
	b->dyn = 0;
	b->part = outa != 0;
	b->words[0] = ix;
	// slot 0's S and D may change even untranslated: jit_get compares the rest
	if (var[a]) b->dyn = 1;
	// the run ends at an unconditional jump or a slot whose D may point anywhere; changed op/flags/cond stop it
	while (len < P8X32A_JMAX && a + len < 0x1F0) {
		uint32_t w = len ? ram[a + len] : ix, v = var[a + len];
		bool dyn = v != 0;
		if ((v & ~P8X32A_JDYN) || !(op_ok(op_of(w)) || (op_of(w) <= 2 && !dyn))) break;
		if (!dyn && !supported(w, outa)) break;
		// the byte reader's loop (p8x32a.c) may begin here: a block of its own, so that run_local sees it
		if (len && p8x32a_sr_at(ram, a + len)) break;
		b->words[len] = w;
		if (dyn) b->dyn |= 1u << len;
		len++;
		hubslot = !outa && op_of(w) <= 2 && cond_of(w) != 0;
		if ((is_jump(op_of(w)) && cond_of(w) == 15) || (dyn && fwr(w)) || hubslot) break;
	}
	// a fixed instruction must not rewrite a later fixed slot other than the next
	for (k = 0; k < len; k++) {
		uint32_t w = b->words[k];
		unsigned d = dst_of(w);
		if (!(b->dyn >> k & 1) && fwr(w) && d >= a + k + 2 && d < a + len && !(b->dyn >> (d - a) & 1)) len = d - a;
	}
	if (!len) return b;
	emit_block(j, b, a, len, outa);
	return b;
}
#else
extern "C" void *p8x32a_jit_new(void) { return NULL; }
extern "C" void p8x32a_jit_free(void *jit) { (void)jit; }
extern "C" p8x32a_jblk *p8x32a_jit_build(void *jit, p8x32a_jblk *old, unsigned a, uint32_t ix, const uint32_t *ram, const uint32_t *var, int outa)
{
	(void)jit; (void)old; (void)a; (void)ix; (void)ram; (void)var; (void)outa;
	return NULL;
}
#endif
