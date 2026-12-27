// license:BSD-3-Clause
/* cgc_align.c - the ARM kernel's unaligned access fix-up, for a 32-bit program run on a 64-bit kernel.
 *
 * Loaded into the game (LD_PRELOAD) by cgc-run. An ARMv7 processor faults on LDRD, STRD, LDM, STM and the
 * VFP loads and stores at an address that is not a multiple of four. On the machine its 32-bit kernel does
 * the access for the program; a 64-bit kernel before 6.2 (the cabinets run 5.10) ends it with SIGBUS.
 * spike2_align.c is the same for SPIKE 2, whose games are ARM code; this one reads Thumb-2 as well, which
 * Pulp Fiction and its libraries are. Any other bus error ends the program as it would have.
 *
 * It uses no C library: arm-linux-gnueabihf-gcc -shared -nostdlib -O2 -fPIC -fno-builtin -o libcgcalign.so
 */
#include <signal.h>
#include <ucontext.h>

typedef unsigned int u32;
typedef unsigned short u16;

static unsigned s_done; /* how many: the first few and every power of ten are named */

static int sys3(int nr, long a, long b, long c, long d)
{
	register int r7 __asm__("r7") = nr;
	register long r0 __asm__("r0") = a, r1 __asm__("r1") = b, r2 __asm__("r2") = c, r3 __asm__("r3") = d;
	__asm__ volatile("svc 0" : "+r"(r0) : "r"(r7), "r"(r1), "r"(r2), "r"(r3) : "memory");
	return (int)r0;
}

static void say(const char *what, unsigned count, u32 pc, u32 op, u32 at)
{
	char b[120];
	const u32 v[4] = { count, pc, op, at };
	int n = 0, i, k;
	const char *p;
	for (p = "[align] "; *p; p++) b[n++] = *p;
	for (p = what; *p; p++) b[n++] = *p;
	for (i = 0; i < 4; i++) {
		for (p = (const char *[]){ " count 0x", " pc 0x", " op 0x", " at 0x" }[i]; *p; p++) b[n++] = *p;
		for (k = 28; k >= 0; k -= 4) b[n++] = "0123456789abcdef"[v[i] >> k & 15];
	}
	b[n++] = '\n';
	sys3(4, 2, (long)b, n, 0);
}

/* byte by byte, and volatile so that the compiler does not make one of the instructions of it */
static u32 get(u32 a)
{
	const volatile unsigned char *const p = (const volatile unsigned char *)a;
	return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}
static void put(u32 a, u32 v)
{
	volatile unsigned char *const p = (volatile unsigned char *)a;
	p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); p[2] = (unsigned char)(v >> 16); p[3] = (unsigned char)(v >> 24);
}

/* the VFP registers in the signal's frame, as 64 words (s0 first), or 0 */
static u32 *vfp(ucontext_t *c)
{
	u32 *p = (u32 *)c->uc_regspace;
	int i;
	for (i = 0; i < 4 && p[0]; i++, p += p[1] / 4)
		if (p[0] == 0x56465001) return p + 2;
	return 0;
}

static u32 multiple(u32 *r, u32 list, int n, int load, int back, u32 a, u32 moved, u32 store_pc)
{
	u32 got[16];
	int i;
	for (i = 0; i < 16; i++)
		if (list >> i & 1) {
			if (load) got[i] = get(a);
			else put(a, i == 15 ? store_pc : r[i]);
			a += 4;
		}
	if (back) r[n] = moved;
	if (load) for (i = 0; i < 16; i++) if (list >> i & 1) r[i] = got[i];
	return load && list >> 15 & 1; /* a jump */
}

/* r is r0 to r15 as at the fault; op the instruction, a 32-bit Thumb one with its first half on top */
static int fix(ucontext_t *c, u32 *r, u32 *cpsr, u32 op, int thumb, u32 *at)
{
	const u32 pc = r[15], here = thumb ? (pc + 4) & ~3u : pc + 8;
	const int size = thumb && op < 0x10000 ? 2 : 4, n = op >> 16 & 15;
	const int pre = op >> 24 & 1, up = op >> 23 & 1, back = op >> 21 & 1, load = op >> 20 & 1;
	u32 bytes = 0, a, moved, jump = 0;
	int i;
	if (size == 2) {
		if ((op & 0xF000) != 0xC000) return 0; /* LDM, STM of low registers */
		{
			const int b = op >> 8 & 7, l = op >> 11 & 1;
			for (i = 0; i < 8; i++) bytes += (op >> i & 1) * 4;
			*at = r[b];
			multiple(r, op & 255, b, l, !(l && (op >> b & 1)), r[b], r[b] + bytes, 0);
		}
	}
	else if ((op & (thumb ? 0xFE000E00 : 0x0E000E00)) == (thumb ? 0xEC000A00 : 0x0C000A00) && (pre || up)) { /* VLDR, VSTR, VLDM, VSTM */
		u32 *const f = vfp(c);
		const int dbl = op >> 8 & 1, d = op >> 22 & 1, one = pre && !back;
		const u32 off = (op & 255) * 4, base = n == 15 ? here : r[n];
		int reg = dbl ? (int)(((u32)d << 4 | (op >> 12 & 15)) * 2) : (int)((op >> 12 & 15) << 1 | (u32)d);
		int words = one ? 1 + dbl : (int)(op & 255) & (dbl ? ~1 : ~0);
		if (!f || reg + words > 64) return 0;
		moved = up ? base + off : base - off;
		a = one ? moved : up ? base : moved;
		*at = a;
		for (; words--; reg++, a += 4) if (load) f[reg] = get(a); else put(a, f[reg]);
		if (back) r[n] = moved;
	}
	else if (thumb && (op & 0xFE400000) == 0xE8400000 && (pre || back)) { /* LDRD, STRD */
		const int t = op >> 12 & 15, t2 = op >> 8 & 15;
		const u32 base = n == 15 ? here : r[n], off = (op & 255) * 4;
		moved = up ? base + off : base - off;
		a = pre ? moved : base;
		*at = a;
		if (load) {
			const u32 lo = get(a), hi = get(a + 4);
			if (back) r[n] = moved;
			r[t] = lo;
			r[t2] = hi;
		} else {
			put(a, r[t]);
			put(a + 4, r[t2]);
			if (back) r[n] = moved;
		}
	}
	else if (!thumb && (op & 0x0E1000D0) == 0x000000D0) {
		const int l = !(op >> 5 & 1), t = op >> 12 & 15;
		const u32 base = n == 15 ? here : r[n], off = op >> 22 & 1 ? (op >> 4 & 0xF0) | (op & 15) : r[op & 15];
		if ((t & 1) || t == 14) return 0;
		moved = up ? base + off : base - off;
		a = pre ? moved : base;
		*at = a;
		if (l) {
			const u32 lo = get(a), hi = get(a + 4);
			if (!pre || back) r[n] = moved;
			r[t] = lo;
			r[t + 1] = hi;
		} else {
			put(a, r[t]);
			put(a + 4, r[t + 1]);
			if (!pre || back) r[n] = moved;
		}
	}
	else if (thumb ? (op & 0xFE400000) == 0xE8000000 && pre != up : (op & 0x0E400000) == 0x08000000) { /* LDM, STM */
		for (i = 0; i < 16; i++) bytes += (op >> i & 1) * 4;
		if (!bytes || n == 15) return 0;
		moved = up ? r[n] + bytes : r[n] - bytes;
		a = up ? r[n] : moved;
		if (!thumb && pre == up) a += 4;
		*at = a;
		jump = multiple(r, op & 0xFFFF, n, load, back, a, moved, pc + 8);
	}
	else return 0;
	if (jump) { /* bit 0 is the instruction set */
		*cpsr = (*cpsr & ~0x20u) | (r[15] & 1) << 5;
		r[15] &= ~1u;
	}
	else r[15] = pc + (u32)size;
	if (thumb) { /* the next instruction of an IT block */
		u32 it = (*cpsr >> 8 & 0xFC) | (*cpsr >> 25 & 3);
		it = jump || !(it & 7) ? 0 : (it & 0xE0) | (it << 1 & 0x1F);
		*cpsr = (*cpsr & ~0x0600FC00u) | (it & 0xFC) << 8 | (it & 3) << 25;
	}
	return 1;
}

static void on_bus(int sig, siginfo_t *info, void *context)
{
	ucontext_t *const c = (ucontext_t *)context;
	mcontext_t *const m = &c->uc_mcontext;
	const u32 pc = m->arm_pc;
	const int thumb = m->arm_cpsr >> 5 & 1;
	u32 op, at = 0, r[16], cpsr = m->arm_cpsr;
	int i;
	if (thumb) {
		op = *(const volatile u16 *)pc;
		if (op >> 11 >= 0x1D) op = op << 16 | *(const volatile u16 *)(pc + 2);
	}
	else op = *(const volatile u32 *)pc;
	if (info->si_code == BUS_ADRALN) {
		for (i = 0; i < 16; i++) r[i] = (&m->arm_r0)[i];
		if (fix(c, r, &cpsr, op, thumb, &at)) {
			unsigned count = __sync_add_and_fetch(&s_done, 1), k = 1;
			for (i = 0; i < 16; i++) (&m->arm_r0)[i] = r[i];
			m->arm_cpsr = cpsr;
			while (k < count && k < 1000000000u) k *= 10;
			if (count <= 8 || k == count) say("done for the game:", count, pc, op, at);
			return;
		}
	}
	say(info->si_code == BUS_ADRALN ? "an instruction it does not know:" : "another bus error:", s_done, pc, op, (u32)info->si_addr);
	{
		const u32 dfl[4] = { 0, 0, 0, 0 };
		sys3(174, sig, (long)dfl, 0, 8); /* the instruction runs again and ends the program */
	}
}

__attribute__((naked, target("arm"))) static void back(void) { __asm__("mov r7, #173\n svc 0"); } /* rt_sigreturn */

__attribute__((constructor)) static void align_start(void)
{
	const u32 mine[5] = { (u32)on_bus, 4 | 0x04000000 | 0x10000000, (u32)back, 0, 0 }; /* SA_SIGINFO | SA_RESTORER | SA_RESTART */
	sys3(174, SIGBUS, (long)mine, 0, 8);
}
