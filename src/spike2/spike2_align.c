// license:BSD-3-Clause
/* spike2_align.c - the ARM kernel's unaligned access fix-up, for a SPIKE 2 game run on a 64-bit kernel.
 *
 * Not part of libpinmame: linked into the control plug-in (spike2_sndctl.c), the one library of ours that
 * every game loads into its own process at its start, before it plays anything.
 *
 * An ARMv7 processor faults on LDRD, STRD, LDM and STM at an address that is not a multiple of four. On the
 * machine its 32-bit kernel does the access for the program and nobody notices. A 64-bit kernel before 6.2
 * (the cabinets run 5.10) has no such fix-up for its 32-bit programs and ends the game with SIGBUS.
 * Led Zeppelin 1.22.0 does it in the player of its sequenced sounds: LDRD at 0x20937c on a table that
 * image.bin has on a two-byte boundary, first reached by the sound of the volume buttons (2026-12-24).
 *
 * Only these instructions, in ARM encoding (the game and the libraries it runs are ARM code). Any other bus
 * error is passed on to the handler that was there before, or ends the game as it would have.
 */
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <ucontext.h>

typedef unsigned int u32;

static struct sigaction s_before;
static unsigned s_done; /* how many were fixed: the first few are named in the game's log */

/* byte by byte, and volatile so that the compiler does not make one of the four instructions of it */
static u32 get(u32 a)
{
    const volatile unsigned char *const p = (const volatile unsigned char *)a;
    return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static void put(u32 a, u32 v)
{
    volatile unsigned char *const p = (volatile unsigned char *)a;
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
    p[2] = (unsigned char)(v >> 16);
    p[3] = (unsigned char)(v >> 24);
}

/* 0: not an instruction to fix. r is r0 to r15 as at the fault; they are written only when it is done */
static int fix(u32 *r, u32 *cpsr, u32 *at)
{
    const u32 pc = r[15], op = get(pc);
    const int pre = op >> 24 & 1, up = op >> 23 & 1, back = op >> 21 & 1, n = op >> 16 & 15;
    if (op >> 28 == 15)
        return 0;
    if ((op & 0x0E1000D0) == 0x000000D0) { /* LDRD, STRD */
        const int load = !(op >> 5 & 1), t = op >> 12 & 15;
        const u32 base = n == 15 ? pc + 8 : r[n];
        const u32 off = op >> 22 & 1 ? (op >> 4 & 0xF0) | (op & 15) : r[op & 15];
        const u32 moved = up ? base + off : base - off, a = pre ? moved : base;
        if ((t & 1) || t == 14)
            return 0;
        *at = a;
        if (load) {
            const u32 lo = get(a), hi = get(a + 4);
            if (!pre || back)
                r[n] = moved;
            r[t] = lo;
            r[t + 1] = hi;
        }
        else {
            put(a, r[t]);
            put(a + 4, r[t + 1]);
            if (!pre || back)
                r[n] = moved;
        }
        r[15] = pc + 4;
        return 1;
    }
    if ((op & 0x0E400000) == 0x08000000) { /* LDM, STM */
        const int load = op >> 20 & 1;
        u32 got[16], a, moved, bytes = 0;
        int i;
        for (i = 0; i < 16; i++)
            if (op >> i & 1)
                bytes += 4;
        if (!bytes || n == 15)
            return 0;
        moved = up ? r[n] + bytes : r[n] - bytes;
        a = (up ? r[n] : moved) + (pre == up ? 4 : 0);
        *at = a;
        for (i = 0; i < 16; i++)
            if (op >> i & 1) {
                if (load)
                    got[i] = get(a);
                else
                    put(a, i == 15 ? pc + 8 : r[i]);
                a += 4;
            }
        r[15] = pc + 4;
        if (back)
            r[n] = moved;
        if (load)
            for (i = 0; i < 16; i++)
                if (op >> i & 1)
                    r[i] = got[i];
        if (load && op >> 15 & 1) { /* a jump: bit 0 is the instruction set */
            *cpsr = (*cpsr & ~0x20u) | (r[15] & 1) << 5;
            r[15] &= ~1u;
        }
        return 1;
    }
    return 0;
}

static void on_bus(int sig, siginfo_t *info, void *context)
{
    mcontext_t *const m = &((ucontext_t *)context)->uc_mcontext;
    u32 pc = m->arm_pc, at = 0, r[16], cpsr = m->arm_cpsr;
    if (info->si_code == BUS_ADRALN && !(cpsr & 0x20)) {
        memcpy(r, &m->arm_r0, sizeof r); /* arm_r0 to arm_pc lie in order */
        if (fix(r, &cpsr, &at)) {
            memcpy(&m->arm_r0, r, sizeof r);
            m->arm_cpsr = cpsr;
            if (__sync_add_and_fetch(&s_done, 1) <= 4) {
                char line[96];
                const int len = snprintf(line, sizeof line, "[align] unaligned access at 0x%x done for the game (pc 0x%x)\n", at, pc);
                if (write(2, line, len) < 0) { }
            }
            return;
        }
    }
    if ((s_before.sa_flags & SA_SIGINFO) && s_before.sa_sigaction)
        s_before.sa_sigaction(sig, info, context);
    else if (s_before.sa_handler != SIG_DFL && s_before.sa_handler != SIG_IGN)
        s_before.sa_handler(sig);
    else
        signal(sig, SIG_DFL); /* the instruction runs again and ends the game */
}

__attribute__((constructor)) static void align_start(void)
{
    struct sigaction mine;
    memset(&mine, 0, sizeof mine);
    mine.sa_sigaction = on_bus;
    mine.sa_flags = SA_SIGINFO | SA_RESTART;
    sigemptyset(&mine.sa_mask);
    sigaction(SIGBUS, &mine, &s_before);
}
