// license:BSD-3-Clause

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* the ROM Spin interpreter's polling loops sleep like PASM polling loops (p8x32a_spin); undefine to run them */
#define P8X32A_SPIN_LOOPS

#define P8X32A_NEVER 0xFFFFFFFFFFFFFFFFull
#define P8X32A_PEND_COG(n) (1u << (n))       /* pend_what: cog n's OUTA or DIRA */
#define P8X32A_PEND_CTR(j) (1u << (8 + (j))) /* pend_what: counter j (2 * cog + 0 for A, 1 for B) */

typedef struct p8x32a_bus {
	void *ctx;
	uint32_t (*pins_in)(void *ctx, uint64_t t);
	uint64_t (*pins_next)(void *ctx, uint64_t t); /* next input edge, or P8X32A_NEVER */
	void (*pins_out)(void *ctx, uint64_t t, uint32_t out, uint32_t dir);
	void (*cog_start)(void *ctx, uint64_t t, int cog, uint32_t ptr);
	void (*clkset)(void *ctx, uint64_t t, uint8_t cfg);
	void (*log)(void *ctx, const char *msg);
	void (*ctr_state)(void *ctx, uint64_t t, int cog, int ctr, uint32_t ctr_reg, uint32_t frq); /* ctr: 0 = A, 1 = B */
	uint32_t pure_in; /* inputs that change only at pins_next edges */
	void (*lazy)(void *ctx, uint64_t t, uint32_t mask, uint32_t out, uint32_t dir); /* from t the lazy cog owns mask */
	void (*lazy_pins)(void *ctx, uint64_t t, uint32_t out, uint32_t dir);   /* the lazy cog's pins changed */
	/* The lazy cog may run on a chip of its own, on another thread (p8x32a_lazy_give and the functions after it):
	   away_start: 1 if the host took it; away_write: a hub write at h that changed bytes; away_until: it may run
	   to t; away_back: the host waits for it and gives it back with p8x32a_lazy_take */
	int (*away_start)(void *ctx);
	void (*away_write)(void *ctx, unsigned a, unsigned sz, uint32_t v, uint64_t h);
	void (*away_until)(void *ctx, uint64_t t);
	void (*away_back)(void *ctx);
	/* optional: a run of changes of one pin alone, one of clock_out, a counter's output: pins_clock(pin, n, out, dir) for
	   n pins_out calls, out and dir as after the last; pins_peek(n): the inputs in clock_in as they would read after n
	   further changes of that pin, -1 if the device cannot tell without them */
	void (*pins_clock)(void *ctx, uint32_t pin, unsigned n, uint32_t out, uint32_t dir);
	int (*pins_peek)(void *ctx, unsigned n);
	uint32_t clock_out, clock_in, clock_dev; /* clock_dev: every pin that device looks at or drives */
	uint32_t const_in, const_val; /* inputs whose level from outside never changes, and that level */
	/* optional: a serial output only one device watches (p8x32a.c, "byte sender"; p8x32a_link sets the pins). link: byte
	   v's edges at times in (from, to], t being the slot of its hub read (P8X32A_LINK_...) */
	void (*link)(void *ctx, uint64_t t, uint8_t v, uint64_t from, uint64_t to);
	/* optional: whole bytes from the clocked device (p8x32a.c, "byte reader"). clock_bytes: how many of the next n bytes
	   it can tell without being clocked, into v (0 also when it is not between two bytes); clock_run: n changes of
	   clock_out, which pins_out does not hear of */
	int (*clock_bytes)(void *ctx, uint8_t *v, int n);
	void (*clock_run)(void *ctx, unsigned n);
	void (*pins_home)(void *ctx, uint32_t mask, uint32_t out); /* link's or clock_run's pins as they stand: pins_out takes over again */
	uint32_t link_clock, link_data, link_watch; /* link_watch: every pin the device looks at */
} p8x32a_bus;

/* a byte of the byte sender, in clock cycles from the slot of its hub read: data goes low at ZERO; bit 7 is out at
   DATA, bit 7 - k (k > 0) at RISE + 4 * k - 2; the clock rises at RISE + 4 * k and falls two cycles later */
#define P8X32A_LINK_ZERO 5
#define P8X32A_LINK_DATA 9
#define P8X32A_LINK_RISE 19
#define P8X32A_LINK_LEN  64

typedef struct p8x32a_reg {
	uint32_t prev, cur;
	uint64_t at;
} p8x32a_reg;

typedef struct p8x32a_cog {
	uint32_t ram[512];
	uint32_t ptr, ix, nix, i, s, d;
	uint16_t p, px;
	uint8_t c, z, cancel, run, cond, pad[3]; /* pad: snapshots are compared with memcmp */
	int ev;
	uint64_t ev_t, t0, latch, disable_at, restart_at;
	p8x32a_reg outa, dira;
	uint32_t ctr[2], frq[2], phs[2], vcfg, vscl;
	uint64_t phs_t[2];
	uint32_t ctr_old[2], frq_old[2], phs_old[2];
	uint64_t phs_t_old[2], ctr_at[2];
	uint32_t ctr_seen[2], frq_seen[2];
} p8x32a_cog;

#define P8X32A_PAT 32
#define P8X32A_SNAP (sizeof(p8x32a_cog) - offsetof(p8x32a_cog, ptr))

/* a cog polling in a loop: a recorded iteration replays while its inputs stay the same */
typedef struct p8x32a_loop {
	uint8_t state, edge, dirty, hub, spin; /* spin: a Spin loop (p8x32a_spin) */
	uint16_t head, edge_head, nins, nins0;
	uint64_t head_t, edge_t, period, t0;
	int nsnap, nin, nhub;
	uint32_t in_mask[4], in_val[4], hub_v[4], wake;
	uint16_t hub_a[4];
	uint8_t hub_n[4];
	uint64_t snap_t[P8X32A_PAT];
	unsigned char snap[P8X32A_PAT][P8X32A_SNAP];
} p8x32a_loop;

#ifdef P8X32A_SPIN_LOOPS
/* A Spin loop: the ROM interpreter repeating bytecodes that change nothing, recorded per event like p8x32a_loop, with
   the cog RAM at the start and the register writes after it */
#define P8X32A_SPIN_EV 512   /* events per iteration */
#define P8X32A_SPIN_LOG 1024 /* register writes per iteration */
#define P8X32A_SPIN_HUB 32   /* hub locations read or written */
#define P8X32A_SPIN_SEEN 16  /* bytecode addresses remembered while searching */
typedef struct p8x32a_spin {
	uint32_t ram0[512];
	uint32_t log_v[P8X32A_SPIN_LOG];
	uint16_t log_r[P8X32A_SPIN_LOG], log_e[P8X32A_SPIN_LOG]; /* register, event after which it holds log_v */
	int nlog, nhub, nseen;
	unsigned skip, fails;   /* fetches not looked at after a recording failed; failures in a row */
	uint16_t head;
	uint16_t hub_a[P8X32A_SPIN_HUB];
	uint8_t hub_n[P8X32A_SPIN_HUB];
	uint32_t hub_v[P8X32A_SPIN_HUB];
	uint16_t seen[P8X32A_SPIN_SEEN];
	uint64_t snap_t[P8X32A_SPIN_EV];
	unsigned char snap[P8X32A_SPIN_EV][P8X32A_SNAP];
} p8x32a_spin;
#endif

/* Translated runs of a cog's local instructions (p8x32ajit.cpp). fn runs a block and its successors, returns the
   instruction count and updates st as run_local would. A block ends after a taken jump or before a slot whose word
   no longer fits P8X32A_JDYN. */
#define P8X32A_JMAX 32
#define P8X32A_JDYN 0x3FFFFu /* S and D fields: a slot differing only here is read at run time */

typedef struct p8x32a_jblk p8x32a_jblk;
struct p8x32a_jst;

/* the block at a cog address as seen by a block exit: entry, first word under mask, length (~0: none) */
typedef struct p8x32a_jlink {
	const void *body;
	uint32_t word, mask, len, part; /* part: a lazy cog's block */
	uint32_t (*fn)(struct p8x32a_jst *st); /* its entry from run_local */
} p8x32a_jlink;

typedef struct p8x32a_jst {
	uint32_t *ram;
	const uint8_t *code; /* bit s: slot s is a fixed word of a block */
	p8x32a_jblk **tab;   /* the cog's blocks by address */
	const p8x32a_jlink *link; /* and their links */
	p8x32a_loop *loop;
	uint64_t t2;
	uint32_t budget, ix, fl, pc, px, nix, jmp, jc, edge, w, s, d; /* fl: Z bit 0, C bit 1; rest: last instruction */
	uint32_t inv, inv_old; /* 0, or the changed code slot + 1 and its old word; ~0: several */
	uint32_t on;           /* a lazy cog's OUTA writes (ot/ov) */
	uint64_t *ot;
	uint32_t *ov;
	uint64_t tl, slot;     /* lazy cog: last start time allowed; first hub slot */
	uint64_t latch;        /* slot of the last hub read run, 0 if none */
	const uint8_t *hub;
	const uint8_t *jmap;   /* p8x32a.jmap: a block stops before reading a journalled long */
	uint32_t par;
	/* a block's closing hub op runs inline via hubfn when event_run would run it now (h <= t, key below lim,
	   latch + 5 < dis, *pgen == gen); else the block stops before it with hiss = 1 */
	uint64_t t, lim, dis, hlatch;
	const unsigned *pgen;
	unsigned gen, n, hiss, hs, hd, hi;
	uint32_t (*hres)(struct p8x32a_jst *st); /* with hiss: resume entry */
	void *chip;
	uint32_t (*hubfn)(struct p8x32a_jst *st);
	uint64_t *pnow;        /* p8x32a.now */
	uint32_t ca, csz;      /* test builds: chkfn checks a hub read */
	void (*chkfn)(struct p8x32a_jst *st);
	/* a block's read of INA at hlatch through the mask hd: 1 with the pins in hs if event_run would run it now,
	   0 if it must wait (the block stops before it) */
	uint32_t (*inafn)(struct p8x32a_jst *st);
	/* a block's write to a register $1F4 to $1FF at hlatch: evfn 1 if event_run would run the instruction now, 0
	   if it must wait (the block stops before it); then spwfn with the register in hd and the value in hs */
	uint32_t (*evfn)(struct p8x32a_jst *st);
	uint32_t (*spwfn)(struct p8x32a_jst *st);
} p8x32a_jst;
#define P8X32A_JOUT 256 /* the OUTA writes a run of blocks may leave */
#define P8X32A_JN 64    /* journal entries */
#ifndef P8X32A_LZH
#define P8X32A_LZH 8    /* a lazy cog's pin changes after its catch-up end (at most 2) */
#endif

struct p8x32a_jblk {
	uint32_t (*fn)(p8x32a_jst *st);
	const void *body; /* entry for a block reached from another */
	unsigned len, valid, part; /* part: a lazy cog's block, stops at its budget */
	uint32_t words[P8X32A_JMAX], dyn; /* dyn bit k: slot k is read at run time */
};

/* translate the run at cog address a; var[k]: bits slot k has changed in; outa: record OUTA writes (lazy cog) */
typedef p8x32a_jblk *(*p8x32a_jit_fn)(void *jit, p8x32a_jblk *old, unsigned a, uint32_t ix, const uint32_t *ram, const uint32_t *var, int outa);

/* The Spin runner (p8x32a_spin.inc): a cog running the ROM's Spin interpreter is run bytecode by bytecode in C, with
   the interpreter itself as the referee: it runs a bytecode once on the plain path while its events are logged, the
   handler is run against that log, and only what the log proved is used. */
#define P8X32A_SP_LOG 256   /* events of one bytecode that can be logged */
#define P8X32A_SP_SITES 24  /* event sites of a handler; 0 and the last three are ways to the next fetch */
#define P8X32A_SP_ROWS 768
typedef struct p8x32a_spev {
	uint8_t kind, sz;
	uint16_t k;             /* instruction slots since the last hub access (or the fetch) */
	uint32_t a, v;
} p8x32a_spev;

/* what is known of one bytecode (and sub-opcode): the slots between its events, site to site */
typedef struct p8x32a_sprow {
	uint32_t key;           /* opcode | (sub-opcode + 1) << 8 */
	uint8_t st, why;        /* st: 0 not proven, 1 proven, 2 failed (why, at), 3 no handler */
	uint16_t at;
	uint32_t n, used;       /* times proven; times run */
	uint16_t k[P8X32A_SP_SITES][P8X32A_SP_SITES];
} p8x32a_sprow;

/* A read the runner made ahead of the other cogs (p8x32a_spin.inc, "reads ahead"): the runner's state as it was with
   that read issued, to come back to if another cog writes the long before the read's time */
#define P8X32A_SP_AHEAD 16  /* reads ahead a cog may have open */
#define P8X32A_SP_AHEV 12   /* events of the bytecode so far that such a read may have behind it */
typedef struct p8x32a_spck {
	uint64_t h, lat, base, flat;
	uint32_t reg[6], reg0[6], v[8];
	p8x32a_sprow *row;
	uint32_t ha;
	uint16_t nev, hk;
	uint8_t op, step, prev, end, fetching, hsz, hsite, over;
	p8x32a_spev ev[P8X32A_SP_AHEV];
} p8x32a_spck;

typedef struct p8x32a_sp {
	uint8_t rec;            /* the recorder: 1 armed at a pending fetch, 2 logging */
	uint8_t op, step, prev, dry, over, end, fetching;
	uint8_t hsz, hwr, hsite;
	uint16_t nev, rec_kend, di, hk;
	p8x32a_spev *ev;        /* this bytecode's events so far (the runner's, then the recorder's) */
	p8x32a_sprow *row;
	uint32_t reg[6], reg0[6]; /* dcall, pbase, vbase, dbase, pcurr, dcurr ($1EA to $1EF); reg0: at the fetch */
	uint32_t v[8];          /* a handler's values across its events */
	uint32_t ha, hv, hq;    /* the event issued: address, value written; hq: value read */
	uint64_t flat, base, lat, rec_t0; /* the fetch's hub slot; start of the first slot after the last access; the issued access's slot */
	uint64_t t, lim;
	unsigned gen;
	unsigned nah;           /* reads ahead open */
	uint64_t ah_end;        /* this turn's reads ahead reach no later */
	p8x32a_spev evs[P8X32A_SP_LOG];
	p8x32a_spck ah[P8X32A_SP_AHEAD];
} p8x32a_sp;

/* a decoded instruction word, valid while word matches the instruction being run */
typedef struct p8x32a_dec {
	uint32_t word;
	uint16_t src, dst;
	uint8_t kind, fl, cond, jh; /* jh: a hub op a block may end with */
} p8x32a_dec;

#define P8X32A_SR_BYTES 4   /* bytes the byte reader takes in one event */

#define P8X32A_PA_READS 64 /* pin reads a cog may have made ahead */

typedef struct p8x32a {
	p8x32a_bus bus;
	uint8_t hub[65536];
	p8x32a_cog cog[8];
	uint8_t cog_e, lock_e, lock_state, cfg, sys_q, sys_c;
	uint64_t now, horizon, flushed, slot_base;
	uint64_t pend[40];
	uint32_t pend_pins[40], pend_what[40]; /* pins and registers a pending point changes */
	int npend;
	uint32_t last_out, last_dir;
	uint32_t logged;
	int stop;
	int ctr_ok;
	uint64_t ctr_from, ctr_nt;
	uint16_t nco_mask, nco_ok;  /* counters (2 * cog + ctr) in an NCO mode; cached next changes */
	uint8_t nco_n, nco_list[16];
	int pins_ok; /* reg_out .. nco_lvl are current */
	uint32_t reg_out, reg_dir, cog_dir[8], cog_out[8], nco_lvl[16];
	uint64_t nco_from[16], nco_nt[16];
	uint8_t sleepers;
	uint8_t waiters;            /* cogs in WAITPEQ/WAITPNE (bit n); a bit may outlive its wait */
	uint8_t lz_on, lz, lz_nh;   /* the lazy cog; its pending pin changes */
	uint8_t lz_away;            /* it runs on another chip (bus.away_start) */
	uint32_t lz_wait_away;      /* cycles it stays home after it was called back, doubling when called back soon */
	uint64_t lz_back, lz_went;  /* when it may go again; when it went */
	uint32_t lazy_ok;           /* pins a lazy cog may drive; 0 = none */
	uint32_t lz_pins, lz_out, lz_hout[P8X32A_LZH];
	p8x32a_reg lz_reg;          /* the lazy cog's OUTA */
	uint64_t lz_at, lz_to, lz_evt, lz_ht[P8X32A_LZH], lz_try[8]; /* lz_evt: its next event */
	uint32_t lz_wait[8];
	uint64_t lazies;            /* lazy cogs entered */
	/* journal: other cogs' hub writes the lazy cog has not reached, with the bytes replaced */
	uint8_t jn, jn_off;         /* entries; jn_off: journal disabled */
	uint8_t jn_sz[P8X32A_JN], jn_old[P8X32A_JN][4];
	uint16_t jn_a[P8X32A_JN];
	uint64_t jn_t[P8X32A_JN];
	uint8_t jmap[2048];         /* bit a / 4: hub long a has an entry */
	uint64_t jn_full, jn_writes;/* catch-ups forced by a full journal; entries made */
	unsigned sched_gen; /* bumped when one cog changes another's next event */
	uint64_t sleeps; /* idle loops entered */
	p8x32a_loop loop[8];
#ifdef P8X32A_SPIN_LOOPS
	uint64_t spin_sleeps; /* of them Spin loops */
	uint8_t watch[2048]; /* bit a / 4: a sleeper reads or writes hub long a */
	p8x32a_spin spin[8];
#endif
	p8x32a_dec dec[8][512];
	p8x32a_jit_fn jit_build;    /* NULL: no translation */
	void *jit;
	p8x32a_jblk *jblk[8][512];
	p8x32a_jlink jlink[8][512];
	/* resume entry of the block that issued cog n's pending hub op; valid while jep[n] == jres_ep[n] */
	uint32_t (*jres[8])(p8x32a_jst *st);
	uint32_t jres_i[8];
	unsigned jres_px[8], jres_ep[8], jep[8];
	uint32_t jvar[8][512];
	uint64_t jit_refused;       /* lookups left to the interpreter */
	uint8_t jcode[8][64];
	uint64_t jot[P8X32A_JOUT];
	uint32_t jov[P8X32A_JOUT];
	uint8_t sp_on;              /* the Spin runner: 0 off, 1 log every bytecode, 2 run what is proven */
	uint8_t spinrun;            /* bit n: the runner has cog n */
	unsigned sp_verify, sp_vc;  /* every sp_verify-th bytecode goes through the interpreter again (0: none) */
	uint16_t sp_nrow;
	uint16_t sp_idx[4096];      /* row + 1 by hash of its key */
	uint64_t sp_run, sp_lle, sp_deopt, sp_inexact; /* bytecodes run by handlers; left to the interpreter; given back midway; faults */
	/* Pin reads ahead (p8x32a.c, "pins ahead"): cogs that read a pin ahead of the others' events, each cog as it was
	   before the first such read, the time of its last; every pin a DIRA write has ever named since the reset */
	uint8_t pa_on, pa, pa_redo; /* pa_redo: put back, to go over the reads that stand again */
	uint32_t dira_ever, pa_m[8]; /* the pins that decide what the cog read */
	uint64_t pa_t[8];
	p8x32a_cog pa_cog[8];
	uint8_t pa_nr[8], pa_ir[8]; /* its reads, by time and value: how many, and the next one a repetition takes */
	uint64_t pa_rt[8][P8X32A_PA_READS];
	uint32_t pa_rv[8][P8X32A_PA_READS];
	unsigned pa_test, pa_n;     /* test: at every pa_test-th turn one is put back for no reason */
	uint64_t pa_runs, pa_undone, pa_faults;
	unsigned sp_window;         /* reads ahead: how many clock cycles past its turn's start a cog may read (0: none) */
	unsigned sp_nah;            /* reads ahead open, all cogs */
	uint8_t sp_ahl[8192];       /* by long of hub RAM: reads ahead open on it */
	uint64_t sp_ahead, sp_redo, sp_redo_last; /* reads made ahead; taken back for another cog's write; for a bytecode left to the interpreter */
	p8x32a_sp sp[8];
	p8x32a_sprow sp_row[P8X32A_SP_ROWS];
	struct { p8x32a_sprow *row; uint16_t k; uint8_t prev, site; } sp_note[160]; /* slots a proof found, kept if it holds */
	uint16_t sp_nnote;
	void *sp_dump;              /* test: FILE the logs go to */
	/* The byte sender (p8x32a.c): cog lk_cog is lk_n bytes past the state its registers hold; the last two bytes, the
	   slot of the last one's hub read, and up to when its edges have gone to bus.link */
	uint32_t lk_pins;           /* 0: none to look for */
	uint8_t lk_on, lk_cog, lk_replay, lk_b, lk_b1;
	uint32_t lk_n, lk_left;
	uint64_t lk_t, lk_sent;
	/* The byte reader (p8x32a.c): cog sr_cog's turns of its loop from the one at sr_t, at cog address sr_a, sr_n bytes;
	   the registers it changed, as they were; edges sent to bus.clock_run */
	uint8_t sr_ok, sr_on, sr_cog, sr_n, sr_c, sr_b[P8X32A_SR_BYTES];
	uint16_t sr_a, sr_end;
	uint32_t sr_x, sr_y, sr_z, sr_sent;
	uint64_t sr_t, sr_t1, sr_bytes; /* sr_t1: the first movi FRQA */
	unsigned lk_test, lk_k;     /* test: at every lk_test-th event such a cog is put back for no reason */
	uint64_t lk_bytes, lk_homes;/* bytes sent; times the cog went back to the plain path */
} p8x32a;

void p8x32a_init(p8x32a *p, const p8x32a_bus *bus);
void p8x32a_spin_runner(p8x32a *p, int mode, unsigned verify); /* the Spin runner: 0 off, 1 observe, 2 run */
/* on: cogs read pins ahead of the other cogs where the bus says what they are (clock_in, const_in); test: see pa_test */
void p8x32a_pins_ahead(p8x32a *p, int on, unsigned test);
/* window > 0: a runner cog reads hub RAM up to that many clock cycles ahead of the other cogs; a write to a long read
   ahead, at a time before the read's, takes the cog back to that read (exact: the read is then made in its turn) */
void p8x32a_spin_ahead(p8x32a *p, unsigned window);
void p8x32a_spin_report(const p8x32a *p, void *file);           /* what it knows, as text (FILE *) */
/* The lazy cog on a chip of its own. give: away becomes a copy of p with only that cog to run, its own bus (lazy_pins)
   and translator (again: the same cog as at the last give, away keeps the blocks it translated); put / until: what p's away_write / away_until were told, in that order, on away's thread;
   take: its state comes back to p (away must have done all it was given) */
void p8x32a_lazy_give(const p8x32a *p, p8x32a *away, const p8x32a_bus *bus, void *jit, p8x32a_jit_fn jit_build, int again);
void p8x32a_lazy_put(p8x32a *away, unsigned a, unsigned sz, uint32_t v, uint64_t h);
void p8x32a_lazy_until(p8x32a *away, uint64_t t);
void p8x32a_lazy_take(p8x32a *p, const p8x32a *away);
void p8x32a_link(p8x32a *p, uint32_t clock, uint32_t data, uint32_t watch); /* bus.link's pins */
void p8x32a_byte_reader(p8x32a *p, int on);

/* A byte reader's loop may begin at cog address a: the address of its movi FRQA, #$40, or 0. The translator ends a block before it */
#define P8X32A_SR_FIRST 0xA0FFF800u /* mov PHSA, #0 */
static inline unsigned p8x32a_sr_at(const uint32_t *ram, unsigned a)
{
	uint32_t w;
	if (a > 0x1DC || ram[a] != P8X32A_SR_FIRST) return 0;
	w = ram[a + 1];
	if (w == 0x58FFF440u) return a + 1;
	return (w & 0xFFFC0000u) == 0xE87C0000u && (w & 511) <= 0x1DC && ram[w & 511] == 0x58FFF440u ? w & 511 : 0; /* tjnz flag, #b */
}

/* the devices have every edge up to now; home: the byte sender's and the byte reader's cogs are on the plain path too */
void p8x32a_bytes_sync(p8x32a *p, int home);
void p8x32a_reset(p8x32a *p, uint64_t t);
void p8x32a_run_until(p8x32a *p, uint64_t t);
uint32_t p8x32a_pins(p8x32a *p, uint64_t t, uint32_t *dir);
uint8_t p8x32a_hub_at(const p8x32a *p, uint32_t a, uint64_t t); /* hub RAM as the lazy cog reads it at t */

#ifdef __cplusplus
}
#endif
