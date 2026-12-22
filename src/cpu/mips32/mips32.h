// license:BSD-3-Clause

#pragma once

#include <stdint.h>

enum {
	MIPS32_EXC_INT  = 0,
	MIPS32_EXC_ADEL = 4,
	MIPS32_EXC_ADES = 5,
	MIPS32_EXC_IBE  = 6,
	MIPS32_EXC_DBE  = 7,
	MIPS32_EXC_SYS  = 8,
	MIPS32_EXC_BP   = 9,
	MIPS32_EXC_RI   = 10,
	MIPS32_EXC_CPU  = 11,
	MIPS32_EXC_OV   = 12,
	MIPS32_EXC_TR   = 13
};

enum { MIPS32_HOOK_DELIVER = 0, MIPS32_HOOK_SKIP = 1, MIPS32_HOOK_STOP = 2 };

typedef struct mips32_state mips32_state;

#define MIPS32_REGIONS 4

/* fast_run skips idle loops (loop_skip in mips32.c); undefine to run them */
#define MIPS32_IDLE_LOOPS

#if defined(_MSC_VER)
#define MIPS32_ALIGN64 __declspec(align(64))
#elif defined(__GNUC__) || defined(__clang__)
#define MIPS32_ALIGN64 __attribute__((aligned(64)))
#else
#define MIPS32_ALIGN64
#endif

/* physical memory served directly, without the bus callbacks; wr NULL = read-only (writes go to the bus) */
typedef struct mips32_region {
	uint32_t base, size;
	const uint8_t *rd;
	uint8_t *wr;
} mips32_region;

typedef struct mips32_bus {
	void *ctx;
	uint32_t (*read)(void *ctx, uint32_t pa, int size, int fetch, int *err);
	void (*write)(void *ctx, uint32_t pa, uint32_t data, int size, int *err);
	int (*exc_hook)(void *ctx, mips32_state *s, int exccode);
	void (*irq_taken)(void *ctx, int vector);
	/* the true bits of an uncertain read (mips32_uncertain), in the read's value; 1 when known (always with wait) */
	int (*settle)(void *ctx, uint32_t token, int wait, uint32_t *bits);
} mips32_bus;

/* Translated blocks (mips32jit.cpp). A block runs the instructions from its address on the current register set and
   the state, as fast_run would, and returns the cycles it took << 32 | the address to go on at; cyc is the most it can
   take, fn NULL where nothing translates. mips32_run uses them from a block's start while a whole block fits. */
typedef uint64_t (*mips32_jfn)(uint32_t *regs, mips32_state *s);
typedef struct mips32_jblk { mips32_jfn fn; uint32_t cyc; } mips32_jblk;
typedef struct mips32_jit_mem { uint32_t ram_size, flash_pa, flash_size; } mips32_jit_mem;
typedef const mips32_jblk *(*mips32_jit_fn)(void *jit, uint32_t pc, const uint8_t *code, uint32_t nwords, const mips32_jit_mem *m);

/* fast_run's data first, in as few cache lines as it fits (checked in mips32.c): its scalars in line 0, the region
   table and what mips32_run checks between fast_run calls in lines 1-2, then the register sets, aligned so that each takes exactly two lines */
struct mips32_state {
	uint32_t pc, npc, hi, lo;
	int delay;
	int dslot;                    /* direct region of the last fast load */
	int wslot;                    /* direct region of the last fast store, -1 none */
	uint32_t status, srsctl;
	/* instructions come from fbase + pc for pc - fva aligned and below 4 * fwords; fwords 0 none */
	uint32_t fva, fwords;
	uint64_t cycles;
	uintptr_t fbase;
	mips32_region region[MIPS32_REGIONS];
	uint64_t c0, ti_at;           /* instruction start; Timer fires at ti_at */
	int irq_chk;                  /* interrupt state may have changed */
	int waiting;
	int prov;                     /* a register awaits bus.settle (prov_* below) */
	int stop;
	MIPS32_ALIGN64 uint32_t gpr[8][32];
	uint32_t cur_pc, skip_pc;
	int cur_delay;
	int llbit;
	int shadow_sets;
	uint32_t cause, epc, errorepc, badvaddr, count, compare, ebase;
	uint32_t intctl, srsmap, hwrena, config0, prid;
	int count_half;
	int eic_ripl, eic_vector, eic_srs;
	mips32_bus bus;
	uint64_t count_at;            /* count/count_half hold Count at count_at */
	unsigned exc_seq;             /* exceptions taken */
	/* a register whose bits prov_mask await bus.settle; readers wait for them */
	int prov_kind;
	unsigned prov_set, prov_reg, prov_gen, prov_n;
	uint32_t prov_v, prov_mask, prov_tok, unc, unc_tok;
	/* the instructions ahead of that register's load that are known not to read it, the last one writing it whole
	   (prov_scan): fast_run may run them. pr_end: the cycle count after the last, 0 none; for prov_gen pr_gen, while
	   exc_seq is pr_seq */
	uint64_t pr_end;
	unsigned pr_gen, pr_seq;
	/* the translator (mips32_jit): blocks by address for the program at kseg0 address jva, jsize bytes at jcode; the
	   RAM (physical 0) and that program's memory as a block's loads and stores reach them */
	void *jit;
	mips32_jit_fn jit_build;
	const mips32_jblk **jtab;
	const uint8_t *jcode, *jflash;
	uint8_t *jram;
	uint32_t jva, jsize;
	mips32_jit_mem jmem;
#ifdef MIPS32_IDLE_LOOPS
	/* idle loops (fast_run): the last taken backward branch's target, its cycle and registers, stores that changed memory */
	uint32_t lp_head, lp_state, lp_wr, lp_wr0;
	uint64_t lp_cyc, lp_len;
	uint32_t lp_gpr[32], lp_hi, lp_lo;
#endif
};

void mips32_init(mips32_state *s, const mips32_bus *bus, int shadow_sets, uint32_t prid);
void mips32_reset(mips32_state *s);
void mips32_direct(mips32_state *s, int slot, uint32_t base, uint32_t size, const uint8_t *rd, uint8_t *wr);
/* translate the program in direct region code_slot, mapped at kseg0 address va, with the RAM in ram_slot (physical 0);
   tab: one zeroed entry per instruction word, kept by the caller; jit NULL: none */
void mips32_jit(mips32_state *s, void *jit, mips32_jit_fn build, const mips32_jblk **tab, uint32_t va, int code_slot, int ram_slot);
int mips32_run(mips32_state *s, int cycles);
uint32_t *mips32_regs(mips32_state *s);
void mips32_uncertain(mips32_state *s, uint32_t mask, uint32_t token); /* from bus.read: bits of this read not known yet */
void mips32_settle(mips32_state *s);                                   /* a register not known yet gets its bits */
void mips32_set_eic(mips32_state *s, int ripl, int vector, int srs);
int mips32_timer_irq(const mips32_state *s);
int mips32_soft_irq(const mips32_state *s);
int mips32_translate(const mips32_state *s, uint32_t va, uint32_t *pa);
uint32_t mips32_get_cp0(const mips32_state *s, int reg, int sel);
unsigned mips32_dasm(char *buf, uint32_t pc, uint32_t op);
