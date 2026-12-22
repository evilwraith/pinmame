// license:BSD-3-Clause

/* The Spin runner. Included by p8x32a.c.

   A cog that runs the ROM's Spin interpreter spends its time between hub accesses in a few dozen instructions of that
   interpreter, and every hub access is a trip through the scheduler. Here such a cog is run bytecode by bytecode in C:
   a handler per bytecode makes the same hub accesses at the same cycles, and nothing is emulated between them.

   The interpreter itself is the referee. What a bytecode means follows spinsim's spininterp.c (Dave Hein, MIT
   licence). When its hub accesses fall is not written down here at all: a bytecode not yet known is run once by the
   interpreter on the plain path (LOOP_LEARN) while its events are logged with the instruction slots between them;
   the handler is then run dry against that log, event for event, and must end with the cog's registers. Only what
   such a proof has shown is used, a handler that fails one is never used, and every sp_verify-th bytecode goes
   through the interpreter and the proof again. A cog can be given back to the interpreter at any event: its state
   at the bytecode's fetch is restored and the accesses made so far are run through the interpreter once more. */

enum { SPE_RD, SPE_WR, SPE_CNT, SPE_OTHER };
enum { SPR_DCALL, SPR_PBASE, SPR_VBASE, SPR_DBASE, SPR_PCURR, SPR_DCURR }; /* cog registers $1EA to $1EF */
#define SP_REG0 0x1EA
#define SP_END1 (P8X32A_SP_SITES - 3) /* further ways to the next fetch, beside site 0 */
#define SP_KNONE 0xFFFFu

typedef int (*sp_fn)(p8x32a *p, int n, p8x32a_sp *x);
static sp_fn sp_handler[256];
static int sp_leave(p8x32a *p, int n, int learn);

static p8x32a_sprow *sp_row(p8x32a * const p, const unsigned op, const unsigned sub)
{
	const uint32_t key = op | sub << 8;
	unsigned h = (key * 2654435761u) >> 20;
	p8x32a_sprow *r;
	for (;; h++) {
		const unsigned i = p->sp_idx[h & 4095];
		if (!i) break;
		if (p->sp_row[i - 1].key == key) return &p->sp_row[i - 1];
	}
	if (p->sp_nrow == P8X32A_SP_ROWS) return NULL;
	r = &p->sp_row[p->sp_nrow++];
	memset(r, 0, sizeof(*r));
	memset(r->k, 0xFF, sizeof(r->k));
	r->key = key;
	p->sp_idx[h & 4095] = p->sp_nrow;
	return r;
}

/* ---- the recorder: the interpreter runs one bytecode on the plain path ---- */

static void sp_rec_add(p8x32a * const p, const int n, const unsigned kind, const unsigned sz, const uint64_t t0, const uint32_t a, const uint32_t v)
{
	p8x32a_sp * const x = &p->sp[n];
	p8x32a_spev *e;
	if (x->nev == P8X32A_SP_LOG) { x->over = 1; return; }
	e = &x->ev[x->nev++];
	e->kind = (uint8_t)((t0 < x->base || ((t0 - x->base) & 3) || (t0 - x->base) / 4 >= SP_KNONE) ? SPE_OTHER : kind);
	e->sz = (uint8_t)sz;
	e->k = (uint16_t)((t0 - x->base) / 4);
	e->a = a;
	e->v = v;
}

#include <stdio.h>
static void sp_rec_dump(p8x32a * const p, const int n)
{
	static const char * const nm[] = { "R", "W", "CNT", "OTHER" };
	const p8x32a_sp * const x = &p->sp[n];
	FILE * const f = (FILE *)p->sp_dump;
	unsigned k;
	fprintf(f, "cog %d op %02x regs", n, x->op);
	for (k = 0; k < 6; k++) fprintf(f, " %x", (unsigned)x->reg0[k]);
	fprintf(f, " ->");
	for (k = 0; k < 6; k++) fprintf(f, " %x", (unsigned)p->cog[n].ram[SP_REG0 + k]);
	fprintf(f, " |");
	for (k = 0; k < x->nev; k++) {
		const p8x32a_spev * const e = &x->ev[k];
		if (e->kind <= SPE_WR) fprintf(f, " %u:%s%u[%x]=%x", e->k, nm[e->kind], e->sz, (unsigned)e->a, (unsigned)e->v);
		else fprintf(f, " %u:%s(%x)", e->k, nm[e->kind], (unsigned)e->v);
	}
	fprintf(f, " | end %u%s\n", x->rec_kend, x->over ? " (log full)" : "");
}

/* a slot count the proof under way found: as known, or kept until the proof holds; 0 if it contradicts */
static int sp_note(p8x32a * const p, p8x32a_sprow * const row, const unsigned prev, const unsigned site, const unsigned k)
{
	unsigned i;
	if (row->k[prev][site] != SP_KNONE) return row->k[prev][site] == k;
	for (i = 0; i < p->sp_nnote; i++)
		if (p->sp_note[i].row == row && p->sp_note[i].prev == prev && p->sp_note[i].site == site) return p->sp_note[i].k == k;
	if (p->sp_nnote == sizeof(p->sp_note) / sizeof(p->sp_note[0])) return 0;
	p->sp_note[p->sp_nnote].row = row;
	p->sp_note[p->sp_nnote].prev = (uint8_t)prev;
	p->sp_note[p->sp_nnote].site = (uint8_t)site;
	p->sp_note[p->sp_nnote++].k = (uint16_t)k;
	return 1;
}

static int sp_dry_fail(p8x32a_sp * const x, const unsigned why)
{
	if (x->row && x->row->st != 2) { x->row->st = 2; x->row->why = (uint8_t)why; x->row->at = x->di; }
	x->dry = 2;
	return 2;
}

/* a handler's event in a proof: it must be the next one logged; a read takes the logged value */
static int sp_dry_ev(p8x32a * const p, p8x32a_sp * const x, const unsigned site, const unsigned kind, const unsigned sz, const uint32_t addr, const uint32_t val)
{
	const p8x32a_spev *e;
	if (x->di >= x->nev) return sp_dry_fail(x, 4);
	e = &x->ev[x->di];
	if (e->kind != kind || e->sz != sz) return sp_dry_fail(x, 1);
	if (kind != SPE_CNT && ((e->a ^ addr) & 0xFFFF & ~(sz - 1))) return sp_dry_fail(x, 2);
	if (kind == SPE_WR && e->v != (sz == 4 ? val : val & (sz == 2 ? 0xFFFFu : 0xFFu))) return sp_dry_fail(x, 3);
	if (!sp_note(p, x->row, x->prev, site, e->k)) return sp_dry_fail(x, 6);
	x->hq = e->v;
	x->di++;
	if (kind != SPE_CNT) x->prev = (uint8_t)site;
	return 0;
}

/* the logged bytecode against its handler */
static void sp_prove(p8x32a * const p, const int n)
{
	p8x32a_sp * const x = &p->sp[n];
	p8x32a_sprow * const base = sp_row(p, x->op, 0);
	p8x32a_sp d;
	unsigned i;
	int r;
	if (!base) return;
	if (!sp_handler[x->op]) { base->st = 3; return; }
	if (base->st >= 2 || x->over) return;
	memcpy(&d, x, offsetof(p8x32a_sp, evs));
	d.ev = x->evs;
	d.dry = 1;
	d.di = 0;
	d.prev = d.step = d.end = 0;
	d.row = base;
	memcpy(d.reg, x->reg0, sizeof(d.reg));
	p->sp_nnote = 0;
	r = sp_handler[x->op](p, n, &d);
	if (r == 3) { if (d.row && d.row->st == 0) d.row->st = 3; return; }
	if (!d.row) return;
	if (r == 0) {
		if (d.di != x->nev) sp_dry_fail(&d, 4);
		else if (!sp_note(p, d.row, d.prev, d.end, x->rec_kend)) sp_dry_fail(&d, 6);
		else if (memcmp(d.reg, p->cog[n].ram + SP_REG0, sizeof(d.reg))) sp_dry_fail(&d, 5);
	}
	if (d.dry == 2) return;
	for (i = 0; i < p->sp_nnote; i++) p->sp_note[i].row->k[p->sp_note[i].prev][p->sp_note[i].site] = p->sp_note[i].k;
	if (d.row->st == 0) d.row->st = 1;
	d.row->n++;
	if (base->st == 0) base->st = 1;
}

/* the logged bytecode is over: the next fetch is being issued at t0 */
static void sp_rec_end(p8x32a * const p, const int n, const uint64_t t0)
{
	p8x32a_sp * const x = &p->sp[n];
	x->rec_kend = (uint16_t)((t0 - x->base) / 4);
	if (t0 < x->base || ((t0 - x->base) & 3) || (t0 - x->base) / 4 >= SP_KNONE) x->over = 1;
	if (p->sp_dump) {
		p8x32a_sprow * const r = sp_row(p, x->op, 0);
		if (r && r->used++ < 60) sp_rec_dump(p, n);
	}
	sp_prove(p, n);
	p->sp_lle++;
	x->rec = 0;
	p->loop[n].state = LOOP_SEARCH;
}

/* exec() on a logging cog: instruction c->i at t0 with its operands read */
static void sp_rec_exec(p8x32a * const p, const int n, const uint64_t t0)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	const uint32_t i = c->i;
	const unsigned op = OP(i);
	if (p->loop[n].state != LOOP_LEARN) { x->rec = 0; return; }
	if (x->rec != 2 || !c->cond) return;
	if (op <= 2) {
		if (i == SPIN_FETCH_WORD && ((c->p - 1) & 511) == SPIN_FETCH) { sp_rec_end(p, n, t0); return; }
		x->rec_t0 = t0;
	} else if (op == 3 || op >= 0x3C)
		sp_rec_add(p, n, SPE_OTHER, 0, t0, op, 0);
	if (!FIM(i) && SRC(i) == 0x1F1) sp_rec_add(p, n, SPE_CNT, 4, t0, 0x1F1, c->s);
	else if (!FIM(i) && SRC(i) == 0x1F2) sp_rec_add(p, n, SPE_OTHER, 0, t0, 0x1F2, 0);
	if (FWR(i) && DST(i) >= 0x1F0 && op > 3) sp_rec_add(p, n, SPE_OTHER, 0, t0, DST(i), 0);
}

/* do_hub() on a logging cog: its hub access, q read */
static void sp_rec_hub(p8x32a * const p, const int n, const uint32_t a, const uint32_t q)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	const unsigned op = OP(c->i), sz = op == 2 ? 4 : op == 1 ? 2 : 1;
	if (p->loop[n].state != LOOP_LEARN) { x->rec = 0; return; }
	if (x->rec == 1) {
		if (c->i != SPIN_FETCH_WORD) { x->rec = 0; p->loop[n].state = LOOP_SEARCH; return; }
		x->rec = 2;
		x->op = (uint8_t)q;
		x->nev = 0;
		x->over = 0;
		x->flat = c->latch;
	} else if (x->rec == 2) {
		if (FWR(c->i)) sp_rec_add(p, n, SPE_RD, sz, x->rec_t0, a & 0xFFFF, q);
		else sp_rec_add(p, n, SPE_WR, sz, x->rec_t0, a & 0xFFFF, sz == 4 ? c->d : c->d & (sz == 2 ? 0xFFFFu : 0xFFu));
	}
	x->base = c->latch + 5;
}

/* a cog on the plain path waits at a bytecode fetch: log the bytecode (observe mode) */
static void sp_observe(p8x32a * const p, const int n)
{
	p8x32a_sp * const x = &p->sp[n];
	x->ev = x->evs;
	memcpy(x->reg0, p->cog[n].ram + SP_REG0, sizeof(x->reg0));
	x->rec = 1;
	p->loop[n].state = LOOP_LEARN;
}

/* ---- the runner ---- */

/* the access issued: made at its slot */
static void sp_do(p8x32a * const p, const int n, p8x32a_sp * const x)
{
	const uint64_t h = x->lat + 2;
	const unsigned sz = x->hsz, a = x->ha;
	p->now = h;
	p->cog[n].latch = x->lat;
	if (!x->hwr) {
		const uint32_t w = rd32(p, a);
		CHK_READ(a & ~(sz - 1), sz, h);
		x->hq = sz == 4 ? w : sz == 2 ? (w >> ((a & 2) * 8)) & 0xFFFF : (w >> ((a & 3) * 8)) & 0xFF;
	} else if (a < 0x8000) {
		const unsigned ha = a & ~(sz - 1);
		CHK_WRITE(ha, sz, h);
		SP_AH_WRITE(p, n, ha, sz, h);
		if (p->lz_on) lazy_write(p, ha, sz, x->hv, h);
		if (hub_store(p, ha, sz, x->hv) && p->sleepers) loop_hub_write(p, n, ha, sz, h);
	}
	if (!x->fetching) {
		if (x->nev == P8X32A_SP_LOG) x->over = 1;
		else {
			p8x32a_spev * const e = &x->ev[x->nev++];
			e->kind = (uint8_t)(x->hwr ? SPE_WR : SPE_RD);
			e->sz = (uint8_t)sz;
			e->k = x->hk;
			e->a = a;
			e->v = x->hwr ? x->hv : x->hq;
		}
	}
	x->base = x->lat + 5;
	x->prev = x->hsite;
}

/* ---- reads ahead ----
   The runner's cogs make most of the chip's hub accesses, four in five of them reads, and each one waited for its
   turn among the other cogs' events. A read changes nothing, so it may be made early if the value is the one it would
   have had: that holds unless some cog writes the long between now and the read's time. Writes are made in order of
   time by every path (hub_rw, do_hub, sp_do), so each one looks whether a read ahead of a later time has the long
   (sp_ah_write); if so that cog goes back to the read: its state as it was with the read issued (sp_ah_read keeps
   it), pending at the read's time, the later reads dropped. At the cog's next turn (sp_run) every read it made ahead
   is behind the turn's time and stands. Writes are never made ahead: the cog waits at its next write as before. */

/* cog n no longer has reads ahead (its turn has come, or it stops or restarts) */
static void sp_ah_drop(p8x32a * const p, const int n)
{
	p8x32a_sp * const x = &p->sp[n];
	unsigned i;
	for (i = 0; i < x->nah; i++)
		if (x->ah[i].ha < 0x8000) p->sp_ahl[x->ah[i].ha >> 2]--;
	p->sp_nah -= x->nah;
	x->nah = 0;
}

/* cog n goes back to its read ahead i: pending at it, as sp_hub leaves a cog whose access waits. Returns 2. */
static int sp_ah_back(p8x32a * const p, const int n, const unsigned i, const int last)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	const p8x32a_spck * const k = &x->ah[i];
	unsigned j;
	for (j = i; j < x->nah; j++)
		if (x->ah[j].ha < 0x8000) p->sp_ahl[x->ah[j].ha >> 2]--;
	p->sp_nah -= x->nah - i;
	x->nah = i;
	if (last) p->sp_redo_last++;
	else p->sp_redo++;
	memcpy(x->reg, k->reg, sizeof(x->reg));
	memcpy(x->reg0, k->reg0, sizeof(x->reg0));
	memcpy(x->v, k->v, sizeof(x->v));
	memcpy(x->ev, k->ev, k->nev * sizeof(x->ev[0]));
	x->row = k->row;
	x->nev = k->nev;
	x->op = k->op;
	x->step = k->step;
	x->prev = k->prev;
	x->end = k->end;
	x->fetching = k->fetching;
	x->over = k->over;
	x->base = k->base;
	x->flat = k->flat;
	x->lat = k->lat;
	x->ha = k->ha;
	x->hv = 0;
	x->hsz = k->hsz;
	x->hwr = 0;
	x->hsite = k->hsite;
	x->hk = k->hk;
	c->ev = EV_HUB;
	c->ev_t = k->h;
	c->latch = k->lat;
	c->s = x->ha;
	c->d = 0;
	c->i = (uint32_t)(k->hsz == 4 ? 2 : k->hsz == 2 ? 1 : 0) << 26 | 1u << 23 | 15u << 18;
	p->sched_gen++;
	return 2;
}

/* a write of sz bytes at a, at time h, by cog w: a cog that read any of them ahead, for a later time, goes back */
P8_COLD void sp_ah_write(p8x32a * const p, const int w, const unsigned a, const unsigned sz, const uint64_t h)
{
	int n;
	for (n = 0; n < 8; n++) {
		p8x32a_sp * const x = &p->sp[n];
		unsigned i;
		if (n == w || !x->nah) continue;
		for (i = 0; i < x->nah; i++) {
			const p8x32a_spck * const k = &x->ah[i];
			const unsigned ka = k->ha & ~((unsigned)k->hsz - 1);
			if (k->h > h && ka < a + sz && a < ka + k->hsz) { sp_ah_back(p, n, i, 0); break; }
		}
	}
}

/* the access issued in x (a read whose time h is past other cogs' events) is made now */
static void sp_ah_read(p8x32a * const p, const int n, p8x32a_sp * const x, const uint64_t h)
{
	p8x32a_spck * const k = &x->ah[x->nah++];
	const unsigned sz = x->hsz, a = x->ha;
	const uint32_t w = rd32(p, a);
	k->h = h;
	k->lat = x->lat;
	k->base = x->base;
	k->flat = x->flat;
	memcpy(k->reg, x->reg, sizeof(k->reg));
	memcpy(k->reg0, x->reg0, sizeof(k->reg0));
	memcpy(k->v, x->v, sizeof(k->v));
	memcpy(k->ev, x->ev, x->nev * sizeof(x->ev[0]));
	k->row = x->row;
	k->ha = a;
	k->nev = x->nev;
	k->hk = x->hk;
	k->op = x->op;
	k->step = x->step;
	k->prev = x->prev;
	k->end = x->end;
	k->fetching = x->fetching;
	k->hsz = (uint8_t)sz;
	k->hsite = x->hsite;
	k->over = x->over;
	if (a < 0x8000) p->sp_ahl[a >> 2]++;
	p->sp_nah++;
	p->sp_ahead++;
	/* as sp_do makes it; the chip's time stays where the turn is */
	x->hq = sz == 4 ? w : sz == 2 ? (w >> ((a & 2) * 8)) & 0xFFFF : (w >> ((a & 3) * 8)) & 0xFF;
	if (!x->fetching) {
		p8x32a_spev * const e = &x->ev[x->nev++];
		e->kind = SPE_RD;
		e->sz = (uint8_t)sz;
		e->k = x->hk;
		e->a = a;
		e->v = x->hq;
	}
	x->base = x->lat + 5;
	x->prev = x->hsite;
}

/* a handler's hub access at a site. 0: made, a read's value in x->hq; 1: it waits, the cog is pending;
   2: the cog is the interpreter's again, or stopped (in a proof: the proof failed) */
static int sp_hub(p8x32a * const p, const int n, p8x32a_sp * const x, const unsigned site, const unsigned wr, const unsigned sz, const uint32_t addr, const uint32_t val)
{
	p8x32a_cog * const c = &p->cog[n];
	unsigned k;
	uint64_t t0, latch, h;
	if (x->dry) return sp_dry_ev(p, x, site, wr ? SPE_WR : SPE_RD, sz, addr, val);
	k = x->row->k[x->prev][site];
	if (k == SP_KNONE) return sp_leave(p, n, 1);
	t0 = x->base + 4 * (uint64_t)k;
	if (t0 >= c->disable_at) {
		if (x->nah) return sp_ah_back(p, n, x->nah - 1, 1);
		p->spinrun &= (uint8_t)~(1u << n); idle(p, n); return 2;
	}
	latch = next_slot(p, n, t0 + 3);
	h = latch + 2;
	x->ha = addr & 0xFFFF;
	x->hv = sz == 4 ? val : val & (sz == 2 ? 0xFFFFu : 0xFFu);
	x->hsz = (uint8_t)sz;
	x->hwr = (uint8_t)wr;
	x->hsite = (uint8_t)site;
	x->hk = (uint16_t)k;
	x->lat = latch;
	if (p->sched_gen == x->gen && !p->stop && h <= x->t && c->disable_at == P8X32A_NEVER) {
		if (((h << 4) | (uint64_t)n) < x->lim) {
			sp_do(p, n, x);
			return 0;
		}
		/* a read may be made ahead of the other cogs (below) */
		if (!wr && h <= x->ah_end && x->nah < P8X32A_SP_AHEAD && x->nev <= P8X32A_SP_AHEV && !x->over) {
			sp_ah_read(p, n, x, h);
			return 0;
		}
	}
	c->ev = EV_HUB;
	c->ev_t = h;
	c->latch = latch;
	c->s = x->ha;
	c->d = x->hv;
	c->i = (uint32_t)(sz == 4 ? 2 : sz == 2 ? 1 : 0) << 26 | (wr ? 0u : 1u << 23) | 15u << 18;
	return 1;
}

/* a handler's read of CNT at a site: 0, the value in x->hq; 2 as sp_hub */
static int sp_cnt(p8x32a * const p, const int n, p8x32a_sp * const x, const unsigned site)
{
	unsigned k;
	if (x->dry) return sp_dry_ev(p, x, site, SPE_CNT, 4, 0x1F1, 0);
	k = x->row->k[x->prev][site];
	if (k == SP_KNONE) return sp_leave(p, n, 1);
	x->hq = cnt(x->base + 4 * (uint64_t)k + 2);
	if (x->nev == P8X32A_SP_LOG) x->over = 1;
	else {
		p8x32a_spev * const e = &x->ev[x->nev++];
		e->kind = SPE_CNT;
		e->sz = 4;
		e->k = (uint16_t)k;
		e->a = 0x1F1;
		e->v = x->hq;
	}
	return 0;
}

/* Give the cog back to the interpreter in the middle of a bytecode (or right after its fetch): the state at the
   fetch, then the fetch and the hub accesses made so far completed with the values they had. learn: the interpreter
   logs the rest of the bytecode and the handler is proven against the whole. Returns 2. */
static int sp_leave(p8x32a * const p, const int n, const int learn)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	const uint64_t now = p->now;
	unsigned i = 0, hubs = 0, done = 0;
	/* with reads ahead open the bytecode is not the interpreter's yet: back to the last of them, which is then made in
	   its turn, and the handler gets here again with none open */
	if (x->nah) return sp_ah_back(p, n, x->nah - 1, 1);
	p->spinrun &= (uint8_t)~(1u << n);
	if (x->nev) p->sp_deopt++;
	/* (a log that overflowed cannot be replayed: SP_NEED keeps a long loop from getting here) */
	if (x->over) p->sp_inexact++;
	memcpy(c->ram + SP_REG0, x->reg0, sizeof(x->reg0));
	c->i = c->ix = SPIN_FETCH_WORD;
	c->cond = 1;
	c->cancel = 0;
	c->run = 1;
	c->s = x->reg0[SPR_PCURR];
	c->d = c->ram[DST(SPIN_FETCH_WORD)];
	c->p = c->px = SPIN_FETCH + 1;
	c->nix = c->ram[SPIN_FETCH + 1];
	c->latch = x->flat;
	c->ev = EV_HUB;
	c->ev_t = x->flat + 2;
	loop_reset(&p->loop[n]);
	p->loop[n].state = LOOP_LEARN;
	x->rec = 0;
	complete(p, n, x->flat + 4, x->op, p->sys_c);
	for (i = 0; i < x->nev; i++) hubs += x->ev[i].kind <= SPE_WR;
	i = 0;
	while (done < hubs) {
		if (c->ev == EV_EXEC) {
			p->now = c->ev_t;
			exec(p, n);
		} else if (c->ev == EV_HUB) {
			const p8x32a_spev *e;
			const unsigned op = OP(c->i), sz = op == 2 ? 4 : op == 1 ? 2 : 1;
			while (x->ev[i].kind > SPE_WR) i++;
			e = &x->ev[i++];
			if (op > 2 || sz != e->sz || !FWR(c->i) != (e->kind == SPE_WR) || ((c->s ^ e->a) & 0xFFFF & ~(sz - 1))) p->sp_inexact++;
			complete(p, n, c->latch + 4, e->kind == SPE_RD ? e->v : 0, p->sys_c);
			done++;
		} else {
			p->sp_inexact++;
			break;
		}
	}
	p->now = now;
	p->jres[n] = NULL;
	if (learn && !x->over && c->ev == EV_EXEC) {
		x->rec = 2;
		x->base = c->t0;
	} else {
		p->loop[n].state = LOOP_SEARCH;
		p->sp_lle++;
	}
	return 2;
}

/* a cog on the plain path waits at a bytecode fetch: the runner takes it, the fetch as its pending access */
static void sp_enter(p8x32a * const p, const int n)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	if (p->lz_on && n == p->lz) return;
	x->ev = x->evs;
	memcpy(x->reg, c->ram + SP_REG0, sizeof(x->reg));
	x->rec = x->dry = 0;
	x->row = NULL;
	x->lat = c->latch;
	x->ha = c->s & 0xFFFF;
	x->hsz = 1;
	x->hwr = 0;
	x->hsite = 0;
	x->fetching = 1;
	x->nev = 0;
	p->spinrun |= (uint8_t)(1u << n);
}

/* the fetch gave op: 0 if its handler runs it, 2 if the cog went back to the interpreter */
static int sp_begin(p8x32a * const p, const int n, p8x32a_sp * const x, const unsigned op)
{
	p8x32a_sprow * const row = sp_row(p, op, 0);
	x->op = (uint8_t)op;
	x->flat = x->lat;
	x->prev = x->step = x->end = 0;
	x->nev = 0;
	x->over = 0;
	memcpy(x->reg0, x->reg, sizeof(x->reg0));
	x->row = row;
	if (!row || !sp_handler[op] || row->st >= 2) return sp_leave(p, n, 0);
	if (row->st == 0) return sp_leave(p, n, 1);
	if (p->sp_verify && ++p->sp_vc >= p->sp_verify) { p->sp_vc = 0; return sp_leave(p, n, 1); }
	row->used++;
	p->sp_run++;
	return 0;
}

/* the scheduler's turn for a cog the runner has: its pending access, then on until one must wait */
static void sp_run(p8x32a * const p, const int n, const uint64_t t, const uint64_t lim, const unsigned gen)
{
	p8x32a_cog * const c = &p->cog[n];
	p8x32a_sp * const x = &p->sp[n];
	x->t = t;
	x->lim = lim;
	x->gen = gen;
	/* the reads made ahead were before this turn's access, and no write came in between */
	if (x->nah) sp_ah_drop(p, n);
	x->ah_end = p->sp_window ? c->ev_t + p->sp_window : 0;
	if (c->disable_at != P8X32A_NEVER) {
		if (x->lat >= c->disable_at) { p->spinrun &= (uint8_t)~(1u << n); idle(p, n); return; }
		sp_do(p, n, x);
		if (x->lat + 5 >= c->disable_at) { p->spinrun &= (uint8_t)~(1u << n); idle(p, n); return; }
	} else
		sp_do(p, n, x);
	for (;;) {
		if (x->fetching) {
			x->fetching = 0;
			if (sp_begin(p, n, x, x->hq)) return;
		}
		if (sp_handler[x->op](p, n, x)) return;
		x->fetching = 1;
		if (sp_hub(p, n, x, x->end, 0, 1, x->reg[SPR_PCURR], 0)) return;
	}
}

/* ---- the handlers ---- */

#define SP_ARGS p8x32a * const p, const int n, p8x32a_sp * const x
#define PB x->reg[SPR_PBASE]
#define VB x->reg[SPR_VBASE]
#define DB x->reg[SPR_DBASE]
#define PC x->reg[SPR_PCURR]
#define DC x->reg[SPR_DCURR]
#define DCALL x->reg[SPR_DCALL]
#define A x->v[0]
#define B x->v[1]
#define C x->v[2]
#define D x->v[3]
#define E x->v[4]
#define F x->v[5]
#define AD x->v[6]
#define SZ x->v[7]
#define Q x->hq
/* an event at a site, and the step the handler resumes at when it waited (each use its own step; a site may serve
   in several branches that never share a row) */
#define SP_EV(step_, call) do { int r_; x->step = step_; r_ = (call); if (r_) return r_; /* resumes here */ case step_:; } while (0)
#define RDS(step_, site, sz, addr) SP_EV(step_, sp_hub(p, n, x, site, 0, sz, addr, 0))
#define WRS(step_, site, sz, addr, val) SP_EV(step_, sp_hub(p, n, x, site, 1, sz, addr, val))
#define RD(site, sz, addr) RDS(site, site, sz, addr)
#define WR(site, sz, addr, val) WRS(site, site, sz, addr, val)
#define CNTR(site) SP_EV(site, sp_cnt(p, n, x, site))
#define SP_BEGIN switch (x->step) { case 0: PC += 1;
#define SP_END } return 0
/* no handler for this form: the interpreter's */
#define SP_NONE return x->dry ? 3 : sp_leave(p, n, 0)
/* A loop longer than the log cannot be given back midway (sp_leave replays the log): every transition it can take
   must be known before it starts, or the interpreter takes the whole bytecode */
#define SP_NEED(prev_, site) do { if (!x->dry && x->row->k[prev_][site] == SP_KNONE) return sp_leave(p, n, 1); } while (0)
/* the rest of the bytecode is known by its sub-opcode */
#define SP_SUB(sub) do { x->row = sp_row(p, x->op, (sub) + 1u); if (!x->row) SP_NONE; if (!x->dry && x->row->st != 1) return sp_leave(p, n, x->row->st == 0); } while (0)
/* a jump offset of one or two bytes at PC, sign-extended into A */
#define SP_OFFSS(st1, st2, s1, s2) \
	RDS(st1, s1, 1, PC); PC += 1; A = Q; \
	if (A & 0x80) { RDS(st2, s2, 1, PC); PC += 1; A = (uint32_t)((int32_t)(((A << 8) | Q) << 17) >> 17); } \
	else A = (uint32_t)((int32_t)(A << 25) >> 25)
#define SP_OFFS(s1, s2) SP_OFFSS(s1, s2, s1, s2)

static uint32_t sp_brev(uint32_t v)
{
	v = (v >> 1 & 0x55555555u) | (v & 0x55555555u) << 1;
	v = (v >> 2 & 0x33333333u) | (v & 0x33333333u) << 2;
	v = (v >> 4 & 0x0F0F0F0Fu) | (v & 0x0F0F0F0Fu) << 4;
	v = (v >> 8 & 0x00FF00FFu) | (v & 0x00FF00FFu) << 8;
	return v >> 16 | v << 16;
}

#define SP_UNARY(op) ((0x810A02C0u >> ((op) & 0x1F)) & 1)
/* encode, divide, remainder and square root take a number of slots that depends on their operands: the interpreter's */
#define SP_VARIES(op) ((0x01C20000u >> ((op) & 0x1F)) & 1)

/* a math bytecode $E0 to $FF: a op b (a alone for a unary one) */
static uint32_t sp_math(const unsigned op, const uint32_t a, const uint32_t b)
{
	const int32_t sa = (int32_t)a, sb = (int32_t)b;
	const unsigned s = b & 31;
	switch (op) {
	case 0xE0: return a >> s | a << ((32 - s) & 31);
	case 0xE1: return a << s | a >> ((32 - s) & 31);
	case 0xE2: return a >> s;
	case 0xE3: return a << s;
	case 0xE4: return sb > sa ? b : a;
	case 0xE5: return sb < sa ? b : a;
	case 0xE6: return 0u - a;
	case 0xE7: return ~a;
	case 0xE8: return a & b;
	case 0xE9: return sa < 0 ? 0u - a : a;
	case 0xEA: return a | b;
	case 0xEB: return a ^ b;
	case 0xEC: return a + b;
	case 0xED: return a - b;
	case 0xEE: return (uint32_t)(sa >> s);
	case 0xEF: return sp_brev(a) >> ((32 - s) & 31);
	case 0xF0: return a && b ? ~0u : 0;
	case 0xF1: { unsigned k = 0; uint32_t v = a; while (v) { k++; v >>= 1; } return k; }
	case 0xF2: return a || b ? ~0u : 0;
	case 0xF3: return 1u << (a & 31);
	case 0xF4: return a * b;
	case 0xF5: return (uint32_t)(((int64_t)sa * (int64_t)sb) >> 32);
	case 0xF6: return !b || (sa == INT32_MIN && sb == -1) ? 0 : (uint32_t)(sa / sb);
	case 0xF7: return !b || (sa == INT32_MIN && sb == -1) ? 0 : (uint32_t)(sa % sb);
	case 0xF8: { uint32_t r = 0, bit = 1u << 30, v = a; while (bit) { r |= bit; if (r <= v) { v -= r; r += bit; } else r -= bit; r >>= 1; bit >>= 2; } return r; }
	case 0xF9: return sa < sb ? ~0u : 0;
	case 0xFA: return sa > sb ? ~0u : 0;
	case 0xFB: return a != b ? ~0u : 0;
	case 0xFC: return a == b ? ~0u : 0;
	case 0xFD: return sa <= sb ? ~0u : 0;
	case 0xFE: return sa >= sb ? ~0u : 0;
	default: return a ? 0 : ~0u;
	}
}

/* $34 to $36: push -1, 0, 1 */
static int sp_h_const(SP_ARGS)
{
	SP_BEGIN
	WR(1, 4, DC, x->op == 0x34 ? ~0u : x->op - 0x35u);
	DC += 4;
	SP_END;
}

/* $37: push a packed constant */
static int sp_h_packed(SP_ARGS)
{
	SP_BEGIN
	RD(1, 1, PC);
	PC += 1;
	A = (Q & 31) == 31 ? 1 : 2u << (Q & 31);
	if (Q & 0x20) A--;
	if (Q & 0x40) A = ~A;
	WR(2, 4, DC, A);
	DC += 4;
	SP_END;
}

/* $38 to $3B: push a constant of one to four bytes */
static int sp_h_bytes(SP_ARGS)
{
	SP_BEGIN
	B = x->op - 0x37u;
	RD(1, 1, PC);
	PC += 1;
	A = Q;
	while (--B) {
		RD(2, 1, PC);
		PC += 1;
		A = A << 8 | Q;
	}
	WR(3, 4, DC, A);
	DC += 4;
	SP_END;
}

/* $04: jump */
static int sp_h_jmp(SP_ARGS)
{
	SP_BEGIN
	SP_OFFS(1, 2);
	PC += A;
	SP_END;
}

/* $0A, $0B: pop, jump if zero / not zero */
static int sp_h_jz(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	B = Q;
	DC -= 4;
	SP_OFFS(2, 3);
	if ((B == 0) == (x->op == 0x0A)) { PC += A; x->end = SP_END1; }
	SP_END;
}

/* $08: jump and pop if the top is zero; $09: decrement the top, jump if not zero, else pop */
static int sp_h_tjz(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	B = x->op == 0x09 ? Q - 1 : Q;
	SP_OFFS(2, 3);
	if (x->op == 0x08 ? B == 0 : B != 0) PC += A;
	if (B) WR(4, 4, DC - 4, B);
	else DC -= 4;
	SP_END;
}

/* $0C: leave a case: drop the selector, go to the address under it */
static int sp_h_casedone(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	RD(2, 4, DC - 8);
	DC -= 8;
	PC = PB + Q;
	SP_END;
}

/* $0D: pop a value, jump if it is the case's selector */
static int sp_h_casevalue(SP_ARGS)
{
	SP_BEGIN
	SP_OFFS(1, 2);
	RD(3, 4, DC - 4);
	B = Q;
	DC -= 4;
	RD(4, 4, DC - 4);
	C = Q;
	RD(5, 4, DC - 12);
	if (B == C) { PC += A; x->end = SP_END1; }
	SP_END;
}

/* $14: pop a count and that many bytes */
static int sp_h_pop(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	DC -= 4;
	DC -= Q;
	SP_END;
}

/* $00 to $03: make a call frame */
static int sp_h_frame(SP_ARGS)
{
	SP_BEGIN
	WR(1, 2, DC, PB | x->op);
	WR(2, 2, DC + 2, VB);
	WR(3, 2, DC + 4, DB);
	WR(4, 2, DC + 6, DCALL);
	DCALL = DC + 6;
	WR(5, 4, DC + 8, 0);
	DC += 12;
	SP_END;
}

/* $05: call a method of this object; $06: of another object */
static int sp_h_call(SP_ARGS)
{
	SP_BEGIN
	if (x->op == 0x06) {
		RD(1, 1, PC);
		PC += 1;
		RD(2, 4, PB + Q * 4);
		PB += Q;
		VB += Q >> 16;
	}
	RD(3, 1, PC);
	PC += 1;
	RD(4, 4, PB + Q * 4);
	B = Q;
	RD(5, 2, DCALL);
	C = Q;
	WR(6, 2, DCALL, PC);
	DB = DCALL + 2;
	DCALL = C;
	PC = PB + B;
	DC += B >> 16;
	SP_END;
}

/* $32: return the result variable; $33: return the top of the stack */
static int sp_h_ret(SP_ARGS)
{
	SP_BEGIN
	if (x->op & 1) RD(1, 4, DC - 4);
	else RD(2, 4, DB);
	A = Q;
	RD(3, 2, DB - 2);
	B = Q;
	RD(4, 2, DB - 4);
	C = Q;
	RD(5, 2, DB - 6);
	D = Q;
	RD(6, 2, DB - 8);
	E = Q;
	if (E & 2) SP_NONE;
	DC = DB - 8;
	PB = E & 0xFFFC;
	VB = D;
	DB = C;
	PC = B;
	if (!(E & 1)) {
		WR(7, 4, DC, A);
		DC += 4;
	}
	SP_END;
}

/* $18: fill bytes; $1C: move bytes */
static int sp_h_bytes_fill(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	A = Q;
	RD(2, 4, DC - 8);
	B = Q;
	RD(3, 4, DC - 12);
	C = Q;
	DC -= 12;
	if (A) {
		SP_NEED(3, 4);
		SP_NEED(4, 4);
		SP_NEED(4, 0);
	}
	for (D = 0; D < A; D++) WR(4, 1, C + D, B);
	SP_END;
}

static int sp_h_bytes_move(SP_ARGS)
{
	SP_BEGIN
	RD(1, 4, DC - 4);
	A = Q;
	RD(2, 4, DC - 8);
	B = Q;
	RD(3, 4, DC - 12);
	C = Q;
	DC -= 12;
	if (C <= B) SP_NONE;
	if (A) {
		SP_NEED(3, 4);
		SP_NEED(4, 5);
		SP_NEED(5, 4);
		SP_NEED(5, 0);
	}
	while (A) {
		A--;
		RD(4, 1, B + A);
		WR(5, 1, C + A, Q);
	}
	SP_END;
}

/* $3F: a register; here only a read of CNT */
static int sp_h_reg(SP_ARGS)
{
	SP_BEGIN
	RD(1, 1, PC);
	PC += 1;
	if (Q != 0x91) SP_NONE;
	SP_SUB(0x91);
	CNTR(2);
	WR(3, 4, DC, Q);
	DC += 4;
	SP_END;
}

/* $E0 to $FF: math on the stack */
static int sp_h_math(SP_ARGS)
{
	SP_BEGIN
	if (SP_UNARY(x->op)) {
		RD(1, 4, DC - 4);
		WR(2, 4, DC - 4, sp_math(x->op, Q, 0));
	} else {
		RD(3, 4, DC - 4);
		B = Q;
		RD(4, 4, DC - 8);
		WR(5, 4, DC - 8, sp_math(x->op, Q, B));
		DC -= 4;
	}
	SP_END;
}

/* An assignment bytecode's second part: sub-opcode E at PC on the variable at AD, SZ bytes. Sites 10 to 20. The
   interpreter pushes the variable first, works on the stack and stores the result. */
#define SP_ASSIGN \
	RD(10, 1, PC); PC += 1; E = Q; \
	SP_SUB(E); \
	if ((E & 0x7F) >= 0x40 && (E & 0x7F) < 0x60) { \
		if (SP_UNARY(E) || SP_VARIES(E)) SP_NONE; \
		RDS(30, 11, SZ, AD); \
		WRS(31, 12, 4, DC, Q); \
		RDS(32, 13, 4, DC); \
		D = Q; \
		RDS(33, 14, 4, DC - 4); \
		F = (E & 0x20) ? sp_math(0xE0 | (E & 0x1F), Q, D) : sp_math(0xE0 | (E & 0x1F), D, Q); \
		WRS(34, 15, 4, DC - 4, F); \
		WRS(35, 16, SZ, AD, F); \
		if (!(E & 0x80)) DC -= 4; \
	} else if ((E & 0x7F) == 0x00) { \
		RDS(36, 11, 4, DC - 4); \
		WRS(37, 12, SZ, AD, Q); \
		if (!(E & 0x80)) DC -= 4; \
	} else if ((E & 0x7B) == 0x02) { \
		RDS(38, 11, SZ, AD); \
		C = Q; \
		WRS(39, 12, 4, DC, C); \
		RDS(40, 13, 4, DC - 4); \
		D = Q; \
		RDS(41, 14, 4, DC - 8); \
		F = Q; \
		RDS(42, 15, 4, DC - 12); \
		B = (E & 4) ? Q : 1; \
		DC -= (E & 4) ? 12 : 8; \
		SP_OFFSS(43, 44, 17, 18); \
		if ((int32_t)D >= (int32_t)F) { C += B; B = (int32_t)C >= (int32_t)F && (int32_t)C <= (int32_t)D; } \
		else { C -= B; B = (int32_t)C <= (int32_t)F && (int32_t)C >= (int32_t)D; } \
		if (B) { PC += A; x->end = SP_END1; } \
		WRS(45, 16, SZ, AD, C); \
	} else if ((E & 0x78) == 0x18) { \
		RDS(46, 11, SZ, AD); \
		WRS(47, 12, 4, DC, Q); \
		WRS(48, 16, SZ, AD, (E & 4) ? ~0u : 0); \
		if (E & 0x80) DC += 4; \
	} else if ((E & 0x78) == 0x28 || (E & 0x78) == 0x38) { \
		RDS(49, 11, SZ, AD); \
		C = Q; \
		WRS(50, 12, 4, DC, C); \
		WRS(51, 16, SZ, AD, (E & 0x10) ? C - 1 : C + 1); \
		if (E & 0x80) DC += 4; \
	} else \
		SP_NONE

/* $40 to $7F: a long of the object's or the method's first eight */
static int sp_h_var(SP_ARGS)
{
	SP_BEGIN
	AD = ((x->op & 0x20) ? DB : VB) + (x->op & 0x1C);
	SZ = 4;
	/* (no switch in a handler: its case labels would take the sites) */
	if ((x->op & 3) == 0) {
		RD(1, 4, AD);
		WR(2, 4, DC, Q);
		DC += 4;
	} else if ((x->op & 3) == 1) {
		RD(3, 4, DC - 4);
		DC -= 4;
		WR(4, 4, AD, Q);
	} else if ((x->op & 3) == 3) {
		WR(5, 4, DC, AD & 0xFFFF);
		DC += 4;
	} else {
		SP_ASSIGN;
	}
	SP_END;
}

/* $80 to $DF: a byte, word or long at an address popped or given from a base, with an index or not */
static int sp_h_mem(SP_ARGS)
{
	SP_BEGIN
	SZ = 1u << ((x->op >> 5) & 3);
	AD = 0;
	if (x->op & 0x10) {
		RD(1, 4, DC - 4);
		DC -= 4;
		AD = Q << ((x->op >> 5) & 3);
	}
	if (x->op & 0x0C) {
		RD(2, 1, PC);
		PC += 1;
		B = Q;
		if (B & 0x80) {
			RD(3, 1, PC);
			PC += 1;
			B = (B & 0x7F) << 8 | Q;
		}
		AD += B + x->reg[SPR_PBASE + ((x->op >> 2) & 3) - 1];
	} else {
		RD(4, 4, DC - 4);
		DC -= 4;
		AD += Q;
	}
	if ((x->op & 3) == 0) {
		RD(5, SZ, AD);
		WR(6, 4, DC, Q);
		DC += 4;
	} else if ((x->op & 3) == 1) {
		RD(7, 4, DC - 4);
		DC -= 4;
		WR(8, SZ, AD, Q);
	} else if ((x->op & 3) == 3) {
		WR(9, 4, DC, AD & 0xFFFF);
		DC += 4;
	} else {
		SP_ASSIGN;
	}
	SP_END;
}

static void sp_handlers(void)
{
	unsigned k;
	if (sp_handler[0x35]) return;
	for (k = 0x00; k <= 0x03; k++) sp_handler[k] = sp_h_frame;
	sp_handler[0x04] = sp_h_jmp;
	sp_handler[0x05] = sp_handler[0x06] = sp_h_call;
	sp_handler[0x08] = sp_handler[0x09] = sp_h_tjz;
	sp_handler[0x0A] = sp_handler[0x0B] = sp_h_jz;
	sp_handler[0x0C] = sp_h_casedone;
	sp_handler[0x0D] = sp_h_casevalue;
	sp_handler[0x14] = sp_h_pop;
	sp_handler[0x18] = sp_h_bytes_fill;
	sp_handler[0x1C] = sp_h_bytes_move;
	sp_handler[0x32] = sp_handler[0x33] = sp_h_ret;
	for (k = 0x34; k <= 0x36; k++) sp_handler[k] = sp_h_const;
	sp_handler[0x37] = sp_h_packed;
	for (k = 0x38; k <= 0x3B; k++) sp_handler[k] = sp_h_bytes;
	sp_handler[0x3F] = sp_h_reg;
	for (k = 0x40; k <= 0x7F; k++) sp_handler[k] = sp_h_var;
	for (k = 0x80; k <= 0xDF; k++) sp_handler[k] = sp_h_mem;
	for (k = 0xE0; k <= 0xFF; k++)
		if (!SP_VARIES(k)) sp_handler[k] = sp_h_math;
}

void p8x32a_spin_runner(p8x32a *p, int mode, unsigned verify)
{
	sp_handlers();
	p->sp_on = (uint8_t)mode;
	p->sp_verify = verify;
}

void p8x32a_spin_ahead(p8x32a *p, unsigned window)
{
	p->sp_window = window;
}

void p8x32a_spin_report(const p8x32a *p, void *file)
{
	static const char * const st[] = { "not proven", "proven", "FAILED", "no handler" };
	static const char * const why[] = { "", "another event", "another address", "another value written", "more or fewer events", "other registers at the end", "slots differ" };
	FILE * const f = (FILE *)file;
	unsigned k;
	fprintf(f, "spin runner: %llu bytecodes by handlers, %llu by the interpreter, %llu given back midway, %llu faults, %u rows\n",
		(unsigned long long)p->sp_run, (unsigned long long)p->sp_lle, (unsigned long long)p->sp_deopt, (unsigned long long)p->sp_inexact, (unsigned)p->sp_nrow);
	for (k = 0; k < p->sp_nrow; k++) {
		const p8x32a_sprow * const r = &p->sp_row[k];
		fprintf(f, "spin row op %02x", (unsigned)(r->key & 0xFF));
		if (r->key >> 8) fprintf(f, " sub %02x", (unsigned)((r->key >> 8) - 1));
		fprintf(f, ": %s, proven %u times, run %u times", st[r->st], (unsigned)r->n, (unsigned)r->used);
		if (r->st == 2) fprintf(f, " (%s at event %u)", why[r->why], (unsigned)r->at);
		fprintf(f, "\n");
	}
}

#undef PB
#undef VB
#undef DB
#undef PC
#undef DC
#undef DCALL
#undef A
#undef B
#undef C
#undef D
#undef E
#undef F
#undef AD
#undef SZ
#undef Q
