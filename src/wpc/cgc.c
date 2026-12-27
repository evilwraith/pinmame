// license:BSD-3-Clause

/************************************************************************************************
  The Chicago Gaming subsystem's CPU, as PinMAME's CPU interface (src/cpuintrf.c) sees it, shared by
  the titles on it: Pulp Fiction (cgcpf.c), Cactus Canyon (cgccc.c), FunHouse 2.0 (cgcfh2.c), Whirlwind:
  Total Chaos (cgcww.c) and Tales of the Arabian Nights (cgctotan.c). It runs the game program in
  src/cgc for the cycles PinMAME hands it, through the running title's cgc_title_run; the program
  keeps its own memory, so the debugger's views show nothing.
************************************************************************************************/

#include "driver.h"
#include "cpuintrf.h"
#include "cgc.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_CGC

int cgccpu_ICount;
int (*cgc_title_run)(int cycles);

void cgccpu_init(void) {}
void cgccpu_reset(void *param) { (void)param; }
void cgccpu_exit(void) { cgc_title_run = NULL; }

int cgccpu_execute(int cycles)
{
  cgccpu_ICount = cycles;
  if (cgc_title_run) cgc_title_run(cycles);
  cgccpu_ICount = 0;
  return cycles;
}

/* cpuintrf_init_cpu() refuses a CPU without a context, though this one keeps its own */
unsigned cgccpu_get_context(void *dst) { (void)dst; return sizeof(void *); }
void cgccpu_set_context(void *src) { (void)src; }
unsigned cgccpu_get_reg(int regnum) { (void)regnum; return 0; }
void cgccpu_set_reg(int regnum, unsigned val) { (void)regnum; (void)val; }
void cgccpu_set_irq_line(int irqline, int state) { (void)irqline; (void)state; }
void cgccpu_set_irq_callback(int (*callback)(int irqline)) { (void)callback; }

const char *cgccpu_info(void *context, int regnum)
{
  (void)context;
  switch (regnum) {
  case CPU_INFO_NAME: return "Chicago Gaming";
  case CPU_INFO_FAMILY: return "ARM Linux (ARMv7-A, ARMv8-A AArch32)";
  case CPU_INFO_VERSION: return "1.1";
  case CPU_INFO_FILE: return __FILE__;
  case CPU_INFO_CREDITS: return "dynarmic; Linux at the system-call level";
  }
  return "";
}

unsigned cgccpu_dasm(char *buffer, unsigned pc) { (void)pc; strcpy(buffer, "???"); return 4; }

/*-------------------------------------------------
/  the device list (PINMAME_DEVICES, cgc.h): the rows a title adds, sorted by kind, then by PinMAME
/  number (mechs after the numbered ones, then the ones PinMAME does not expose), written as CSV
/-------------------------------------------------*/
typedef struct {
  int kind, pinmame, order;
  char number[16], name[64], details[256];
} cgc_devrow;

static cgc_devrow *cgc_devrows;
static int cgc_ndevrows, cgc_maxdevrows;

int cgc_devices_wanted(void)
{
  const char *dir = getenv("PINMAME_DEVICES");
  return dir && *dir;
}

void cgc_devices_add(int kind, int pinmame, const char *number, const char *name, const char *details, ...)
{
  cgc_devrow *r;
  if (cgc_ndevrows == cgc_maxdevrows) {
    const int more = cgc_maxdevrows ? 2 * cgc_maxdevrows : 256;
    cgc_devrow *grown = (cgc_devrow *)realloc(cgc_devrows, more * sizeof(*grown));
    if (!grown) return;
    cgc_devrows = grown;
    cgc_maxdevrows = more;
  }
  r = &cgc_devrows[cgc_ndevrows];
  memset(r, 0, sizeof(*r));
  r->kind = kind;
  r->pinmame = pinmame;
  r->order = cgc_ndevrows++;
  snprintf(r->number, sizeof(r->number), "%s", number ? number : "");
  snprintf(r->name, sizeof(r->name), "%s", name ? name : "");
  if (details) {
    va_list ap;
    va_start(ap, details);
    vsnprintf(r->details, sizeof(r->details), details, ap);
    va_end(ap);
  }
}

static int cgc_devrow_key(const cgc_devrow *r)
{
  if (r->pinmame == CGC_DEV_NONE) return 0x30000;
  return r->pinmame & CGC_DEV_MECH ? 0x20000 + (r->pinmame & 0xffff) : r->pinmame;
}

static int cgc_devrow_cmp(const void *a, const void *b)
{
  const cgc_devrow *x = (const cgc_devrow *)a, *y = (const cgc_devrow *)b;
  if (x->kind != y->kind) return x->kind - y->kind;
  if (cgc_devrow_key(x) != cgc_devrow_key(y)) return cgc_devrow_key(x) - cgc_devrow_key(y);
  return x->order - y->order;
}

/* a CSV field: quoted when it has a comma or a quote, a quote doubled */
static void cgc_csv(FILE *f, const char *s, int last)
{
  if (strpbrk(s, ",\"\r\n")) {
    fputc('"', f);
    for (; *s; s++) { if (*s == '"') fputc('"', f); fputc(*s, f); }
    fputc('"', f);
  } else
    fputs(s, f);
  fputc(last ? '\n' : ',', f);
}

int cgc_devices_write(const char *set, void (*log)(const char *line))
{
  static const char *const kinds[] = { "switch", "coil", "servo", "motor", "lamp", "gi" };
  const char *dir = getenv("PINMAME_DEVICES");
  char path[1024], no[16], line[1100];
  FILE *f;
  int i;
  if (!dir || !*dir) { cgc_ndevrows = 0; return 0; }
  snprintf(path, sizeof(path), "%s/%s.csv", dir, set);
  f = fopen(path, "wb");
  if (!f) {
    snprintf(line, sizeof(line), "the device list %s cannot be written (no such folder, or the file is open in another program)", path);
    if (log) log(line);
    cgc_ndevrows = 0;
    return 0;
  }
  qsort(cgc_devrows, cgc_ndevrows, sizeof(*cgc_devrows), cgc_devrow_cmp);
  fputs("kind,pinmame,number,address,name,details\n", f);
  for (i = 0; i < cgc_ndevrows; i++) {
    const cgc_devrow *r = &cgc_devrows[i];
    if (r->pinmame == CGC_DEV_NONE) no[0] = 0;
    else if (r->pinmame & CGC_DEV_MECH) snprintf(no, sizeof(no), "mech %d", r->pinmame & 0xffff);
    else snprintf(no, sizeof(no), "%d", r->pinmame);
    cgc_csv(f, kinds[r->kind], 0);
    cgc_csv(f, no, 0);
    cgc_csv(f, r->number, 0);
    cgc_csv(f, "", 0); /* address: none, see src/cgc/README.md */
    cgc_csv(f, r->name, 0);
    cgc_csv(f, r->details, 1);
  }
  fclose(f);
  snprintf(line, sizeof(line), "the device list (%d rows): %s", cgc_ndevrows, path);
  if (log) log(line);
  cgc_ndevrows = 0;
  return 1;
}

const cgc_devname *cgc_devname_find(const cgc_devname *table, const char *kinds, int no)
{
  for (; table && table->kind; table++)
    if (table->no == no && strchr(kinds, table->kind)) return table;
  return NULL;
}

#endif /* HAS_CGC */
