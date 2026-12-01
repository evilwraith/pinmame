// license:BSD-3-Clause

#ifndef INC_SPIKE2
#define INC_SPIKE2

/* The SPIKE 2 game CPU as PinMAME's CPU interface sees it (src/cpuintrf.c). The game is a separate
   process (src/spike2), so the CPU runs nothing: it gives the machine MAME's scheduling, vblank
   and timers, as every other machine has them */

extern int spike2cpu_ICount;

void spike2cpu_init(void);
void spike2cpu_reset(void *param);
void spike2cpu_exit(void);
int spike2cpu_execute(int cycles);
unsigned spike2cpu_get_context(void *dst);
void spike2cpu_set_context(void *src);
unsigned spike2cpu_get_reg(int regnum);
void spike2cpu_set_reg(int regnum, unsigned val);
void spike2cpu_set_irq_line(int irqline, int state);
void spike2cpu_set_irq_callback(int (*callback)(int irqline));
const char *spike2cpu_info(void *context, int regnum);
unsigned spike2cpu_dasm(char *buffer, unsigned pc);

/* 1 while the spike2 machine runs: a host's switch, lamp, solenoid and mech calls then go to
   src/spike2 as they are (libpinmame), since a SPIKE 2 machine's numbers are not a matrix's */
int spike2_machine_running(void);
/* Why the spike2 machine's game did not start, set in its machine init; empty when it started */
const char *spike2_start_error(void);

#endif
