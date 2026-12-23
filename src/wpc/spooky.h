// license:BSD-3-Clause

#ifndef INC_SPOOKY
#define INC_SPOOKY

/* The CPU of the Spooky machines on the Warden board (src/wpc/spooky.c): the game is a process of its own
   (src/spooky), so the CPU runs nothing: it gives the machine MAME's scheduling, vblank and timers */

extern int spookycpu_ICount;

void spookycpu_init(void);
void spookycpu_reset(void *param);
void spookycpu_exit(void);
int spookycpu_execute(int cycles);
unsigned spookycpu_get_context(void *dst);
void spookycpu_set_context(void *src);
unsigned spookycpu_get_reg(int regnum);
void spookycpu_set_reg(int regnum, unsigned val);
void spookycpu_set_irq_line(int irqline, int state);
void spookycpu_set_irq_callback(int (*callback)(int irqline));
const char *spookycpu_info(void *context, int regnum);
unsigned spookycpu_dasm(char *buffer, unsigned pc);

/* Why the machine has no game: it did not start, or has ended since; empty while it runs */
const char *spooky_game_error(void);

#endif /* INC_SPOOKY */
