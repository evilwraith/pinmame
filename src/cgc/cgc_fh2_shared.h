/* license:BSD-3-Clause */

/* What FunHouse 2.0's program and cgc-run share beside its serial lines: the first 16 MB of the pictures' memory
   (cgc_native.h's DUMB_SIZE), written by the library in the program's process (cgc_fh2_lib.c, which is C and 32-bit).
   A picture is at its handle << 24, as the other games' are */

#ifndef CGC_FH2_SHARED_H
#define CGC_FH2_SHARED_H

#define FH2_LCDS 2                  /* 0 the backbox's panel, 1 the mini playfield's */
#define FH2_BUFFERS 3               /* each panel's pictures in turn, handles 1 to 3 and 4 to 6 */
#define FH2_SHARED_SIZE (7u << 24)
#define FH2_LCD_MAX (1u << 24)

struct cgc_fh2_shared
{
	struct { unsigned frames, handle, width, height; } lcd[FH2_LCDS]; /* the picture last shown, b,g,r,x bytes; frames is written last */
	unsigned restarts;              /* how often the program has started itself again */
	unsigned pace;                  /* cgc-run's: 1 while each picture waits for a 60 Hz panel (the original game's display has no other pace) */
	unsigned late, given_up;        /* answers of the FAST board that were waited for, and that did not come */
};

#endif
