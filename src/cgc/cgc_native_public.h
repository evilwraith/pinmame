// license:BSD-3-Clause

/* What libpinmame asks this fork's native Chicago Gaming machine beyond cgc_public.h, VPMU's contract */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Why the game did not start, or stopped by itself; "" while all is well */
const char *cgc_native_error(void);

/* As PinmameGetSetupProgress says it: 1 while the game's files are being unpacked, with a text and how far it is
   (0 to 1; -1 not known), 2 while the game is being started, 0 otherwise */
int cgc_native_loading(char *text, unsigned size, float *fraction);

/* Held around a look at a switch: the host's thread and the emulation's both make them */
void pf_pinmame_lock(void);
void pf_pinmame_unlock(void);

#ifdef __cplusplus
}
#endif
