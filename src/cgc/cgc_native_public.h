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

/* A set out of its maker's own installer (cgc_installer.h). has: 1 for a set there is one of. from: looks for it in the
   folder roms and makes roms/<set>; 0 when it is not there, else 1 and what came of it in message */
int cgc_native_has_installer(const char *set);
int cgc_native_from_installer(const char *roms, const char *set, char *message, unsigned size);

/* Held around a look at a switch: the host's thread and the emulation's both make them */
void pf_pinmame_lock(void);
void pf_pinmame_unlock(void);

#ifdef __cplusplus
}
#endif
