// license:BSD-3-Clause

/* What libpinmame asks this fork's native Chicago Gaming machine beyond cgc_public.h, VPMU's contract */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Why the game did not start, or stopped by itself; "" while all is well */
const char *cgc_native_error(void);

/* 2 while the game is being started, as PinmameGetSetupProgress says it; 0 otherwise */
int cgc_native_loading(void);

/* Held around a look at a switch: the host's thread and the emulation's both make them */
void pf_pinmame_lock(void);
void pf_pinmame_unlock(void);

#ifdef __cplusplus
}
#endif
