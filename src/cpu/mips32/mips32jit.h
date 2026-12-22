// license:BSD-3-Clause

#pragma once

#include "mips32.h"

#ifdef __cplusplus
extern "C" {
#endif

/* the translator (AArch64 hosts; elsewhere mips32_jit_new gives NULL) */
void *mips32_jit_new(void);
void mips32_jit_free(void *jit);
const mips32_jblk *mips32_jit_build(void *jit, uint32_t pc, const uint8_t *code, uint32_t nwords, const mips32_jit_mem *m);

#ifdef __cplusplus
}
#endif
