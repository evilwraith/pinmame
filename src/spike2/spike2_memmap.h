// license:BSD-3-Clause

/* PinMAME spike2 subsystem - a title's memory map from its game program (spike2_memmap.cpp) */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Writes the memory map of the set whose game program is game_program into memmaps_dir (a table's
   pinmame/memmaps: index.json, platforms/stern-spike2.json, maps/stern/spike2/<set>.map.json), unless
   the folder already holds this generator's map for this game, or an index.json of somebody's own.
   1: written; 0: nothing to do; -1: not written (note says why). note also names what was written */
int spike2_write_memmaps(const char *game_program, const char *memmaps_dir, const char *set_name, char *note, unsigned note_size);

#ifdef __cplusplus
}
#endif
