// license:BSD-3-Clause

/* PinMAME procgame subsystem - the contract with PinMAME's half of the build

   A P-ROC game (pyprocgame, SkeletonGame) is a Python program that drove a P-ROC board in a real
   machine. Here it runs as a separate process, with a fake board that reads and writes a block of
   shared memory (ProcShm.h). This header is the one crossing between that subsystem and
   src/wpc/procgame.c: plain C, and it includes no PinMAME header. src/procgame/procgame_pinmame.cpp
   implements it.

   Numbers are VPinMAME's for a WPC machine, which the game process already speaks: lamps 11-88,
   solenoids 1-63 (the flipper hold coils at 34, 36, 46, 48), GI strings 0-4, switches 1-8
   (dedicated), 11-98 (matrix) and 111-118 (flipper). Nothing here waits on the game process except
   procgame_start(), which runs once */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#define PROCGAME_LAMPS    90 /* lamp numbers 0-89, 11-88 used */
#define PROCGAME_COILS    64 /* solenoid numbers 0-63 */
#define PROCGAME_GI        5
/* The largest display a game may have: a SkeletonGame game draws at the size its config.yaml asks
   for (Gremlins 271x148, Evil Dead 520x290, Rick and Morty 1280x720), a pyprocgame game 128x32,
   Fathom Revisited's three LCDs side by side 1920x360. A side at most, and the bytes of a picture */
#define PROCGAME_MAX_WIDTH  1920
#define PROCGAME_MAX_HEIGHT 720
#define PROCGAME_MAX_BYTES  (1280 * 720 * 3)

/* 1 if dir holds a game (ProcBridge::IsGameDir: pyprocgame's, SkeletonGame's, the Mission Pinball Framework's or
   American Pinball's layout) */
int procgame_is_game_dir(const char *dir);

/* The game named name is not in proc_dir but may lie beside it as its maker's package or in a zip
   (ProcBridge::PackageWaiting): 1 if so. procgame_set_up makes its folder from that, blocking, with
   progress called on this thread; 1 when it is there, 0 with the reason in error, empty when none of it is this game */
int procgame_package_waiting(const char *proc_dir, const char *name);
int procgame_set_up(const char *proc_dir, const char *name, void (*progress)(const char *text, float fraction, void *context), void *context,
                    char *error, unsigned error_size);

/* The game the machine runs: the host names its directory before it starts the machine
   (PinmameSetProcGameDir). Empty until then */
void procgame_set_game_dir(const char *dir);
const char *procgame_game_dir(void);

/* Starts the game in game_dir and waits until its setup has run, for at most timeout_ms (0: the
   default, 30 s). The game process loads a 40k-line Python program, so this is seconds. 0 on
   failure, with the reason in error */
int procgame_start(const char *game_dir, unsigned timeout_ms, char *error, unsigned error_size);
/* Asks the game to leave its loop, so it saves what it keeps on disk, and reaps it */
void procgame_stop(void);
/* 1 while the game process runs; when it has stopped, why, in reason */
int procgame_running(char *reason, unsigned reason_size);

/* Takes the game's outputs as they are now; 0 when the game was writing them, and the last ones
   stand. Then the getters below read what it took */
int procgame_poll(void);
int procgame_lamp(int number);
int procgame_coil(int number);
int procgame_gi(int index);

/* A switch change, queued for the game; dropped, not waited for, if the game is a queue behind */
void procgame_set_switch(int number, int closed);

/* The game's display, fixed once it has started: its size, and the newest frame as RGB24 rows
   into rgb (width * height * 3 bytes), 1 when it is new since the last call. A pyprocgame game's
   128x32 dots come through its palette (dmd_palette.bin beside the game, white when it has none) */
void procgame_display_size(unsigned *width, unsigned *height);
int procgame_display_frame(unsigned char *rgb);

/* Sound: what the game mixes, 16-bit interleaved at procgame_audio_rate() with
   procgame_audio_channels() channels (0 until it has started). Takes up to frames frames and
   returns how many it took; backlog beyond 200 ms is dropped, not played late */
unsigned procgame_audio_rate(void);
unsigned procgame_audio_channels(void);
unsigned procgame_audio(short *dst, unsigned frames);

/* A game made for its own machine on a P3-ROC (machineType pdb) has no VPinMAME numbers: its
   switches, coils and RGB LEDs go by the names in its machine yaml, in a block of its own beside
   the shared one (ProcNames.h). Whether the game that runs is one is settled when it has started,
   before the first switch is passed on, and stands until it stops.

   These are safe from any thread and never wait on the game. What "changed since the last call"
   is kept for one caller of each function. Indices are positions in the name table, from 0 */
#define PROCGAME_NAMES_NO_GAME   0 /* no game runs */
#define PROCGAME_NAMES_NOT_READY 1 /* the game is starting */
#define PROCGAME_NAMES_NONE      2 /* the game runs and speaks numbers */
#define PROCGAME_NAMES_READY     3
#define PROCGAME_NAME_SWITCH 0
#define PROCGAME_NAME_COIL   1
#define PROCGAME_NAME_LED    2
int procgame_names_state(void);
int procgame_name_count(int kind);
/* The name of item index into name; 0 outside the table */
int procgame_name(int kind, int index, char *name, unsigned size);
/* A switch by name or index: 1 active, 0 inactive. By name it may be set before the game is ready
   and is passed on when it is; an unknown name is said once on stderr. "Before the game is ready"
   begins at procgame_start(): with no game (PROCGAME_NAMES_NO_GAME) a call is dropped, so a host
   sets no switch before its Run has returned with the machine running (src/wpc/procgame.c starts
   the game in its machine init, and a table's Controller.Run waits for that) */
void procgame_set_named_switch(const char *name, int active);
void procgame_set_named_switch_index(int index, int active);
/* (index, value) pairs into pairs, at most max_pairs of them; what does not fit comes at the next
   call. Coils: the level, 0 to 100; a coil driven at any time since the last call is given as
   driven and its 0 at the next call at the earliest. LEDs: the colour as 0x00BBGGRR. Displays (a
   score display's line, in the order they came): (display, command), with its newest text from
   procgame_display_text() */
int procgame_changed_coils(int *pairs, int max_pairs);
int procgame_changed_leds(int *pairs, int max_pairs);
int procgame_changed_displays(int *pairs, int max_pairs);
int procgame_display_text(int display, char *text, unsigned size);
int procgame_flippers_enabled(void);
/* A game that says VPMU's numbers beside its names (ProcNumbers.h: American Pinball's two) is one a table may drive by
   numbers as well: switches 0-127, solenoids 1-66 (33 the flippers are enabled, 46 / 48 the right / left flipper), lamps from
   1, three to an RGB light, mechs. They go past the core's matrices, so libpinmame passes its calls on to these.
     selected   the game named by procgame_set_game_dir() is of that kind: its switches may be set before it is started,
                which starts with its balls in the trough and the coin door shut unless told otherwise
     running    it runs and has said its numbers
   procgame_set_levels: PinMAME's SolMask(2): 1 solenoids as levels of 0 to 255, 2 lamps too */
int procgame_numbers_selected(void);
int procgame_numbers_running(void);
void procgame_set_levels(int mode);
void procgame_set_number_switch(int number, int closed);
int procgame_get_number_switch(int number);
int procgame_get_number_solenoid(int number);
int procgame_get_number_lamp(int number);
int procgame_get_number_mech(int number);
int procgame_changed_number_solenoids(int *numbers, int *states, int max);
int procgame_changed_number_lamps(int *numbers, int *states, int max);
/* The next line of what such a game shows on its screen by name, "A <id> <0|1>": 1, or 0 when there is none. For tables with
   pictures of their own; the newest 1024 are kept */
int procgame_screen_event(char *text, unsigned size);
/* src/wpc/procgame.c, once a frame: takes them from the helper */
void procgame_pump_screen_events(void);
/* src/wpc/procgame.c, on its own thread: the switches set above go to the game. A game with names
   takes no numbered switch */
void procgame_pump_named_switches(void);

/* Diagnostics: the game loop's heartbeat, torn reads, and the audio dropped to stay in step */
void procgame_stats(unsigned *heartbeat, unsigned *torn_reads, unsigned *audio_resyncs, unsigned *audio_dropped_bytes);

#ifdef __cplusplus
}
#endif
