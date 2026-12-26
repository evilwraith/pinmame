// license:BSD-3-Clause

/* PinMAME spike2 subsystem - the contract with PinMAME's half of the build (src/wpc/spike2.c) and
   with libpinmame.

   A Stern SPIKE 2 game (2017-: Guardians of the Galaxy, Iron Maiden, Godzilla, ...) is a 32-bit ARM
   Linux program. On the RK3588 cabinets it runs natively, as itself, in a sandbox beside the host,
   with the hardware shim of the Pinball Asset Decryptor project (PAD, MIT,
   github.com/davidvanderburgh/pinball-asset-decryptor) loaded into it: the shim answers for the
   machine's boards and publishes what the game does with them in two blocks of shared memory, "padsw"
   (switches in) and "padled" (LEDs, coils, steppers out). This subsystem is the other side of those
   two blocks. Plain C, and it includes no PinMAME header; src/spike2/spike2_bridge.cpp implements it.
   Plan and measurements: the fork's notes, spike2-pinmame-driver-plan.md.

   The game's sandbox is built, and the game run and stopped, by a helper process, spike2-run, which
   lies beside the library (src/spike2/spike2_run.cpp).

   There is no ROM: the game is a directory the host names before it starts the machine,

       <dir>/<title>/            the title's tree from the machine's SD card, as it is
       <dir>/stage-os.tar        the card's OS partition with the shim in it
       <dir>/<title>.conf        the shim's switches for this title
       <dir>/<map>.padmap        the table's numbers (below); "game <title>" in it names the title
                                 when the map has a name of its own
       <dir>/s2game.py           (titles prepared before spike2-run existed) the script that helper was
                                 ported from; used only when no spike2-run lies beside the library
       <dir>/host/               the LCD and video hosts
       <dir>/data/<title>.tar    the machine's saved data, kept across runs

   Numbers are Stern's own, as PAD's table maps use them:
     switches   1000 + the game's switch id (1-255); 9008-9011 the coin door's service buttons;
                a small number the map rewrites ("swrw")
     solenoids  1000 + node * 16 + the coil's index on its board, and the small number the map gives
                a coil ("sol"); the map's "gameon" number is on while the flippers are armed
     lamps      1000 + node * 100 + the LED's index on its board, 1 lit / 0 dark; a map group
                ("lamp <n> <order> <node> <idx> ...") is one insert under its own number, and a group
                of three is an RGB insert whose value is its colour (0xBBGGRR, never 0 or 1)
     mechs      the map's ("mech <n> stepper <node> <motor>": steps from home; "mech <n> magmode":
                the Mag Sensor board's mode)

   Every call below but spike2_start() and spike2_stop() is a memory read or write and does not
   wait; the switch, lamp, solenoid and mech calls are made by the host's script thread. */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* The game the machine runs, named by the host (PinmameSetSpike2Game). Strings are copied; NULL
   members read as "" */
typedef struct {
  const char *dir;             /* the title's place (above) */
  const char *map;             /* the map's name, what the table calls the game; "" = the directory's only map */
  const char *stage;           /* where the sandbox is built, a tmpfs directory; "" = /tmp/s2stage */
  const char *lcd_output;      /* the panel the machine's LCD goes to (a connector name); "" = no LCD */
  const char *wayland_display; /* the compositor the LCD host joins as a client, */
  const char *xdg_runtime_dir; /*   and where its socket is */
  const char *gpu_dir;         /* the directory of the GPU userspace the LCD host may load */
} spike2_setup;

/* Where the subsystem's log lines go (libpinmame's log); stderr until set */
void spike2_set_log(void (*info)(const char *text), void (*error)(const char *text));

/* Where a table's SPIKE 2 game is, for a host that knows only the table's folder: writes the directory to
   name in spike2_setup.dir and returns 1, or returns 0 when the folder holds none. map "": any game at
   all (asked before a table is loaded, so it reads no archive: a few stat calls and a directory listing);
   a map's name: that map is there. Two layouts are known, and the set layout wins when a folder has both:
     <table>/pinmame/roms/   <set>.padmap with <set>.os.tar and the card's game folder <set>/ beside it
     <table>/spike2/         stage-os.tar, <map>.padmap and <title>/  (the layout before sets)
   A table patched by PAD's kit names the title instead of a set (james_bond_le): it runs the folder's set of
   that title with PAD's own map, <dir>/<name>.padmap or the library's spike2/padmaps/<name>.padmap. Such a
   name is answered with 1 also when the folder's set is another title: spike2_start() then says which. */
int spike2_find_game(const char *table_dir, const char *map, char *dir, unsigned dir_size);

/* Names the game; NULL: none. 0 while the machine runs (it keeps the game it has) */
int spike2_set_game(const spike2_setup *setup);
/* 1 once a game is named: from then on switches written before the machine runs are kept for it */
int spike2_selected(void);
/* Does the folder named in spike2_setup.dir hold the set <name> (its map, OS stage and game folder)? 1 and a
   description for a host that asks whether the library "has" a game before it names one: VPMU's spike2.vbs
   takes VPX's own PinMAME when Games(<set>).Description is not empty */
int spike2_known_set(const char *name, char *description, unsigned size);
/* 1 while a card image in the selected folder is being made into its set (the machine's start waits for that:
   the host sees a machine still starting), with one short line for a person and how far it is, 0 to 1
   (-1: not known yet); 0 when no setup runs. Takes no lock the start holds: a host calls it while it waits */
int spike2_setup_progress(char *text, unsigned size, float *fraction);
/* The host's output mode, PinMAME's SolMask(2): 2 = lamps and coils as levels (0 to 255). Only a map with
   "face manual" follows it; a PAD map's numbers and values stay as they are */
void spike2_set_levels(int mode);

/* Starts the named game's process now, ahead of the machine: a SPIKE 2 game boots for most of a
   minute, and a host that knows its table early (the table file is being opened) can let it boot
   meanwhile. spike2_start() adopts it. 1 when a game process runs afterwards */
int spike2_prestart(void);
/* Stops a game started ahead that no machine adopted */
void spike2_cancel_prestart(const char *why);

/* The machine's init and stop. spike2_start() loads the map, adopts the game started ahead or
   starts it, and starts reading its sound; 0 with the reason in error when it cannot */
int spike2_start(char *error, unsigned error_size);
void spike2_stop(void);
/* 1 while the game's helper process runs; when it has gone, why, in reason */
int spike2_running(char *reason, unsigned reason_size);
/* 1 once the game is alive: its shim has published the two blocks and they are attached */
int spike2_ready(void);
/* The table begins to play now (a host that waited for spike2_ready() behind its loading screen
   says so): the table's switches are handed to the game a moment later, once its balls have
   settled. Without this call that moment counts from the first lamp or solenoid read */
void spike2_play_starts(void);

void spike2_set_switch(int number, int closed);
int spike2_get_switch(int number);
int spike2_get_lamp(int number);
int spike2_get_solenoid(int number);
/* What changed since the last call, up to max entries (the rest at the next call); the count */
int spike2_changed_lamps(int *numbers, int *states, int max);
int spike2_changed_solenoids(int *numbers, int *states, int max);
/* The CPU board's backbox light (the game's "BACKBOX GI", node 0 LED 0), 0-255; -1 while nothing has
   published it: before the game lights it, and for a game whose devices PAD's shim answers */
int spike2_backbox_level(void);
int spike2_get_mech(int number);

/* The game program's memory at its own addresses (a fixed-address executable loaded at 0x8000: its
   data and bss hold the settings, audits, high scores and the game's state), for libpinmame's memory
   maps and PinmameReadMainCPUMemory. Copies size bytes and returns size, or 0 when any of them cannot
   be read (no game yet, an address the game has not mapped). One system call, no lock, any thread */
int spike2_read_memory(unsigned address, unsigned char *buffer, int size);

/* The machine's other display, where a title has one (Star Wars' playfield LCD, 480x272): the picture the
   game composes for the CPU board's second output, at the panel's size, as the LCD host hands it out.
   spike2_display2_size: 1 and the size once the game has drawn a frame there. spike2_display2_copy: when
   the newest frame is not the one *serial names, copies it (R G B A, top row first, pitch bytes a row),
   sets *serial and returns 1; 0 when there is none, no newer one, or the size is not the display's. Made
   for a render thread, each frame: one short lock of its own and one copy, no wait for the game */
int spike2_display2_size(unsigned *width, unsigned *height);
int spike2_display2_copy(unsigned char *rgba, unsigned pitch, unsigned width, unsigned height, unsigned *serial);

/* 1 if the map says the table's own sound of that name stays silent ("mute <name>": the machine
   plays its own music and voices, and a table made for another ROM still carries that ROM's) */
int spike2_sound_muted(const char *name);

/* Sound: what the game's sound board would play, 16-bit interleaved at spike2_audio_rate() with
   spike2_audio_channels() channels (0 until the game has opened its sound device). Takes up to
   frames frames and returns how many; a backlog beyond 200 ms is dropped, not played late */
unsigned spike2_audio_rate(void);
unsigned spike2_audio_channels(void);
unsigned spike2_audio(short *dst, unsigned frames);

#ifdef __cplusplus
}
#endif
