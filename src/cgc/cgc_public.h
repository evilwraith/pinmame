// license:BSD-3-Clause

/* PinMAME Chicago Gaming subsystem - the contract with PinMAME's half of the build

   The subsystem includes no PinMAME headers, and this plain C header is the one crossing between
   them, included by src/wpc/cgcpf.c and implemented by src/cgc/cgc_pinmame.cpp.

   Pulp Fiction (2020) is Play Mechanix's `pin`, an ARMv7 Linux program on a BeagleBone Black: it
   runs with its own Ubuntu 12.10 libraries from the set (every name under root/), talks to its
   controller board through the PRU, reads the cabinet switches on GPIO and plays its sound through
   /dev/dsp (src/cgc/cgc_devices.cpp). Switches are the program's own indices 0-79 (its name table;
   1.02's at 0xea584), as the wire has them (closed = the contact made; an opto is closed while its beam is
   clear) */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* The emulated CPU's clock: PinMAME's MDRV_CPU_ADD and the subsystem's time base both use it */
#define CGC_CPU_HZ 1000000000

#define PF_SWITCHES 80
#define PF_FRAM_SIZE 8192

/* One of the machine's files: its name in the ROM set, its path on the machine, and its bytes, which
   the caller keeps alive until cgc_pinmame_stop() */
typedef struct cgc_file
{
	const char *name;
	const char *path;
	const unsigned char *data;
	unsigned long long size;
} cgc_file;

/* Where the subsystem's log goes beside stderr (CGC_LOG=1 in the environment: all of it) */
void cgc_pinmame_set_log(void (*sink)(const char *line));
void cgc_pinmame_stop(void);
/* 1 while the game program runs; else 0, with why it stopped */
int cgc_pinmame_running(char *reason, unsigned reason_size);
/* Copies `size` bytes of the game program's memory from `address` on, from any thread: its image
   and heap, where its variables are. Returns size, or 0 when the range cannot be read */
unsigned cgc_pinmame_read_memory(unsigned address, unsigned char *buffer, unsigned size);

/* Starts Pulp Fiction: files are the ones PinMAME loaded as ROMs (names root/..., path set), set
   the ROM set itself - its stored zip or its folder, a path on the host - for the rest (the sound
   banks), fram the 8 KB FRAM as pf_pinmame_fram() gave it or NULL for a new machine. Balls and drop
   targets are the host's to move; the briefcase is modelled. 0 on failure, with the reason */
int pf_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                     const unsigned char *fram, unsigned fram_size, char *error, unsigned error_size);
/* Runs `cycles` CPU cycles, in 20 us slices with the PRU's mailbox answered between them */
int pf_pinmame_run(int cycles);
/* cgc_pinmame_read_memory() for Pulp Fiction: also answers 0x1000-0x101f, the game state the program
   keeps in a block that moves (cgc_pinmame.cpp): game over, the ball, the player up, the scores */
unsigned pf_pinmame_read_memory(unsigned address, unsigned char *buffer, unsigned size);
/* The FRAM's 8 KB (settings, audits, high scores), copied into dst when it fits */
unsigned pf_pinmame_fram(unsigned char *dst, unsigned capacity);

/* Where the running program keeps its message words (8 bytes each), its coil test's records and its
   lamp test's (its release's addresses: cgc_pf_program.h); 0 before a start */
int pf_pinmame_tables(unsigned *words, unsigned *coil_test, unsigned *lamp_test);
const char *pf_pinmame_switch_name(int index); /* "" for an index the program has no name for */
int pf_pinmame_switch_closed(int index);
void pf_pinmame_set_switch(int index, int closed);

/* The outputs as the program last sent them: image = the controller packet's 39 bytes (lamps 0-119
   in 0-14, MOTOR 15, FLIPPER 18, SOL 0-23 in 19-21), bbox = the 24 backbox lamps on the GPIO latch
   (3 bytes), pwm = the 5 PWM pages of 16 levels (pages 2-4: lamps 120-167) - any may be NULL */
void pf_pinmame_outputs(unsigned char *image, unsigned char *bbox, unsigned char *pwm);
/* The lamps the program switches rather than sets a level for, 0-255, as their on-time over about the
   last 30 ms: it dims and ramps them by dithering. 146 of them: 0-119 the playfield's, 120-143 the
   backbox's, 144-145 the topper's flashers */
void pf_pinmame_lamp_levels(unsigned char *levels);
/* Display 1-5's seven digits, digit 0 the rightmost: 17 segment bits each (16 segments with split top
   and bottom bars, bit 16 the comma), as the program's font draws them */
void pf_pinmame_digits(int display, unsigned *segments);
/* The briefcase's position as its two optos code it (switch 36 x 2 + switch 37): 0-3, met in the
   order 1, 0, 2, 3 along its travel; 3 is FORWARD, where it rests at power-up. -1 before the first look */
int pf_pinmame_briefcase(void);
/* Sound: what the game wrote to /dev/dsp, 16-bit stereo at pf_pinmame_audio_rate(); takes up to
   `frames` frames, the number taken */
unsigned pf_pinmame_audio_rate(void);
unsigned pf_pinmame_audio(short *dst, unsigned frames);

/* Cactus Canyon (Chicago Gaming's remake, 2021): CGC's own engine Z5, `pin`, an ARMv7 Linux program
   on a BeagleBone Black (Debian 7.5, glibc 2.13, SDL 1.2), runs with its own libraries from the set
   (every name under root/, the game at /home/debian/pin). It drives the cape itself through /dev/mem
   (src/cgc/cgc_cc.cpp): the controller board's PIC and the 8 KB FRAM on McSPI0, the cabinet's
   switches on a GPIO bus. Its colour DMD is the picture on its DRM display; its sound, the DCS
   board's, which the engine plays itself, goes through SDL to /dev/dsp. Switches are the program's
   own numbers 0-91: 0-15 the cabinet's, 16-79 the playfield matrix, 80-91 those the controller
   board's PIC passes on from its UART (closed = the contact made) */
#define CC_SWITCHES 92
#define CC_FRAM_SIZE 8192
#define CC_PIC_PACKET 24

/* Starts Cactus Canyon: files and set as for Pulp Fiction, fram the 8 KB FRAM as cc_pinmame_fram()
   gave it or NULL for a new machine. 0 on failure, with the reason */
int cc_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                     const unsigned char *fram, unsigned fram_size, char *error, unsigned error_size);
int cc_pinmame_run(int cycles);
unsigned cc_pinmame_fram(unsigned char *dst, unsigned capacity);
/* Adjustment n (0-191 the game's, 192-... the engine's) as the FRAM holds it now: the 16-bit word at
   0xC00 + 2n; -1 before the machine runs or out of range */
int cc_pinmame_adjustment(int n);
void cc_pinmame_set_switch(int no, int closed);
int cc_pinmame_switch_closed(int no);
/* The outputs as the program last sent them: pic = the PIC packet's 24 bytes (0x13, 22 bytes of
   outputs, the checksum), cabinet = the two bytes it latches on the cabinet bus - either may be NULL */
void cc_pinmame_outputs(unsigned char *pic, unsigned char *cabinet);
/* Each output's last 32 states, one a PIC packet (about a millisecond), the newest in bit 0, into
   history[CC_OUTPUTS]: 0-79 the program's lamps, 80-95 its flashers 0-15, 96-99 its flipper drivers
   0-3 (left flipper, right flipper, Bart topper, Bart toy), 100-103 the PIC's PWM outputs (the
   train's two, beer, mine: the train forward on 100 and reverse on 101 while adjustment 294 is 0, the
   other way round otherwise - z5_pfpwm_stuff), 104-127 its coils 0-23, 128-130 the J8 RGB LED (red, green,
   blue: software PWM on GPIO) */
#define CC_OUTPUTS 131
#define CC_OUT_LAMP 0
#define CC_OUT_FLASH 80
#define CC_OUT_FLIP 96
#define CC_OUT_PWM 100
#define CC_OUT_SOL 104
#define CC_OUT_J8 128
void cc_pinmame_output_history(unsigned *history);
/* The RGB channels' levels (0-255) as the program last set them, into rgb[CC_RGB_CHANNELS]: 0-8 the
   three GI zones (GI3 green, GI3 red, GI2 blue, GI2 green, GI2 red, GI1 blue, GI1 green, GI1 red, GI3
   blue), then the toys' and the topper's colours */
#define CC_RGB_CHANNELS 112
void cc_pinmame_rgb(unsigned char *rgb);
/* The controller board's command channel: command cmd's last argument (0-255), -1 before the first.
   0x21-0x24 the PWM outputs' duty, 0x2a the flippers' strength, 0x61-0x6a the Bart topper's moves */
int cc_pinmame_command(int cmd);
/* The J118 RGB LED on the controller board: red, green, blue, 0-8 each */
void cc_pinmame_j118(unsigned char *rgb);
/* The Saloon kit's USB board, into state[CC_SALOON_STATE]: 0 present (1 once the program talks to it),
   1 the door's position (0 closed - 255 open), 2 its status (0 unknown, 1 closed, 2 opening, 3 open,
   4 closing), 3 the last door command (1 open, 2 close, 3 the motor nudged), 4-13 its ten lamps'
   levels, 0-16: BART 1-5, none, SALOON GI, FLASH, LOCK 1, LOCK 2 */
#define CC_SALOON_STATE 14
void cc_pinmame_saloon(unsigned char *state);
/* The picture the program last showed on its display, as b,g,r,x bytes (width x height x 4: little endian
   0x00RRGGBB words, the fourth byte unused) into bgra when it is not NULL; the pictures shown so far, 0 before the first */
unsigned cc_pinmame_display(unsigned char *bgra, unsigned *width, unsigned *height);
/* Sound: what the game wrote to /dev/dsp, 16-bit stereo at cc_pinmame_audio_rate() */
unsigned cc_pinmame_audio_rate(void);
unsigned cc_pinmame_audio(short *dst, unsigned frames);

/* Chicago Gaming's WPC remakes (Medieval Madness, Attack From Mars, Monster Bash): `emumm`, Steve
   Ellenoff's WPC-95 emulator with Chicago Gaming's colour DMD, menus and sound on top, an ARMv7 Linux
   program on a BeagleBone Black (Debian 7.5, glibc 2.13, SDL 1.2), runs with its own libraries from
   the set (every name under root/, the game in /home/debian/emumm). Inside it a 6809 runs the stock
   Williams ROM. It drives the cape Cactus Canyon's engine also drives (src/cgc/cgc_wpc.cpp): the
   controller board's PIC and the SPI FRAM on McSPI0, the cabinet's switches on a GPIO bus. Its colour
   DMD is the picture on its DRM display; its sound, pre-rendered DCS samples, goes through SDL to
   /dev/dsp. The driver reads the WPC state the program keeps (its `emuio` block: lamps, solenoids,
   switches; its 6809's memory) with cgc_pinmame_read_memory */
#define WPC_REMAKE_FRAM_SIZE 32768
#define WPC_REMAKE_PIC_PACKET 18

/* A build's tables and its PIC's answer (src/cgc/cgc_wpc.h, cgc_wpc_build) */
typedef struct cgc_wpc_title
{
	const char *program;        /* the game program's path on the machine */
	int map_format;             /* 0: MM's ints; 1: AFM's and MB's entries */
	int pic_data;               /* the PIC's data bytes after its 'C' */
	int pic_switch_first;       /* the first switch byte among them */
	unsigned char pic_first;    /* the first data byte (revision, status) */
	unsigned pic_map, pic_map_count, map_pointers, cabinet_map, system_map, system_map_count, entry_size;
	unsigned cp_key;            /* the copy-protection key table, 0 for none */
} cgc_wpc_title;

/* Starts a WPC remake: files and set as for Pulp Fiction, fram the 32 KB FRAM as wpc_pinmame_fram()
   gave it or NULL for a new machine. 0 on failure, with the reason */
int wpc_pinmame_start(const cgc_wpc_title *title, const cgc_file *files, unsigned count, const char *set,
                      const unsigned char *fram, unsigned fram_size, char *error, unsigned error_size);
int wpc_pinmame_run(int cycles);
unsigned wpc_pinmame_fram(unsigned char *dst, unsigned capacity);
/* The switches as the Williams ROM reads them, raw (1 = closed; an opto's beam clear): matrix[c - 1]
   the matrix's column c (bit r - 1 = row r), system[0] the coin door D1-D8, system[1] the flipper
   switches F1-F8 */
void wpc_pinmame_set_switches(const unsigned char *matrix, const unsigned char *system);
/* The outputs as the program last sent them: the PIC packet's 18 bytes, the two bytes it latches on
   the cabinet bus - either may be NULL */
void wpc_pinmame_outputs(unsigned char *pic, unsigned char *cabinet);
/* As cc_pinmame_display and cc_pinmame_audio */
unsigned wpc_pinmame_display(unsigned char *bgra, unsigned *width, unsigned *height);
unsigned wpc_pinmame_audio_rate(void);
unsigned wpc_pinmame_audio(short *dst, unsigned frames);
/* FunHouse 2.0 / Rudy's Nightmare (2022): Pedretti's kit for the 1990 Williams FunHouse. The game is
   `pinterface`, an ARMv8-A AArch32 Linux program on a Raspberry Pi 4 (glibc 2.35, SDL2, FFmpeg 4.4),
   which runs the original playfield through a FAST FP-CPU-2000 board and plays its sound on a
   PinSound XL board (src/cgc/cgc_fh2.cpp). The set holds the Pi's root filesystem with the game at
   /opt, as the machine's run.sh installs it. Numbers here are the kit's: switches by roster number
   1-112 as the FAST board reports them (1 = closed on the board), drivers, lamps and GI strings
   0-based as the program sends them */
#define FH2_SWITCHES 112
#define FH2_DRIVERS 64
#define FH2_LAMPS 64
#define FH2_GIS 8

/* Starts FunHouse 2.0: files and set as for Pulp Fiction; nv the block fh2_pinmame_nvram() gave
   (the files the game wrote: its EEPROM, and the classic game's battery RAM), or NULL for a new
   machine, which starts as the kit does: at the game-select screen. 0 on failure, with the reason */
int fh2_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                      const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size);
/* Runs the program, and the classic game's board while it is on. The program restarts itself (its
   own script) to leave the classic game, or when START is held five seconds: that happens here,
   with its files and the switches kept */
int fh2_pinmame_run(int cycles);
/* The classic game. The kit plays the 1990 FunHouse (ROM L-9) on a WPC emulation board of its own,
   which the program switches on when Original is picked on its select screen; the board then runs
   the playfield in the program's place, and the program only shows its display. 1 while that board
   runs: the switches go to it and the outputs come from it, in WPC's numbers. The ROM comes out of
   the board's firmware in the set (update/fast/fh_e112_f201.hex); the board's battery RAM is kept
   with the program's files (fh2_pinmame_nvram) */
int fh2_pinmame_classic(void);
void fh2_pinmame_classic_switch(int no, int active); /* matrix switch 11-88, at the level the ROM reads */
void fh2_pinmame_classic_cabinet(int bits);          /* the coin door column: coins 1-4, Escape, Down, Up, Enter */
int fh2_pinmame_classic_solenoid(int no);            /* 1-28 */
int fh2_pinmame_classic_lamps(int column);           /* 0-7: lamp column + 1, bit r its row r + 1 */
int fh2_pinmame_classic_gi(int n);                   /* string 0-4: 0-8 */
int fh2_pinmame_classic_flippers(void);              /* the flipper relay */
/* The files the game wrote, as one block: copied into dst when it fits; the size either way */
unsigned fh2_pinmame_nvram(unsigned char *dst, unsigned capacity);
void fh2_pinmame_set_switch(int roster, int closed);
int fh2_pinmame_switch_closed(int roster);
/* Driver n: 1 while on, or when it pulsed since the last look (a 30 ms tap can fall between two) */
int fh2_pinmame_driver(int n);
int fh2_pinmame_driver_held(int n); /* 1 while the program holds it on, whatever it taps */
int fh2_pinmame_lamp(int n);
int fh2_pinmame_gi(int n); /* 0-255 */
/* The FAST board's watchdog: kicks so far (about 95 a second while the game runs) */
unsigned fh2_pinmame_watchdogs(void);
/* The LCD panels: display 0 the backbox's (1280x390), 1 the mini playfield's (480x800). The latest
   frame the game showed, as b,g,r,x bytes (as cc_pinmame_display), into bgra when it is not NULL
   (width x height x 4 bytes); the frames shown so far, 0 before the first */
#define FH2_DISPLAYS 2
unsigned fh2_pinmame_display(int display, unsigned char *bgra, unsigned *width, unsigned *height);
/* Sound: the PinSound board's mix of the cues the game names, 16-bit stereo at FH2_AUDIO_RATE; fills
   `frames` frames (silence when there is no pack in the set) */
#define FH2_AUDIO_RATE 44100
void fh2_pinmame_audio(short *dst, unsigned frames);

/* Whirlwind: Total Chaos (2023): Pedretti's kit for the 1990 Williams Whirlwind, the same program on
   the same boards (src/cgc/cgc_fh2.h has what differs). It starts here, and everything else is the
   fh2_pinmame_ functions': run, NVRAM, switches (roster 1-64 are the matrix's own numbers, 91 and 93
   the coin door's Advance and Up/Down), drivers, lamps, display 0, and sound, at WW_AUDIO_RATE. It has
   no GI strings (its GI relays are drivers) */
int ww_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                     const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size);
/* The machine's auxiliary latch: bit n is the Williams game's solenoid 37 + n */
int ww_pinmame_aux(void);
/* 1 while the program is in its service menu */
int ww_pinmame_in_menu(void);
/* The Original game, as FunHouse 2.0's classic one: the 1990 Whirlwind (ROM L-3) on a System 11B board
   of its own, from the board's firmware in the set (update/_fast/ww_e125_f215_test.hex). 1 while that
   board runs the playfield: the switches go to it and the outputs come from it, in System 11's numbers */
int ww_pinmame_classic(void);
void ww_pinmame_classic_switch(int no, int closed); /* 1-64 */
void ww_pinmame_classic_door(int buttons);          /* the coin door's, held down: 1 back, 2 down, 4 up, 8 enter */
int ww_pinmame_classic_solenoid(int no);            /* 1-32 (17-22 the special ones, 23 game on), 37-41 */
int ww_pinmame_classic_lamps(int column);           /* 0-7: bit r is lamp column x 8 + r + 1 */
#define WW_AUDIO_RATE 48000

/* ---- Tales of the Arabian Nights (Pedretti's remake, 2026): CGC's Z5 engine on a Raspberry Pi, an
   AArch64 Linux program, with FAST's Neuron controller and LED boards on its serial ports
   (src/cgc/cgc_totan.h has their protocol). Switches, drivers and LEDs have the boards' own numbers;
   src/wpc/cgctotan.c has the Williams game's for them */
#define TOTAN_SWITCHES 128
#define TOTAN_DRIVERS 48
#define TOTAN_LEDS 640
/* Starts it: files and set as for Pulp Fiction; nv the block totan_pinmame_nvram() gave, or NULL for
   a new machine (which asks for its factory settings first). 0 on failure, with the reason */
int totan_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                        const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size);
/* Runs the program for `cycles` of PinMAME's CGC_CPU_HZ clock */
int totan_pinmame_run(int cycles);
/* Its settings, audits and scores (the files fram.bin and BIOS.bin), as one block: copied into dst
   when it fits; the size either way */
unsigned totan_pinmame_nvram(unsigned char *dst, unsigned capacity);
/* A switch as the board reports it: an opto is closed while its beam is clear */
void totan_pinmame_set_switch(int id, int closed);
int totan_pinmame_switch_closed(int id);
/* A driver's last 32 states, one for each millisecond's packet, the newest in bit 0: the program
   pulses its coils itself. 0 once the program has sent none for a while, as the board's watchdog has it */
unsigned totan_pinmame_driver(int n);
unsigned totan_pinmame_led(int n);     /* 0xRRGGBB */
int totan_pinmame_shaker(void);        /* the shaker motor's speed, 0-255 */
int totan_pinmame_flippers(void);      /* 1 while the program has the flippers enabled */
/* The backbox's panel as the program last drew it, b,g,r,x bytes (as cc_pinmame_display), into bgra when
   it is not NULL; the pictures shown so far, 0 before the first (or when this one is not ready yet) */
#define TOTAN_LCD_W 1920
#define TOTAN_LCD_H 445
unsigned totan_pinmame_display(unsigned char *bgra);
/* The sound played since the last call, 16-bit stereo at TOTAN_AUDIO_RATE: the frames put into dst */
#define TOTAN_AUDIO_RATE 48000
unsigned totan_pinmame_audio(short *dst, unsigned frames);

#ifdef __cplusplus
}
#endif
