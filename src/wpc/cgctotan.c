// license:BSD-3-Clause

/************************************************************************************************
  Pedretti Gaming: Tales of the Arabian Nights (2026 remake of the 1996 Williams game)

  The game (`pp`, 0.9.92) is the Williams game ported to Chicago Gaming's Z5 engine: an AArch64 Linux
  program on a Raspberry Pi 4. It drives a FAST Neuron controller and FAST's LED boards over serial
  ports, plays its sound through SDL and draws on the backbox's 1920x445 panel through DRM. It runs as
  the native process it is (src/cgc/cgc_run_totan.cpp) with its own libraries from the set; the boards
  are src/cgc/cgc_totan_board.cpp. From VPMU, with this fork's changes: src/cgc/UPSTREAM.md.

  PinMAME numbers are the Williams game's (totan_14), from the program's own maps (an_input_map,
  an_output_map, an_lamp_to_led_map, flash_map), so a table for the one plays the other:
    switches 1, 3, 5-8      the coin door: coins 1 and 3, Escape, Down, Up, Enter
    switches 11-78          the matrix: 13 Start, 14 Tilt, 21 Slam Tilt, 22 Coin Door Closed, and the
                            playfield's. The optos 31-37 (the trough's, its jam and the cages') are
                            closed while a ball blocks them, as PinMAME's Williams game has them; 56
                            and 68, optos on the remake, close as they did there
    switches 111-118        the flipper switches: 112, 114, 116, 118 the buttons, 111 and 113 the lower
                            flippers' end of stroke (the game plays without them)
    solenoids 1-15, 21      the coils. 1 and 2, the cages', stay out of the ball search: the remake
                            has a driver of its own for them (its adjustment "use 2026 cage drivers")
    solenoids 16-20, 22-28  the flashers. The remake has LEDs in their place: each is as bright as the
                            brightest of its LEDs
    solenoid 31             on while the game has the flippers enabled, as PinMAME's WPC has it for a
                            table's own flipper control (UseSolenoids = 2)
    solenoids 33-38         the fliptronic and auxiliary coils
    solenoids 45-48         the lower flippers: right power, right hold, left power, left hold
    solenoid 51             the remake's shaker motor, its speed 0-255
    lamps 11-87             the lamps, each as bright as its LED (or the brightest of several); 88 the
                            Start button's
    lamps 91-764            the LEDs' colours, for a table that takes lamp levels: VPMU's src/cgc/TOTAN_LAMPS.md
    GI strings 0-2          0-8: the white playfield GI, the genie's lamp, the back panel
  The display: the panel's picture in direct colour (CORE_VIDEO).

  The cabinet keys are WPC's: coins 5 and 3, Escape 7, Down 8, Up 9, Enter 0, the coin door End, Tilt
  Insert, Slam Tilt Home.
************************************************************************************************/

#include "driver.h"
#include "core.h"
#include "cpuintrf.h"
#include "usrintrf.h"
#include "cgc.h"
#include "../cgc/cgc_public.h"
#include "../cgc/cgc_native_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_CGC

#define TOTAN_NV_MAX   (256 * 1024)
#define TOTAN_NGI      3

/*-------------------------------------------------
/  switches: PinMAME's (the Williams game's) number, the FAST board's, and whether the board's is the
/  other way round: an opto's is closed while its beam is clear
/-------------------------------------------------*/
static const struct { UINT8 wpc, fast, opto; } totan_sw[] = {
  { 1, 5, 0 }, { 3, 6, 0 },                             /* coins 1 and 3 */
  { 5, 0, 0 }, { 6, 1, 0 }, { 7, 2, 0 }, { 8, 3, 0 },   /* Escape, Down, Up, Enter */
  { 11, 33, 0 }, { 12, 74, 0 }, { 13, 10, 0 }, { 14, 11, 0 }, { 15, 36, 0 }, { 16, 69, 0 }, { 17, 66, 0 }, { 18, 63, 0 },
  { 21,  7, 0 }, { 22,  4, 0 }, { 23, 32, 0 }, { 25, 25, 0 }, { 26, 68, 0 }, { 27, 67, 0 }, { 28, 37, 0 },
  { 31, 62, 1 }, { 32, 56, 1 }, { 33, 57, 1 }, { 34, 58, 1 }, { 35, 59, 1 }, { 36, 79, 1 }, { 37, 24, 1 }, { 38, 75, 0 },
  { 41, 35, 0 }, { 42, 34, 0 }, { 43, 38, 0 }, { 44, 39, 0 }, { 45, 47, 0 }, { 46, 73, 0 }, { 47, 43, 0 }, { 48, 27, 0 },
  { 51, 70, 0 }, { 52, 65, 0 }, { 53, 44, 0 }, { 54, 46, 0 }, { 55, 45, 0 }, { 56, 48, 1 }, { 58, 72, 0 },
  { 61, 78, 0 }, { 62, 50, 0 }, { 63, 40, 0 }, { 64, 41, 0 }, { 65, 42, 0 }, { 66, 55, 0 }, { 67, 53, 0 }, { 68, 54, 1 },
  { 71, 77, 0 }, { 72, 76, 0 }, { 73, 51, 0 }, { 74, 52, 0 }, { 75, 26, 0 },
  { 111, 64, 0 }, { 112, 16, 0 }, { 113, 71, 0 }, { 114, 8, 0 }, { 116, 17, 0 }, { 118, 9, 0 },
};
#define TOTAN_NSW (sizeof(totan_sw) / sizeof(totan_sw[0]))

/*-------------------------------------------------
/  solenoids: the coils' drivers, and the flashers' LEDs
/-------------------------------------------------*/
static const struct { UINT8 sol, driver; } totan_coil[] = {
  {  1, 18 }, {  2, 20 }, {  3, 32 }, {  4,  8 }, {  5, 17 }, {  6, 15 }, {  7,  7 }, {  8, 35 }, {  9, 28 }, { 10, 22 },
  { 11, 23 }, { 12, 11 }, { 13,  9 }, { 14, 10 }, { 15, 16 }, { 21, 13 },
  { 33, 29 }, { 34, 30 }, { 35, 34 }, { 36, 12 }, { 37, 19 }, { 38, 21 },
  { 45, 26 }, { 46, 27 }, { 47, 24 }, { 48, 25 }, /* the program's 29-32 */
};
static const struct { UINT8 sol, first, last; } totan_flasher[] = {
  { 16, 236, 237 }, { 17, 106, 106 }, { 17, 126, 126 }, { 18, 110, 112 }, { 19, 166, 170 }, { 20, 55, 55 }, { 22, 11, 15 },
  { 23, 188, 191 }, { 24, 46, 50 }, { 25, 173, 176 }, { 26, 192, 195 }, { 27, 134, 138 }, { 28, 160, 163 },
};
#define TOTAN_SOL_FLIPPERS 31
#define TOTAN_SOL_SHAKER   51
#define TOTAN_LAMP_DRIVER  2 /* the Start button's lamp, 88, is on a driver */

/* The program pulses its coils itself, a packet with every driver's state each millisecond, and holds
   them with patterns that leave up to 13 packets without a pulse: a coil is on while it had one in
   the last 20, which is also long enough for a table that looks once a frame to see the shortest. The
   flippers' holds leave one out at most, and they drop at once */
#define TOTAN_COIL_WINDOW 20
#define TOTAN_FLIP_WINDOW 4

/*-------------------------------------------------
/  lamps: the Williams game's lamps and the LEDs that show them; the LEDs whose colours a table gets,
/  three lamps each, and the strips of LEDs it gets as one colour (tables: src/cgc/TOTAN_LAMPS.md)
/-------------------------------------------------*/
#define TOTAN_COLOUR_LEDS   173
#define TOTAN_COLOUR_STRIPS 7
#define TOTAN_LAMP_COLOUR   64 /* the first one's index; index i is lamp (i / 8 + 1) x 10 + i % 8 + 1 */
#define TOTAN_LAMPS         (TOTAN_LAMP_COLOUR + 3 * (TOTAN_COLOUR_LEDS + TOTAN_COLOUR_STRIPS))
#define TOTAN_LAMPCOLS      ((TOTAN_LAMPS + 7) / 8 - CORE_CUSTLAMPCOL)

static const struct { UINT8 lamp, led; } totan_lampLed[] = {
  { 11, 107 }, { 12, 108 }, { 13, 109 }, { 14, 113 }, { 15, 114 }, { 16, 115 }, { 17, 116 }, { 18, 120 }, { 21, 133 },
  { 22, 128 }, { 23, 129 }, { 24, 130 }, { 25, 131 }, { 26, 132 }, { 27, 172 }, { 28, 101 }, { 28, 125 }, { 28, 16 },
  { 28, 127 }, { 31, 33 }, { 31, 34 }, { 31, 35 }, { 32, 36 }, { 33, 177 }, { 34, 178 }, { 35, 117 }, { 36, 118 },
  { 37, 119 }, { 38, 100 }, { 41, 66 }, { 42, 64 }, { 43, 65 }, { 44, 67 }, { 45, 2 }, { 46, 1 }, { 47, 0 },
  { 48, 41 }, { 51, 40 }, { 52, 39 }, { 53, 38 }, { 54, 37 }, { 55, 71 }, { 56, 70 }, { 57, 72 }, { 58, 96 },
  { 61, 7 }, { 62, 6 }, { 63, 5 }, { 64, 4 }, { 65, 3 }, { 66, 68 }, { 67, 69 }, { 68, 51 }, { 71, 230 },
  { 72, 228 }, { 72, 229 }, { 73, 226 }, { 73, 227 }, { 74, 225 }, { 75, 224 }, { 76, 97 }, { 77, 98 }, { 78, 99 },
  { 81, 44 }, { 81, 45 }, { 82, 42 }, { 82, 43 }, { 83, 73 }, { 83, 74 }, { 84, 75 }, { 85, 76 }, { 86, 171 },
  { 87, 32 },
};

static const UINT16 totan_colourLed[TOTAN_COLOUR_LEDS] = {
    0,   1,   2,   3,   4,   5,   6,   7,  32,  33,  34,  35,  36,  37,  38,  39,  40,  41,  42,  43,  44,  45,  51,  64,
   65,  66,  67,  68,  69,  70,  71,  72,  73,  74,  75,  76,  96,  97,  98,  99, 100, 101, 107, 108, 109, 113, 114, 115,
  116, 117, 118, 119, 120, 125, 128, 129, 130, 131, 132, 133, 171, 172, 177, 178, 224, 225, 226, 227, 228, 229, 230, /* the inserts */
  102, 103, 104, 105, 121, 122, 123, 124, 164, 165, 197, 198, 199, 200, 201, 202, 203, 204, 205, 206, 207, 208, 209, 210,
  211, 216, 214, 213, 215, 212, /* the RGB GI */
  180, 181, 182, 183, 184, 185, 186, 187, /* the genie's lamp */
   17,  18,  19,  20,  21,  22,  23,  24,  25,  26, /* the apron, left then right */
  241, 242, 240, 243, 239, 244, 238, 245, 246, 247, 248, 249, 250, 251, 252, 253,  95,  94,  93,  92,  91,  90,  89,  88,
   87,  80,  86,  81,  82,  85,  83,  84, 141, 142, 140, 143, 144, 145, 146, 147, 148, 149, 150, 151, /* the ramp's stars, left, right and upper left */
   60, 217,  16, 127, /* the remake's own playfield lights */
  484, 485, 486, 487, 488, 489, /* the back panel's features */
};

static const struct { UINT16 first, last; } totan_colourStrip[TOTAN_COLOUR_STRIPS] = {
  { 256, 319 }, /* the left side strip */
  { 320, 383 }, /* the right side strip */
  { 384, 483 }, /* the back panel */
  { 576, 605 }, /* the left back strip */
  { 608, 637 }, /* the right back strip */
  { 512, 541 }, /* the backglass */
  { 544, 560 }, /* the speakers */
};

/* the GI strings' LEDs: the white playfield GI, the genie's lamp and the back panel's white ones */
static const UINT16 totan_gi0[] = { 53, 54, 56, 57, 58, 77, 78, 79, 59, 179, 196, 231, 232, 233, 234, 235, 139, 52 };
static const UINT16 totan_gi1[] = { 180, 181, 182, 183, 184, 185, 186, 187 };
static const UINT16 totan_gi2[] = {
  384, 385, 386, 387, 388, 389, 390, 391, 392, 393, 394, 395, 396, 397, 398, 399, 400, 401, 402, 403, 404, 405, 406, 407,
  408, 409, 410, 411, 412, 413, 414, 415, 416, 417, 418, 419, 426, 427, 428, 429, 430, 431, 432, 433, 434, 435, 439, 440,
  441, 442, 443, 448, 449, 450, 451, 452, 453, 454, 455, 460, 461, 462
};
static const struct { const UINT16 *led; int count; } totan_gi[TOTAN_NGI] = {
  { totan_gi0, sizeof(totan_gi0) / sizeof(totan_gi0[0]) },
  { totan_gi1, sizeof(totan_gi1) / sizeof(totan_gi1[0]) },
  { totan_gi2, sizeof(totan_gi2) / sizeof(totan_gi2[0]) },
};

static struct {
  int running, warned;
  UINT8 swState[TOTAN_NSW];   /* each switch as PinMAME last handed it over */
  UINT32 swSeen[TOTAN_NSW];   /* the core's change count of it as of the last look */
  UINT8 swAgain[TOTAN_NSW];   /* it was found half changed at the last look */
  unsigned shown;             /* the pictures the program has shown, as of the last one fetched */
  UINT32 drawn;               /* the picture drawn last (core_video_key) */
} locals;

static UINT8 totan_nv[TOTAN_NV_MAX];
static unsigned totan_nvSize;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
static void totan_log(const char *line) { libpinmame_log_info("Arabian Nights: %s", line); }
#else
static void totan_log(const char *line) { logerror("Arabian Nights: %s\n", line); }
#endif

/* the core counts each change of a switch, so a closure shorter than a look still reaches the machine */
static volatile UINT32 totan_swChanges[128];
static void totan_look_switches(int m);
/* Not VPMU's: the game runs beside the emulation (src/cgc/cgc_native.cpp), so a change goes to it at once and
   not at the emulation's next slice, which a host that shows 60 frames a second leaves up to a frame away */
static void totan_swChanged(int m)
{
  if (m < 0 || m >= 128) return;
  totan_swChanges[m]++;
  if (locals.running) totan_look_switches(m);
}
static int totan_sw2m(int no) { return (no / 10) * 8 + (no % 10 - 1); } /* as WPC's */
static int totan_m2sw(int col, int row) { return col * 10 + row + 1; }

#define TOTAN_COMPORTS \
  PORT_START /* 2: CORE_COREINPORT; the low byte is the coin door, as WPC's */ \
    COREPORT_BITDEF(  0x0001, IPT_COIN1,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0002, IPT_COIN2,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0004, IPT_COIN3,        KEYCODE_3) \
    COREPORT_BITDEF(  0x0008, IPT_COIN4,        KEYCODE_4) \
    COREPORT_BIT(     0x0010, "Escape",         KEYCODE_7) \
    COREPORT_BIT(     0x0020, "Down",           KEYCODE_8) \
    COREPORT_BIT(     0x0040, "Up",             KEYCODE_9) \
    COREPORT_BIT(     0x0080, "Enter",          KEYCODE_0) \
    COREPORT_BITTOG(  0x0100, "Coin Door",      KEYCODE_END) \
    COREPORT_BITDEF(  0x0200, IPT_START1,       IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0400, IPT_TILT,         KEYCODE_INSERT) \
    COREPORT_BIT(     0x0800, "Slam Tilt",      KEYCODE_HOME)

static SWITCH_UPDATE(cgctotan)
{
  if (!inports) return;
  coreGlobals.swMatrix[CORE_COINDOORSWCOL] = inports[CORE_COREINPORT] & 0xff;
  core_setSw(22, !(inports[CORE_COREINPORT] & 0x0100)); /* closed while the door is shut */
  core_setSw(13, inports[CORE_COREINPORT] & 0x0200);
  core_setSw(14, inports[CORE_COREINPORT] & 0x0400);
  core_setSw(21, inports[CORE_COREINPORT] & 0x0800);
  /* the flipper buttons: not as FLIP_SWNO, with which the core would rewrite them every frame from
     its own flipper bits and open a button a client like VPX holds closed */
  core_setSw(114, inports[CORE_FLIPINPORT] & CORE_LLFLIPKEY);
  core_setSw(112, inports[CORE_FLIPINPORT] & CORE_LRFLIPKEY);
  core_setSw(118, inports[CORE_FLIPINPORT] & CORE_ULFLIPKEY);
  core_setSw(116, inports[CORE_FLIPINPORT] & CORE_URFLIPKEY);
}

/*-------------------------------------------------
/  the I/O: switches in and coils out every millisecond, lamps and GI once a frame
/-------------------------------------------------*/
#define TOTAN_IO_HZ 1000

static int totan_closed(int no)
{
  /* each cabinet flipper button closes two switches, and a table without upper flippers sets only
     the lower one's */
  if (no == 116 && core_getSw(112)) return 1;
  if (no == 118 && core_getSw(114)) return 1;
  return core_getSw(no) ? 1 : 0;
}

static void totan_put_switch(unsigned i, int closed)
{
  totan_pinmame_set_switch(totan_sw[i].fast, (closed ? 1 : 0) ^ totan_sw[i].opto);
}

/* Not VPMU's: a closure over before the look goes to the board as the two changes it is, and the board holds
   it for the game to see (cgc_totan_board.cpp); the host's thread and the emulation's both come here */
static void totan_look_switch(unsigned i)
{
  const int no = totan_sw[i].wpc;
  UINT32 changes;
  UINT8 closed;
  pf_pinmame_lock();
  changes = totan_swChanges[totan_sw2m(no)];
  closed = (UINT8)totan_closed(no);
  if (closed != locals.swState[i]) {
    locals.swState[i] = closed;
    totan_put_switch(i, closed);
  } else if (changes != locals.swSeen[i]) {
    /* an odd number of changes and the level of before: one is half made, and the next look has it */
    if (((changes - locals.swSeen[i]) & 1) && !locals.swAgain[i]) { locals.swAgain[i] = 1; pf_pinmame_unlock(); return; }
    totan_put_switch(i, !closed);
    totan_put_switch(i, closed);
  }
  locals.swAgain[i] = 0;
  locals.swSeen[i] = changes;
  pf_pinmame_unlock();
}

static void totan_look_switches(int m) /* the switch at m, or all: -1. The upper flippers' follow the lower ones' */
{
  unsigned i;
  for (i = 0; i < TOTAN_NSW; i++)
    if (m < 0 || totan_sw2m(totan_sw[i].wpc) == m || totan_sw[i].wpc == 116 || totan_sw[i].wpc == 118) totan_look_switch(i);
}

static int totan_level(int led) /* 0-255: the brightest channel */
{
  const unsigned rgb = totan_pinmame_led(led);
  const int r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;
  return r > g ? (r > b ? r : b) : (g > b ? g : b);
}

/* Not VPMU's as a function: solenoid no as the board has it at this moment, 0-255. A host's thread asks it too (GEN_CGC in core.c) */
static int totan_solenoid(int no)
{
  unsigned i;
  int n, level = 0;
  if (no == TOTAN_SOL_FLIPPERS) return totan_pinmame_flippers() ? 255 : 0;
  if (no == TOTAN_SOL_SHAKER) return totan_pinmame_shaker();
  for (i = 0; i < sizeof(totan_coil) / sizeof(totan_coil[0]); i++)
    if (totan_coil[i].sol == no) return (totan_pinmame_driver(totan_coil[i].driver) & ((1u << (no >= 45 ? TOTAN_FLIP_WINDOW : TOTAN_COIL_WINDOW)) - 1)) ? 255 : 0;
  for (i = 0; i < sizeof(totan_flasher) / sizeof(totan_flasher[0]); i++)
    if (totan_flasher[i].sol == no)
      for (n = totan_flasher[i].first; n <= totan_flasher[i].last; n++)
        if (totan_level(n) > level) level = totan_level(n);
  return level;
}

static void totan_sync_solenoids(void)
{
  UINT32 sols = 0, flips = 0;
  int n;
  UINT8 sol[CORE_MAXSOL + 1];
  for (n = 1; n <= CORE_MAXSOL; n++) {
    sol[n] = (UINT8)totan_solenoid(n);
    coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + n - 1].value = sol[n] / 255.0f;
    if (sol[n] && n <= 32) sols |= CORE_SOLBIT(n);
  }
  coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
  for (n = 0; n < 4; n++) if (sol[45 + n]) flips |= 1u << n; /* as the core has them */
  coreGlobals.solenoids2 = (coreGlobals.solenoids2 & ~(UINT32)(CORE_LLFLIPSOLBITS | CORE_LRFLIPSOLBITS)) | flips;
}

static void totan_sync_lamps(void)
{
  UINT8 level[64], matrix[8];
  unsigned i;
  int n, c;
  memset(level, 0, sizeof(level));
  memset(matrix, 0, sizeof(matrix));
  for (i = 0; i < sizeof(totan_lampLed) / sizeof(totan_lampLed[0]); i++) {
    const int no = totan_lampLed[i].lamp, at = (no / 10 - 1) * 8 + no % 10 - 1, now = totan_level(totan_lampLed[i].led);
    if (now > level[at]) level[at] = (UINT8)now;
  }
  { /* the Start button's: its on-time over the driver's last 32 packets */
    UINT32 h = totan_pinmame_driver(TOTAN_LAMP_DRIVER);
    for (n = 0; h; h &= h - 1) n++;
    level[63] = (UINT8)(n * 255 / 32);
  }
  for (n = 0; n < 64; n++) {
    coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + n].value = level[n] / 255.0f;
    if (level[n]) matrix[n / 8] |= 1 << (n % 8);
  }
  for (n = 0; n < 8; n++) coreGlobals.lampMatrix[n] = matrix[n];
  /* the colours: levels alone, never in the lamp matrix. On or off is no colour, and a table that
     asks for no levels was written for the Williams game's 64 lamps: its arrays may end there */
  for (n = 0; n < TOTAN_COLOUR_LEDS; n++) {
    const unsigned rgb = totan_pinmame_led(totan_colourLed[n]);
    for (c = 0; c < 3; c++)
      coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + TOTAN_LAMP_COLOUR + 3 * n + c].value = ((rgb >> (16 - 8 * c)) & 0xff) / 255.0f;
  }
  for (n = 0; n < TOTAN_COLOUR_STRIPS; n++) {
    const int first = totan_colourStrip[n].first, count = totan_colourStrip[n].last - first + 1;
    unsigned sum[3] = { 0, 0, 0 };
    int led;
    for (led = first; led < first + count; led++) {
      const unsigned rgb = totan_pinmame_led(led);
      for (c = 0; c < 3; c++) sum[c] += (rgb >> (16 - 8 * c)) & 0xff;
    }
    for (c = 0; c < 3; c++)
      coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + TOTAN_LAMP_COLOUR + 3 * (TOTAN_COLOUR_LEDS + n) + c].value = sum[c] / (255.0f * count);
  }
  for (n = 0; n < TOTAN_NGI; n++) {
    unsigned sum = 0, mean;
    for (c = 0; c < totan_gi[n].count; c++) sum += totan_level(totan_gi[n].led[c]);
    mean = sum / totan_gi[n].count;
    coreGlobals.gi[n] = (UINT8)((mean * 8 + 127) / 255);
    coreGlobals.physicOutputState[CORE_MODOUT_GI0 + n].value = mean / 255.0f;
  }
}

static INTERRUPT_GEN(cgctotan_io)
{
  if (!locals.running) return;
  totan_look_switches(-1);
  totan_sync_solenoids();
}

/* Not VPMU's: a table for the Williams game asks for a bulb's or an LED's model for its flashers and GI
   (SolMask(1000 + n)). The outputs are levels already, and a model would hold them at 0: taken back */
static void totan_plain_outputs(void)
{
  static const int first[3] = { CORE_MODOUT_SOL0, CORE_MODOUT_GI0, CORE_MODOUT_LAMP0 }, count[3] = { CORE_MAXSOL, TOTAN_NGI, TOTAN_LAMPS };
  int k, n;
  for (k = 0; k < 3; k++)
    for (n = first[k]; n < first[k] + count[k]; n++)
      if (coreGlobals.physicOutputState[n].type != CORE_MODOUT_NONE) core_set_pwm_output_type(n, 1, CORE_MODOUT_NONE);
}

static INTERRUPT_GEN(cgctotan_vblank)
{
  char reason[128];
  if (locals.running) {
    totan_plain_outputs();
    totan_sync_lamps();
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "Arabian Nights: the game program stopped: %s", reason);
      totan_log(reason);
    }
  }
  core_updateSw(0);
}

static int totan_getSol(int solNo) { return locals.running && solNo >= 1 && solNo <= CORE_MAXSOL ? totan_solenoid(solNo) : 0; }

/*-------------------------------------------------
/  the display: the backbox's panel, fetched when the program has shown a new picture
/-------------------------------------------------*/
static PINMAME_VIDEO_UPDATE(totan_video)
{
  static UINT8 lcd[TOTAN_LCD_W * TOTAN_LCD_H * 4];
  static int have;
  unsigned shown;
  int x, y;
  (void)cliprect;
  shown = locals.running ? totan_pinmame_display(NULL) : 0;
  if (!shown) have = 0;
  else if (shown != locals.shown && totan_pinmame_display(lcd)) {
    locals.shown = shown;
    have = 1;
  }
  if (core_video_key(&locals.drawn, have ? locals.shown : 0) && CORE_VIDEO_KEEP_UNCHANGED) return; /* the same picture: hosts skip it */
  if (!have) {
    struct rectangle r;
    r.min_x = layout->left; r.max_x = layout->left + TOTAN_LCD_W - 1;
    r.min_y = layout->top; r.max_y = layout->top + TOTAN_LCD_H - 1;
    fillbitmap(bitmap, 0, &r);
    return;
  }
  for (y = 0; y < TOTAN_LCD_H && layout->top + y < bitmap->height; y++) {
    const UINT8 *src = lcd + (size_t)y * TOTAN_LCD_W * 4;
    if (bitmap->depth == 32) {
      UINT32 *line = (UINT32 *)bitmap->line[layout->top + y] + layout->left;
      const int available = bitmap->width - layout->left;
      if (available > 0) memcpy(line, src, (size_t)(available < TOTAN_LCD_W ? available : TOTAN_LCD_W) * 4); /* b,g,r,x: the screen's own words */
    } else {
      UINT16 *line = (UINT16 *)bitmap->line[layout->top + y] + layout->left;
      for (x = 0; x < TOTAN_LCD_W && layout->left + x < bitmap->width; x++, src += 4)
        line[x] = (UINT16)(((src[2] >> 3) << 10) | ((src[1] >> 3) << 5) | (src[0] >> 3));
    }
  }
}

/* CORE_VIDEO_DMD is not VPMU's: this fork's word for a picture that stands where the DMD would, so that a host shows it there */
static core_tLCDLayout totan_disp[] = {
  { 0, 0, TOTAN_LCD_H, TOTAN_LCD_W, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)totan_video, NULL },
  { 0 }
};

/*-------------------------------------------------
/  sound: SDL's 16-bit stereo, a buffer of it (about 21 ms) at a time, through a FIFO that starts
/  playing once 1/30 s is waiting
/-------------------------------------------------*/
static int totan_stream = -1;
#define TOTAN_FIFO 16384 /* stereo frames */
static struct { INT16 s[2 * TOTAN_FIFO]; int head, count, primed; INT16 last[2]; int low, looked; } fifo;

/* Not VPMU's: here the game runs by the wall clock (src/cgc/cgc_native.cpp), so sound piles up while a host
   holds the machine (a table's loading, a pause) and would stay late from then on. Once a second, what
   was never needed in it beyond the starting mark is left out */
static void totan_catch_up(int length, int mark)
{
  if (!fifo.looked || fifo.count < fifo.low) fifo.low = fifo.count;
  fifo.looked += length;
  if (fifo.looked < 30 * mark) return;
  fifo.looked = 0;
  if (fifo.low <= 3 * mark) return;
  fifo.head = (fifo.head + fifo.low - mark) % TOTAN_FIFO;
  fifo.count -= fifo.low - mark;
}

static void totan_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  int i;
  (void)num;
  while (locals.running && fifo.count < TOTAN_FIFO) {
    const int room = TOTAN_FIFO - fifo.count, want = room > 1024 ? 1024 : room;
    const int n = (int)totan_pinmame_audio(tmp, (unsigned)want);
    for (i = 0; i < n; i++) {
      const int at = (fifo.head + fifo.count + i) % TOTAN_FIFO;
      fifo.s[2 * at] = tmp[2 * i];
      fifo.s[2 * at + 1] = tmp[2 * i + 1];
    }
    fifo.count += n;
    if (n < want) break;
  }
  totan_catch_up(length, TOTAN_AUDIO_RATE / 30);
  if (!fifo.primed && fifo.count >= length + TOTAN_AUDIO_RATE / 30) fifo.primed = 1;
  for (i = 0; i < length; i++) {
    if (fifo.primed && fifo.count) {
      fifo.last[0] = fifo.s[2 * fifo.head];
      fifo.last[1] = fifo.s[2 * fifo.head + 1];
      fifo.head = (fifo.head + 1) % TOTAN_FIFO;
      fifo.count--;
    } else
      fifo.primed = 0;
    buffer[0][i] = fifo.last[0];
    buffer[1][i] = fifo.last[1];
  }
}

static int totan_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Arabian Nights Left", "Arabian Nights Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  totan_stream = stream_init_multi(2, names, vol, TOTAN_AUDIO_RATE, 0, totan_snd_update);
  return totan_stream < 0;
}

static void totan_sh_stop(void) { totan_stream = -1; }

static struct CustomSound_interface totan_sndInt = { totan_sh_start, totan_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int totan_run(int cycles)
{
  if (locals.running) totan_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int totan_find_set(char *path, int size)
{
  char zip[64];
  const char *set = Machine->gamedrv->name;
  int i, n = osd_get_path_count(FILETYPE_ROM);
  snprintf(zip, sizeof(zip), "%s.zip", set);
  for (i = 0; i < n; i++) {
    if (osd_get_path_info(FILETYPE_ROM, i, set) == PATH_IS_DIRECTORY && osd_get_full_path(FILETYPE_ROM, i, set, path, size)) return 1;
    if (osd_get_path_info(FILETYPE_ROM, i, zip) == PATH_IS_FILE && osd_get_full_path(FILETYPE_ROM, i, zip, path, size)) return 1;
  }
  return 0;
}

/* The game's memory, for libpinmame's memory maps and PinmameReadMainCPUMemory: the program and its
   variables are at 0x10000000 in the subsystem's memory, not CPU 0's (core_readMemoryHook) */
static int totan_readMemory(UINT32 address, UINT8 *buffer, int size)
{
  return size > 0 ? (int)cgc_pinmame_read_memory(address, buffer, (unsigned)size) : 0;
}

#define TOTAN_MAXFILES 32

static MACHINE_INIT(cgctotan)
{
  static cgc_file files[TOTAN_MAXFILES];
  static char set[1024];
  unsigned count = 0, i;
  const struct RomModule *region, *rom;
  char error[256];

  memset(&locals, 0, sizeof(locals));
  memset(&fifo, 0, sizeof(fifo));
  /* the small files, loaded as ROMs: each named by its path, root/ for the root of the filesystem */
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < TOTAN_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(totan_log);
  if (!totan_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "Arabian Nights: the set %s (folder or zip) is not on the ROM path", Machine->gamedrv->name);
    totan_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  totan_log(set);
  /* the board starts with the switches as PinMAME's are, the coin door shut (the table moves the balls). Not
     VPMU's: before the start, since the program runs from there on (src/cgc/cgc_native.cpp) */
  core_setSw(22, 1);
  for (i = 0; i < TOTAN_NSW; i++) {
    locals.swState[i] = (UINT8)totan_closed(totan_sw[i].wpc);
    locals.swSeen[i] = totan_swChanges[totan_sw2m(totan_sw[i].wpc)];
    totan_put_switch(i, locals.swState[i]);
  }
  if (!totan_pinmame_start(files, count, set, totan_nvSize ? totan_nv : NULL, totan_nvSize, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "Arabian Nights: the game program does not start: %s", error);
    totan_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = totan_run;
  core_swChangedHook = totan_swChanged;
  core_readMemoryHook = totan_readMemory;
  coreGlobals.nLamps = TOTAN_LAMPS;
  coreGlobals.nSolenoids = CORE_MAXSOL;
  coreGlobals.nGI = TOTAN_NGI;
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_GI0, coreGlobals.nGI, CORE_MODOUT_NONE);
  totan_log("the machine runs");
}

static MACHINE_STOP(cgctotan)
{
  if (locals.running) {
    const unsigned n = totan_pinmame_nvram(totan_nv, sizeof(totan_nv));
    if (n && n <= sizeof(totan_nv)) totan_nvSize = n;
  }
  locals.running = 0;
  cgc_title_run = NULL;
  core_swChangedHook = NULL;
  cgc_pinmame_stop();
  core_readMemoryHook = NULL; /* after the stop: a read meanwhile finds no machine and gets nothing */
}

/* the NVRAM: the settings, audits and scores the program keeps in two files */
static NVRAM_HANDLER(cgctotan)
{
  if (read_or_write) {
    if (file && totan_nvSize) mame_fwrite(file, totan_nv, totan_nvSize);
    return;
  }
  totan_nvSize = file ? (unsigned)mame_fread(file, totan_nv, sizeof(totan_nv)) : 0;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgctotan_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgctotan_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

MACHINE_DRIVER_START(cgctotan)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(cgctotan, NULL, cgctotan)
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ)
  MDRV_CPU_MEMORY(cgctotan_readmem, cgctotan_writemem)
  MDRV_CPU_VBLANK_INT(cgctotan_vblank, 1)
  MDRV_CPU_PERIODIC_INT(cgctotan_io, TOTAN_IO_HZ)
  MDRV_NVRAM_HANDLER(cgctotan)
  MDRV_SWITCH_UPDATE(cgctotan)
  MDRV_SWITCH_CONV(totan_sw2m, totan_m2sw)
  MDRV_LAMP_CONV(totan_sw2m, totan_m2sw)
  MDRV_SOUND_ADD(CUSTOM, totan_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
  MDRV_SCREEN_SIZE(TOTAN_LCD_W, TOTAN_LCD_H)
  MDRV_VISIBLE_AREA(0, TOTAN_LCD_W - 1, 0, TOTAN_LCD_H - 1)
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN) /* 32-bit colour, as the display's */
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the game
/-------------------------------------------------*/
INPUT_PORTS_START(totanr)
  CORE_PORTS
  TOTAN_COMPORTS
INPUT_PORTS_END

static core_tGameData totanrGameData = {
  GEN_CGC, totan_disp,
  { FLIP_SOL(FLIP_L), 0, TOTAN_LAMPCOLS, 1, 0, 0, 0, 0, totan_getSol, NULL, NULL }
};
static void init_totanr(void) { core_gameData = &totanrGameData; }

/*-------------------------------------------------------------------
/ Tales of the Arabian Nights (Pedretti Gaming, 2026 remake) - software 0.9.92
/ The set is the program and its data folder andata (the update package has the same files) and the
/ system libraries it loads, each under root/ at its path on the Raspberry Pi: the folder
/ totanr_0992/ or totanr_0992.zip. The ROMs are the small files; the subsystem maps the pictures
/ (dtt.so) and the sounds (usb.so) from the set
/-------------------------------------------------------------------*/
ROM_START(totanr_0992)
  ROM_REGION(0x00a8a000, REGION_USER1, 0)
    ROM_LOAD("root/home/pi/pp/pp", 0x00000000, 0x007bde48, CRC(d0ea058e) SHA1(facce7c61f1920e6c13568a3d627bd3cb6808e4c))
    ROM_LOAD("root/lib/ld-linux-aarch64.so.1", 0x007be000, 0x000318a0, CRC(4d65c50f) SHA1(b393db639273a3b8fbb4911f97270232c1748f84))
    ROM_LOAD("root/home/pi/pp/andata/attract.bmp", 0x007f0000, 0x0000c036, CRC(a1a1c9a4) SHA1(7520629c4caec89cacc9c8230c8a201d28f886db))
    ROM_LOAD("root/home/pi/pp/andata/i2c.so", 0x007fd000, 0x000075c3, CRC(5e981c59) SHA1(bc9ae537a7a5d343c824227d5537ebfb62386815))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libc.so.6", 0x00805000, 0x001932d0, CRC(e2a45c07) SHA1(cb3e574492b7a6b8efe911833d11b8c3d449a9d2))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libm.so.6", 0x00999000, 0x00090858, CRC(d53166be) SHA1(411fd52caaaa33c9304fabe01278d3e284047f9c))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libdrm.so.2", 0x00a2a000, 0x00020b08, CRC(2c3a3270) SHA1(6c7793f59ba018fe4482792e3d4f22cdca971550))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libqrencode.so.4", 0x00a4b000, 0x0000caa8, CRC(6913015f) SHA1(ef053bef09ac94ce0742cc234c2eef2157919c96))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libpthread.so.0", 0x00a58000, 0x000107c8, CRC(bb2d92db) SHA1(3da2295f78976f2bd2954dbb7667fd8fa59b3ed8))
    ROM_LOAD("root/lib/aarch64-linux-gnu/libgcc_s.so.1", 0x00a69000, 0x00020948, CRC(013ec263) SHA1(630a6348119231ace55ec1cc563d9ef2e2834a70))
ROM_END
CORE_GAMEDEF(totanr, 0992, "Tales of the Arabian Nights (Pedretti remake, 0.9.92)", 2026, "Pedretti Gaming", cgctotan, 0)

#endif /* HAS_CGC */
