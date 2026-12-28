// license:BSD-3-Clause

/************************************************************************************************
  Pedretti Gaming: Whirlwind: Total Chaos (2023), a kit for Williams' Whirlwind (1990)

  The second of Pedretti's 2.0 kits, and the same machine as the first (FunHouse 2.0, cgcfh2.c): a
  Raspberry Pi 4 running `pinterface` (0.70), an ARMv8-A AArch32 Linux program, which drives the
  original playfield through a FAST FP-CPU-2000 board, plays its sound on a PinSound XL board and
  shows its pictures on the backbox's 1280x390 LCD panel. It runs as the native process it is
  (src/cgc/cgc_run_fh2.cpp) with the Pi's own libraries from the set; the boards are modelled in
  src/cgc/cgc_fh2.cpp (its Whirlwind kit). From VPMU, with this fork's changes: src/cgc/UPSTREAM.md.

  The game boots to the kit's select screen: the flippers pick Original or Total Chaos, START plays.
    Total Chaos             the program itself, through the FAST board.
    Original                the 1990 game (L-3) on the kit's second computer, a System 11B emulation
                            board (src/cgc/cgc_s11b.cpp, its ROMs from the board's firmware in the set):
                            that runs the playfield, the program shows its display, the PinSound board
                            plays its sounds from the pack made for it. START held four seconds goes back
                            to the select screen; the game gets a shorter press as the button comes up,
                            as on the kit. Its battery RAM is in the NVRAM.

  PinMAME numbers are the Williams Whirlwind's, so a table for whirl_l3 finds everything in its place:
    display 0               the LCD panel, 25 frames a second (CORE_VIDEO, drawn by the host)
    switches 1-64           the System 11 matrix; the kit's roster has the same numbers. 57 is the right
                            flipper's button and 58 the left's
    switches -7 to -4       the coin door: Advance, Up/Down, CPU and Sound Diagnostic. A cabinet's four
                            service buttons are these switches, and in both games they are what they are
                            on later machines, FunHouse 2.0's too: Up/Down back, Advance down, CPU
                            Diagnostic up, Sound Diagnostic enter, which also opens the menu. In Total
                            Chaos they press what the kit has for it: High Score Reset (8) opens its
                            service menu, and in it START is enter, Advance (roster 91) back, Up/Down
                            (93) left and High Score Reset right. In the Original game they work the 1990
                            door's Advance and Up/Down (whirlwind_1990 in cgc_run_fh2.cpp): enter opens
                            the audits and adjustments, and in a menu changes a setting or a test's lamp
                            or tune (START the other way); up is the next line or test, down the line
                            before; back leaves the menu. Down opens the tests, and in one steps its
                            digits, sounds and coils by hand
    solenoids 1-8           the A side: FAST drivers 0x00-0x07
    solenoids 9, 10, 13-15  drivers 0x10, 0x11, 0x14 (the ramp diverter), 0x15, 0x16
    solenoids 11, 16        the GI relays, drivers 0x12 (upper playfield) and 0x17 (lower playfield and
                            backbox): on is dark, as on the Williams machine
    solenoid 12             the A/C select relay, driver 0x13. A table can ignore it: PinMAME gives the
                            two sides their own numbers
    solenoids 17-22         the jets and slingshots, drivers 0x18-0x1c, and the right ramp's down coil,
                            0x1d
    solenoids 9, 10, 15, 17-21: the jets (switches 49-54) and slingshots (55 left, 56 right). The program
                            fires them only in its ball search: in play the machine does, each from its own
                            switch while solenoid 23 is on, and so does this driver. A table moves the ball
                            itself, as with whirl_l3; the coils are there for what listens to them (DOF).
                            The Original game fires them itself
    solenoid 23             on while the game has the flippers enabled (driver 0x1e held on), as
                            System 11's game-on solenoid
    solenoids 25-32         the C side, flashers: drivers 0x08-0x0f
    solenoids 37-41         the auxiliary latch: the back panel's left (37), middle (39) and right (40)
                            flashers, the blower (38) and the spinning wheels (41)
    solenoids 45-48         the flippers, the cabinet's own while 23 is on
    lamps 1-64              the lamp matrix. The kit counts it along the rows where Williams counts down
                            the columns: the FAST's lamps 0, 8, 16... are lamps 1, 2, 3...

  The sound is the PinSound board's: the cues the game names, played from the WAVs on its USB stick
  (the set's /mnt/audio/Whirlwind_20), 48 kHz stereo.

  The cabinet keys are System 11's: START 1, coins 5, 6 and 3, Tilt Insert, Slam Tilt Home, High Score
  Reset 4, Up/Down 7, Advance 8, CPU Diagnostic 9, Sound Diagnostic 0.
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

#define WW_NSOL      41
#define WW_NLAMPS    64
#define WW_FLIPPERS  0x1e /* the FAST driver that enables the flippers */
#define WW_GAMEON    23   /* and the solenoid that shows it */
#define WW_AUX       37   /* the auxiliary latch's first solenoid, of five */
#define WW_NV_MAX    (256 * 1024)
#define WW_MIN_PULSE_MS 20 /* a pulse shows at least this long: longer than a frame (60 Hz) */
#define WW_DIRECT_MS 50 /* a jet's or slingshot's coil, fired by its switch */

/* PinMAME's switches: the matrix, whose numbers the kit's roster has too, and the coin door's four
   buttons after it, -7 to -4 */
#define WW_MATRIX    64
#define WW_BUTTONS   4
#define WW_NSW       (WW_MATRIX + WW_BUTTONS)
enum { WW_ADVANCE = -7, WW_UPDOWN, WW_CPUDIAG, WW_SNDDIAG };
/* the kit's own, by roster number */
#define WW_R_START   3
#define WW_R_HSRESET 8
#define WW_R_ADVANCE 91
#define WW_R_UPDOWN  93
/* the FAST lamp of lamp matrix output n (both from 0): rows and columns change places */
static int ww_lamp(int n) { return (n % 8) * 8 + n / 8; }
static int ww_swNo(unsigned i) { return i < WW_MATRIX ? (int)i + 1 : WW_ADVANCE + (int)(i - WW_MATRIX); }

/* solenoids 1-32 and the FAST drivers behind them, 0xff for none */
static const UINT8 ww_driver[33] = { 0xff,
  0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,   /* 1-8 */
  0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,   /* 9-16 */
  0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0xff, 0xff,   /* 17-24 */
  0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,   /* 25-32 */
};

/* the jets' and slingshots' coils by their switches, 49-56: the same pairs as the 1990 game fires */
#define WW_DIRECT_SW 49
static const UINT8 ww_direct[8] = { 17, 19, 21, 9, 15, 10, 18, 20 };

static struct {
  int running, warned;
  UINT8 swState[WW_NSW];    /* each switch as PinMAME last handed it over */
  UINT32 swSeen[WW_NSW];    /* the core's change count of it as of the last look */
  UINT8 swAgain[WW_NSW];    /* it was found half changed at the last look */
  UINT8 sol[WW_NSOL + 1];
  volatile UINT8 solHold[WW_NSOL + 1]; /* looks left of a short pulse held on */
  unsigned shown;           /* the panel's frame fetched last */
  UINT32 drawn;             /* the picture drawn last (core_video_key) */
  int classic;              /* the Original game's board runs the playfield (ww_pinmame_classic) */
  int door;                 /* its coin door's buttons */
  int button[WW_BUTTONS];   /* Total Chaos: the roster switch each coin door button holds, 0 for none */
} locals;

static UINT8 ww_nv[WW_NV_MAX];
static unsigned ww_nvSize;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
extern int core_swSeq2m(int no); /* core.c's, not in core.h */
static void ww_log(const char *line) { libpinmame_log_info("Total Chaos: %s", line); }
#else
static void ww_log(const char *line) { logerror("Total Chaos: %s\n", line); }
#endif

/* the core counts each change of a switch, so a closure shorter than a look still reaches the machine */
static volatile UINT32 ww_swChanges[128];
static void ww_look_switches(int m);
/* Not VPMU's: the game runs beside the emulation (src/cgc/cgc_native.cpp), so a change goes to it at once and
   not at the emulation's next slice, which a host that shows 60 frames a second leaves up to a frame away */
static void ww_swChanged(int m)
{
  if (m < 0 || m >= 128) return;
  ww_swChanges[m]++;
  if (locals.running) ww_look_switches(m);
}

/* System 11's keys and bits (s11.h's S11_COMPORTS), but Up/Down is a press: the driver keeps it as set
   for the Original game, and Total Chaos wants a press */
#define WW_COMPORTS \
  PORT_START /* 2: CORE_COREINPORT */ \
    COREPORT_BITDEF(  0x0001, IPT_TILT,         KEYCODE_INSERT) \
    COREPORT_BITDEF(  0x0004, IPT_START1,       IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0008, IPT_COIN1,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0010, IPT_COIN2,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0020, IPT_COIN3,        KEYCODE_3) \
    COREPORT_BIT(     0x0040, "Slam Tilt",      KEYCODE_HOME) \
    COREPORT_BIT(     0x0080, "Hiscore Reset",  KEYCODE_4) \
    COREPORT_BIT(     0x0100, "Advance",        KEYCODE_8) \
    COREPORT_BIT(     0x0200, "Up/Down",        KEYCODE_7) \
    COREPORT_BIT(     0x0400, "CPU Diagnostic", KEYCODE_9) \
    COREPORT_BIT(     0x0800, "Sound Diagnostic", KEYCODE_0)

/* the cabinet's keys, as on a System 11 machine: the coin door's in column 0, the rest in column 1 */
static SWITCH_UPDATE(cgcww)
{
  if (!inports) return;
  coreGlobals.swMatrix[0] = (inports[CORE_COREINPORT] & 0x0f00) >> 8;
  coreGlobals.swMatrix[1] = inports[CORE_COREINPORT] & 0xff;
}

/*-------------------------------------------------
/  the I/O: switches in and coils out every millisecond, lamps once a frame
/-------------------------------------------------*/
#define WW_IO_HZ 1000

/* a jet's or slingshot's switch closed: the machine fires its coil, if the game has enabled them (the
   Original game fires its own) */
static int ww_game_on(void);
static void ww_fire_direct(int no)
{
  if (!locals.classic && no >= WW_DIRECT_SW && no < WW_DIRECT_SW + 8 && ww_game_on())
    locals.solHold[ww_direct[no - WW_DIRECT_SW]] = WW_DIRECT_MS;
}

/* the roster switch a coin door button is in Total Chaos, as it is pressed: in the menu back, down, up
   and enter, and enter opens it */
static int ww_button(int no)
{
  const int menu = ww_pinmame_in_menu();
  switch (no) {
  case WW_UPDOWN:  return WW_R_ADVANCE;
  case WW_ADVANCE: return WW_R_UPDOWN;
  case WW_CPUDIAG: return menu ? WW_R_HSRESET : 0;
  default:         return menu ? WW_R_START : WW_R_HSRESET;
  }
}

/* a switch on its way to the board that runs the playfield */
static void ww_set_switch(unsigned i, int closed)
{
  const int no = ww_swNo(i);
  if (locals.classic) {
    const int bit = no == WW_UPDOWN ? 1 : no == WW_ADVANCE ? 2 : no == WW_CPUDIAG ? 4 : 8;
    if (no > 0) { ww_pinmame_classic_switch(no, closed); return; }
    if (closed) locals.door |= bit;
    else locals.door &= ~bit;
    ww_pinmame_classic_door(locals.door);
  } else if (no > 0) fh2_pinmame_set_switch(no, closed);
  else {
    int *button = &locals.button[i - WW_MATRIX];
    if (closed && !*button) *button = ww_button(no);
    /* the button lets go of what it pressed, unless that switch's own contact is closed */
    if (*button) fh2_pinmame_set_switch(*button, closed || (*button <= WW_MATRIX && core_getSw(*button)));
    if (!closed) *button = 0;
  }
}

/* Not VPMU's: a closure over before the look goes to the board as the two changes it is, and the board holds each
   until the game has seen it (cgc_run_fh2.cpp); the host's thread and the emulation's both come here */
static void ww_look_switch(unsigned i)
{
  const int no = ww_swNo(i);
  UINT32 changes;
  UINT8 closed;
  pf_pinmame_lock();
  changes = ww_swChanges[core_swSeq2m(no)];
  closed = core_getSw(no) ? 1 : 0;
  if (closed != locals.swState[i]) {
    locals.swState[i] = closed;
    ww_set_switch(i, closed);
    if (closed) ww_fire_direct(no);
  } else if (changes != locals.swSeen[i]) {
    /* an odd number of changes and the level of before: one is half made, and the next look has it */
    if (((changes - locals.swSeen[i]) & 1) && !locals.swAgain[i]) { locals.swAgain[i] = 1; pf_pinmame_unlock(); return; }
    ww_set_switch(i, !closed);
    ww_set_switch(i, closed);
    if (!closed) ww_fire_direct(no);
  }
  locals.swAgain[i] = 0;
  locals.swSeen[i] = changes;
  pf_pinmame_unlock();
}

static void ww_look_switches(int m) /* the switch at m, or all: -1 */
{
  unsigned i;
  for (i = 0; i < WW_NSW; i++)
    if (m < 0 || core_swSeq2m(ww_swNo(i)) == m) ww_look_switch(i);
}

static void ww_sync_switches(void)
{
  const int classic = ww_pinmame_classic();
  if (classic != locals.classic) { /* the playfield changed boards: the helper gives the new one every switch */
    unsigned i;
    pf_pinmame_lock();
    for (i = WW_MATRIX; i < WW_NSW; i++) /* and the coin door's buttons mean something else there */
      if (locals.swState[i]) ww_set_switch(i, 0);
    locals.classic = classic;
    pf_pinmame_unlock();
    ww_log(classic ? "the Original game has the playfield" : "Total Chaos has the playfield");
  }
  ww_look_switches(-1);
}

/* the machine lets the flippers and the jets work */
static int ww_game_on(void)
{
  return locals.running && (locals.classic ? ww_pinmame_classic_solenoid(WW_GAMEON) : fh2_pinmame_driver_held(WW_FLIPPERS));
}

static void ww_sync_solenoids(void)
{
  const int aux = ww_pinmame_aux();
  UINT32 sols = 0;
  int n;
  pf_pinmame_lock(); /* a jet's switch on the host's thread fires its coil */
  for (n = 1; n <= WW_NSOL; n++) {
    /* PinMAME looks at the solenoids once a frame: a pulse is held on long enough for one look */
    UINT8 now = 0;
    if (locals.classic) now = (UINT8)ww_pinmame_classic_solenoid(n);
    else if (n == WW_GAMEON) now = (UINT8)fh2_pinmame_driver_held(WW_FLIPPERS);
    else if (n >= WW_AUX) now = (UINT8)((aux >> (n - WW_AUX)) & 1);
    else if (n <= 32 && ww_driver[n] != 0xff) now = (UINT8)fh2_pinmame_driver(ww_driver[n]);
    if (now && !locals.sol[n] && locals.solHold[n] < WW_MIN_PULSE_MS) locals.solHold[n] = WW_MIN_PULSE_MS;
    locals.sol[n] = (UINT8)(now || locals.solHold[n]);
    if (locals.solHold[n]) locals.solHold[n]--;
    coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + n - 1].value = locals.sol[n] ? 1.0f : 0.0f;
    if (locals.sol[n] && n <= 32) sols |= CORE_SOLBIT(n);
  }
  pf_pinmame_unlock();
  coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
}

static INTERRUPT_GEN(cgcww_io)
{
  if (!locals.running) return;
  ww_sync_switches();
  ww_sync_solenoids();
}

/* Not VPMU's: a table for the Williams game may give its bulbs and coils a bulb's or an LED's model
   (SolMask(1000 + n)). The outputs are levels already, and a model would hold them at 0: taken back */
static void ww_plain_outputs(void)
{
  static const int first[2] = { CORE_MODOUT_SOL0, CORE_MODOUT_LAMP0 }, count[2] = { CORE_MAXSOL, WW_NLAMPS };
  int k, n;
  for (k = 0; k < 2; k++)
    for (n = first[k]; n < first[k] + count[k]; n++)
      if (coreGlobals.physicOutputState[n].type != CORE_MODOUT_NONE) core_set_pwm_output_type(n, 1, CORE_MODOUT_NONE);
}

static INTERRUPT_GEN(cgcww_vblank)
{
  char reason[128];
  if (locals.running) {
    ww_plain_outputs();
    UINT8 matrix[WW_NLAMPS / 8];
    int n;
    memset(matrix, 0, sizeof(matrix));
    for (n = 0; n < WW_NLAMPS; n++) {
      const int on = locals.classic ? (ww_pinmame_classic_lamps(n / 8) >> (n % 8)) & 1 : fh2_pinmame_lamp(ww_lamp(n));
      coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + n].value = on ? 1.0f : 0.0f;
      if (on) matrix[n / 8] |= 1 << (n % 8);
    }
    for (n = 0; n < WW_NLAMPS / 8; n++) coreGlobals.lampMatrix[n] = matrix[n];
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "Total Chaos: the game program stopped: %s", reason);
      ww_log(reason);
    }
  }
  core_updateSw(ww_game_on()); /* the flippers are the cabinet's, enabled by the game */
}

/* Not VPMU's: 0-255, as the other GEN_CGC drivers answer (core.c), and as the board has it at this moment too, for a
   host that asks between two slices of the emulation. 23 is what a table's own flipper control takes (UseSolenoids = 2);
   45-48 are the flippers while it is on */
static int ww_getSol(int solNo)
{
  if (solNo == WW_GAMEON) return ww_game_on() ? 255 : 0;
  if (solNo >= 1 && solNo <= WW_NSOL) {
    int now = locals.sol[solNo] || locals.solHold[solNo];
    if (!now && locals.running) {
      if (locals.classic) now = ww_pinmame_classic_solenoid(solNo);
      else if (solNo >= WW_AUX) now = (ww_pinmame_aux() >> (solNo - WW_AUX)) & 1;
      else if (solNo <= 32 && ww_driver[solNo] != 0xff) now = ww_pinmame_classic_solenoid(ww_driver[solNo] + 1); /* either board's */
    }
    return now ? 255 : 0;
  }
  if (solNo >= sLRFlipPow && solNo <= sLLFlip) return ww_game_on() && ((coreGlobals.solenoids2 >> (solNo - sLRFlipPow)) & 1) ? 255 : 0;
  return 0;
}

/*-------------------------------------------------
/  the LCD panel, as the game last showed it (src/cgc/cgc_fh2_lib.c), in direct colour
/-------------------------------------------------*/
#define WW_LCD_W 1280
#define WW_LCD_H 390

static PINMAME_VIDEO_UPDATE(ww_video)
{
  static UINT8 bgra[WW_LCD_W * WW_LCD_H * 4];
  unsigned w = 0, h = 0, frames;
  int x, y;
  (void)cliprect;
  /* the latest frame, fetched when the game has shown a new one (25 a second) */
  frames = fh2_pinmame_display(0, NULL, &w, &h);
  if (frames && w == WW_LCD_W && h == WW_LCD_H && frames != locals.shown && fh2_pinmame_display(0, bgra, &w, &h)) locals.shown = frames;
  if (!locals.shown) memset(bgra, 0, sizeof(bgra));
  if (core_video_key(&locals.drawn, locals.shown) && CORE_VIDEO_KEEP_UNCHANGED) return; /* the same picture: hosts skip it */
  for (y = 0; y < WW_LCD_H && layout->top + y < bitmap->height; y++) {
    const UINT8 *src = bgra + (size_t)y * WW_LCD_W * 4;
    if (bitmap->depth == 32) {
      UINT32 *line = (UINT32 *)bitmap->line[layout->top + y] + layout->left;
      const int available = bitmap->width - layout->left;
      if (available > 0) memcpy(line, src, (size_t)(available < WW_LCD_W ? available : WW_LCD_W) * 4); /* b,g,r,x: the screen's own words */
    } else {
      UINT16 *line = (UINT16 *)bitmap->line[layout->top + y] + layout->left;
      for (x = 0; x < WW_LCD_W && layout->left + x < bitmap->width; x++, src += 4)
        line[x] = (UINT16)(((src[2] >> 3) << 10) | ((src[1] >> 3) << 5) | (src[0] >> 3));
    }
  }
}

/* CORE_VIDEO_DMD is not VPMU's: this fork's word for a picture that stands where the DMD would, so that a host shows it there */
static core_tLCDLayout ww_disp[] = {
  { 0, 0, WW_LCD_H, WW_LCD_W, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)ww_video, NULL },
  { 0 }
};

/*-------------------------------------------------
/  sound: the PinSound board's mix (src/cgc/cgc_fh2_sound.cpp), 16-bit stereo, as the stream asks
/-------------------------------------------------*/
static int ww_stream = -1;

static void ww_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  int done = 0, i;
  (void)num;
  while (done < length) {
    const int n = length - done > 1024 ? 1024 : length - done;
    if (locals.running) fh2_pinmame_audio(tmp, (unsigned)n);
    else memset(tmp, 0, sizeof(INT16) * 2 * n);
    for (i = 0; i < n; i++) { buffer[0][done + i] = tmp[2 * i]; buffer[1][done + i] = tmp[2 * i + 1]; }
    done += n;
  }
}

static int ww_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Total Chaos Left", "Total Chaos Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  ww_stream = stream_init_multi(2, names, vol, WW_AUDIO_RATE, 0, ww_snd_update);
  return ww_stream < 0;
}

static void ww_sh_stop(void) { ww_stream = -1; }

static struct CustomSound_interface ww_sndInt = { ww_sh_start, ww_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int ww_run(int cycles)
{
  if (locals.running) fh2_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int ww_find_set(char *path, int size)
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

#define WW_MAXFILES 64

static MACHINE_INIT(cgcww)
{
  static cgc_file files[WW_MAXFILES];
  static char set[1024];
  unsigned count = 0, i;
  const struct RomModule *region, *rom;
  char error[256];

  memset(&locals, 0, sizeof(locals));
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < WW_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(ww_log);
  if (!ww_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "Total Chaos: the set %s (folder or zip) is not on the ROM path", Machine->gamedrv->name);
    ww_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  ww_log(set);
  /* the wire starts as PinMAME's switches are. Not VPMU's: before the start, since the program runs from there
     on (src/cgc/cgc_native.cpp) */
  for (i = 0; i < WW_NSW; i++) {
    const int no = ww_swNo(i);
    locals.swState[i] = core_getSw(no) ? 1 : 0;
    locals.swSeen[i] = ww_swChanges[core_swSeq2m(no)];
    if (i < WW_MATRIX) ww_set_switch(i, locals.swState[i]);
  }
  if (!ww_pinmame_start(files, count, set, ww_nvSize ? ww_nv : NULL, ww_nvSize, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "Total Chaos: the game program does not start: %s", error);
    ww_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = ww_run;
  core_swChangedHook = ww_swChanged;
  coreGlobals.nLamps = WW_NLAMPS;
  coreGlobals.nSolenoids = CORE_MAXSOL;
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  ww_log("the machine runs");
}

static MACHINE_STOP(cgcww)
{
  if (locals.running) {
    const unsigned n = fh2_pinmame_nvram(ww_nv, sizeof(ww_nv));
    ww_nvSize = n <= sizeof(ww_nv) ? n : 0;
  }
  locals.running = 0;
  cgc_title_run = NULL;
  core_swChangedHook = NULL;
  cgc_pinmame_stop();
}

/* the NVRAM: the files the game wrote, its EEPROM (one file an adjustment, audit and high score) */
static NVRAM_HANDLER(cgcww)
{
  if (read_or_write) {
    if (file && ww_nvSize) mame_fwrite(file, ww_nv, ww_nvSize);
    return;
  }
  ww_nvSize = file ? (unsigned)mame_fread(file, ww_nv, sizeof(ww_nv)) : 0;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgcww_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgcww_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

MACHINE_DRIVER_START(cgcww)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(cgcww, NULL, cgcww)
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ)
  MDRV_CPU_MEMORY(cgcww_readmem, cgcww_writemem)
  MDRV_CPU_VBLANK_INT(cgcww_vblank, 1)
  MDRV_CPU_PERIODIC_INT(cgcww_io, WW_IO_HZ)
  MDRV_NVRAM_HANDLER(cgcww)
  MDRV_SWITCH_UPDATE(cgcww)
  MDRV_SOUND_ADD(CUSTOM, ww_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
  MDRV_SCREEN_SIZE(WW_LCD_W, WW_LCD_H)
  MDRV_VISIBLE_AREA(0, WW_LCD_W - 1, 0, WW_LCD_H - 1)
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN) /* 32-bit colour, as the display's */
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the game
/-------------------------------------------------*/
INPUT_PORTS_START(whirltc)
  CORE_PORTS
  WW_COMPORTS
INPUT_PORTS_END

static core_tGameData whirltcGameData = {
  GEN_CGC, ww_disp,
  { FLIP_SWNO(58, 57), 0, 0, 0, 0, 0, 0, 0, ww_getSol, NULL, NULL }
};
static void init_whirltc(void) { core_gameData = &whirltcGameData; }

/*-------------------------------------------------------------------
/ Whirlwind: Total Chaos (Pedretti Gaming) - 0.70 (Aug 31 2023)
/ The set is the Pi 4's libraries from the kit's SD card image (sdcard11.zip) and pinball-ww-070.code,
/ installed as run.sh does: the program and its pictures at /opt, the sounds (audio/Whirlwind_20) at
/ /mnt/audio on the USB stick, each file under root/ at its path: the folder whirltc_070/ or
/ whirltc_070.zip. The ROMs are the program and its dynamic linker; the subsystem maps the rest
/ from the set
/-------------------------------------------------------------------*/
ROM_START(whirltc_070)
  ROM_REGION(0x00330000, REGION_USER1, 0)
    ROM_LOAD("root/opt/pinterface", 0x00000000, 0x002f672c, CRC(d8ee6f53) SHA1(03fbe87fda58803851726f8a34433f06ad170e50))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x002f7000, 0x0002c83c, CRC(5886e281) SHA1(2a51c2626b5cae4e60161d5ae1c79a5132a93516))
ROM_END
CORE_GAMEDEF(whirltc, 070, "Whirlwind: Total Chaos (0.70)", 2023, "Pedretti Gaming", cgcww, 0)

#endif /* HAS_CGC */
