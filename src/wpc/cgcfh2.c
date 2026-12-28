// license:BSD-3-Clause

/************************************************************************************************
  Pedretti Gaming: FunHouse 2.0 / Rudy's Nightmare (2022), a kit for Williams' FunHouse (1990)

  The kit replaces the WPC boards with a Raspberry Pi 4 running `pinterface`, an ARMv8-A AArch32
  Linux program (glibc 2.35, SDL2, FFmpeg 4.4), which drives the original playfield through a FAST
  FP-CPU-2000 board on /dev/ttyACM0 and plays its sound on a PinSound XL board, and shows two LCD
  panels: the backbox's 1280x390 and the mini playfield's 480x800. It runs as the native process it is
  (src/cgc/cgc_run_fh2.cpp) with the Pi's own libraries from the set, the FAST board and the PinSound
  daemon modelled in src/cgc/cgc_fh2.cpp. From VPMU, with this fork's changes: src/cgc/UPSTREAM.md.

  The game boots to the kit's game-select screen (flippers pick, START plays; Original is picked at
  first), and both games are here, as on the kit:
    Rudy's Nightmare        the program itself, through the FAST board.
    Original                the 1990 game, FunHouse L-9, on the kit's second computer: a WPC-89
                            emulation board (src/cgc/cgc_wpc89.cpp, a 6809 with the Williams ROM out
                            of the board's firmware in the set) which the program switches on over
                            /dev/ttyACM1 and which then runs the playfield in its place. The program
                            only shows that board's display: its two rows of sixteen characters on
                            the backbox panel (as segments, or as dot letters over a film with
                            the kit's "Dot Display Emulation" adjustment on) and the six Mystery
                            Mirror lamps on the mini panel. Switches, solenoids, lamps, GI and the
                            flipper relay are then that board's - the same numbers, fh_l9's. Its
                            battery RAM is kept in the NVRAM with the program's files; a new one
                            says FACTORY SETTINGS RESTORED until Escape is pressed, as the machine
                            does. START held five seconds with no game on goes back to the select
                            screen (the board asks the program to restart itself; in Rudy's
                            Nightmare the program does that on its own).
  Adjustment 45 (ENABLE 1.0) off skips the select screen, as on the kit.

  PinMAME numbers are the Williams FunHouse's, so its tables drive this as they drive fh_l9:
    displays 0, 1           the LCD panels: the backbox's 1280x390, the mini playfield's 480x800
                            below it, 25 frames a second each (CORE_VIDEO, drawn by the host)
    switches 11-87          the WPC matrix. The kit's roster number r is (col - 1) x 8 + row for
                            WPC col x 10 + row, but for the flipper buttons: 11 Right Flipper is
                            roster 2, 12 Left Flipper roster 1. 24 (Always Closed, the kit's
                            TestPosition) is closed on the wire whatever the table does
    switches 1-8            the coin door: coins 1-4, Escape, Down, Up, Enter (roster 81-88)
    optos 51, 55            Dummy Jaw and Steps Superdog read as fh_l9's: closed while the ball
                            blocks the beam (on the wire the other way round)
    solenoids 1-28          Williams solenoid n = FAST driver n - 1, timed as the FAST board times
                            its drivers (src/cgc/cgc_fh2.cpp); a pulse shorter than a frame shows
                            for 20 ms. Rudy as fh_l9 drives him: 21 Mouth Motor runs while the game
                            moves the jaw and 22 Up/Down Driver is on while that opens it (talking:
                            21 held, 22 flipping); 26 Eyes Open, 27 Eyes Closed (the lids, 100 ms);
                            25 Eyes Right, 28 Eyes Left (glances: the kit taps them, 5 ms); 16
                            Dummy Eject. The ramp diverter (2) the board fires itself when the game
                            has armed it and the ball reaches the upper ramp switch (16)
    solenoid 31             on while the game has the flippers enabled (GameOn), as PinMAME's WPC has it
    solenoids 45-48         the flippers, which the relay enables and the cabinet's buttons 112, 114 fire
    lamps 11-88             the WPC lamp matrix: FAST lamp w is lamp (w / 8 + 1) x 10 + w % 8 + 1
    GI 0-4                  the five GI strings, FAST GI 0-4; FAST GI 7 is the flipper relay,
                            which enables the flippers as on a WPC-89 machine

  The sound is the PinSound board's: the cues the game names, played from the set's
  /mnt/Funhouse_20.pspack (the USB stick) with the pack's own gains and ducking, 44.1 kHz stereo.

  Not yet: the pack's per-cue gains.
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

#define FH2_NSOL     28
#define FH2_NLAMPS   64
#define FH2_NGI      5
#define FH2_FLIPREL  7   /* FAST GI 7: the flipper relay */
#define FH2_SOL_GAMEON 31
#define FH2_NV_MAX   (256 * 1024)
#define FH2_MIN_PULSE_MS 20 /* a pulse shows at least this long: longer than a frame (60 Hz) */

/* the switches PinMAME has: WPC number -> the kit's roster number */
static const struct { UINT8 wpc, roster, opto; } fh2_sw[] = {
  { 1, 81, 0 }, { 2, 82, 0 }, { 3, 83, 0 }, { 4, 84, 0 },  /* coins 1-4 */
  { 5, 85, 0 }, { 6, 86, 0 }, { 7, 87, 0 }, { 8, 88, 0 },  /* Escape, Down, Up, Enter */
  { 11, 2, 0 }, { 12, 1, 0 },                              /* Right Flipper, Left Flipper */
  { 13, 3, 0 }, { 14, 4, 0 }, { 15, 5, 0 }, { 16, 6, 0 }, { 17, 7, 0 }, { 18, 8, 0 },
  { 21,  9, 0 }, { 22, 10, 0 }, { 23, 11, 0 }, { 24, 12, 0 }, { 25, 13, 0 }, { 26, 14, 0 }, { 27, 15, 0 }, { 28, 16, 0 },
  { 31, 17, 0 }, { 32, 18, 0 }, { 33, 19, 0 }, { 34, 20, 0 }, { 35, 21, 0 }, { 36, 22, 0 }, { 37, 23, 0 }, { 38, 24, 0 },
  { 41, 25, 0 }, { 42, 26, 0 }, { 43, 27, 0 }, { 44, 28, 0 }, { 45, 29, 0 }, { 46, 30, 0 }, { 47, 31, 0 }, { 48, 32, 0 },
  { 51, 33, 1 }, { 52, 34, 0 }, { 53, 35, 0 }, { 54, 36, 0 }, { 55, 37, 1 }, { 56, 38, 0 }, { 57, 39, 0 }, { 58, 40, 0 },
  { 61, 41, 0 }, { 62, 42, 0 }, { 63, 43, 0 }, { 64, 44, 0 }, { 65, 45, 0 }, { 66, 46, 0 }, { 67, 47, 0 }, { 68, 48, 0 },
  { 71, 49, 0 }, { 72, 50, 0 }, { 73, 51, 0 }, { 74, 52, 0 }, { 75, 53, 0 }, { 76, 54, 0 }, { 77, 55, 0 }, { 78, 56, 0 },
  { 81, 57, 0 }, { 82, 58, 0 }, { 83, 59, 0 }, { 84, 60, 0 }, { 85, 61, 0 }, { 86, 62, 0 }, { 87, 63, 0 }, { 88, 64, 0 },
};
#define FH2_NSW (sizeof(fh2_sw) / sizeof(fh2_sw[0]))
#define FH2_ALWAYS_CLOSED 24

static struct {
  int running, warned;
  int classic;              /* the classic game's board runs the playfield (fh2_pinmame_classic) */
  UINT8 cabinet;            /* its coin door column */
  UINT8 swState[FH2_NSW];   /* each switch as PinMAME last handed it over */
  UINT32 swSeen[FH2_NSW];   /* the core's change count of it as of the last look */
  UINT8 swAgain[FH2_NSW];   /* it was found half changed at the last look */
  UINT8 sol[FH2_NSOL + 1];
  UINT8 solHold[FH2_NSOL + 1]; /* looks left of a short pulse held on */
} locals;

static UINT8 fh2_nv[FH2_NV_MAX];
static unsigned fh2_nvSize;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
static void fh2_log(const char *line) { libpinmame_log_info("FunHouse 2.0: %s", line); }
#else
static void fh2_log(const char *line) { logerror("FunHouse 2.0: %s\n", line); }
#endif

/* the core counts each change of a switch, so a closure shorter than a look still reaches the machine */
static volatile UINT32 fh2_swChanges[128];
static void fh2_look_switches(int m);
/* Not VPMU's: the game runs beside the emulation (src/cgc/cgc_native.cpp), so a change goes to it at once and
   not at the emulation's next slice, which a host that shows 60 frames a second leaves up to a frame away */
static void fh2_swChanged(int m)
{
  if (m < 0 || m >= 128) return;
  fh2_swChanges[m]++;
  if (locals.running) fh2_look_switches(m);
}
/* WPC's numbers (wpc.c's wpc_sw2m / wpc_m2sw) for switches and lamps alike, in place of the PinMAME
   machine's sequential ones: the core reads the flipper buttons (112, 114) from column 11 as on a WPC
   machine, and a table gets lamps 11-88 */
static int fh2_sw2m(int no) { return (no / 10) * 8 + (no % 10 - 1); }
static int fh2_m2sw(int col, int row) { return col * 10 + row + 1; }

#define FH2_COMPORTS \
  PORT_START /* 2: CORE_COREINPORT */ \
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

/* the cabinet's keys, as on a WPC machine: the coin door's in column 0, then 13, 14, 21, 22 */
static SWITCH_UPDATE(cgcfh2)
{
  if (!inports) return;
  coreGlobals.swMatrix[CORE_COINDOORSWCOL] = inports[CORE_COREINPORT] & 0xff;
  core_setSw(13, inports[CORE_COREINPORT] & 0x0200);
  core_setSw(14, inports[CORE_COREINPORT] & 0x0400);
  core_setSw(21, inports[CORE_COREINPORT] & 0x0800);
  core_setSw(22, inports[CORE_COREINPORT] & 0x0100);
}

/*-------------------------------------------------
/  the I/O: switches in and coils out every millisecond, lamps and GI once a frame
/-------------------------------------------------*/
#define FH2_IO_HZ 1000

/* A switch to whichever board has the playfield: the FAST board (Rudy's Nightmare), by the kit's
   roster number, or the classic game's WPC board, by its own number - the coin door is its column 0.
   closed is as the table has it; an opto is the other way round on either board */
static void fh2_put_switch(unsigned i, int closed)
{
  const int no = fh2_sw[i].wpc, level = (closed ? 1 : 0) ^ fh2_sw[i].opto;
  if (!locals.classic) fh2_pinmame_set_switch(fh2_sw[i].roster, level);
  else if (no >= 11) fh2_pinmame_classic_switch(no, level);
  else {
    if (level) locals.cabinet |= (UINT8)(1 << (no - 1)); else locals.cabinet &= (UINT8)~(1 << (no - 1));
    fh2_pinmame_classic_cabinet(locals.cabinet);
  }
}

/* Not VPMU's: a closure over before the look goes to the board as the two changes it is, and the board holds each
   until the game has seen it (cgc_run_fh2.cpp); the host's thread and the emulation's both come here */
static void fh2_look_switch(unsigned i)
{
  const int no = fh2_sw[i].wpc;
  UINT32 changes;
  UINT8 closed;
  pf_pinmame_lock();
  changes = fh2_swChanges[fh2_sw2m(no)];
  closed = core_getSw(no) || no == FH2_ALWAYS_CLOSED ? 1 : 0;
  if (closed != locals.swState[i]) {
    locals.swState[i] = closed;
    fh2_put_switch(i, closed);
  } else if (changes != locals.swSeen[i] && no != FH2_ALWAYS_CLOSED) {
    /* an odd number of changes and the level of before: one is half made, and the next look has it */
    if (((changes - locals.swSeen[i]) & 1) && !locals.swAgain[i]) { locals.swAgain[i] = 1; pf_pinmame_unlock(); return; }
    fh2_put_switch(i, !closed);
    fh2_put_switch(i, closed);
  }
  locals.swAgain[i] = 0;
  locals.swSeen[i] = changes;
  pf_pinmame_unlock();
}

static void fh2_look_switches(int m) /* the switch at m, or all: -1 */
{
  unsigned i;
  for (i = 0; i < FH2_NSW; i++)
    if (m < 0 || fh2_sw2m(fh2_sw[i].wpc) == m) fh2_look_switch(i);
}

/* the flippers are the cabinet's, enabled by the flipper relay as on a WPC-89 machine: FAST GI 7,
   or the classic game's own (its GI latch's top bit) */
static int fh2_flippers(void)
{
  return locals.running && (locals.classic ? fh2_pinmame_classic_flippers() : fh2_pinmame_gi(FH2_FLIPREL)) != 0;
}

static void fh2_sync_switches_coils(void)
{
  UINT32 sols = 0;
  int n;
  const int classic = fh2_pinmame_classic();
  if (classic != locals.classic) { /* the playfield changed boards: the helper gives the new one every switch */
    locals.classic = classic;
    fh2_log(classic ? "the classic game has the playfield" : "Rudy's Nightmare has the playfield");
  }
  fh2_look_switches(-1);
  for (n = 1; n <= FH2_NSOL; n++) {
    /* PinMAME looks at the solenoids once a frame: a pulse shorter than that (Rudy's eyes are
       tapped for 5 ms) is held on long enough for one look to see it */
    const UINT8 now = (UINT8)(classic ? fh2_pinmame_classic_solenoid(n) : fh2_pinmame_driver(n - 1));
    if (now && !locals.sol[n]) locals.solHold[n] = FH2_MIN_PULSE_MS;
    locals.sol[n] = (UINT8)(now || locals.solHold[n]);
    if (locals.solHold[n]) locals.solHold[n]--;
    coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + n - 1].value = locals.sol[n] ? 1.0f : 0.0f;
    if (locals.sol[n]) sols |= CORE_SOLBIT(n);
  }
  coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + FH2_SOL_GAMEON - 1].value = fh2_flippers() ? 1.0f : 0.0f;
  if (fh2_flippers()) sols |= CORE_SOLBIT(FH2_SOL_GAMEON);
  coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
}

static INTERRUPT_GEN(cgcfh2_io)
{
  if (locals.running) fh2_sync_switches_coils();
}

static void fh2_sync_frame(void)
{
  int n;
  memset((void *)coreGlobals.lampMatrix, 0, sizeof(coreGlobals.lampMatrix));
  for (n = 0; n < FH2_NLAMPS; n++) {
    /* the same matrix either way: FAST lamp n, or the classic game's column n / 8 + 1, row n % 8 + 1 */
    const int on = locals.classic ? (fh2_pinmame_classic_lamps(n / 8) >> (n % 8)) & 1 : fh2_pinmame_lamp(n);
    coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + n].value = on ? 1.0f : 0.0f;
    if (on) coreGlobals.lampMatrix[n / 8] |= 1 << (n % 8);
  }
  for (n = 0; n < FH2_NGI; n++) {
    if (locals.classic) { /* a triac's part of the half wave, 0-8 */
      const int level = fh2_pinmame_classic_gi(n);
      coreGlobals.gi[n] = (UINT8)level;
      coreGlobals.physicOutputState[CORE_MODOUT_GI0 + n].value = level / 8.0f;
    } else {
      const int level = fh2_pinmame_gi(n);
      coreGlobals.gi[n] = (UINT8)((level * 8 + 127) / 255);
      coreGlobals.physicOutputState[CORE_MODOUT_GI0 + n].value = level / 255.0f;
    }
  }
}

/* Not VPMU's: a table for the Williams game may give its bulbs and coils a bulb's or an LED's model
   (SolMask(1000 + n)). The outputs are levels already, and a model would hold them at 0: taken back */
static void fh2_plain_outputs(void)
{
  static const int first[3] = { CORE_MODOUT_SOL0, CORE_MODOUT_GI0, CORE_MODOUT_LAMP0 }, count[3] = { CORE_MAXSOL, FH2_NGI, FH2_NLAMPS };
  int k, n;
  for (k = 0; k < 3; k++)
    for (n = first[k]; n < first[k] + count[k]; n++)
      if (coreGlobals.physicOutputState[n].type != CORE_MODOUT_NONE) core_set_pwm_output_type(n, 1, CORE_MODOUT_NONE);
}

static INTERRUPT_GEN(cgcfh2_vblank)
{
  char reason[128];
  if (locals.running) {
    fh2_plain_outputs();
    fh2_sync_frame();
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "FunHouse 2.0: the game program stopped: %s", reason);
      fh2_log(reason);
    }
  }
  core_updateSw(fh2_flippers());
}

/* Not VPMU's: 0-255, as the other GEN_CGC drivers answer (core.c), and as the board has it at this moment too, for a
   host that asks between two slices of the emulation. 31 is GameOn, as PinMAME's WPC has it for a table's own flipper
   control (UseSolenoids = 2); 45-48 are the flippers on that relay */
static int fh2_getSol(int solNo)
{
  if (solNo >= 1 && solNo <= FH2_NSOL)
    return locals.sol[solNo] || (locals.running && fh2_pinmame_classic_solenoid(solNo)) ? 255 : 0; /* either board's */
  if (solNo == FH2_SOL_GAMEON) return fh2_flippers() ? 255 : 0;
  if (solNo >= sLRFlipPow && solNo <= sLLFlip) return fh2_flippers() && ((coreGlobals.solenoids2 >> (solNo - sLRFlipPow)) & 1) ? 255 : 0;
  return 0;
}

/*-------------------------------------------------
/  the LCD panels: the backbox's 1280x390 above the mini playfield's 480x800, as the game last showed
/  them (src/cgc/cgc_fh2_video.cpp draws them), in direct colour
/-------------------------------------------------*/
#define FH2_MAIN_W 1280
#define FH2_MAIN_H 390
#define FH2_MINI_W 480
#define FH2_MINI_H 800

static unsigned fh2_have[FH2_DISPLAYS]; /* the frame of each panel fetched last */
static UINT32 fh2_drawn[FH2_DISPLAYS]; /* each panel's picture drawn last (core_video_key) */

static void fh2_video(struct mame_bitmap *bitmap, const core_tLCDLayout *layout, int display, int width, int height)
{
  /* each panel's latest frame, fetched when the game has shown a new one (25 a second) */
  static UINT8 bgra[FH2_DISPLAYS][FH2_MINI_W * FH2_MINI_H * 4 > FH2_MAIN_W * FH2_MAIN_H * 4 ? FH2_MINI_W * FH2_MINI_H * 4 : FH2_MAIN_W * FH2_MAIN_H * 4];
  unsigned w = 0, h = 0, frames;
  int x, y, black;
  if (display < 0 || display >= FH2_DISPLAYS) return;
  frames = fh2_pinmame_display(display, NULL, &w, &h);
  if (frames && (int)w == width && (int)h == height && frames != fh2_have[display] && fh2_pinmame_display(display, bgra[display], &w, &h))
    fh2_have[display] = frames;
  black = !frames || !fh2_have[display] || (int)w != width || (int)h != height;
  if (core_video_key(&fh2_drawn[display], black ? 0 : fh2_have[display]) && CORE_VIDEO_KEEP_UNCHANGED) return; /* the same picture: hosts skip it */
  if (black) {
    struct rectangle r;
    r.min_x = layout->left; r.max_x = layout->left + width - 1;
    r.min_y = layout->top; r.max_y = layout->top + height - 1;
    fillbitmap(bitmap, 0, &r);
    return;
  }
  for (y = 0; y < height && layout->top + y < bitmap->height; y++) {
    const UINT8 *src = bgra[display] + (size_t)y * width * 4;
    if (bitmap->depth == 32) {
      UINT32 *line = (UINT32 *)bitmap->line[layout->top + y] + layout->left;
      const int available = bitmap->width - layout->left;
      if (available > 0) memcpy(line, src, (size_t)(available < width ? available : width) * 4); /* b,g,r,x: the screen's own words */
    } else {
      UINT16 *line = (UINT16 *)bitmap->line[layout->top + y] + layout->left;
      for (x = 0; x < width && layout->left + x < bitmap->width; x++, src += 4)
        line[x] = (UINT16)(((src[2] >> 3) << 10) | ((src[1] >> 3) << 5) | (src[0] >> 3));
    }
  }
}

static PINMAME_VIDEO_UPDATE(fh2_main_video) { (void)cliprect; fh2_video(bitmap, layout, 0, FH2_MAIN_W, FH2_MAIN_H); }
static PINMAME_VIDEO_UPDATE(fh2_mini_video) { (void)cliprect; fh2_video(bitmap, layout, 1, FH2_MINI_W, FH2_MINI_H); }

/* PinMAME's display 0, the backbox's panel; display 1, the mini playfield's, below it. CORE_VIDEO_DMD is this
   fork's word for a picture that stands where the Williams game's display would, so that a host shows it there */
static core_tLCDLayout fh2_disp[] = {
  { 0, 0, FH2_MAIN_H, FH2_MAIN_W, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)fh2_main_video, NULL },
  { FH2_MAIN_H, 0, FH2_MINI_H, FH2_MINI_W, CORE_VIDEO, (genf *)fh2_mini_video, NULL },
  { 0 }
};

/*-------------------------------------------------
/  sound: the PinSound board's mix (src/cgc/cgc_fh2_sound.cpp), 16-bit stereo, as the stream asks
/-------------------------------------------------*/
static int fh2_stream = -1;

static void fh2_snd_update(int num, INT16 **buffer, int length)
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

static int fh2_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "FunHouse 2.0 Left", "FunHouse 2.0 Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  fh2_stream = stream_init_multi(2, names, vol, FH2_AUDIO_RATE, 0, fh2_snd_update);
  return fh2_stream < 0;
}

static void fh2_sh_stop(void) { fh2_stream = -1; }

static struct CustomSound_interface fh2_sndInt = { fh2_sh_start, fh2_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int fh2_run(int cycles)
{
  if (locals.running) fh2_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int fh2_find_set(char *path, int size)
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

#define FH2_MAXFILES 64

static MACHINE_INIT(cgcfh2)
{
  static cgc_file files[FH2_MAXFILES];
  static char set[1024];
  unsigned count = 0, i;
  const struct RomModule *region, *rom;
  char error[256];

  memset(&locals, 0, sizeof(locals));
  memset(fh2_have, 0, sizeof(fh2_have));
  memset(fh2_drawn, 0, sizeof(fh2_drawn));
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < FH2_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(fh2_log);
  if (!fh2_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "FunHouse 2.0: the set %s (folder or zip) is not on the ROM path", Machine->gamedrv->name);
    fh2_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  fh2_log(set);
  /* the wire starts as PinMAME's switches are: open, the optos' beams clear, the coin door shut. Not VPMU's:
     before the start, since the program runs from there on (src/cgc/cgc_native.cpp) */
  core_setSw(22, 1);
  for (i = 0; i < FH2_NSW; i++) {
    const int no = fh2_sw[i].wpc;
    locals.swState[i] = core_getSw(no) || no == FH2_ALWAYS_CLOSED ? 1 : 0;
    locals.swSeen[i] = fh2_swChanges[fh2_sw2m(no)];
    fh2_put_switch(i, locals.swState[i]);
  }
  if (!fh2_pinmame_start(files, count, set, fh2_nvSize ? fh2_nv : NULL, fh2_nvSize, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "FunHouse 2.0: the game program does not start: %s", error);
    fh2_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = fh2_run;
  core_swChangedHook = fh2_swChanged;
  coreGlobals.nLamps = FH2_NLAMPS;
  coreGlobals.nSolenoids = CORE_MAXSOL;
  coreGlobals.nGI = FH2_NGI;
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_GI0, coreGlobals.nGI, CORE_MODOUT_NONE);
  fh2_log("the machine runs");
}

static MACHINE_STOP(cgcfh2)
{
  if (locals.running) {
    const unsigned n = fh2_pinmame_nvram(fh2_nv, sizeof(fh2_nv));
    fh2_nvSize = n <= sizeof(fh2_nv) ? n : 0;
  }
  locals.running = 0;
  cgc_title_run = NULL;
  core_swChangedHook = NULL;
  cgc_pinmame_stop();
}

/* the NVRAM: the files the game wrote, its EEPROM (one file an adjustment, audit and high score) */
static NVRAM_HANDLER(cgcfh2)
{
  if (read_or_write) {
    if (file && fh2_nvSize) mame_fwrite(file, fh2_nv, fh2_nvSize);
    return;
  }
  fh2_nvSize = file ? (unsigned)mame_fread(file, fh2_nv, sizeof(fh2_nv)) : 0;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgcfh2_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgcfh2_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

MACHINE_DRIVER_START(cgcfh2)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(cgcfh2, NULL, cgcfh2)
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ)
  MDRV_CPU_MEMORY(cgcfh2_readmem, cgcfh2_writemem)
  MDRV_CPU_VBLANK_INT(cgcfh2_vblank, 1)
  MDRV_CPU_PERIODIC_INT(cgcfh2_io, FH2_IO_HZ)
  MDRV_NVRAM_HANDLER(cgcfh2)
  MDRV_SWITCH_UPDATE(cgcfh2)
  MDRV_SWITCH_CONV(fh2_sw2m, fh2_m2sw)
  MDRV_LAMP_CONV(fh2_sw2m, fh2_m2sw)
  MDRV_SOUND_ADD(CUSTOM, fh2_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
  MDRV_SCREEN_SIZE(FH2_MAIN_W, FH2_MAIN_H + FH2_MINI_H)
  MDRV_VISIBLE_AREA(0, FH2_MAIN_W - 1, 0, FH2_MAIN_H + FH2_MINI_H - 1)
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN) /* 32-bit colour, as the display's */
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the game
/-------------------------------------------------*/
INPUT_PORTS_START(fh2)
  CORE_PORTS
  FH2_COMPORTS
INPUT_PORTS_END

static core_tGameData fh2GameData = {
  GEN_CGC, fh2_disp,
  { FLIP_SWNO(12, 11), 0, 0, 0, 0, 0, 0, 0, fh2_getSol, NULL, NULL }
};
static void init_fh2(void) { core_gameData = &fh2GameData; }

/*-------------------------------------------------------------------
/ FunHouse 2.0: Rudy's Nightmare (Pedretti Gaming) - 1.1 (pinterface 10.10, Aug 16 2024)
/ The set is the Pi 4's root filesystem from the factory SD card (sdcard10.zip), with
/ pinball-fh2-10.code and then pinball-fh2-1010_1.code installed at /opt as run.sh does, and the
/ sound pack Funhouse_20.pspack from pinball-fh2-10.code on the USB stick at /mnt, each file under
/ root/ at its path: the folder fh2_11/ or fh2_11.zip. The ROMs are the program and its
/ dynamic linker; the subsystem maps the rest from the set
/-------------------------------------------------------------------*/
ROM_START(fh2_11)
  ROM_REGION(0x00360000, REGION_USER1, 0)
    ROM_LOAD("root/opt/pinterface", 0x00000000, 0x003309d0, CRC(76d204cf) SHA1(7a969514c3d6bb986b6718947aedc7b6c22d09ec))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x00331000, 0x0002c83c, CRC(5886e281) SHA1(2a51c2626b5cae4e60161d5ae1c79a5132a93516))
ROM_END
CORE_GAMEDEF(fh2, 11, "FunHouse 2.0: Rudy's Nightmare (1.1)", 2024, "Pedretti Gaming", cgcfh2, 0)

#endif /* HAS_CGC */
