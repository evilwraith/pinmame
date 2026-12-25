// license:BSD-3-Clause

/************************************************************************************************
  Spooky Pinball - the PC games on the Warden board (2023 on: Scooby-Doo, Evil Dead, ...)

  The game is a Unity program on a PC in the cabinet; it drives the playfield through one serial board,
  the Warden, and draws its own screen and plays its own sound. src/spooky runs its rules (.NET code) as
  a process of its own on this machine's processor, with a stand-in for Unity's engine and the board's
  model, and shares a block of memory with it. This driver makes that a PinMAME machine.

  The numbers, the sets' names and the titles' tables are those of VPMU (VPMUnleashed/vpmu, src/wpc/spooky.c,
  BSD-3-Clause), so a table made for one runs on the other; the board's model in the game's process is
  VPMU's too. How the game runs, and how it reaches PinMAME, is not.

  A set is the folder <set>/ on the ROM path: game/ as the cabinet has it, standin/ what the stand-in needs
  of it in a form it reads. It has no ROM file for PinMAME to load. What the game writes (settings, audits,
  scores) goes to nvram/<set>/.

    switches 0-95     the Warden's switch inputs, logical: active is what the game calls active (a ball
                      on the trough's optos, a button pressed). The flipper buttons and EOS switches sit
                      in PinMAME's flipper column
    solenoids 1-32    Warden outputs 0-31: the coils and the PWM outputs (flashers, motors), as output + 1
    solenoid 33       GAME ON, as SAM's and Spike's: the game has flipper rules on the board
    solenoids 46, 48  the lower right and left flipper, as PinMAME has them
    solenoids 51-66   Warden outputs 48-63
    solenoid 67       SLINGS ON: the board fires coils from a switch by itself
    lamps 1-n         the RGB LEDs' channels: LED k (from 0 across both chains) is lamps 3k+1, 3k+2, 3k+3
                      (red, green, blue); then the start and launch buttons' lights
    mech 0-15         the servos from the title's first servo output on: the angle the game set (0-180), for
                      a continuous servo its value; -1 before the game set one
    mech 16           the stepper's position, mm from home
    mech 17           the now-serving sign's number (Beetlejuice), -1 while it is off

  A switch goes to the game's board from the thread that sets it, and a solenoid is read from the board as it
  is at that moment. PinMAME runs a video frame of emulated time in one burst and then waits, so either way
  through the emulated time would cost up to a frame: a flipper would answer that much later.
************************************************************************************************/

#include "driver.h"
#include "core.h"
#include "cpuintrf.h"
#include "usrintrf.h"
#include "osdepend.h"
#include "spooky.h"
#include "../spooky/spooky_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_SPOOKY

#define SPOOKY_CPU_HZ       1000000
#define SPOOKY_SWITCHES     96
#define SPOOKY_OUTPUTS      64
#define SPOOKY_GAMEONSOL    33
#define SPOOKY_FLIPSOL_R    46
#define SPOOKY_FLIPSOL_L    48
#define SPOOKY_SLINGSOL     67
#define SPOOKY_NCUSTSOLS    (SPOOKY_SLINGSOL - CORE_FIRSTCUSTSOL + 1)
#define SPOOKY_SERVOS       16
#define SPOOKY_STEPPERMECH  16
#define SPOOKY_SIGNMECH     17
#define SPOOKY_MECHS        18
#define SPOOKY_WIDTH        1280
#define SPOOKY_HEIGHT       720
#define SPOOKY_AUDIO_RATE   44100

typedef struct {
  core_tGameData core;
  int flip[8];         /* left button, right button, left EOS, right EOS, the same for the upper flippers (-1: none) */
  int flipCoils[2][2]; /* the lower left and the lower right flipper's outputs */
  int firstServo;      /* the output of its first servo, mech 0 */
  int startLight;      /* the start button's light in the board's two cabinet-light bits; the launch button's is the other */
  const char *rest;    /* the switches active at rest: the balls in the trough, targets that stand */
  int leds;            /* RGB LEDs across both chains; the two buttons' lights are the lamps after them */
  const char *version; /* the game's own version, which names the maker's download: <version><ending> */
  const char *ending;
  const char *gain;    /* dB its sound is lifted by to stand beside the others; "" for none */
  const char *alias;   /* the set's name in VPMU, where it is another (libpinmame knows the game by it too); NULL */
} spooky_tGameData;

static const spooky_tGameData *spooky_game(void) { return (const spooky_tGameData *)core_gameData; }

static struct {
  int running;
  int mech[SPOOKY_MECHS];
  unsigned audioRate;
  short last[2];
  int drawn; /* the screen's renderer has run since the start (core_video_unchanged) */
} locals;

static int spooky_stream = -1;
/* why there is no game: it did not start, or it has ended since. The text stands before the flag does (a host asks
   from its own thread) */
static char spooky_error[320];
static volatile int spooky_failed;

const char *spooky_game_error(void) { return spooky_failed ? spooky_error : ""; }

static void spooky_fail(void)
{
  logerror("Spooky: %s\n", spooky_error);
  usrintf_showmessage_secs(30, "Spooky: %s", spooky_error);
  spooky_failed = 1;
}

/*-------------------------------------------------
/  the CPU: nothing to run
/-------------------------------------------------*/
int spookycpu_ICount;

void spookycpu_init(void) {}
void spookycpu_reset(void *param) { (void)param; }
void spookycpu_exit(void) {}
int spookycpu_execute(int cycles) { spookycpu_ICount = 0; return cycles; }
/* cpuintrf_init_cpu() refuses a CPU without a context, though this one has none */
unsigned spookycpu_get_context(void *dst) { (void)dst; return sizeof(void *); }
void spookycpu_set_context(void *src) { (void)src; }
unsigned spookycpu_get_reg(int regnum) { (void)regnum; return 0; }
void spookycpu_set_reg(int regnum, unsigned val) { (void)regnum; (void)val; }
void spookycpu_set_irq_line(int irqline, int state) { (void)irqline; (void)state; }
void spookycpu_set_irq_callback(int (*callback)(int irqline)) { (void)callback; }

const char *spookycpu_info(void *context, int regnum)
{
  (void)context;
  switch (regnum) {
  case CPU_INFO_NAME: return "Spooky";
  case CPU_INFO_FAMILY: return "PC (the game's own process)";
  case CPU_INFO_VERSION: return "1.0";
  case CPU_INFO_FILE: return __FILE__;
  case CPU_INFO_CREDITS: return "The game runs as a process of its own";
  }
  return "";
}

unsigned spookycpu_dasm(char *buffer, unsigned pc) { (void)pc; strcpy(buffer, "???"); return 4; }

static MEMORY_READ32_START(spooky_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(spooky_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

/*-------------------------------------------------
/  switch numbers <-> PinMAME's matrix (12 columns of 8): as they are, except that the title's flipper
/  switches trade places with the numbers 88-95, PinMAME's flipper column
/-------------------------------------------------*/
static int spooky_flipSlot(int k)
{
  static const int slot[8] = { 3, 1, 2, 0, 7, 5, 6, 4 }; /* entry 88 + k holds flip[slot[k]] */
  return spooky_game()->flip[slot[k]];
}

static int spooky_swap(int n)
{
  int k;
  for (k = 0; k < 8; k++) {
    const int flip = spooky_flipSlot(k);
    if (flip < 0) continue;
    if (n == flip) return 88 + k;
    if (n == 88 + k) return flip;
  }
  return n;
}

static int spooky_sw2m(int no) { return no >= 0 && no < SPOOKY_SWITCHES ? spooky_swap(no) : 127; }
static int spooky_m2sw(int col, int row) { const int m = col * 8 + row; return m < SPOOKY_SWITCHES ? spooky_swap(m) : -1; }

/* lamp n <-> matrix entry n - 1; the core passes and expects matrix columns counted from 1 */
static int spooky_lamp2m(int no) { return no + 7; }
static int spooky_m2lamp(int col, int row) { return (col - 1) * 8 + row + 1; }

/* the core tells of a switch that changed, on the thread that set it */
static void spooky_swChanged(int m)
{
  if (locals.running && m >= 0 && m < SPOOKY_SWITCHES) {
    const int no = spooky_swap(m);
    spooky_game_switch(no, core_getSw(no) ? 1 : 0);
  }
}

/*-------------------------------------------------
/  the outputs. The core reads every solenoid here (GEN_SPOOKY), as a level of 0-255
/-------------------------------------------------*/
static int spooky_flipper_level(int side)
{
  const int *const c = spooky_game()->flipCoils[side];
  const int a = c[0] >= 0 ? spooky_game_output(c[0]) : 0, b = c[1] >= 0 ? spooky_game_output(c[1]) : 0;
  return a > b ? a : b;
}

static int spooky_getSol(int solNo)
{
  if (!locals.running) return 0;
  if (solNo >= 1 && solNo <= 32) return spooky_game_output(solNo - 1);
  if (solNo >= CORE_FIRSTCUSTSOL && solNo < SPOOKY_SLINGSOL) return spooky_game_output(48 + solNo - CORE_FIRSTCUSTSOL);
  switch (solNo) {
  case SPOOKY_GAMEONSOL: return spooky_game_flippers_on() ? 255 : 0;
  case SPOOKY_SLINGSOL: return spooky_game_slings_on() ? 255 : 0;
  case SPOOKY_FLIPSOL_L: return spooky_flipper_level(0);
  case SPOOKY_FLIPSOL_R: return spooky_flipper_level(1);
  }
  return 0;
}

static void spooky_lamp(int lamp, unsigned level)
{
  coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + lamp].value = level / 255.0f;
  if (level) coreGlobals.lampMatrix[lamp / 8] |= 1 << (lamp % 8);
  else coreGlobals.lampMatrix[lamp / 8] &= ~(1 << (lamp % 8));
}

static INTERRUPT_GEN(spooky_vblank)
{
  if (locals.running) {
    const int leds = (int)spooky_game_leds(), most = spooky_game()->leds;
    int i, c;
    UINT32 sols = 0;
    spooky_game_frame();
    for (i = 0; i < leds && i < most; i++) {
      const unsigned char *const rgb = spooky_game_led(i);
      for (c = 0; c < 3; c++) spooky_lamp(3 * i + c, rgb[c]);
    }
    /* the buttons' lights after the LEDs: start, launch. The board's bits are on when clear */
    for (c = 0; c < 2; c++)
      spooky_lamp(3 * most + c, spooky_game_cabinet_lights() & (1 << (c ^ spooky_game()->startLight)) ? 0 : 255);
    for (i = 0; i < SPOOKY_SERVOS; i++) locals.mech[i] = spooky_game_servo(spooky_game()->firstServo + i);
    locals.mech[SPOOKY_STEPPERMECH] = (int)(spooky_game_stepper() + 0.5f);
    locals.mech[SPOOKY_SIGNMECH] = spooky_game_sign();
    /* what reads the core's own state and not the solenoids through it (its status display) */
    for (i = 1; i <= SPOOKY_SLINGSOL; i++) {
      const int level = spooky_getSol(i);
      coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + i - 1].value = level / 255.0f;
      if (level && i <= 32) sols |= CORE_SOLBIT(i);
    }
    coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
    if (!spooky_failed && !spooky_game_running(spooky_error, sizeof(spooky_error)))
      spooky_fail();
  }
  core_updateSw(0); /* the flippers are the board's own */
}

/* asked by the host from its own thread */
static int spooky_getMech(int mechNo) { return mechNo >= 0 && mechNo < SPOOKY_MECHS ? locals.mech[mechNo] : 0; }

/*-------------------------------------------------
/  the screen: the game's LCD, 32-bit. Black until the first picture; one not new leaves it as it is, and the core is told so
/-------------------------------------------------*/
static PINMAME_VIDEO_UPDATE(spooky_video)
{
  int newer = 0;
  (void)cliprect;
  if (locals.running && bitmap->depth == 32 && bitmap->width >= layout->left + SPOOKY_WIDTH && bitmap->height >= layout->top + SPOOKY_HEIGHT) {
    const int pitch = (int)(((UINT8 *)bitmap->line[1] - (UINT8 *)bitmap->line[0]) / 4);
    newer = spooky_game_picture((unsigned *)bitmap->line[layout->top] + layout->left, pitch, SPOOKY_WIDTH, SPOOKY_HEIGHT);
  }
  if (locals.drawn && !newer) core_video_unchanged(); /* hosts skip it; the first call after a start always counts */
  locals.drawn = 1;
}

/* the machine's LCD stands where a DMD would: CORE_VIDEO_DMD has a host show it there */
static core_tLCDLayout spooky_lcd[] = {
  {0, 0, SPOOKY_HEIGHT, SPOOKY_WIDTH, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)spooky_video, NULL}, {0}
};

/*-------------------------------------------------
/  the sound. The game's mixer keeps a lead of about 46 ms in the block, more than the stream takes at once;
/  should it run dry all the same, the last sample is held (zeros would click) until the lead is there again
/-------------------------------------------------*/
static void spooky_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  int done = 0;
  (void)num;
  while (locals.running && done < length) {
    const int want = length - done > 1024 ? 1024 : length - done;
    const int got = (int)spooky_game_audio(tmp, (unsigned)want);
    int i;
    for (i = 0; i < got; i++) {
      buffer[0][done + i] = locals.last[0] = tmp[2 * i];
      buffer[1][done + i] = locals.last[1] = tmp[2 * i + 1];
    }
    done += got;
    if (got < want) break;
  }
  for (; done < length; done++) {
    buffer[0][done] = locals.last[0];
    buffer[1][done] = locals.last[1];
  }
}

static int spooky_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Spooky Left", "Spooky Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  spooky_stream = stream_init_multi(2, names, vol, SPOOKY_AUDIO_RATE, 0, spooky_snd_update);
  return spooky_stream < 0;
}

static void spooky_sh_stop(void) { spooky_stream = -1; }

static struct CustomSound_interface spooky_sndInt = { spooky_sh_start, spooky_sh_stop, 0 };

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/
/* the set's folder, and unless it is whole what to make it from: the maker's download (<version>.ed, ...) or a zip of
   the set. Folder and zip may have the set's name in VPMU, as a table made for it comes with; one made here has ours */
static int spooky_find_set(char *folder, char *package, size_t size)
{
  const char *const names[2] = { Machine->gamedrv->name, spooky_game()->alias };
  const char *const name = names[0];
  const int n = osd_get_path_count(FILETYPE_ROM), ways = names[1] ? 2 : 1;
  char file[128];
  int i, k;
  package[0] = 0;
  for (k = 0; k < ways; k++)
    for (i = 0; i < n; i++)
      if (osd_get_path_info(FILETYPE_ROM, i, names[k]) == PATH_IS_DIRECTORY && osd_get_full_path(FILETYPE_ROM, i, names[k], folder, size) && spooky_game_set_whole(folder))
        return 1;
  for (i = 0; i < n; i++)
    for (k = 0; k <= ways; k++) {
      snprintf(file, sizeof(file), "%s%s", k ? names[k - 1] : spooky_game()->version, k ? ".zip" : spooky_game()->ending);
      if (osd_get_path_info(FILETYPE_ROM, i, file) == PATH_IS_FILE && osd_get_full_path(FILETYPE_ROM, i, file, package, size) && osd_get_full_path(FILETYPE_ROM, i, name, folder, size))
        return 1;
    }
  for (k = 0; k < ways; k++) /* game/ put there by hand: only what is read out of it is not there yet */
    for (i = 0; i < n; i++)
      if (osd_get_path_info(FILETYPE_ROM, i, names[k]) == PATH_IS_DIRECTORY && osd_get_full_path(FILETYPE_ROM, i, names[k], folder, size))
        return 1;
  return 0;
}

static MACHINE_INIT(spooky)
{
  static char set[1024], package[1024], state[1024];
  spooky_start_info info;
  const char *p;
  int i;

  memset(&locals, 0, sizeof(locals));
  for (i = 0; i < SPOOKY_MECHS; i++) locals.mech[i] = -1;
  coreGlobals.nLamps = 8 * (CORE_STDLAMPCOLS + core_gameData->hw.lampCol);
  coreGlobals.nSolenoids = SPOOKY_SLINGSOL;
  coreGlobals.nGI = 0;
  /* the board reports levels: nothing to integrate */
  core_set_pwm_output_driver_value(CORE_MODOUT_LAMP0, coreGlobals.nLamps);
  core_set_pwm_output_driver_value(CORE_MODOUT_SOL0, coreGlobals.nSolenoids);

  spooky_failed = 0;
  spooky_error[0] = 0;
  if (!spooky_find_set(set, package, sizeof(set)))
    snprintf(spooky_error, sizeof(spooky_error), "neither %s%s nor %s.zip nor the folder %s is on the ROM path", spooky_game()->version, spooky_game()->ending, Machine->gamedrv->name, Machine->gamedrv->name);
  else if (!osd_get_full_path(FILETYPE_NVRAM, 0, Machine->gamedrv->name, state, sizeof(state)))
    snprintf(spooky_error, sizeof(spooky_error), "no NVRAM folder");
  else {
    info.set = set;
    info.package = package;
    info.version = spooky_game()->version;
    info.state = state;
    info.rest = spooky_game()->rest;
    info.gain = spooky_game()->gain;
    info.timeout_ms = 60000;
    /* The game loads here, before the machine reports it runs: a host waiting for that starts its table on a
       game that is ready, behind its loading screen (spooky_game_loading says how far it is) */
    spooky_game_start(&info, spooky_error, sizeof(spooky_error));
  }
  if (spooky_error[0]) {
    spooky_fail();
    return;
  }
  /* The matrix holds what the board was given for the start, so a table's first "not active" is a change. What
     the table set before the machine ran is not kept: a host drops it (PinmameSetSwitch) */
  for (p = info.rest; *p; p++)
    if (p == info.rest || p[-1] == ',') core_setSw(atoi(p), 1);
  core_swChangedHook = spooky_swChanged;
  locals.running = 1;
}

static MACHINE_STOP(spooky)
{
  core_swChangedHook = NULL;
  locals.running = 0;
  spooky_game_stop();
}

MACHINE_DRIVER_START(spooky)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(spooky, NULL, spooky)
  MDRV_CPU_ADD_TAG("mcpu", SPOOKY, SPOOKY_CPU_HZ)
  MDRV_CPU_MEMORY(spooky_readmem, spooky_writemem)
  MDRV_CPU_VBLANK_INT(spooky_vblank, 1)
  MDRV_SWITCH_CONV(spooky_sw2m, spooky_m2sw)
  MDRV_LAMP_CONV(spooky_lamp2m, spooky_m2lamp)
  MDRV_SOUND_ADD(CUSTOM, spooky_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
  MDRV_SCREEN_SIZE(SPOOKY_WIDTH, SPOOKY_HEIGHT)
  MDRV_VISIBLE_AREA(0, SPOOKY_WIDTH - 1, 0, SPOOKY_HEIGHT - 1)
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN)
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the games
/-------------------------------------------------*/
/* lamps: the LEDs' three channels each, then the two buttons' lights, in whole columns past the standard ones */
#define SPOOKY_LAMPCOLS(leds) ((3 * (leds) + 2 + 7) / 8 - CORE_STDLAMPCOLS)

/*-------------------------------------------------------------------
/ Evil Dead (Spooky Pinball, 2025)
/ 129 RGB LEDs on two chains (53 + 76); 34 coils (0-23 and ten of 49-63), the flashers on outputs 24-29 and
/ 31 (30: the topper's motor); seven servos on 32-38 (32 the tape deck's, continuous); the hand on the stepper.
/ Flipper buttons: left 86 (EOS 52), right 80 (EOS 21), the lower playfield's flipper on 83 (EOS 17), the
/ sling flipper on 95 or 82 (EOS 20). At rest the trough's six balls are on 66 and 13-9, the lower
/ playfield's on 68, and the Groovy drop targets (45-50) stand. Start 87, launch 85, coin 90, tilt 84
/-------------------------------------------------------------------*/
INPUT_PORTS_START(evildead)
  CORE_PORTS
  PORT_START /* 2: CORE_COREINPORT, unused: the table owns the cabinet's buttons */
    COREPORT_BIT(0x0001, "Unused", KEYCODE_NONE)
INPUT_PORTS_END

static spooky_tGameData evildeadGameData = {
  { GEN_SPOOKY, spooky_lcd,
    { FLIP_SW(FLIP_L | FLIP_UL | FLIP_UR) | ((FLIP_L) << 24), 0, SPOOKY_LAMPCOLS(129), SPOOKY_NCUSTSOLS, 0, 0, 0, 0, spooky_getSol, NULL, spooky_getMech } },
  { 86, 80, 52, 21, 83, 82, 17, 20 }, { { 1, 2 }, { 9, 12 } }, 32, 0,
  "66,13,12,11,10,9,68,45,46,47,48,49,50", 129, "2026.10.30", ".ed", "", NULL };
static void init_evildead(void) { core_gameData = &evildeadGameData.core; }

ROM_START(evildead_261030)
  ROM_REGION(0x100, REGION_USER1, 0) /* no ROM file; the ROM loader wants a region */
ROM_END
CORE_GAMEDEF(evildead, 261030, "Evil Dead (2026.10.30)", 2025, "Spooky Pinball", spooky, 0)

/*-------------------------------------------------------------------
/ Beetlejuice (Spooky Pinball, 2025)
/ 118 RGB LEDs; 25 coils (0-5, 7, 48-63) and the pick-up magnet on output 27, the flashers on 24-26 and 28-31;
/ seven servos on 32-38 (right ramp, Beetlejuice, outlane bridge, sandworm bank, sandworm up and across, couch);
/ the now-serving sign. Flipper buttons: left 86 (EOS 21), right 80 (EOS 13), upper left 83, upper right 82, the
/ upper flipper's EOS 35. At rest six balls are in the trough (7-3 and 1) and the right drop target is down (10).
/ Start 87, launch 85, action 81, coin 90, tilt 84. VPMU has no such title: the set's name and the mech numbers
/ are those a table made for VPMU's numbering uses
/-------------------------------------------------------------------*/
INPUT_PORTS_START(beetlej)
  CORE_PORTS
  PORT_START /* 2: CORE_COREINPORT, unused: the table owns the cabinet's buttons */
    COREPORT_BIT(0x0001, "Unused", KEYCODE_NONE)
INPUT_PORTS_END

static spooky_tGameData beetlejGameData = {
  { GEN_SPOOKY, spooky_lcd,
    { FLIP_SW(FLIP_L | FLIP_UL | FLIP_UR) | ((FLIP_L) << 24), 0, SPOOKY_LAMPCOLS(118), SPOOKY_NCUSTSOLS, 0, 0, 0, 0, spooky_getSol, NULL, spooky_getMech } },
  { 86, 80, 21, 13, 83, 82, -1, 35 }, { { 1, 2 }, { 55, 53 } }, 32, 0,
  "7,6,5,4,3,1,10", 118, "v2026.11.19.11", ".beetlejuice", "5.6", "beetlejuice_261119" };
static void init_beetlej(void) { core_gameData = &beetlejGameData.core; }

ROM_START(beetlej_261119)
  ROM_REGION(0x100, REGION_USER1, 0)
ROM_END
CORE_GAMEDEF(beetlej, 261119, "Beetlejuice (2026.11.19.11)", 2025, "Spooky Pinball", spooky, 0)

#endif /* HAS_SPOOKY */
