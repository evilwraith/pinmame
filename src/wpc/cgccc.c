// license:BSD-3-Clause

/************************************************************************************************
  Chicago Gaming Company: Cactus Canyon (2021 remake of the 1998 Bally game)

  The game is CGC's own engine, Z5 (`pin`, "Z5 Engine", 1.15 "1.1.5 SALOON"): a dynamically linked
  ARMv7 Linux program (Debian 7.5, glibc 2.13, SDL 1.2) on a BeagleBone Black with CGC's cape. It
  drives the cape itself through /dev/mem: the controller board's PIC (the playfield's 64 switches,
  lamps, coils, flashers, flippers) and the 8 KB FRAM on McSPI0, the cabinet's 16 switches on a GPIO
  bus, and the Saloon kit's USB board (the door mechanism and the spinner of the update kit and of
  Lyman Sheats' Complete Upgrade, modelled with the cape). The engine plays the DCS sound board's part
  itself (its samples in the set's usb.so) through
  SDL to /dev/dsp, and draws the colour DMD on its DRM display. It runs in src/cgc (dynarmic under
  Linux emulated at the system-call level) with its own libraries from the set and the cape modelled
  in src/cgc/cgc_cc.cpp.

  PinMAME numbers are the Williams game's (cc_13), which the engine itself maps to its own
  (z5_io_map_sw_wms_to_cgc; cc_swNo below is that map as the program builds it):
    switches 1-8            the coin door: coins 1-3, Escape, Down, Up, Enter (4 has no input)
    switches 11-88          the matrix: 13 Start, 14 Tilt, 21 Slam Tilt, 22 Coin Door Closed (closed
                            while shut), the playfield's as on the Williams game. The optos read as a
                            ball would close a switch, as PinMAME's Williams game has them (closed
                            while something blocks the beam): the trough jam 31, the trough 32-35,
                            36, 37, 41, 42, 71, 77, 78
    switches 11, 12, 23     the Saloon kit's board: 11 and 12 the door open and closed (the modelled
                            door's own), 23 the spinner (the table's; the program scores it as it
                            closes and as it opens, and only once the playfield is valid)
    switches 111-118        the flipper switches F1-F8 (112, 114, 116, 118 the buttons)
    solenoids 1-16          coils 1-16 (1 Autoplunger, 2-5 the drop targets, 6 Mine Popper, 7
                            Knocker, 8 Saloon Popper, 9 Ball Release, 10-13 and 16 slings and jets,
                            14-15 the gunfight posts)
    solenoids 17-28         17 the Mine motor (one of the PIC's PWM outputs), 18-28 flashers (21 and
                            22 the loop gates, on flasher drivers)
    solenoids 33, 36        the Bart toy (a flipper driver) and its hat (a coil)
    solenoids 37, 38        the train, reverse and forward (PWM outputs)
    solenoids 45-48         the lower flippers: right power, right hold, left power, left hold
    solenoids 51-62         the program's outputs the Williams game has no number for: 51 the Bart
                            topper (a flipper driver), 52 the beer mug (a PWM output), 53-57 its coils
                            18, 19, 20, 22, 23, 58-62 its flashers 3, 12-15, 63 the Saloon door (on
                            while the board opens it or it stands open)
    lamps 11-88             the lamps, as the Williams game numbers them (88 the Start button's, on
                            the cabinet bus); each one's on-time over the last 32 ms, so dimmed and
                            fading lamps reach a table that takes levels (UseVPMModSol)
    lamps 91-...            the remake's outputs the Williams game has no lamp for, by index i
                            (PinMAME lamp col * 10 + row + 1 for index 8 (col - 1) + row, as WPC's):
                            i 64-79 the cabinet bus's lamps 0-15 (lamps 91-98, 101-108), i 80-191
                            the RGB channels 0-111 (the GI zones' and the toys' and topper's
                            colours, each 0-255: lamps 111-...), i 192-194 the J8 RGB LED, i 195-197
                            the controller board's J118 RGB LED, i 198-207 the Saloon board's lamps
                            (lamps 257, 258, 261-268, 0-16 each): BART 1-5, none, SALOON GI, FLASH,
                            LOCK 1, LOCK 2
    mechs 0-9               the Bart topper's moves: the last argument of its commands 0x61-0x6a
    mech 10                 the flippers' strength (0-255)
    mech 11                 the Saloon door's position, 0 closed - 255 open (it takes 350 ms either
                            way: the board's timing is not known)
    GI strings 0-2          the remake's GI is three RGB LED zones, GI1-GI3 (the PIC's RGB channels
                            0-8): each string is its zone's brightest colour, 0-8 (and 0-1 for a
                            table that takes levels). The colour itself (warm white, R 255 G 112 B 56,
                            once attract runs) is not passed on
  The display: the colour DMD as the remake's LCD shows it, in direct colour (CORE_VIDEO): the
  program draws the 128x32 dots 10 pixels apart, 1280x320 at row 150 of its 1280x768 DRM picture
  (z5_video_init), and the service menu in the same band.

  The cabinet keys are WPC's: coins 1-4 (5, 6, 3, 4), Escape 7, Down 8, Up 9, Enter 0, the coin door
  End, Tilt Insert, Slam Tilt Home.
************************************************************************************************/

#include "driver.h"
#include "core.h"
#include "cpuintrf.h"
#include "usrintrf.h"
#include "cgc.h"
#include "../cgc/cgc_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_CGC

#define CC_AUDIO_RATE 48000
#define CC_LCD_W 1280 /* the program's DRM picture */
#define CC_LCD_H 768
#define CC_W 1280     /* the DMD in it, from row CC_TOP */
#define CC_H 320
#define CC_TOP 150

static struct {
  int running, warned;
  UINT8 sw[CC_SWITCHES];    /* each switch as last handed to the machine */
  UINT8 sol[CORE_MAXSOL + 1]; /* solenoid n's level, 0-255 (cc_sync_outputs) */
  UINT8 out[CORE_MAXSOL + 1]; /* ... once all are known. Not VPMU's: in this fork a host's thread reads them at any moment (GEN_CGC in core.c) */
  UINT8 dropUp[4];          /* the drop targets, as the remake last moved them: 1 raised, 0 knocked down */
  unsigned audioRate;
  unsigned shown;           /* the pictures the program has shown, as of the last one fetched */
  UINT32 drawn;             /* the picture drawn last (core_video_key) */
} locals;

static UINT8 cc_fram[CC_FRAM_SIZE];
static int cc_framValid;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
static void cc_log(const char *line) { libpinmame_log_info("Cactus Canyon: %s", line); }
#else
static void cc_log(const char *line) { logerror("Cactus Canyon: %s\n", line); }
#endif

/*-------------------------------------------------
/  switches: PinMAME's are the Williams game's numbers (as WPC's: 1-8 the coin door, 11-88 the matrix,
/  111-118 the flipper switches); the program's own switch n is WPC switch cc_swNo[n] (0: none)
/-------------------------------------------------*/
static const UINT8 cc_swNo[CC_SWITCHES] = {
   13,   0,  14,  22, 114, 112, 118, 116,   1,   2,   3,  21,   5,   6,   7,   8, /*  0-15: the cabinet */
    0,   0,   0,   0,   0,   0,   0,   0,  84,   0,  17,  18, 111,  52,  27,   0, /* 16-31: the matrix */
   31,  32,  33,  34,  35,   0,  37,   0,  67,   0,  28,  44,   0,   0,   0,   0, /* 32-47 */
   47,  46,  53,  54,  55,  36,  57,  58,  61,  62,  63,  64,  77,  78,  41,  42, /* 48-63 */
    0,  72,  88,   0,  75,   0,  73,  82, 113,  16,  26,  51,   0,  86,  87,  71, /* 64-79 */
   48,  83,  85,  56,  66,  65,  68,  15,  11,  12,  23,   0                      /* 80-91: the PIC's UART */
};

/* The optos the board reads closed while their beam is clear, which PinMAME has closed while a ball
   blocks it (the Williams game's inverted switches, 31-37, 41, 42, 71, 77 and 78, but for those the
   engine inverts itself, its switch flag 0x10: 41, 42, 77, 78) */
static const UINT8 cc_inverted[CC_SWITCHES] = {
  0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0, /*  0-31 */
  1,1,1,1,1,0,1,0, 0,0,0,0,0,0,0,0,  0,0,0,0,0,1,0,0, 0,0,0,0,0,0,0,0, /* 32-63: 31-35, 37, 36 */
  0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,1,  0,0,0,0,0,0,0,0, 0,0,0,0          /* 64-91: 71 */
};

static int cc_sw2m(int no) { return (no / 10) * 8 + (no % 10 - 1); } /* as WPC's */
static int cc_m2sw(int col, int row) { return col * 10 + row + 1; }

#define CC_COMPORTS \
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

static SWITCH_UPDATE(cgccc)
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

static void cc_sync_switches(void)
{
  int n;
  for (n = 0; n < CC_SWITCHES; n++) {
    UINT8 closed;
    if (!cc_swNo[n]) continue;
    closed = core_getSw(cc_swNo[n]) ? 1 : 0;
    /* each cabinet flipper button closes two switches: the upper flipper buttons' (116, 118) close with
       the lower ones' (112, 114). A table without upper flippers never sets them (WPC.VBS), and the
       game's test report then asks to check F6 and F8 */
    if ((cc_swNo[n] == 116 && core_getSw(112)) || (cc_swNo[n] == 118 && core_getSw(114))) closed = 1;
    if (closed == locals.sw[n]) continue;
    locals.sw[n] = closed;
    cc_pinmame_set_switch(n, closed ^ cc_inverted[n]);
  }
}

/*-------------------------------------------------
/  the outputs: the program's coils, flashers, flipper drivers and PWM outputs as the Williams game's
/  solenoids, its lamps as its lamps - the program's own maps (z5_sol_, z5_flash_, z5_flip_ and
/  z5_lp_cgc_to_wms_map, as 1.15 builds them), the WMS numbers turned into PinMAME's (WMS 29-32, the
/  lower flippers' power and hold, are PinMAME's 45-48). 0: none
/-------------------------------------------------*/
static const UINT8 cc_solNo[24] = {   /* coils 0-23: 16 and 17 the right and left flipper holds, 21 Bart's hat */
   1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15, 16, 46, 48, 53, 54, 55, 36, 56, 57
};
static const UINT8 cc_flashNo[16] = { /* flashers 0-15 */
  23, 18, 20, 58, 21, 22, 24, 19, 25, 26, 27, 28, 59, 60, 61, 62
};
static const UINT8 cc_flipNo[4] = { 47, 45, 51, 33 }; /* left flipper, right flipper, Bart topper, Bart toy */
static const UINT8 cc_pwmNo[4] = { 38, 37, 52, 17 };  /* the program's PWM entries 0-3: train forward, train reverse, beer mug, mine */
static const UINT8 cc_lampNo[80] = {  /* the program's lamps 0-79 (0-15 on the cabinet bus): WPC 11-88 */
   0, 88,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
  11, 12, 13, 14, 15, 16, 17, 24, 18, 22, 23, 21, 25, 26, 27, 28,
  31, 32,  0, 34, 35, 36, 37, 38, 41, 42, 43, 44, 45, 46, 64, 65,
  51, 62, 63, 54, 55, 56, 57, 58, 53, 52,  0,  0,  0, 66, 67, 68,
  73, 72, 75, 74, 76, 33, 77, 78, 81, 71, 61, 84, 83, 82, 47, 48
};
#define CC_FIRSTCUSTSOL CORE_FIRSTCUSTSOL /* 51 */
#define CC_NCUSTSOLS    13                /* 51-63 */
#define CC_SOL_SALOON   63                /* the Saloon door */
#define CC_LAMP_CAB     64                /* lamp indices of the outputs with no Williams lamp */
#define CC_LAMP_RGB     80
#define CC_LAMP_J8      (CC_LAMP_RGB + CC_RGB_CHANNELS)
#define CC_LAMP_J118    (CC_LAMP_J8 + 3)
#define CC_LAMP_SALOON  (CC_LAMP_J118 + 3)
#define CC_LAMPS        (CC_LAMP_SALOON + 10) /* 208 */
#define CC_LAMPCOLS     ((CC_LAMPS + 7) / 8 - CORE_CUSTLAMPCOL)

static int cc_ones(UINT32 v) { int n = 0; while (v) { v &= v - 1; n++; } return n; }

/* A flasher's level, 0-255: its on-time over the last 8 packets */
static void cc_set_sol(int no, UINT32 history)
{
  if (no >= 1 && no <= CORE_MAXSOL) {
    const int level = cc_ones(history & 0xff) * 255 / 8;
    if (level > locals.sol[no]) locals.sol[no] = (UINT8)level; /* two outputs on one number: the stronger */
  }
}

/* A coil, on (255) or off: on while it had an on-time in the last `window` packets. The program holds
   coils with sparse patterns - the Williams game's duty cycles (DUTY_CYCLE_IRQ: the gunfight posts at
   one tick in four after their first 64) gated by the coil's own PWM (z5_pwm) - which leave as little
   as one packet in eight on. As an on-time a held post would read below half, which a table's
   SolCallback takes for off (core.vbs), so a coil is reported as PinMAME reports a Williams coil the
   game holds with a duty cycle: on. 32 packets bridge every hold pattern; the flippers take 8, so
   they drop at once */
#define CC_HOLD_WINDOW 32
#define CC_FLIP_WINDOW 8
static void cc_set_coil(int no, UINT32 history, int window)
{
  const UINT32 mask = window >= 32 ? 0xffffffffu : (1u << window) - 1;
  if (no >= 1 && no <= CORE_MAXSOL && (history & mask)) locals.sol[no] = 255;
}

/* The packets since an output was last on (0: in the newest), 32 when not in its history */
static int cc_since(UINT32 history)
{
  int n = 0;
  if (!history) return 32;
  while (!(history & 1)) { history >>= 1; n++; }
  return n;
}

/* The drop targets: the Williams game holds each one up on its coil (2-5) and lets it drop; the
   remake's targets latch. Its port of the game raises one with a pulse on that coil that ramps up and
   then stops (DUTY_CYCLE_IRQ's patterns for duty-cycle entries 4-7 end in 0), and knocks it down with
   a 50-tick pulse on flashers 12-15 (duty_cycle_off: z5_flash_wms_isr). A Cactus Canyon table moves
   its targets as the Williams coils do, so coils 2-5 read on from a target's raise to its knock-down */
static void cc_sync_drops(const UINT32 *h)
{
  int n;
  for (n = 0; n < 4; n++) {
    const int up = cc_since(h[CC_OUT_SOL + 1 + n]), down = cc_since(h[CC_OUT_FLASH + 12 + n]);
    if (up < 32 || down < 32) locals.dropUp[n] = up < down; /* the newer of the two */
    locals.sol[2 + n] = locals.dropUp[n] ? 255 : 0;
  }
}

static void cc_sync_outputs(void)
{
  UINT32 h[CC_OUTPUTS], sols = 0, flips = 0;
  int n;
  cc_pinmame_output_history(h);
  memset(locals.sol, 0, sizeof(locals.sol));
  for (n = 0; n < 24; n++) /* coils 16 and 17 are the flippers' holds */
    cc_set_coil(cc_solNo[n], h[CC_OUT_SOL + n], n == 16 || n == 17 ? CC_FLIP_WINDOW : CC_HOLD_WINDOW);
  for (n = 0; n < 16; n++) /* flashers 4 and 5 are the loop gates' coils */
    if (n == 4 || n == 5) cc_set_coil(cc_flashNo[n], h[CC_OUT_FLASH + n], CC_HOLD_WINDOW);
    else cc_set_sol(cc_flashNo[n], h[CC_OUT_FLASH + n]);
  for (n = 0; n < 4; n++) /* the flippers' power, then the Bart topper and toy */
    cc_set_coil(cc_flipNo[n], h[CC_OUT_FLIP + n], n < 2 ? CC_FLIP_WINDOW : CC_HOLD_WINDOW);
  cc_sync_drops(h);
  { /* the motors: on while the PIC drives them, whatever the duty the program set (commands 0x21-0x24,
       the PIC's own PWM). A table runs them as the Williams game's coils, on or off: its SolCallback
       takes a value under half for off (core.vbs), so a motor at a slow duty would never start the
       table's train or mine, and its mech moves at its own speed anyway. The packet carries entry 0
       (train forward) on PWM output 0 and entry 1 (reverse) on output 1 while adjustment 294 is 0,
       the other way round otherwise (z5_pfpwm_stuff); a factory FRAM has 1 */
    const int swapTrain = cc_pinmame_adjustment(294) > 0;
    for (n = 0; n < 4; n++) {
      const int out = swapTrain && n < 2 ? 1 - n : n, no = cc_pwmNo[n];
      const int duty = cc_pinmame_command(0x21 + n);
      if (no && duty != 0 && (h[CC_OUT_PWM + out] & 0xff)) locals.sol[no] = 255;
    }
  }
  { /* the Saloon door: on while the board opens it (status 2) or it stands open (3) */
    UINT8 s[CC_SALOON_STATE];
    cc_pinmame_saloon(s);
    if (s[2] == 2 || s[2] == 3) locals.sol[CC_SOL_SALOON] = 255;
  }
  memcpy(locals.out, locals.sol, sizeof(locals.out));
  for (n = 1; n <= CORE_MAXSOL; n++) {
    coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + n - 1].value = locals.sol[n] / 255.0f;
    if (locals.sol[n] && n <= 32) sols |= CORE_SOLBIT(n);
  }
  coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
  /* the lower flippers, as the core has them: right power, right hold, left power, left hold */
  if (locals.sol[45]) flips |= 0x01;
  if (locals.sol[46]) flips |= 0x02;
  if (locals.sol[47]) flips |= 0x04;
  if (locals.sol[48]) flips |= 0x08;
  coreGlobals.solenoids2 = (coreGlobals.solenoids2 & ~(UINT32)(CORE_LLFLIPSOLBITS | CORE_LRFLIPSOLBITS)) | flips;
}

/* the lamps: each one's on-time over the last 32 packets, as the program dims and fades them */
static void cc_sync_lamps(void)
{
  UINT32 h[CC_OUTPUTS];
  int k;
  cc_pinmame_output_history(h);
  memset((void *)coreGlobals.lampMatrix, 0, sizeof(coreGlobals.lampMatrix));
  for (k = 0; k < 80; k++) {
    const int no = cc_lampNo[k];
    int i, level;
    if (!no) continue;
    i = (no / 10 - 1) * 8 + (no % 10 - 1);
    level = cc_ones(h[CC_OUT_LAMP + k]) * 255 / 32;
    coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + i].value = level / 255.0f;
    if (level) coreGlobals.lampMatrix[i / 8] |= 1 << (i % 8);
  }
  /* the outputs with no Williams lamp: the cabinet bus's lamps, the RGB channels, J8, J118 and the
     Saloon board's lamps */
  {
    UINT8 rgb[CC_RGB_CHANNELS], j118[3], saloon[CC_SALOON_STATE];
    cc_pinmame_rgb(rgb);
    cc_pinmame_j118(j118);
    cc_pinmame_saloon(saloon);
    for (k = 0; k < CC_LAMPS - CC_LAMP_CAB; k++) {
      const int i = CC_LAMP_CAB + k;
      int level;
      if (i < CC_LAMP_RGB) level = cc_ones(h[CC_OUT_LAMP + k]) * 255 / 32;
      else if (i < CC_LAMP_J8) level = rgb[i - CC_LAMP_RGB];
      else if (i < CC_LAMP_J118) level = cc_ones(h[CC_OUT_J8 + i - CC_LAMP_J8] & 0xff) * 255 / 8;
      else if (i < CC_LAMP_SALOON) level = j118[i - CC_LAMP_J118] * 255 / 8;
      else level = saloon[4 + i - CC_LAMP_SALOON] * 255 / 16;
      if (level > 255) level = 255;
      coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + i].value = level / 255.0f;
      if (level) coreGlobals.lampMatrix[i / 8] |= 1 << (i % 8);
    }
  }
}

/* the GI: zone GI1 -> string 0, GI2 -> 1, GI3 -> 2, by the RGB channels of each (red, green, blue) */
#define CC_GI 3
static const UINT8 cc_giChannels[CC_GI][3] = { { 7, 6, 5 }, { 4, 3, 2 }, { 1, 0, 8 } };

static void cc_sync_gi(void)
{
  UINT8 rgb[CC_RGB_CHANNELS];
  int n, c;
  cc_pinmame_rgb(rgb);
  for (n = 0; n < CC_GI; n++) {
    UINT8 level = 0;
    for (c = 0; c < 3; c++) if (rgb[cc_giChannels[n][c]] > level) level = rgb[cc_giChannels[n][c]];
    coreGlobals.gi[n] = (UINT8)((level * 8 + 127) / 255);
    coreGlobals.physicOutputState[CORE_MODOUT_GI0 + n].value = level / 255.0f;
  }
}

static int cc_getSol(int solNo) { return solNo >= 1 && solNo <= CORE_MAXSOL ? locals.out[solNo] : 0; }

/* mechs 0-9: the Bart topper's moves (commands 0x61-0x6a); 10: the flippers' strength (0x2a). -1:
   not sent yet. 11: the Saloon door's position, 0 closed - 255 open */
static int cc_getMech(int mechNo)
{
  if (mechNo >= 0 && mechNo <= 9) return cc_pinmame_command(0x61 + mechNo);
  if (mechNo == 10) return cc_pinmame_command(0x2a);
  if (mechNo == 11) { UINT8 s[CC_SALOON_STATE]; cc_pinmame_saloon(s); return s[1]; }
  return 0;
}

/*-------------------------------------------------
/  the device list (PINMAME_DEVICES, cgc.h): every switch and output above, by PinMAME number, named as
/  pin 1.15's tests name them (cgc_devnames.h; 1.1.7 drives the same devices); the remake's devices the
/  Williams game has no number for are named by this driver. Not listed: switches 4, 115 and 117 (no
/  input), RGB channels the program has no entry for (15, 64-111), mechs 6-10 (topper commands that
/  move nothing, the flippers' strength)
/-------------------------------------------------*/
#include "cgc_devnames.h"

#define CC_SRC(d) ((d) && (d)->src == 'd' ? "; name: VPX's machine definition (the manual)" : "")
#define CC_DRIVER "; name from the driver"
#define CC_IOBLOCK "; name: the program's I/O block (g_z5io)"

static int cc_opto(int no)
{
  return (no >= 31 && no <= 37) || no == 41 || no == 42 || no == 71 || no == 77 || no == 78;
}

static int cc_lampOf(int i) { return (i / 8 + 1) * 10 + i % 8 + 1; } /* lamp index -> PinMAME lamp */

/* a solenoid: named as the game's tests name it, else `name`, which `from` says where from */
static void cc_dev_sol(int no, const char *name, const char *from, const char *what)
{
  const cgc_devname *d = cgc_devname_find(cgc_devnames_ccr, "cfmk", no);
  const int motor = (d && d->kind == 'm') || no == 52;
  if (!d && !name)
    cgc_devices_add(CGC_DEV_COIL, no, NULL, "", "%s; the game's tests list it as unused", what);
  else
    cgc_devices_add(motor ? CGC_DEV_MOTOR : CGC_DEV_COIL, no, NULL, d ? d->name : name, "%s%s%s%s", what,
      d && d->kind == 'f' ? "; flasher" : "", CC_SRC(d), d ? "" : from);
}

static void cc_devices(void)
{
  static const char *const flip[4] = { "LEFT FLIPPER", "RIGHT FLIPPER", "BART TOPPER", "BART TOY" };
  static const char *const pwm[4] = { "TRAIN F (J10.11/12, PIC RC1)", "TRAIN R (J10.11/12, PIC RC2)", "BEER (J9.6, PIC RD4)", "MINE (J23.5/6, PIC RC0)" };
  static const char *const topper[6] = { "BART LEFT ARM", "BART RIGHT ARM", "BART LEFT GUN DRAW", "BART RIGHT GUN DRAW", "BART LEFT GUN FIRE", "BART RIGHT GUN FIRE" };
  static const char *const saloonLamp[10] = { "BART 1", "BART 2", "BART 3", "BART 4", "BART 5", NULL, "SALOON GI", "FLASH", "LOCK 1", "LOCK 2" };
  static const char *const colour[3] = { "RED", "GREEN", "BLUE" };
  const cgc_devname *d;
  char what[160], name[32];
  int n, k;

  /* switches: each of the program's inputs, by its WPC number */
  for (n = 0; n < CC_SWITCHES; n++) {
    const int no = cc_swNo[n];
    if (!no) continue;
    if (no == 11 || no == 12 || no == 23) {
      cgc_devices_add(CGC_DEV_SWITCH, no, NULL, no == 11 ? "SALOON DOOR OPEN" : no == 12 ? "SALOON DOOR CLOSED" : "SALOON SPINNER",
        "program switch %d; the Saloon kit's USB board (an option on the machine; modelled here); name from the driver (the program's switch test has it as unused)", n);
      continue;
    }
    d = cgc_devname_find(cgc_devnames_ccr, "s", no);
    cgc_devices_add(CGC_DEV_SWITCH, no, NULL, d ? d->name : "", "program switch %d%s%s%s%s", n,
      n < 16 ? " (the cabinet bus)" : n >= 80 ? " (the PIC's UART)" : "",
      cc_opto(no) ? "; opto: closed while something blocks it" : "",
      no == 22 ? "; closed at rest (the door shut)" : no == 116 ? "; closes with 112 (the driver)" : no == 118 ? "; closes with 114 (the driver)" : "",
      d ? "" : "; the program's switch test has no name for it");
  }

  /* solenoids, as cc_sync_outputs drives them */
  for (n = 0; n < 24; n++) {
    const int no = cc_solNo[n];
    if (!no) continue;
    if (no >= CC_FIRSTCUSTSOL) {
      snprintf(name, sizeof(name), "COIL %d", n);
      snprintf(what, sizeof(what), "program coil %d, which the program names none and the Williams game has no number for", n);
      cc_dev_sol(no, name, CC_DRIVER, what);
    } else {
      snprintf(what, sizeof(what), "program coil %d%s", n, no >= 2 && no <= 5 ? "; on while the target is up (the driver)" : "");
      cc_dev_sol(no, NULL, NULL, what);
    }
  }
  for (n = 0; n < 16; n++) {
    const int no = cc_flashNo[n];
    if (n >= 12) {
      snprintf(name, sizeof(name), "DROP TARGET %d DOWN", n - 11);
      snprintf(what, sizeof(what), "program flasher %d: knocks drop target %d (coil %d) down (z5_flash_wms_isr)", n, n - 11, n - 10);
      cc_dev_sol(no, name, CC_DRIVER, what);
    } else if (no >= CC_FIRSTCUSTSOL) {
      snprintf(name, sizeof(name), "FLASHER %d", n);
      snprintf(what, sizeof(what), "program flasher %d, which the program names none and the Williams game has no number for", n);
      cc_dev_sol(no, name, CC_DRIVER, what);
    } else {
      snprintf(what, sizeof(what), "program flasher %d", n);
      cc_dev_sol(no, NULL, NULL, what);
    }
  }
  for (n = 0; n < 4; n++) {
    snprintf(what, sizeof(what), "program flipper driver %d, %s%s", n, flip[n], n == 2 ? "; what it drives on the topper is not known" : "");
    cc_dev_sol(cc_flipNo[n], n == 2 ? flip[n] : NULL, CC_IOBLOCK, what);
  }
  for (n = 0; n < 4; n++) {
    snprintf(what, sizeof(what), "PWM output %s; on while the PIC drives it, at any duty", pwm[n]);
    cc_dev_sol(cc_pwmNo[n], n == 2 ? "BEER" : NULL, CC_IOBLOCK, what);
  }
  cgc_devices_add(CGC_DEV_MOTOR, CC_SOL_SALOON, NULL, "SALOON DOOR MOTOR",
    "the Saloon kit's door: on while the board opens it or it stands open; position mech 11; name from the driver");

  /* the Bart topper (on the PIC's UART; an option on the machine): its servos' last positions */
  for (n = 0; n < 6; n++)
    cgc_devices_add(CGC_DEV_SERVO, CGC_DEV_MECH | n, NULL, topper[n],
      "the topper's command 0x%02x, its last argument (%s); -1 until sent; name from the driver", 0x61 + n,
      n < 2 ? "0 home" : n < 4 ? "0x0a-0x5a" : "0x1e-0x50");
  cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 11, NULL, "SALOON DOOR",
    "the Saloon kit's door position, 0 closed - 255 open, 350 ms either way; motor %d; name from the driver", CC_SOL_SALOON);

  /* lamps: the program's lamps with a Williams number, then the outputs with none */
  for (k = 0; k < 80; k++) {
    const int no = cc_lampNo[k];
    if (!no) continue;
    d = cgc_devname_find(cgc_devnames_ccr, "l", no);
    cgc_devices_add(CGC_DEV_LAMP, no, NULL, d ? d->name : "", "program lamp %d%s; level: its on-time%s", k,
      k < 16 ? " (the cabinet bus)" : "", d ? "" : "; the program's lamp test has no name for it");
  }
  for (k = 0; k < 16; k++) {
    d = k == 1 ? cgc_devname_find(cgc_devnames_ccr, "l", 88) : NULL;
    snprintf(name, sizeof(name), "CABINET LAMP %d", k);
    cgc_devices_add(CGC_DEV_LAMP, cc_lampOf(CC_LAMP_CAB + k), NULL, d ? d->name : name, "program lamp %d (the cabinet bus)%s", k,
      d ? ", also lamp 88" : ", which has no Williams number; name from the driver");
  }
  for (n = 0; n < CC_RGB_CHANNELS; n++) {
    d = cgc_devname_find(cgc_devnames_ccr, "r", n);
    if (!d) continue;
    snprintf(name, sizeof(name), "%d", n);
    cgc_devices_add(CGC_DEV_LAMP, cc_lampOf(CC_LAMP_RGB + n), name, d->name, "RGB channel %d%s%s, level 0-255%s", n,
      d->where ? ", connector " : "", d->where ? d->where : "", n <= 8 ? "; a GI zone's colour" : "");
  }
  for (n = 0; n < 3; n++) {
    snprintf(name, sizeof(name), "J8 %s", colour[n]);
    cgc_devices_add(CGC_DEV_LAMP, cc_lampOf(CC_LAMP_J8 + n), NULL, name, "the AUX J8 RGB LED (GPIO %d), dimmed by the program itself; name from the driver", n == 0 ? 65 : n == 1 ? 30 : 31);
  }
  for (n = 0; n < 3; n++) {
    snprintf(name, sizeof(name), "J118 %s", colour[n]);
    cgc_devices_add(CGC_DEV_LAMP, cc_lampOf(CC_LAMP_J118 + n), NULL, name, "the controller board's J118 RGB LED, level 0-8 (commands 0x40-0x48); name from the driver");
  }
  for (n = 0; n < 10; n++)
    if (saloonLamp[n])
      cgc_devices_add(CGC_DEV_LAMP, cc_lampOf(CC_LAMP_SALOON + n), NULL, saloonLamp[n],
        "the Saloon kit's board, lamp %d, level 0-16 (an option on the machine; modelled here); name from the driver", n);

  /* the GI: the three RGB zones */
  for (n = 0; n < CC_GI; n++) {
    d = cgc_devname_find(cgc_devnames_ccr, "g", n);
    cgc_devices_add(CGC_DEV_GI, n, NULL, d ? d->name : "", "zone GI%d: its brightest of RGB channels %d, %d, %d (red, green, blue), 0-8", n + 1,
      cc_giChannels[n][0], cc_giChannels[n][1], cc_giChannels[n][2]);
  }
  cgc_devices_write(Machine->gamedrv->name, cc_log);
}

/*-------------------------------------------------
/  the I/O: switches in and coils out every millisecond, the lamps once a frame
/-------------------------------------------------*/
#define CC_IO_HZ 1000

static INTERRUPT_GEN(cgccc_io)
{
  if (!locals.running) return;
  cc_sync_switches();
  cc_sync_outputs();
}

/* Not VPMU's: a table for the Williams game asks for a bulb's or an LED's model for its flashers and GI
   (SolMask(1000 + n)). The outputs are levels already, and a model would hold them at 0: taken back */
static void cc_plain_outputs(void)
{
  static const int first[3] = { CORE_MODOUT_SOL0, CORE_MODOUT_GI0, CORE_MODOUT_LAMP0 }, count[3] = { CORE_MAXSOL, CC_GI, CC_LAMPS };
  int k, n;
  for (k = 0; k < 3; k++)
    for (n = first[k]; n < first[k] + count[k]; n++)
      if (coreGlobals.physicOutputState[n].type != CORE_MODOUT_NONE) core_set_pwm_output_type(n, 1, CORE_MODOUT_NONE);
}

static INTERRUPT_GEN(cgccc_vblank)
{
  char reason[128];
  if (locals.running) {
    cc_plain_outputs();
    cc_sync_lamps();
    cc_sync_gi();
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "Cactus Canyon: the game program stopped: %s", reason);
      cc_log(reason);
    }
  }
  core_updateSw(0);
}

/*-------------------------------------------------
/  the display: the DMD band of the program's DRM picture, fetched when it has shown a new one
/-------------------------------------------------*/
static PINMAME_VIDEO_UPDATE(cc_video)
{
  static UINT8 lcd[CC_LCD_W * CC_LCD_H * 4];
  static int have;
  const UINT8 *bgra = lcd + (size_t)CC_TOP * CC_LCD_W * 4;
  unsigned w = CC_LCD_W, h = CC_LCD_H, shown;
  int x, y;
  (void)cliprect;
  shown = cc_pinmame_display(NULL, NULL, NULL);
  if (locals.running && shown && shown != locals.shown && cc_pinmame_display(lcd, &w, &h) && w == CC_LCD_W && h == CC_LCD_H) {
    locals.shown = shown;
    have = 1;
  }
  if (core_video_key(&locals.drawn, have ? locals.shown : 0) && CORE_VIDEO_KEEP_UNCHANGED) return; /* the same picture: hosts skip it */
  if (!have) {
    struct rectangle r;
    r.min_x = layout->left; r.max_x = layout->left + CC_W - 1;
    r.min_y = layout->top; r.max_y = layout->top + CC_H - 1;
    fillbitmap(bitmap, 0, &r);
    return;
  }
  for (y = 0; y < CC_H && layout->top + y < bitmap->height; y++) {
    const UINT8 *src = bgra + (size_t)y * CC_LCD_W * 4;
    if (bitmap->depth == 32) {
      UINT32 *line = (UINT32 *)bitmap->line[layout->top + y] + layout->left;
      const int available = bitmap->width - layout->left;
      if (available > 0) memcpy(line, src, (size_t)(available < CC_W ? available : CC_W) * 4); /* b,g,r,x: the screen's own words */
    } else {
      UINT16 *line = (UINT16 *)bitmap->line[layout->top + y] + layout->left;
      for (x = 0; x < CC_W && layout->left + x < bitmap->width; x++, src += 4)
        line[x] = (UINT16)(((src[2] >> 3) << 10) | ((src[1] >> 3) << 5) | (src[0] >> 3));
    }
  }
  return;
}

/* CORE_VIDEO_DMD is not VPMU's: this fork's word for a picture that stands where the DMD would, so that a host shows it there */
static core_tLCDLayout cc_disp[] = {
  { 0, 0, CC_H, CC_W, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)cc_video, NULL },
  { 0 }
};

/*-------------------------------------------------
/  sound: /dev/dsp's 16-bit stereo through a FIFO that starts playing once 1/30 s is waiting
/-------------------------------------------------*/
static int cc_stream = -1;
#define CC_FIFO 16384 /* stereo frames */
static struct { INT16 s[2 * CC_FIFO]; int head, count, primed; INT16 last[2]; int low, looked; } fifo;

/* Not VPMU's: here the game runs by the wall clock (src/cgc/cgc_native.cpp), so sound piles up while a host
   holds the machine (a table's loading, a pause) and would stay late from then on. Once a second, what
   was never needed in it beyond the starting mark is left out */
static void cc_catch_up(int length, int mark)
{
  if (!fifo.looked || fifo.count < fifo.low) fifo.low = fifo.count;
  fifo.looked += length;
  if (fifo.looked < 30 * mark) return;
  fifo.looked = 0;
  if (fifo.low <= 3 * mark) return;
  fifo.head = (fifo.head + fifo.low - mark) % CC_FIFO;
  fifo.count -= fifo.low - mark;
}

/* The engine's DCS mix is quiet: each channel is its level times the sample, >> 14 and >> 16, with the
   master level from its own log table (vol_log10: volume 31 gives 70, against 255 in the WPC remakes'
   engine), and the mix leaves through Chicago Gaming's fader (audio_fader: each side 256 of 512 at its
   centre, never more). The machine's amplifier makes that up. Measured against cc_13 at volume 31, the
   game's music came out 27 dB under PinMAME's DCS level: x16 leaves it 3 dB under (as the WPC remakes
   at x4), coin sounds 3 dB over, and clips less than cc_13 itself. (The power-on bong bypasses the mix,
   so it comes out louder by the same factor, as it does on the machine.) */
#define CC_OUTPUT_GAIN 16
static INT16 cc_gain(INT16 s)
{
  const int v = s * CC_OUTPUT_GAIN;
  return (INT16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static void cc_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  const unsigned rate = locals.running ? cc_pinmame_audio_rate() : CC_AUDIO_RATE;
  const int mark = (int)(rate ? rate : CC_AUDIO_RATE) / 30;
  int i;
  (void)num;
  if (cc_stream >= 0 && rate && rate != locals.audioRate) {
    stream_set_sample_rate(cc_stream, rate);
    stream_set_sample_rate(cc_stream + 1, rate);
    locals.audioRate = rate;
  }
  while (locals.running && fifo.count < CC_FIFO) {
    const int room = CC_FIFO - fifo.count, want = room > 1024 ? 1024 : room;
    const int n = (int)cc_pinmame_audio(tmp, want);
    for (i = 0; i < n; i++) {
      const int at = (fifo.head + fifo.count + i) % CC_FIFO;
      fifo.s[2 * at] = cc_gain(tmp[2 * i]);
      fifo.s[2 * at + 1] = cc_gain(tmp[2 * i + 1]);
    }
    fifo.count += n;
    if (n < want) break;
  }
  cc_catch_up(length, mark);
  if (!fifo.primed && fifo.count >= length + mark) fifo.primed = 1;
  for (i = 0; i < length; i++) {
    if (fifo.primed && fifo.count) {
      fifo.last[0] = fifo.s[2 * fifo.head];
      fifo.last[1] = fifo.s[2 * fifo.head + 1];
      fifo.head = (fifo.head + 1) % CC_FIFO;
      fifo.count--;
    } else if (fifo.primed)
      fifo.primed = 0;
    buffer[0][i] = fifo.last[0];
    buffer[1][i] = fifo.last[1];
  }
}

static int cc_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Cactus Canyon Left", "Cactus Canyon Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  cc_stream = stream_init_multi(2, names, vol, CC_AUDIO_RATE, 0, cc_snd_update);
  return cc_stream < 0;
}

static void cc_sh_stop(void) { cc_stream = -1; }

static struct CustomSound_interface cc_sndInt = { cc_sh_start, cc_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int cc_run(int cycles)
{
  if (locals.running) cc_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int cc_find_set(char *path, int size)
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

/* The game's memory, for libpinmame's memory maps and PinmameReadMainCPUMemory: the game program's
   variables are in the subsystem's memory, not CPU 0's (core_readMemoryHook) */
static int cc_readMemory(UINT32 address, UINT8 *buffer, int size)
{
  return size > 0 ? (int)cgc_pinmame_read_memory(address, buffer, (unsigned)size) : 0;
}

#define CC_MAXFILES 128

static MACHINE_INIT(cgccc)
{
  static cgc_file files[CC_MAXFILES];
  static char set[1024];
  unsigned count = 0;
  const struct RomModule *region, *rom;
  char error[256];

  memset(&locals, 0, sizeof(locals));
  memset(&fifo, 0, sizeof(fifo));
  /* the small files, loaded as ROMs: each named by its path, root/ for the root of the filesystem */
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < CC_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(cc_log);
  if (!cc_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "Cactus Canyon: the set %s (folder or zip) is not on the ROM path", Machine->gamedrv->name);
    cc_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  cc_log(set);
  /* the machine at rest: the coin door shut (the table moves the balls); every switch goes to the
     board at the first look. Not VPMU's: before the start, since the program runs from there on
     (src/cgc/cgc_native.cpp) */
  core_setSw(22, 1);
  memset(locals.sw, 0xff, sizeof(locals.sw));
  cc_sync_switches();
  if (!cc_pinmame_start(files, count, set, cc_framValid ? cc_fram : NULL, cc_framValid ? CC_FRAM_SIZE : 0, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "Cactus Canyon: the game program does not start: %s", error);
    cc_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = cc_run;
  core_readMemoryHook = cc_readMemory;
  coreGlobals.nLamps = CC_LAMPS;
  coreGlobals.nSolenoids = CORE_MAXSOL;
  coreGlobals.nGI = CC_GI;
  core_set_pwm_output_type(CORE_MODOUT_GI0, coreGlobals.nGI, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  cc_log("the machine runs");
  if (cgc_devices_wanted()) cc_devices();
}

static MACHINE_STOP(cgccc)
{
  if (locals.running && cc_pinmame_fram(cc_fram, sizeof(cc_fram)) == CC_FRAM_SIZE) cc_framValid = 1;
  locals.running = 0;
  cgc_title_run = NULL;
  cgc_pinmame_stop();
  core_readMemoryHook = NULL; /* after the stop: a read meanwhile finds no machine and gets nothing */
}

/* the FRAM: 8 KB, as the game keeps it (settings, audits, high scores) */
static NVRAM_HANDLER(cgccc)
{
  if (read_or_write) {
    if (file && cc_framValid) mame_fwrite(file, cc_fram, CC_FRAM_SIZE);
    return;
  }
  cc_framValid = file && mame_fread(file, cc_fram, CC_FRAM_SIZE) == CC_FRAM_SIZE;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgccc_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgccc_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

MACHINE_DRIVER_START(cgccc)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(cgccc, NULL, cgccc)
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ)
  MDRV_CPU_MEMORY(cgccc_readmem, cgccc_writemem)
  MDRV_CPU_VBLANK_INT(cgccc_vblank, 1)
  MDRV_CPU_PERIODIC_INT(cgccc_io, CC_IO_HZ)
  MDRV_NVRAM_HANDLER(cgccc)
  MDRV_SWITCH_UPDATE(cgccc)
  MDRV_SWITCH_CONV(cc_sw2m, cc_m2sw)
  MDRV_LAMP_CONV(cc_sw2m, cc_m2sw)
  MDRV_SOUND_ADD(CUSTOM, cc_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
  MDRV_SCREEN_SIZE(CC_W, CC_H)
  MDRV_VISIBLE_AREA(0, CC_W - 1, 0, CC_H - 1)
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN) /* 32-bit colour, as the display's */
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the game
/-------------------------------------------------*/
INPUT_PORTS_START(ccr)
  CORE_PORTS
  CC_COMPORTS
INPUT_PORTS_END

static core_tGameData ccrGameData = {
  GEN_CGC, cc_disp,
  { FLIP_SOL(FLIP_L), 0, CC_LAMPCOLS, CC_NCUSTSOLS, 0, 0, 0, 0, cc_getSol, NULL, cc_getMech }
};
static void init_ccr(void) { core_gameData = &ccrGameData; }

/*-------------------------------------------------------------------
/ Cactus Canyon (Chicago Gaming, 2021 remake) - software 1.15 ("1.1.5 SALOON")
/ The set is the program and its data folder, the libraries it loads and the files they read, each
/ under root/ at its path on the BeagleBone (scripts/cgc/make_cc_romset.py): the folder ccr_115/ or
/ ccr_115.zip. The ROMs are the small files; the subsystem maps ccdata's big files from the set
/-------------------------------------------------------------------*/
ROM_START(ccr_115)
  ROM_REGION(0x00f0d000, REGION_USER1, 0)
    ROM_LOAD("root/home/debian/pin/pin", 0x00000000, 0x002963a9, CRC(de9f97db) SHA1(49519172ebfd7a28524413e268e7b7551198e99c))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x00297000, 0x00016d20, CRC(cfccd610) SHA1(b205c5c01d8736bb968bdf94016c10419931f0cd))
    ROM_LOAD("root/etc/ld.so.cache", 0x002ae000, 0x0000f2c6, CRC(91ebb690) SHA1(4178679f7cc23ef2e3ff34b347ffb1f53f65120c))
    ROM_LOAD("root/usr/share/alsa/alsa.conf", 0x002be000, 0x000023e0, CRC(bca67d1e) SHA1(c35b2ef48d7aaddf0a859ad8eae463ceb5f3023b))
    ROM_LOAD("root/usr/share/alsa/cards/aliases.conf", 0x002c1000, 0x0000057d, CRC(c4ee9c1a) SHA1(b246c4d11186664bc5ffc4c9403e07af3d8697b7))
    ROM_LOAD("root/usr/share/alsa/pcm/default.conf", 0x002c2000, 0x000002fa, CRC(65007604) SHA1(31188f383f2e9261038458bc89ac8dd5cccbc93b))
    ROM_LOAD("root/usr/share/alsa/pcm/dmix.conf", 0x002c3000, 0x000005ed, CRC(d7b5271f) SHA1(b67a9e1025b6cd80ea6797e1e1b41abd0415ccfe))
    ROM_LOAD("root/usr/share/alsa/pcm/dsnoop.conf", 0x002c4000, 0x000005fc, CRC(b5b5c090) SHA1(25ca24389aa0dc00425e30b3c2954d1e3bbf1b25))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libSDL-1.2.so.0", 0x002c5000, 0x00049fec, CRC(38836984) SHA1(c6118a6120b353a8a809e4b0d4a2b4ac68196382))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libpthread.so.0", 0x0030f000, 0x0001885f, CRC(2ba08096) SHA1(004de45a12029a5780559def221bb2204d061b13))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/librt.so.1", 0x00328000, 0x0000580c, CRC(0e1e9d02) SHA1(8152254c294bf1571b8a02f28be091dfd4052510))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libdrm.so.2", 0x0032e000, 0x0000768c, CRC(bbcd850d) SHA1(b90b96220cc35311383c555b024898c40520309d))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libgcc_s.so.1", 0x00336000, 0x0001b848, CRC(2898b461) SHA1(fe18fa54991cf8dd8531136855ea3b9303243a30))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libc.so.6", 0x00352000, 0x000da074, CRC(4de13e42) SHA1(484293fc79df90a4de51191c368520815c86b539))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/ld-linux-armhf.so.3", 0x0042d000, 0x00016d20, CRC(cfccd610) SHA1(b205c5c01d8736bb968bdf94016c10419931f0cd))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libm.so.6", 0x00444000, 0x00062670, CRC(281ef4f8) SHA1(cfe96be2b4480553467bac9cef6c827bda1f12f6))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libasound.so.2", 0x004a7000, 0x00096268, CRC(dd43a253) SHA1(6cbdd60b38dae21793e67d9e7ad698cdb585d1d5))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libdl.so.2", 0x0053e000, 0x00002658, CRC(bf5a7848) SHA1(887a91630fcdd43778606e6bbf73f4db5879befa))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libpulse-simple.so.0", 0x00541000, 0x0000264c, CRC(2e2e6f9e) SHA1(fd57cd5945f730e0084adeaf39cf544361d8a74f))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libpulse.so.0", 0x00544000, 0x00033b84, CRC(17f7ba18) SHA1(29bf558182758c326ec99e041531fd498c4e8eaa))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libX11.so.6", 0x00578000, 0x000e0c4c, CRC(1b0e2776) SHA1(977bd5798ca2beeba670c5d21d2f73d0a488b501))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libXext.so.6", 0x00659000, 0x000099fc, CRC(c5dbf74b) SHA1(bc202314386332bbf2c1685622094713142c7b7c))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libdirectfb-1.2.so.9", 0x00663000, 0x00050e6c, CRC(8d4fb60d) SHA1(1160c458b9a152acb5e37ff55dcf0cdbea7bb6d6))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libfusion-1.2.so.9", 0x006b4000, 0x00006258, CRC(1ae3438d) SHA1(be2e570a7b6b61707abe365938433ab48ecc05c7))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libdirect-1.2.so.9", 0x006bb000, 0x00010b10, CRC(4841ce32) SHA1(5a44f324baaab625f75b83fdf84de76b01572790))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libcaca.so.0", 0x006cc000, 0x000bad80, CRC(2fa56c07) SHA1(b72c6b1de3391eaa88c55b8c897bfec7f2f69a0e))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libts-0.0.so.0", 0x00787000, 0x000018d4, CRC(c9cb3980) SHA1(ac22ce91d735d1a21038c965fa7a1d4056df87d3))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/pulseaudio/libpulsecommon-2.0.so", 0x00789000, 0x00045020, CRC(6b2d950e) SHA1(ce86d5bee54c1c02ea923ad7cf425896c8630fdd))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libcap.so.2", 0x007cf000, 0x00002b14, CRC(67e9cf55) SHA1(87037c9f20b22fca41873a81c6e956dda8855929))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libjson.so.0", 0x007d2000, 0x00006758, CRC(52e068a1) SHA1(e154eb1076c48ff87778fb8d3f2155ef0d3488bb))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libdbus-1.so.3", 0x007d9000, 0x000299f0, CRC(be74b876) SHA1(0d288abf54f1c770af8e078b09f39bddc3b63961))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libxcb.so.1", 0x00803000, 0x00012748, CRC(fcd41f3f) SHA1(c882c7605dfedb5f88ed81e8e9e134754f4c7665))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libslang.so.2", 0x00816000, 0x000cebf0, CRC(9c590625) SHA1(a61ce1aaa35e387fa0dcc3ac748a3772bbebd362))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libncursesw.so.5", 0x008e5000, 0x0001c9c8, CRC(2969bfad) SHA1(b9787b7c9fdd0852840eb6b7422640ecaa06c31c))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libtinfo.so.5", 0x00902000, 0x00018a70, CRC(6f3cbe26) SHA1(0a6c91dcbcc638569e619e46e0a568829254ac13))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libz.so.1", 0x0091b000, 0x000106f4, CRC(03f9873c) SHA1(4f3d5cadd28d05ddcd8c7a7fc8e0af12f11d049d))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libX11-xcb.so.1", 0x0092c000, 0x00000b18, CRC(046c5dd3) SHA1(6c16a7ff134c0feb6b7ab99b84ccaffdf5d0383a))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libICE.so.6", 0x0092d000, 0x0000e3fc, CRC(e919c3fa) SHA1(cd096ebd56ff45b0c7a71ae6c71446478ea8ec12))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libSM.so.6", 0x0093c000, 0x00004c78, CRC(d9232c59) SHA1(d9283e945c7a36cb1832fd3af509999a547102f8))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libXtst.so.6", 0x00941000, 0x000031e0, CRC(03852d0a) SHA1(dded17a6c8d5ab460cb6d9d3f112c99b428e9870))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libwrap.so.0", 0x00945000, 0x00006928, CRC(b9ac7fe5) SHA1(ad85b68e79d08dfbddc3ea6fa36100edcd85f797))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libsndfile.so.1", 0x0094c000, 0x00046aa8, CRC(5180dcb1) SHA1(fc060bdc5b070879c2dc5bb9326f569db4afca3d))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libasyncns.so.0", 0x00993000, 0x000034ec, CRC(fca8bbf5) SHA1(b4ea09b95c96f524980a3fd34bfb46b756346618))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libattr.so.1", 0x00997000, 0x000035f4, CRC(fe663e50) SHA1(b53fe1d44f259d69eee4a62af71107c1ee5f1300))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libXau.so.6", 0x0099b000, 0x000018f0, CRC(79b93a0c) SHA1(173cff4636fc3f3c25679014dc85612279dc9f8b))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libXdmcp.so.6", 0x0099d000, 0x0000351c, CRC(109074ee) SHA1(2f54cd96000e7b390a7239265124fe5200bd95b6))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libuuid.so.1", 0x009a1000, 0x000036b4, CRC(f76d9d1d) SHA1(b3734c4e7a250df67828e51bedf0fde71e9895cf))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libXi.so.6", 0x009a5000, 0x000088c8, CRC(e4d435c5) SHA1(5c38748eb93ced9974f2261c2a46df5241f1b734))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libnsl.so.1", 0x009ae000, 0x0000d7cc, CRC(36082b7e) SHA1(20d029849bdc65d8127a032515661ce752cb0d76))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libFLAC.so.8", 0x009bc000, 0x00033ec4, CRC(104ada84) SHA1(a8f864f5e6035cfdb838e6bc81ff09275272534e))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbisenc.so.2", 0x009f0000, 0x0016c5f4, CRC(75d47364) SHA1(b2072e1bf99c39b3fd26eb6e4019ac90d7880744))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbis.so.0", 0x00b5d000, 0x00021758, CRC(5e24e34b) SHA1(be303419912f7cc73411af22a12b206ca24ea3bf))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libogg.so.0", 0x00b7f000, 0x000039e0, CRC(545b4bcd) SHA1(d891f04c03fce6c91c346447a182cce9f1058f39))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libresolv.so.2", 0x00b83000, 0x0000d76c, CRC(04c4e6d4) SHA1(4bb8447cea4c82894b75120889ab644e8b07e8af))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/ld-linux.so.3", 0x00b91000, 0x00016d20, CRC(cfccd610) SHA1(b205c5c01d8736bb968bdf94016c10419931f0cd))
    ROM_LOAD("root/home/debian/pin/ccdata/bally.raw", 0x00ba8000, 0x000c8000, CRC(15b85c4e) SHA1(8b95ba6eea143c921f490061d14e0b32a1d9c9ad))
    ROM_LOAD("root/home/debian/pin/ccdata/bootlogo.raw", 0x00c70000, 0x000c8000, CRC(ae91ef42) SHA1(d8b0f49ae07c8a6863ae6bff5d4b10a2071fc016))
    ROM_LOAD("root/home/debian/pin/ccdata/dcsrom.c", 0x00d38000, 0x000728b1, CRC(2e13c21f) SHA1(f9cc135a808d7599dffa4aabb105c3df87a818a2))
    ROM_LOAD("root/home/debian/pin/ccdata/i2c.so", 0x00dab000, 0x0000a499, CRC(006300f3) SHA1(d625bbbf3c47647c4f22e43ce7e296ec8cb3895c))
    ROM_LOAD("root/home/debian/pin/ccdata/logo.bmp", 0x00db6000, 0x00012c36, CRC(15a9325a) SHA1(7eae8316f87a436412aa85d7b9423aea276e5913))
    ROM_LOAD("root/home/debian/pin/ccdata/art/gels.bin", 0x00dc9000, 0x0008c000, CRC(47313859) SHA1(abd8030f3dc1ca6274b0761045f0b72f8e5e0668))
    ROM_LOAD("root/home/debian/pin/ccdata/font/extra_letters.bmp", 0x00e55000, 0x00000066, CRC(b77c6b62) SHA1(98d3e0ff9965e8cd28502962932b5a30e9f98670))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font45_table.bmp", 0x00e56000, 0x000013ce, CRC(acc24943) SHA1(60360e7e128afa0181d654a9688f0a80870e0745))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font57_table.bmp", 0x00e58000, 0x00003636, CRC(e517b58d) SHA1(90c46f5ba7672874cc065f0a1b14627353148610))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_0506_table.bmp", 0x00e5c000, 0x00002736, CRC(f202a45e) SHA1(2838c7c8247aba4e692e6a41220bb5a1663f4d20))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_12hi_table.bmp", 0x00e5f000, 0x000090f6, CRC(8edb98cf) SHA1(98c3ac8f7e23931d06c5dc8abd36a5a280a4e0b8))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_15hi_table.bmp", 0x00e69000, 0x0000c28e, CRC(70f850ef) SHA1(48834eb840748e3dcba3c78533c27ac75e782437))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_20hi_table.bmp", 0x00e76000, 0x00016176, CRC(b16ac286) SHA1(d8715a00e63700040d5312c4f00ebd9c18b53fcf))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_5w_table.bmp", 0x00e8d000, 0x00001146, CRC(75c7b93b) SHA1(0e546e7df5fe21452e773cec297f8b059e38540d))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_7hi_table.bmp", 0x00e8f000, 0x00003612, CRC(256fd134) SHA1(93f044d5fa1f642783a85ff7d723b999bd90ab7c))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_9hi_table.bmp", 0x00e93000, 0x000045a6, CRC(42a7cc4d) SHA1(c6be0b6c15084edd20e63d254133a36ffea2bd9e))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_playbill20.bmp", 0x00e98000, 0x000493b6, CRC(b12f5014) SHA1(734dc9a4600ae76940be7ab6c382c00a1e36a8a3))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_skill_icons_table.bmp", 0x00ee2000, 0x0000ebb6, CRC(346a369f) SHA1(a47e9fd949fd0b033ea104c053665590a2740174))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_skill_icons_tableBA.bmp", 0x00ef1000, 0x00007fb6, CRC(147e9fea) SHA1(058a43e32db969a195764d40d2b74d67caddd1c1))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_switch_box_table.bmp", 0x00ef9000, 0x000000ea, CRC(88f7ab9c) SHA1(a75ccdcda9d77f74bf2fec01e99eeae829597ebe))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_switch_test_table.bmp", 0x00efa000, 0x000033d2, CRC(ef6404d2) SHA1(5b3f0beaaa674eef5ad9187fbb841d9ec65baad0))
    ROM_LOAD("root/home/debian/pin/ccdata/font/font_test_table.bmp", 0x00efe000, 0x00003eca, CRC(4b7fea6d) SHA1(fc7eaab0f5cfa69585cffd6d1e8c95e1a25ac353))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_l1_table.bmp", 0x00f02000, 0x00000cae, CRC(ef8f8b77) SHA1(61c3016354cdd47a5321293c23fec0a36b20b986))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_l2_table.bmp", 0x00f03000, 0x00000e36, CRC(80e5f248) SHA1(27bf6608bb99d74b8b4685ee03eeeb5f8a1a71a4))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_l3_table.bmp", 0x00f04000, 0x00000ff6, CRC(bc7c1c90) SHA1(6451ac15c1a793b90e546a136f69a8a24e27209c))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_l4_table.bmp", 0x00f05000, 0x0000117e, CRC(dc091553) SHA1(6b0b141811cf5984a7ebd2268a965180c0178b03))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_l5_table.bmp", 0x00f07000, 0x00001f62, CRC(3f312e35) SHA1(445cb89fa4c54ecd7e5a296e880049e0a1a3214b))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_s1_table.bmp", 0x00f09000, 0x00000476, CRC(23806c51) SHA1(3239fa5533161e33df28ab92ae56d9c5604ab769))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_s2_table.bmp", 0x00f0a000, 0x00000576, CRC(f4e0c0a7) SHA1(4d62dd707a67fa8b38cacb6112cecd18fb7bf7f0))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_s3_table.bmp", 0x00f0b000, 0x00000656, CRC(7139903c) SHA1(b9e6cacbe5f6b294cb6eaa791a938548fe3afef0))
    ROM_LOAD("root/home/debian/pin/ccdata/font/score_font_s4_table.bmp", 0x00f0c000, 0x00000756, CRC(6e30fb27) SHA1(c1906d169f8790a75d696d5909d6e3ec701b703c))
ROM_END
CORE_GAMEDEF(ccr, 115, "Cactus Canyon (Chicago Gaming remake, 1.15 Saloon)", 2021, "Chicago Gaming", cgccc, 0)

/* 1.1.7 Saloon (2026), on CGC OS (Buildroot, glibc 2.39): the game at /opt/pin, its art inside cgc.so.
   Built by scripts/cgc/make_cc_romset.py --program /opt/pin/pin from the eMMC image in its installer
   (/opt/pinstall/emmc.img) */
ROM_START(ccr_117)
  ROM_REGION(0x00768000, REGION_USER1, 0)
    ROM_LOAD("root/opt/pin/pin", 0x00000000, 0x0027f750, CRC(4bc85968) SHA1(56773d549286f904a4bc7989a36ddedbc4f9e485))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x00280000, 0x0002d3ec, CRC(da97dde9) SHA1(96dd7bbfa8970fc3079584dd77d1ec0278974f0f))
    ROM_LOAD("root/lib/libgcc_s.so.1", 0x002ae000, 0x0001d5ec, CRC(8552e448) SHA1(a16f7be0cce85786b12ca71aec9aef7f911108d8))
    ROM_LOAD("root/etc/asound.conf", 0x002cc000, 0x00000292, CRC(2941c27f) SHA1(aedbdcb0f67e947af0125e47445042bd9aef3f1b))
    ROM_LOAD("root/usr/share/alsa/alsa.conf", 0x002cd000, 0x00002787, CRC(f8f09609) SHA1(858a3fa44f7630e50f7f6487249be67303bd141c))
    ROM_LOAD("root/usr/share/alsa/cards/aliases.conf", 0x002d0000, 0x000005e7, CRC(605f1e51) SHA1(146cedde065f6dccd564414fc7f642b1d94a1c32))
    ROM_LOAD("root/usr/share/alsa/pcm/default.conf", 0x002d1000, 0x000002f8, CRC(15ca11c9) SHA1(ca9adfd71f19f0e271be463424253b68bf2606f4))
    ROM_LOAD("root/usr/share/alsa/pcm/dmix.conf", 0x002d2000, 0x000006ac, CRC(11120114) SHA1(a9d81055b6b1628d5246fd0b3e6781b755f2e4ff))
    ROM_LOAD("root/usr/share/alsa/pcm/dsnoop.conf", 0x002d3000, 0x00000636, CRC(cee9495c) SHA1(e10f5c265d70c6776d3f654abea0972d09132531))
    ROM_LOAD("root/lib/libm.so.6", 0x002d4000, 0x00046534, CRC(a4d74a4f) SHA1(d6068dd13aab5234322f4d48f9820bb1168ab1df))
    ROM_LOAD("root/usr/lib/libSDL-1.2.so.0", 0x0031b000, 0x0003e614, CRC(54cff95b) SHA1(00f9c67d6ec176d1034687cacef2ac44817a3f97))
    ROM_LOAD("root/usr/lib/libdrm.so.2", 0x0035a000, 0x000134f0, CRC(3310e8a4) SHA1(4d43f28e8d1ed45f425b48783ee26678f56e461f))
    ROM_LOAD("root/usr/lib/libasound.so.2", 0x0036e000, 0x000e264c, CRC(c6c948f8) SHA1(b85c739dc78b6302a7b915c341ab7901b8bd036f))
    ROM_LOAD("root/lib/libc.so.6", 0x00451000, 0x00163074, CRC(5c7c234b) SHA1(30036ceae286bf61a654fcbcba8acbbd78a3d83d))
    ROM_LOAD("root/opt/pin/ccdata/bally.raw", 0x005b5000, 0x000c8000, CRC(15b85c4e) SHA1(8b95ba6eea143c921f490061d14e0b32a1d9c9ad))
    ROM_LOAD("root/opt/pin/ccdata/bootlogo.raw", 0x0067d000, 0x000c8000, CRC(ae91ef42) SHA1(d8b0f49ae07c8a6863ae6bff5d4b10a2071fc016))
    ROM_LOAD("root/opt/pin/ccdata/i2c.so", 0x00745000, 0x0000a499, CRC(006300f3) SHA1(d625bbbf3c47647c4f22e43ce7e296ec8cb3895c))
    ROM_LOAD("root/opt/pin/ccdata/logo.bmp", 0x00750000, 0x00012c36, CRC(870b9a45) SHA1(0b74e4c6b4f794916d3d1012fd4aadddba544cd8))
    ROM_LOAD("root/opt/pin/ccdata/logo_original.png", 0x00763000, 0x000041dd, CRC(03f8c744) SHA1(0ce4c1dc5d598dfdfe0598ab32c1f5b531c6601d))
ROM_END
CORE_CLONEDEF(ccr, 117, 115, "Cactus Canyon (Chicago Gaming remake, 1.1.7 Saloon)", 2026, "Chicago Gaming", cgccc, 0)

#endif /* HAS_CGC */
