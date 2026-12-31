// license:BSD-3-Clause

/************************************************************************************************
  Chicago Gaming Company: Pulp Fiction (2020)

  The game is Play Mechanix's `pin`, a dynamically linked ARMv7 Linux program (Ubuntu 12.10, glibc
  2.15, SDL 1.2) on a BeagleBone Black. Its PRU talks to the controller board - 64 switch inputs,
  the 120 playfield lamps, 24 drivers, the flippers, the briefcase motor, PWM levels and the five
  7-digit 17-segment score displays - over SPI; the 16 cabinet buttons are a 2 x 8 matrix on the
  BeagleBone's GPIO, the backbox lamps a GPIO latch, the sound /dev/dsp. It runs in src/cgc
  (dynarmic under Linux emulated at the system-call level) with its own libraries from the set
  and the BeagleBone's devices modelled in src/cgc/cgc_devices.cpp.

  PinMAME numbers:
    switches 1-79           the manual's numbers (the program's own switch indices 0-79 differ
                            above 11: pf_swNo below). The optos read as a ball would close a
                            switch: closed while something blocks the beam - the trough (2-5),
                            trough jam (1), subway (6-11), case popper (12), briefcase lock (13-16).
                            Coin door (67) closed while shut. 18 and 19, the briefcase's position
                            optos, are the machine's: it models the briefcase (mech 0)
    solenoids 1-16          coils 1-16 (manual numbers: 1 Left Sling ... 11 Ball Launch, 12 Ball
                            Trough ... 16 Roll Sc Reset)
    solenoids 29-32         coils 29-32: Right Flip Power, Right Flip Hold, Left Flip Power, Left
                            Flip Hold (also the lower flipper outputs, for the table's flippers)
    solenoids 51-57         coils 51-57 (on playfield lamp outputs): 51 Left Gate, 52 Right Gate,
                            54-56 Inline B/C/T Drop, 57 Roll Sc Drop
    solenoids 58-64         58 Gun Magnet (coil 33), 59 Right Jet (34), 60 Center Jet (35), 61 Left
                            Jet (36), 62 Shaker Motor (44), 63 and 64 the briefcase motor (MOTOR 0,
                            toward FORWARD; MOTOR 1, toward the other end; both on: braked)
    lamps 1-225             the program's outputs 0-224: lamp = output + 1 (src/cgc/PF_LAMPS.md has
                            each one's manual ID). 121-168 and 193-223 are the levels it sends;
                            1-120, 169-192 (the backbox), 224 and 225 are its dithered bits as
                            on-times: lamps dim and fade, and need SolMask(2) = 2 (UseVPMModSol)
    lamps 226-253           the score displays' commas: display d's digit p (p 0-6 from the left)
                            is lamp 226 + 7 (d - 1) + p
    mech 0                  the briefcase's position: 0-3 as its optos code it, met in the order
                            1, 0, 2, 3 along its travel; 3 is FORWARD
  The displays: the four 7-digit score displays, 1-2 on the top row and 3-4 below, then credits
  and ball, 2 digits each. Each digit has 16 segments with split top and bottom bars and a comma,
  17 elements; a display digit holds 16, so the segments are CORE_SEG16S exactly as the firmware
  lights them and the commas are lamps 226-253.
  The hardware agrees (the manual's schematics): the display boards PIN-PCB-7DIGDSP (x4) and
  PIN-PCB-4DIGDSP carry FYF-AN75-CA modules, "17-Seg LED Display Module" - pins A1, A2, B, C,
  D1, D2, E, F, G1, G2, H, J, K, L, M, N and DP (the comma). CGC's product page says 13-segment.

  The cabinet keys: coins 72-74 (3, 4 and the usual coin keys), START 65, the coin door's buttons
  Escape 76, Volume Down 77, Volume Up 78, Enter 79 (7, 8, 9, 0), the coin door (End), tilt 66
  (Insert), slam 75 (Home). Enter opens the service menu, Volume Up steps it.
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

#define PF_AUDIO_RATE 48000
#define PF_LAMPS      253 /* 168 playfield, 24 backbox, 33 topper, 28 commas */
#define PF_FIRSTCUSTSOL CORE_FIRSTCUSTSOL /* 51 */
#define PF_NCUSTSOLS  14                  /* 51-64 */

/* the manual's number of each of the program's switch indices 0-79; 0: none (29-31, 55, 65) */
static const int pf_swNo[PF_SWITCHES] = {
   1,  2,  3,  4,  5,  6,  7,  8,  9, 10, /*  0-9:  trough jam, trough 1-4, subway 1-4, subway entry */
  11, 20, 21, 22, 25, 26, 27, 28, 29, 30, /* 10-19: subway popper, drops L/M/R, EOS left, outlane left, kicker left, return left, kicker right, outlane right */
  31, 32, 33, 34, 35, 36, 64, 53, 12,  0, /* 20-29: return right, EOS right, shooter, with cheese, standups left, shooter upper, left advance X, case popper */
   0,  0, 16, 15, 14, 13, 18, 19, 37, 38, /* 30-39: case 4..1, case left/right (position), standups right */
  39, 40, 41, 43, 44, 45, 46, 48, 57, 54, /* 40-49: saucer right, magnet, spinner right, MPH, jets right/center/left, loop upper right, rubber right, lane top left */
  62, 52, 55, 60, 61,  0, 42, 58, 56, 59, /* 50-59: loop lower right, case exit, saucer top, right advance X, single drop right, spinner left, lane top right, rubber left, loop upper left */
  63, 49, 50, 51, 65,  0, 66, 67, 70, 71, /* 60-69: loop lower left, single drops left B/M/T, start, plumb tilt, coin door, flipper buttons left/right */
  68, 69, 72, 73, 74, 75, 76, 77, 78, 79  /* 70-79: flipper upper left/right, coins left/center/right, slam, escape, volume down/up, enter */
};
/* the optos (the program's switch type 1): closed on the wire while the beam is clear */
static const UINT8 pf_opto[PF_SWITCHES] = {
  1,1,1,1,1,1,1,1,1,1, 1,0,0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,1,0, 0,0,1,1,1,1,0,0,0,0,
  0,0,0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,0,0
};
#define PF_BCASE_SW1 36 /* the briefcase's position optos, the machine's own */
#define PF_COIN_FIRST 72 /* the coin switches, left, center (DBV), right */
#define PF_COIN_LAST  74
#define PF_COIN_MS    60 /* how long the machine sees each coin closed (the I/O looks every ms) */
#define PF_BCASE_SW2 37

static struct {
  int running, warned;
  int indexOf[128];         /* the program's switch index of PinMAME switch n, -1 for none */
  UINT8 swState[PF_SWITCHES]; /* each switch as PinMAME last handed it over (closed = a ball / a press) */
  UINT32 swSeen[PF_SWITCHES]; /* the core's change count of its matrix entry as of the last look */
  UINT8 swAgain[PF_SWITCHES];
  int coinMs[PF_COIN_LAST - PF_COIN_FIRST + 1]; /* a coin's closure: the looks left before it opens */
  UINT8 sol[CORE_MAXSOL + 1]; /* solenoid n on, as of the last look */
  int mech;
  int listed;               /* the device list is written (PINMAME_DEVICES) */
  unsigned audioRate;
  UINT32 segMs;             /* the looks at the displays so far, one a millisecond */
  UINT32 flipOff[2];        /* left, right: the look at which its power coil was last on */
  UINT8 flipPower[2];       /* left, right: neither its hold coil nor the time for one has passed since */
  struct {
    UINT16 now, before;     /* a display digit's segments, and what it showed before them */
    UINT32 since, beforeMs; /* when it changed, and how long it had shown the ones before */
  } seg[32];
} locals;

static int pf_stream = -1;
static UINT8 pf_fram[PF_FRAM_SIZE];
static int pf_framValid;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
static void pf_log(const char *line) { libpinmame_log_info("Pulp Fiction: %s", line); }
#else
static void pf_log(const char *line) { logerror("Pulp Fiction: %s\n", line); }
#endif

/*-------------------------------------------------
/  switches: the manual's numbers 1-79 are matrix entries 1-79
/-------------------------------------------------*/
static int pf_sw2m(int no) { return no >= 0 && no < 128 ? no : 127; }
static int pf_m2sw(int col, int row) { return col * 8 + row; }
static int pf_lamp2m(int no) { return no + 7; }
static int pf_m2lamp(int col, int row) { return (col - 1) * 8 + row + 1; }

/* the core counts each change of a switch, so a closure shorter than a look still reaches the machine */
static volatile UINT32 pf_swChanges[128];
static void pf_look_switch(int i, int tick);
/* Not VPMU's: the game runs beside the emulation (src/cgc/cgc_native.cpp), so a change goes to it at once and
   not at the emulation's next slice, which a host that shows 60 frames a second leaves up to a frame away */
static void pf_swChanged(int m)
{
  if (m < 0 || m >= 128) return;
  pf_swChanges[m]++;
  if (locals.running && locals.indexOf[m] >= 0) pf_look_switch(locals.indexOf[m], 0);
}

#define PF_COMPORTS \
  PORT_START /* 2: CORE_COREINPORT */ \
    COREPORT_BITDEF(  0x0001, IPT_COIN1,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0002, IPT_COIN2,        IP_KEY_DEFAULT) \
    COREPORT_BITDEF(  0x0004, IPT_COIN3,        KEYCODE_3) \
    COREPORT_BIT(     0x0010, "Escape",         KEYCODE_7) \
    COREPORT_BIT(     0x0020, "Volume Down",    KEYCODE_8) \
    COREPORT_BIT(     0x0040, "Volume Up",      KEYCODE_9) \
    COREPORT_BIT(     0x0080, "Enter",          KEYCODE_0) \
    COREPORT_BITTOG(  0x0100, "Coin Door",      KEYCODE_END) \
    COREPORT_BITDEF(  0x0200, IPT_START1,       IP_KEY_DEFAULT) \
    COREPORT_BIT(     0x0400, "Tilt",           KEYCODE_INSERT) \
    COREPORT_BIT(     0x0800, "Slam Tilt",      KEYCODE_HOME)

static SWITCH_UPDATE(cgcpf)
{
  if (!inports) return;
  /* the flipper buttons, two switches each: not as FLIP_SWNO, with which the core would rewrite
     them every frame from its own flipper bits and open a button a client like VPX holds closed */
  core_setSw(70, inports[CORE_FLIPINPORT] & CORE_LLFLIPKEY);
  core_setSw(68, inports[CORE_FLIPINPORT] & CORE_LLFLIPKEY);
  core_setSw(71, inports[CORE_FLIPINPORT] & CORE_LRFLIPKEY);
  core_setSw(69, inports[CORE_FLIPINPORT] & CORE_LRFLIPKEY);
  core_setSw(72, inports[CORE_COREINPORT] & 0x0001);
  core_setSw(74, inports[CORE_COREINPORT] & 0x0002);
  core_setSw(73, inports[CORE_COREINPORT] & 0x0004);
  core_setSw(76, inports[CORE_COREINPORT] & 0x0010);
  core_setSw(77, inports[CORE_COREINPORT] & 0x0020);
  core_setSw(78, inports[CORE_COREINPORT] & 0x0040);
  core_setSw(79, inports[CORE_COREINPORT] & 0x0080);
  core_setSw(67, !(inports[CORE_COREINPORT] & 0x0100)); /* closed while the door is shut */
  core_setSw(65, inports[CORE_COREINPORT] & 0x0200);
  core_setSw(66, inports[CORE_COREINPORT] & 0x0400);
  core_setSw(75, inports[CORE_COREINPORT] & 0x0800);
}

/*-------------------------------------------------
/  the I/O: switches in and coils out every millisecond, lamps, displays and mechs once a frame
/-------------------------------------------------*/
#define PF_IO_HZ 1000

static int pf_bit(const UINT8 *bytes, int n) { return (bytes[n >> 3] >> (n & 7)) & 1; }

/* switch i of the program: what the matrix says of it now. tick: this is one of the looks a millisecond,
   which count a coin's time; the host's own changes come here too (pf_swChanged) */
static void pf_look_switch(int i, int tick)
{
  const int no = pf_swNo[i];
  UINT32 changes;
  UINT8 closed;
  int moved;
  if (!no || i == PF_BCASE_SW1 || i == PF_BCASE_SW2) return;
  pf_pinmame_lock();
  changes = pf_swChanges[no];
  closed = core_getSw(no) ? 1 : 0;
  moved = closed != locals.swState[i];
  /* a level that disagrees with the count's parity is a change half made: the next look takes it */
  if (moved != (int)((changes - locals.swSeen[i]) & 1) && !locals.swAgain[i]) { locals.swAgain[i] = 1; pf_pinmame_unlock(); return; }
  locals.swAgain[i] = 0;
  if (i >= PF_COIN_FIRST && i <= PF_COIN_LAST) {
    /* a coin: the game counts closures of 17-120 ms and ignores longer ones, so it sees each
       closure (a short one between two looks too) as PF_COIN_MS, however long the key or the
       table holds it */
    int *left = &locals.coinMs[i - PF_COIN_FIRST];
    if ((moved && closed) || (!moved && changes != locals.swSeen[i])) {
      pf_pinmame_set_switch(i, 1);
      *left = PF_COIN_MS;
    } else if (tick && *left && --*left == 0) {
      pf_pinmame_set_switch(i, 0);
      *left = 0;
    }
    locals.swState[i] = closed;
  } else if (moved) {
    locals.swState[i] = closed;
    pf_pinmame_set_switch(i, pf_opto[i] ? !closed : closed);
  } else if (changes != locals.swSeen[i]) { /* closed and opened again between two looks */
    pf_pinmame_set_switch(i, pf_opto[i] ? closed : !closed);
    pf_pinmame_set_switch(i, pf_opto[i] ? !closed : closed);
  }
  locals.swSeen[i] = changes;
  pf_pinmame_unlock();
}

/* the coils as the board drives them at this moment (a pulse shorter than a host's frame is held for two:
   cgc_native_block::HOLD) */
static void pf_coils(UINT8 *sol)
{
  UINT8 image[39];
  int n;
  pf_pinmame_outputs(image, NULL, NULL);
  memset(sol, 0, CORE_MAXSOL + 1);
  for (n = 0; n < 16; n++) sol[1 + n] = (UINT8)pf_bit(image + 19, n);          /* SOL 0-15: coils 1-16 */
  sol[29] = (UINT8)pf_bit(image + 18, 1);                                     /* FLIPPER 1: Right Flip Power */
  sol[30] = (UINT8)pf_bit(image + 19, 16);                                    /* SOL 16: Right Flip Hold */
  sol[31] = (UINT8)pf_bit(image + 18, 0);                                     /* FLIPPER 0: Left Flip Power */
  sol[32] = (UINT8)pf_bit(image + 19, 17);                                    /* SOL 17: Left Flip Hold */
  sol[51] = (UINT8)pf_bit(image, 91);                                         /* lamp outputs: the gates */
  sol[52] = (UINT8)pf_bit(image, 90);
  sol[54] = (UINT8)pf_bit(image, 73);                                         /* the drop-down coils */
  sol[55] = (UINT8)pf_bit(image, 74);
  sol[56] = (UINT8)pf_bit(image, 75);
  sol[57] = (UINT8)pf_bit(image, 89);
  sol[58] = (UINT8)pf_bit(image + 18, 3);                                     /* FLIPPER 3: Gun Magnet */
  sol[59] = (UINT8)pf_bit(image + 19, 19);                                    /* SOL 19: Right Jet */
  sol[60] = (UINT8)pf_bit(image + 18, 2);                                     /* FLIPPER 2: Center Jet */
  sol[61] = (UINT8)pf_bit(image + 19, 21);                                    /* SOL 21: Left Jet */
  sol[62] = (UINT8)pf_bit(image + 19, 23);                                    /* SOL 23: Shaker Motor */
  sol[63] = (UINT8)pf_bit(image + 15, 0);                                     /* MOTOR 0 */
  sol[64] = (UINT8)pf_bit(image + 15, 1);                                     /* MOTOR 1 */
}

/* The game switches a flipper's power coil off 1 to 2 ms before its hold coil on. A flipper takes no notice of that; a
   table that is told of it lets it fall and lifts it again. (VPMU's finding) */
#define PF_FLIP_GAP 2
static int pf_flipper(int side, int power, int hold)
{
  if (power) {
    locals.flipOff[side] = locals.segMs;
    locals.flipPower[side] = 1;
  } else if (hold || locals.segMs - locals.flipOff[side] > PF_FLIP_GAP)
    locals.flipPower[side] = 0;
  return hold || locals.flipPower[side];
}

static void pf_sync_switches_coils(void)
{
  UINT32 sols = 0, flips = 0;
  int i, n;
  for (i = 0; i < PF_SWITCHES; i++) pf_look_switch(i, 1);
  pf_coils(locals.sol);
  for (n = 1; n <= CORE_MAXSOL; n++) {
    coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + n - 1].value = locals.sol[n] ? 1.0f : 0.0f;
    if (locals.sol[n] && n <= 32) sols |= CORE_SOLBIT(n);
  }
  coreGlobals.solenoids = coreGlobals.pulsedSolState = sols;
  if (pf_flipper(0, locals.sol[31], locals.sol[32])) flips |= CORE_LLFLIPSOLBITS;
  if (pf_flipper(1, locals.sol[29], locals.sol[30])) flips |= CORE_LRFLIPSOLBITS;
  /* in one write: a host's thread reads it at any moment (pf_getSol) */
  coreGlobals.solenoids2 = (coreGlobals.solenoids2 & ~(UINT32)(CORE_LLFLIPSOLBITS | CORE_LRFLIPSOLBITS)) | flips;
}

static void pf_sync_segments(void);

static INTERRUPT_GEN(cgcpf_io)
{
  if (!locals.running) return;
  pf_sync_switches_coils();
  pf_sync_segments();
}

/* PF's 17 elements -> PinMAME's CORE_SEG16S, the 16 segments with split top and bottom bars, bit for
   bit (the game's font at 0x7e358: bit 15/14 the top bar's left/right half, 11/10 the bottom's,
   13/12 the right side, 9/8 the left, 7/6 the middle's left/right, 5/3 the upper diagonals, 2/0 the
   lower, 4/1 the center line's top/bottom). Bit 16, the comma, has no place in a display digit: it
   is a lamp (pf_sync_frame) */
static UINT16 pf_seg16s(unsigned s)
{
  static const signed char to[16] = { 14, 13, 12, 10, 9, 8, 11, 15, 7, 6, 4, 5, 3, 2, 1, 0 };
  UINT16 w = 0;
  int b;
  for (b = 0; b < 16; b++) if ((s >> b) & 1) w |= (UINT16)(1u << to[b]);
  return w;
}

/* PinMAME's display digit for display d's digit k, 0 its rightmost. 1-4 are the 7-digit score
   displays; 5's record carries the two 2-digit ones, credits in its digits 5-4 and the ball in 1-0
   (its digits 6, 3 and 2 light nothing on the backbox: -1) */
static int pf_digit(int d, int k)
{
  static const signed char five[7] = { 31, 30, -1, -1, 29, 28, -1 };
  return d < 5 ? (d - 1) * 7 + 6 - k : five[k];
}

/* The program shows some text as two halves of each character's segments in turn, each half for two
   of its 16 ms frames: the words a message stresses (SHOOT PAWNSHOP TO START FRENZY's last two), a
   line that pulses. Looked at once a frame, a digit holds one half or the other, which reads as
   broken segments. So the displays are looked at every millisecond, and their segments are
   PinMAME's physical outputs, LEDs summed as the eye sums them: a client that reads those (VPX)
   gets both halves at about half brightness */
#define PF_HALF_MS 50 /* a half shows for 32 ms */

static void pf_sync_segments(void)
{
  int d, k;
  locals.segMs++;
  for (d = 1; d <= 5; d++) {
    unsigned segs[7];
    pf_pinmame_digits(d, segs);
    for (k = 0; k < 7; k++) {
      const int i = pf_digit(d, k);
      UINT16 w;
      if (i < 0) continue;
      w = pf_seg16s(segs[k]);
      if (w == locals.seg[i].now) continue;
      locals.seg[i].before = locals.seg[i].now;
      locals.seg[i].beforeMs = locals.segMs - locals.seg[i].since;
      locals.seg[i].now = w;
      locals.seg[i].since = locals.segMs;
      core_write_pwm_output_16b(CORE_MODOUT_SEG0 + 16 * i, w);
    }
  }
}

/* A digit's segments for a client that takes them as on or off (coreGlobals.segments): both halves
   while a character's two halves alternate */
static UINT16 pf_digit_shown(int i)
{
  const UINT16 now = locals.seg[i].now, before = locals.seg[i].before;
  if (now && before && !(now & before) && locals.seg[i].beforeMs < PF_HALF_MS
      && locals.segMs - locals.seg[i].since < PF_HALF_MS)
    return now | before;
  return now;
}

static void pf_sync_frame(void)
{
  UINT8 pwm[5 * 16], levels[146];
  int n, d, k;
  pf_sync_switches_coils();
  pf_pinmame_outputs(NULL, NULL, pwm);
  pf_pinmame_lamp_levels(levels);
  /* lamps: the game dims and ramps 0-119, 168-191 and 223-224 by dithering them, so these are
     on-times. The topper's levels fill PWM pages 0 and 1, but for page 0's last byte (see 223-224) */
  memset((void *)coreGlobals.lampMatrix, 0, sizeof(coreGlobals.lampMatrix));
  for (n = 0; n < 225; n++) {
    unsigned level;
    if (n < 120) level = levels[n];
    else if (n < 168) level = pwm[16 * (2 + (n - 120) / 16) + (n - 120) % 16];
    else if (n < 192) level = levels[120 + n - 168];
    else if (n < 207) level = pwm[n - 192];
    else if (n < 223) level = pwm[16 + n - 207];
    else level = levels[144 + n - 223];
    coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + n].value = level / 255.0f;
    if (level) coreGlobals.lampMatrix[n / 8] |= 1 << (n % 8);
  }
  /* the displays (pf_sync_segments), and the score displays' commas, lamps 226-253; the two 2-digit
     displays have none */
  for (n = 0; n < 32; n++) coreGlobals.segments[n].w = pf_digit_shown(n);
  for (d = 1; d <= 4; d++) {
    unsigned segs[7];
    pf_pinmame_digits(d, segs);
    for (k = 0; k < 7; k++) {
      const int lamp = 225 + pf_digit(d, k); /* 0-based, as the output below */
      coreGlobals.physicOutputState[CORE_MODOUT_LAMP0 + lamp].value = (segs[k] & 0x10000) ? 1.0f : 0.0f;
      if (segs[k] & 0x10000) coreGlobals.lampMatrix[lamp / 8] |= 1 << (lamp % 8);
    }
  }
  locals.mech = pf_pinmame_briefcase();
  /* the sound stream at the game's rate */
  {
    const unsigned rate = pf_pinmame_audio_rate();
    if (pf_stream >= 0 && rate && rate != locals.audioRate) {
      stream_set_sample_rate(pf_stream, rate);
      stream_set_sample_rate(pf_stream + 1, rate);
      locals.audioRate = rate;
    }
  }
}

/*-------------------------------------------------
/  the device list (PINMAME_DEVICES, cgc.h), by the numbers above. The names are the program's, read
/  from it as it runs: its switch names (pf_pinmame_switch_name), its coil test's 31 records and its
/  lamp test's 197 (src/cgc/PF_LAMPS.md), where its release keeps them (pf_pinmame_tables; 1.02's
/  coil test at 0xa1668, lamp test at 0xa185c), which hold message word numbers (8-byte words; 1.02's
/  from 0xeb9a0). 1.04's tables are 1.02's, moved. The briefcase motor's and the commas' names are the driver's. Not
/  listed as lamps: the program's outputs that drive coils (51, 52, 54-57)
/-------------------------------------------------*/
/* the coil test: {output, coil, word, word}; the lamp test: {word, word, output, manual number, type,
   bank}, their count before them */
#define PF_NCOILREC  31
#define PF_NLAMPREC  197
static unsigned pf_wordsAt, pf_coilRec, pf_lampRec;

static void pf_words(INT32 a, INT32 b, char *out, int size)
{
  char w[2][9];
  int i, n;
  for (i = 0; i < 2; i++) {
    const INT32 no = i ? b : a;
    char *s = w[i];
    s[0] = 0;
    if (no > 0 && no < 4096 && pf_pinmame_read_memory(pf_wordsAt + 8 * (unsigned)no, (unsigned char *)s, 8) == 8) s[8] = 0;
    else s[0] = 0;
    for (n = (int)strlen(s); n > 0 && s[n - 1] == ' '; n--) s[n - 1] = 0;
    while (*s == ' ') memmove(s, s + 1, strlen(s));
  }
  snprintf(out, size, "%s%s%s", w[0], w[0][0] && w[1][0] ? " " : "", w[1]);
}

/* PinMAME's solenoid for the manual's coil number, 0 for none */
static int pf_solOf(int coil)
{
  if ((coil >= 1 && coil <= 16) || (coil >= 29 && coil <= 32) || coil == 51 || coil == 52 || (coil >= 54 && coil <= 57)) return coil;
  if (coil >= 33 && coil <= 36) return coil + 25;
  return coil == 44 ? 62 : 0;
}

static void pf_devices(void)
{
  static const char *const bank[6] = { "", "L", "BL", "CL", "TL", "F" };
  INT32 rec[PF_NLAMPREC * 6], count = 0;
  char name[48], no[16];
  UINT8 lamped[225];
  int i;

  /* where this release keeps its tables (0 when they cannot be had: the reads below then fail) */
  if (!pf_pinmame_tables(&pf_wordsAt, &pf_coilRec, &pf_lampRec)) pf_wordsAt = pf_coilRec = pf_lampRec = 0;

  /* switches: the program's inputs, by the manual's numbers */
  for (i = 0; i < PF_SWITCHES; i++) {
    const int sw = pf_swNo[i];
    if (!sw) continue;
    cgc_devices_add(CGC_DEV_SWITCH, sw, NULL, pf_pinmame_switch_name(i), "program switch %d%s%s%s", i,
      i >= 64 ? " (the cabinet's GPIO matrix)" : "", pf_opto[i] ? "; opto: closed while something blocks it" : "",
      sw == 67 ? "; closed at rest (the door shut)" : sw == 18 || sw == 19 ? "; the briefcase's position: set by the driver's model of it (mech 0)" : "");
  }

  /* coils: the coil test's records */
  if (pf_pinmame_read_memory(pf_coilRec, (unsigned char *)rec, PF_NCOILREC * 16) == PF_NCOILREC * 16) {
    for (i = 0; i < PF_NCOILREC; i++) {
      const INT32 *r = rec + 4 * i;
      const int sol = pf_solOf(r[1]);
      if (!sol) { pf_log("the device list: the coil test is not where 1.02 has it"); break; }
      pf_words(r[2], r[3], name, sizeof(name));
      snprintf(no, sizeof(no), "%d", (int)r[1]);
      if (sol >= 51 && sol <= 57)
        cgc_devices_add(CGC_DEV_COIL, sol, NULL, name, "coil %d; on the program's lamp output %d (manual ID F%d)", (int)r[1],
          sol == 51 ? 91 : sol == 52 ? 90 : sol == 57 ? 89 : sol + 19, sol == 51 ? 14 : sol == 52 ? 13 : sol == 57 ? 18 : sol - 39);
      else
        cgc_devices_add(sol == 62 ? CGC_DEV_MOTOR : CGC_DEV_COIL, sol, sol != r[1] ? no : NULL, name, "coil %d%s", (int)r[1],
          sol >= 29 && sol <= 32 ? "; also the lower flipper outputs" : "");
    }
  }
  cgc_devices_add(CGC_DEV_MOTOR, 63, NULL, "MOTOR 0", "the briefcase motor, toward FORWARD (both on: braked); position mech 0; name: the controller board's output, from the driver");
  cgc_devices_add(CGC_DEV_MOTOR, 64, NULL, "MOTOR 1", "the briefcase motor, toward the other end (both on: braked); position mech 0; name: the controller board's output, from the driver");
  cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 0, NULL, "BRIEFCASE",
    "the briefcase's position, 0-3 as its optos (18, 19) code it, met in the order 1, 0, 2, 3 along its travel; 3 is FORWARD; motors 63 / 64; name from the driver");

  /* lamps: the lamp test's records, then the outputs it has none for */
  memset(lamped, 0, sizeof(lamped));
  lamped[73] = lamped[74] = lamped[75] = lamped[89] = lamped[90] = lamped[91] = 1; /* coils 54-56, 57, 52, 51 */
  if (pf_pinmame_read_memory(pf_lampRec - 4, (unsigned char *)&count, 4) == 4 && count == PF_NLAMPREC
      && pf_pinmame_read_memory(pf_lampRec, (unsigned char *)rec, sizeof(rec)) == sizeof(rec)) {
    for (i = 0; i < PF_NLAMPREC; i++) {
      const INT32 *r = rec + 6 * i;
      const int lamp = r[2] + 1;
      if (r[2] < 0 || r[2] >= 225) continue;
      lamped[r[2]] = 1;
      pf_words(r[0], r[1], name, sizeof(name));
      if (r[5] >= 1 && r[5] <= 5) snprintf(no, sizeof(no), "%s%02d", bank[r[5]], (int)r[3]);
      else no[0] = 0;
      cgc_devices_add(CGC_DEV_LAMP, lamp, no, name, "program output %d; %s%s", (int)r[2],
        (lamp >= 121 && lamp <= 168) || (lamp >= 193 && lamp <= 223) ? "level: as the program sends it" : "level: its on-time (dithered)",
        r[5] == 5 ? "; a flasher" : "");
    }
  } else
    pf_log("the device list: the lamp test is not where 1.02 has it");
  for (i = 0; i < 225; i++)
    if (!lamped[i])
      cgc_devices_add(CGC_DEV_LAMP, i + 1, NULL, "", "program output %d; not in the program's lamp test (PF_LAMPS.md: unconfirmed)%s", i,
        i == 207 ? "; the attract and game drive it" : i >= 216 && i <= 218 ? (i == 216 ? "; an RGB light's red, driven by the attract and game" :
        i == 217 ? "; an RGB light's green, driven by the attract and game" : "; an RGB light's blue, driven by the attract and game") : "");
  for (i = 0; i < 28; i++) {
    snprintf(name, sizeof(name), "DISPLAY %d COMMA %d", i / 7 + 1, i % 7 + 1);
    cgc_devices_add(CGC_DEV_LAMP, 226 + i, NULL, name, "the comma of score display %d's digit %d of 7, counted from the left; name from the driver", i / 7 + 1, i % 7 + 1);
  }
  cgc_devices_write(Machine->gamedrv->name, pf_log);
}

static INTERRUPT_GEN(cgcpf_vblank)
{
  char reason[128];
  if (locals.running) {
    if (!locals.listed) { locals.listed = 1; if (cgc_devices_wanted()) pf_devices(); }
    pf_sync_frame();
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "Pulp Fiction: the game program stopped: %s", reason);
      pf_log(reason);
    }
  }
  core_updateSw(0); /* the flippers are the game's own (FLIP_SOL): pf_sync_switches_coils */
}

/* the core reads every solenoid here (GEN_CGC), as a level of 0-255 */
static int pf_getSol(int solNo)
{
  UINT8 sol[CORE_MAXSOL + 1];
  if (solNo < 1 || solNo > CORE_MAXSOL || !locals.running) return 0;
  pf_coils(sol);
  /* 45-48, the flippers as a table's script is told them (sLLFlipper, sLRFlipper): the core asks the driver for these
     too. On while either of the flipper's coils is, and over the gap between them (pf_flipper) */
  if (solNo >= sLRFlipPow && solNo <= sLLFlip) {
    const int first = solNo >= sLLFlipPow ? 31 : 29;
    return sol[first] || sol[first + 1] || ((coreGlobals.solenoids2 >> (solNo - sLRFlipPow)) & 1) ? 255 : 0;
  }
  return sol[solNo] ? 255 : 0;
}
static int pf_getMech(int mechNo) { return mechNo == 0 ? locals.mech : 0; }

static core_tLCDLayout pf_disp[] = {
  { 0,  0,  0, 7, CORE_SEG16S }, { 0, 16,  7, 7, CORE_SEG16S },
  { 4,  0, 14, 7, CORE_SEG16S }, { 4, 16, 21, 7, CORE_SEG16S },
  { 8, 10, 28, 2, CORE_SEG16S }, { 8, 18, 30, 2, CORE_SEG16S }, /* credits, ball */
  { 0 }
};

/*-------------------------------------------------
/  sound: /dev/dsp's 16-bit stereo through a FIFO that starts playing once 1/30 s is waiting
/-------------------------------------------------*/
#define PF_FIFO 16384 /* stereo frames */
static struct { INT16 s[2 * PF_FIFO]; int head, count, primed; INT16 last[2]; int low, looked; } fifo;

/* Not VPMU's: here the game runs by the wall clock (src/cgc/cgc_native.cpp), so sound piles up while a host
   holds the machine (a table's loading, a pause) and would stay late from then on. Once a second, what
   was never needed in it beyond the starting mark is left out */
static void pf_catch_up(int length, int mark)
{
  if (!fifo.looked || fifo.count < fifo.low) fifo.low = fifo.count;
  fifo.looked += length;
  if (fifo.looked < 30 * mark) return;
  fifo.looked = 0;
  if (fifo.low <= 3 * mark) return;
  fifo.head = (fifo.head + fifo.low - mark) % PF_FIFO;
  fifo.count -= fifo.low - mark;
}

static void pf_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  const int mark = (int)(locals.audioRate ? locals.audioRate : PF_AUDIO_RATE) / 30;
  int i;
  (void)num;
  while (locals.running && fifo.count < PF_FIFO) {
    const int room = PF_FIFO - fifo.count, want = room > 1024 ? 1024 : room;
    const int n = (int)pf_pinmame_audio(tmp, want);
    for (i = 0; i < n; i++) {
      const int at = (fifo.head + fifo.count + i) % PF_FIFO;
      fifo.s[2 * at] = tmp[2 * i];
      fifo.s[2 * at + 1] = tmp[2 * i + 1];
    }
    fifo.count += n;
    if (n < want) break;
  }
  if (!fifo.primed && fifo.count >= length + mark) fifo.primed = 1;
  for (i = 0; i < length; i++) {
    if (fifo.primed && fifo.count) {
      fifo.last[0] = fifo.s[2 * fifo.head];
      fifo.last[1] = fifo.s[2 * fifo.head + 1];
      fifo.head = (fifo.head + 1) % PF_FIFO;
      fifo.count--;
    } else if (fifo.primed)
      fifo.primed = 0;
    buffer[0][i] = fifo.last[0];
    buffer[1][i] = fifo.last[1];
  }
  pf_catch_up(length, mark);
}

static int pf_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Pulp Fiction Left", "Pulp Fiction Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  pf_stream = stream_init_multi(2, names, vol, PF_AUDIO_RATE, 0, pf_snd_update);
  return pf_stream < 0;
}

static void pf_sh_stop(void) { pf_stream = -1; }

static struct CustomSound_interface pf_sndInt = { pf_sh_start, pf_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int pf_run(int cycles)
{
  if (locals.running) pf_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int pf_find_set(char *path, int size)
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

/* Before the ROMs are loaded (common.c): a set that is on no ROM path is made from its maker's own installer, once.
   Another set than those with an installer is left alone, and so is one without the file */
void cgc_prepare_set(void)
{
  char path[1024], message[1200];
  int i, n = osd_get_path_count(FILETYPE_ROM);
  if (!cgc_native_has_installer(Machine->gamedrv->name) || pf_find_set(path, sizeof(path))) return;
  for (i = 0; i < n; i++) {
    if (osd_get_path_info(FILETYPE_ROM, i, "") != PATH_IS_DIRECTORY || !osd_get_full_path(FILETYPE_ROM, i, "", path, sizeof(path))) continue;
    if (!cgc_native_from_installer(path, Machine->gamedrv->name, message, sizeof(message))) continue;
    osd_display_loading_rom_message(message, NULL);
    return;
  }
}

/* The game's memory, for libpinmame's memory maps and PinmameReadMainCPUMemory: the game program's
   variables are in the subsystem's memory, not CPU 0's (core_readMemoryHook). 0x1000-0x101f is the
   game state the program keeps in a block that moves (src/cgc/cgc_pinmame.cpp) */
static int pf_readMemory(UINT32 address, UINT8 *buffer, int size)
{
  return size > 0 ? (int)pf_pinmame_read_memory(address, buffer, (unsigned)size) : 0;
}

#define PF_MAXFILES 64

static MACHINE_INIT(cgcpf)
{
  static cgc_file files[PF_MAXFILES];
  static char set[1024];
  unsigned count = 0;
  const struct RomModule *region, *rom;
  char error[256];
  int i;

  memset(&locals, 0, sizeof(locals));
  memset(&fifo, 0, sizeof(fifo));
  locals.mech = -1;
  /* the displays' 32 digits of 16 segments: LEDs, lit steadily (pf_sync_segments) */
  coreGlobals.nAlphaSegs = 32 * 16;
  core_set_pwm_output_led_vfd(CORE_MODOUT_SEG0, 32 * 16, FALSE, 1.0f);

  /* the small files, loaded as ROMs: each named by its path, root/ for the root of the filesystem */
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < PF_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(pf_log);
  if (!pf_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "Pulp Fiction: the set %s (folder or zip) is not on the ROM path", Machine->gamedrv->name);
    pf_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  pf_log(set);
  if (!pf_pinmame_start(files, count, set, pf_framValid ? pf_fram : NULL, pf_framValid ? PF_FRAM_SIZE : 0, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "Pulp Fiction: the game program does not start: %s", error);
    pf_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = pf_run;
  core_readMemoryHook = pf_readMemory;
  /* PinMAME's switches start as the machine's rest: empty, the coin door shut */
  for (i = 0; i < 128; i++) locals.indexOf[i] = -1;
  for (i = 0; i < PF_SWITCHES; i++) {
    const int no = pf_swNo[i];
    int closed;
    if (!no) continue;
    locals.indexOf[no] = i;
    closed = pf_pinmame_switch_closed(i);
    locals.swState[i] = (UINT8)(pf_opto[i] ? !closed : closed);
    core_setSw(no, locals.swState[i]);
  }
  for (i = 0; i < PF_SWITCHES; i++) if (pf_swNo[i]) { locals.swSeen[i] = pf_swChanges[pf_swNo[i]]; locals.swAgain[i] = 0; }
  core_swChangedHook = pf_swChanged;
  coreGlobals.nLamps = PF_LAMPS;
  coreGlobals.nSolenoids = CORE_MAXSOL;
  coreGlobals.nGI = 0;
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  pf_log("the machine runs");
}

static MACHINE_STOP(cgcpf)
{
  if (locals.running && pf_pinmame_fram(pf_fram, sizeof(pf_fram)) == PF_FRAM_SIZE) pf_framValid = 1;
  locals.running = 0;
  cgc_title_run = NULL;
  core_swChangedHook = NULL;
  cgc_pinmame_stop();
  core_readMemoryHook = NULL; /* after the stop: a read meanwhile finds no machine and gets nothing */
}

/* the FRAM: 8 KB, as the game keeps it (settings, audits, high scores) */
static NVRAM_HANDLER(cgcpf)
{
  if (read_or_write) {
    if (file && pf_framValid) mame_fwrite(file, pf_fram, PF_FRAM_SIZE);
    return;
  }
  pf_framValid = file && mame_fread(file, pf_fram, PF_FRAM_SIZE) == PF_FRAM_SIZE;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgcpf_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgcpf_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

MACHINE_DRIVER_START(cgcpf)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(cgcpf, NULL, cgcpf)
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ)
  MDRV_CPU_MEMORY(cgcpf_readmem, cgcpf_writemem)
  MDRV_CPU_VBLANK_INT(cgcpf_vblank, 1)
  MDRV_CPU_PERIODIC_INT(cgcpf_io, PF_IO_HZ)
  MDRV_NVRAM_HANDLER(cgcpf)
  MDRV_SWITCH_UPDATE(cgcpf)
  MDRV_SWITCH_CONV(pf_sw2m, pf_m2sw)
  MDRV_LAMP_CONV(pf_lamp2m, pf_m2lamp)
  MDRV_SOUND_ADD(CUSTOM, pf_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the game
/-------------------------------------------------*/
INPUT_PORTS_START(pulpf)
  CORE_PORTS
  PF_COMPORTS
INPUT_PORTS_END

#define PF_LAMPCOLS (((PF_LAMPS) + 7) / 8 - CORE_CUSTLAMPCOL)
static core_tGameData pulpfGameData = {
  GEN_CGC, pf_disp,
  { FLIP_SOL(FLIP_L), 0, PF_LAMPCOLS, PF_NCUSTSOLS, 0, 0, 0, 0, pf_getSol, NULL, pf_getMech }
};
static void init_pulpf(void) { core_gameData = &pulpfGameData; }

/*-------------------------------------------------------------------
/ Pulp Fiction (Chicago Gaming, 2020) - software 1.02 (RV1_0_2, Aug 18 2024)
/ The set is the program, its PRU firmware, the libraries it loads and its sound banks, each under
/ root/ at its path on the BeagleBone (scripts/cgc/make_pf_romset.py): the folder pulpf_102/ or
/ pulpf_102.zip. The ROMs are the small files; the subsystem maps the sound banks from the set
/-------------------------------------------------------------------*/
ROM_START(pulpf_102)
  ROM_REGION(0x00504000, REGION_USER1, 0)
    ROM_LOAD("root/home/ubuntu/pin/pin", 0x00000000, 0x000ddbd2, CRC(e7471b43) SHA1(56e3d8ba1ee6b169aba88bea2ea9d4b92316a12d))
    ROM_LOAD("root/home/ubuntu/pin/pru_spi.bin", 0x000de000, 0x00000264, CRC(911c0f2e) SHA1(68542b4d26e92ff5194c41fefb7fce9d6ffa5132))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x000df000, 0x00017d28, CRC(202cad9e) SHA1(a5b76825ebff18afe55cfd0021cd2bf470b049cd))
    ROM_LOAD("root/etc/ld.so.cache", 0x000f7000, 0x000090a1, CRC(ef81a9fa) SHA1(efe791681ce02b6f179b63d4140de40073982567))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libc.so.6", 0x00101000, 0x000d9514, CRC(68d48bdd) SHA1(4bd3922d2e2537a059a31a77a95167c8b9e4e84e))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libdl.so.2", 0x001db000, 0x00002658, CRC(c9ed76e2) SHA1(8e9e9eb3743047d34faa14d20d3443b3d2827738))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libgcc_s.so.1", 0x001de000, 0x000196b8, CRC(d63fa165) SHA1(44ddcf7c42627cdcbeaa6da08d5f39abbc98fe74))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libm.so.6", 0x001f8000, 0x00061650, CRC(638ebb19) SHA1(1b33b0bc7bd3bb53b03d2719bc4e88b1951f4ffb))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libpthread.so.0", 0x0025a000, 0x00018915, CRC(873e8465) SHA1(9b532f7b6a0132731c08213c0f5dadafbb66ac3a))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/librt.so.1", 0x00273000, 0x00005810, CRC(57da9db9) SHA1(0c83ea0e28eafb285b7ca8c9c5a8b40577249baa))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libFLAC.so.8", 0x00279000, 0x00035c38, CRC(ef5a2d39) SHA1(73dd947cfa040e43bd443123bec6b5eb4ecf83d2))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libSDL_mixer-1.2.so.0", 0x002af000, 0x0001f1ac, CRC(7390d524) SHA1(5d3e9712e01fa09fb04e9562d03a67e7744df5ff))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libasound.so.2", 0x002cf000, 0x0008e948, CRC(461889b2) SHA1(817407832b62e5b3175b4dd19ae8a297cfec6b02))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libdrm.so.2", 0x0035e000, 0x0000760c, CRC(aaaf24af) SHA1(d682feca41fca0dd598a0f0da37102714ff4d866))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libmad.so.0", 0x00366000, 0x000135c0, CRC(e80ddfec) SHA1(1a6281fdd0e7570ff48cc28003c199688c6bbdb1))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libmikmod.so.2", 0x0037a000, 0x000340e8, CRC(e59a373c) SHA1(819ef5b9a4f17c7fc9212199d59c2dc6ff49d3b6))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libogg.so.0", 0x003af000, 0x000045d4, CRC(f5ce7271) SHA1(3614394e61d4e5c8b8876231971b5d57c3c4dc1e))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbis.so.0", 0x003b4000, 0x00021650, CRC(f554b480) SHA1(336025bee109790364ce61da81277e99c65a0934))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbisfile.so.3", 0x003d6000, 0x00005664, CRC(0aa139de) SHA1(8391901fb136a2e66019f58580a85f8c67fa5a83))
    ROM_LOAD("root/usr/local/lib/libSDL-1.2.so.0", 0x003dc000, 0x0010b6b7, CRC(ceb757d3) SHA1(c453f3a77f4fab7a881fe3e0d3181dfe7bbe2854))
    ROM_LOAD("root/usr/local/lib/libz.so.1", 0x004e8000, 0x000140cc, CRC(e60c1bc1) SHA1(040bf1e6953cbec1e905c04edea1f3727246333a))
    ROM_LOAD("root/usr/share/alsa/alsa.conf", 0x004fd000, 0x000023de, CRC(24c105f6) SHA1(df6b0f489e1ccf293beb6505f0cfed87b4949748))
    ROM_LOAD("root/usr/share/alsa/cards/aliases.conf", 0x00500000, 0x0000057d, CRC(c4ee9c1a) SHA1(b246c4d11186664bc5ffc4c9403e07af3d8697b7))
    ROM_LOAD("root/usr/share/alsa/pcm/default.conf", 0x00501000, 0x000002fa, CRC(65007604) SHA1(31188f383f2e9261038458bc89ac8dd5cccbc93b))
    ROM_LOAD("root/usr/share/alsa/pcm/dmix.conf", 0x00502000, 0x000005ed, CRC(d7b5271f) SHA1(b67a9e1025b6cd80ea6797e1e1b41abd0415ccfe))
    ROM_LOAD("root/usr/share/alsa/pcm/dsnoop.conf", 0x00503000, 0x000005fc, CRC(b5b5c090) SHA1(25ca24389aa0dc00425e30b3c2954d1e3bbf1b25))
ROM_END
CORE_GAMEDEF(pulpf, 102, "Pulp Fiction (1.02)", 2020, "Chicago Gaming", cgcpf, 0)

/*-------------------------------------------------------------------
/ Pulp Fiction - software 1.04 (Nov 28 2026): a new program and, for Scorbit, its SDK
/ (/opt/scorbit/lib, found through a new /etc/ld.so.cache) and the two libraries it was linked
/ against beside it (libcrypto 1.0.0, libjansson 4); everything else is 1.02's, byte for byte. Not
/ in the set: the machine's own Scorbit keys. The program finds no network, as on a machine without
/ one. Built as 1.02's (make_pf_romset.py --set pulpf_104): pulpf_104/ or pulpf_104.zip
/-------------------------------------------------------------------*/
ROM_START(pulpf_104)
  ROM_REGION(0x01333000, REGION_USER1, 0)
    ROM_LOAD("root/home/ubuntu/pin/pin", 0x00000000, 0x000e8302, CRC(f0906d2c) SHA1(5aecca9804be06aeb0e6a30b7ae329719af03c97))
    ROM_LOAD("root/home/ubuntu/pin/pru_spi.bin", 0x000e9000, 0x00000264, CRC(911c0f2e) SHA1(68542b4d26e92ff5194c41fefb7fce9d6ffa5132))
    ROM_LOAD("root/lib/ld-linux-armhf.so.3", 0x000ea000, 0x00017d28, CRC(202cad9e) SHA1(a5b76825ebff18afe55cfd0021cd2bf470b049cd))
    ROM_LOAD("root/etc/ld.so.cache", 0x00102000, 0x000091f9, CRC(7dac98f9) SHA1(51608237da1ed7955cd30d25a1c3b4de32491e15))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libc.so.6", 0x0010c000, 0x000d9514, CRC(68d48bdd) SHA1(4bd3922d2e2537a059a31a77a95167c8b9e4e84e))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libdl.so.2", 0x001e6000, 0x00002658, CRC(c9ed76e2) SHA1(8e9e9eb3743047d34faa14d20d3443b3d2827738))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libgcc_s.so.1", 0x001e9000, 0x000196b8, CRC(d63fa165) SHA1(44ddcf7c42627cdcbeaa6da08d5f39abbc98fe74))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libm.so.6", 0x00203000, 0x00061650, CRC(638ebb19) SHA1(1b33b0bc7bd3bb53b03d2719bc4e88b1951f4ffb))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libpthread.so.0", 0x00265000, 0x00018915, CRC(873e8465) SHA1(9b532f7b6a0132731c08213c0f5dadafbb66ac3a))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/librt.so.1", 0x0027e000, 0x00005810, CRC(57da9db9) SHA1(0c83ea0e28eafb285b7ca8c9c5a8b40577249baa))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libFLAC.so.8", 0x00284000, 0x00035c38, CRC(ef5a2d39) SHA1(73dd947cfa040e43bd443123bec6b5eb4ecf83d2))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libSDL_mixer-1.2.so.0", 0x002ba000, 0x0001f1ac, CRC(7390d524) SHA1(5d3e9712e01fa09fb04e9562d03a67e7744df5ff))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libasound.so.2", 0x002da000, 0x0008e948, CRC(461889b2) SHA1(817407832b62e5b3175b4dd19ae8a297cfec6b02))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libdrm.so.2", 0x00369000, 0x0000760c, CRC(aaaf24af) SHA1(d682feca41fca0dd598a0f0da37102714ff4d866))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libmad.so.0", 0x00371000, 0x000135c0, CRC(e80ddfec) SHA1(1a6281fdd0e7570ff48cc28003c199688c6bbdb1))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libmikmod.so.2", 0x00385000, 0x000340e8, CRC(e59a373c) SHA1(819ef5b9a4f17c7fc9212199d59c2dc6ff49d3b6))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libogg.so.0", 0x003ba000, 0x000045d4, CRC(f5ce7271) SHA1(3614394e61d4e5c8b8876231971b5d57c3c4dc1e))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbis.so.0", 0x003bf000, 0x00021650, CRC(f554b480) SHA1(336025bee109790364ce61da81277e99c65a0934))
    ROM_LOAD("root/usr/lib/arm-linux-gnueabihf/libvorbisfile.so.3", 0x003e1000, 0x00005664, CRC(0aa139de) SHA1(8391901fb136a2e66019f58580a85f8c67fa5a83))
    ROM_LOAD("root/usr/local/lib/libSDL-1.2.so.0", 0x003e7000, 0x0010b6b7, CRC(ceb757d3) SHA1(c453f3a77f4fab7a881fe3e0d3181dfe7bbe2854))
    ROM_LOAD("root/usr/local/lib/libz.so.1", 0x004f3000, 0x000140cc, CRC(e60c1bc1) SHA1(040bf1e6953cbec1e905c04edea1f3727246333a))
    ROM_LOAD("root/usr/share/alsa/alsa.conf", 0x00508000, 0x000023de, CRC(24c105f6) SHA1(df6b0f489e1ccf293beb6505f0cfed87b4949748))
    ROM_LOAD("root/usr/share/alsa/cards/aliases.conf", 0x0050b000, 0x0000057d, CRC(c4ee9c1a) SHA1(b246c4d11186664bc5ffc4c9403e07af3d8697b7))
    ROM_LOAD("root/usr/share/alsa/pcm/default.conf", 0x0050c000, 0x000002fa, CRC(65007604) SHA1(31188f383f2e9261038458bc89ac8dd5cccbc93b))
    ROM_LOAD("root/usr/share/alsa/pcm/dmix.conf", 0x0050d000, 0x000005ed, CRC(d7b5271f) SHA1(b67a9e1025b6cd80ea6797e1e1b41abd0415ccfe))
    ROM_LOAD("root/usr/share/alsa/pcm/dsnoop.conf", 0x0050e000, 0x000005fc, CRC(b5b5c090) SHA1(25ca24389aa0dc00425e30b3c2954d1e3bbf1b25))
    ROM_LOAD("root/lib/arm-linux-gnueabihf/libcrypto.so.1.0.0", 0x0050f000, 0x00104710, CRC(2c59653f) SHA1(63646d4eb2e030ce952a3cb3a237abfcc96f4cdc))
    ROM_LOAD("root/opt/scorbit/lib/libscorbit_sdk.so.2", 0x00614000, 0x00cef844, CRC(d2ff3b49) SHA1(5811644c2a10d00913ba7c82dbda04980dbbcf96))
    ROM_LOAD("root/usr/local/lib/libjansson.so.4", 0x01304000, 0x0002ebe8, CRC(d74373c3) SHA1(34801c32b53f6088881d36423986bc70f2965310))
ROM_END
CORE_CLONEDEF(pulpf, 104, 102, "Pulp Fiction (1.04)", 2026, "Chicago Gaming", cgcpf, 0)

#endif /* HAS_CGC */
