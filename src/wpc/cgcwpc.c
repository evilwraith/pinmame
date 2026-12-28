// license:BSD-3-Clause

/************************************************************************************************
  Chicago Gaming Company: the WPC remakes - Medieval Madness (2015-2020), Attack From Mars (2017),
  Monster Bash (2018)

  Each runs `emumm` on a BeagleBone Black with CGC's cape: Steve Ellenoff's WPC-95 emulator (ARMv7
  Linux, Debian 7.5, glibc 2.13, SDL 1.2) in which a 6809 runs the stock Williams ROM (MM 1.0, AFM
  1.1, MB 1.06b), with Chicago Gaming's colour DMD, operator menus and sound (pre-rendered DCS
  samples) on top. It drives the cape itself through /dev/mem: the controller board's PIC (the
  playfield's switches, lamps, coils) and the SPI FRAM on McSPI0, the cabinet's switches on a GPIO bus.
  It runs in src/cgc (dynarmic under Linux emulated at the system-call level) with its own libraries
  from the set and the cape modelled in src/cgc/cgc_wpc.cpp.

  PinMAME numbers are the Williams game's, as PinMAME's own WPC-95 driver has them (wpc.c), and so
  are the outputs' timings: the driver reads the WPC state the program keeps (its `emuio` block, the
  latched lamp columns and solenoid registers the ROM wrote; its 6809's memory, CPU1Memory) once a
  millisecond and hands it to the core as wpc.c does - the lamp matrix strobed a column a
  millisecond, the solenoid registers as written, GameOn (31) from the ROM's fast flip byte. The GI
  is the remake's own reading of the ROM's triac writes (sam_triac_get_level, 0-8). Switches go the
  other way, raw (as the ROM reads them, the optos inverted as PinMAME's WPC games have them): the
  board model answers the PIC's packets and the cabinet bus with what makes the program's input code
  store them.

  The display: the colour DMD as the remake's LCD shows it (CORE_VIDEO): the program draws the 128x32
  dots 10 pixels apart, 1280x320 at row 150 of its 1280x768 DRM picture, as Cactus Canyon's engine does.

  The cabinet keys are WPC's: coins 1-4 (5, 6, 3, 4), Escape 7, Down 8, Up 9, Enter 0, the coin door
  End, Tilt Insert, Slam Tilt Home.

  AFM's saucer LEDs are lamps 91-98 and 101-108 and its gates and diverter also solenoids 51-53, as in
  PinMAME's afm (the LEDs' register matches it shift for shift).

  Not done: the remake's own extra outputs (shaker, knocker, RGB) beyond the Williams ones.
************************************************************************************************/

#include "driver.h"
#include "core.h"
#include "cpuintrf.h"
#include "usrintrf.h"
#include "cgc.h"
#include "mech.h"
#include "../cgc/cgc_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_CGC

#define WR_AUDIO_RATE 48000
#define WR_LCD_W 1280 /* the program's DRM picture */
#define WR_LCD_H 768
#define WR_TOP 150     /* the DMD in it: 128x32 dots 10 pixels apart, from row WR_TOP */
#define WR_H 320

/* A build: the program's tables and state as its symbols place them */
typedef struct {
  const char *title;      /* for messages */
  cgc_wpc_title wpc;      /* the board's (cgc_wpc.cpp) */
  UINT32 emuio;           /* the WPC state block: 1-8 the lamp columns, 9-13 the solenoid registers, 0x11-0x18 the switch columns, 0x19-0x1a the system switches */
  UINT32 cpuMemory;       /* the 6809's 64 KB (CPU1Memory): its RAM, the registers as last written */
  UINT32 gi, giStride;    /* the GI strings' levels (0-8): sam_triac_get_level */
  UINT16 fastFlip;        /* the ROM's fast flip byte, as wpc_set_fastflip_addr has it */
  int top, height;        /* the DMD band in the DRM picture */
  UINT32 saucer;          /* AFM: the board's command queue (g_iocq), which keeps the saucer LEDs' shift register; 0 for none */
  void (*outputs)(void);  /* the game's own output types, as wpc.c sets them up */
} wr_build;

#define WR_EMUIO_SIZE 0x1b
#define WR_GI 5

static const wr_build *wr_cur;

static struct {
  int running, warned;
  UINT8 emuio[WR_EMUIO_SIZE]; /* as last read */
  UINT8 sol[4], solFlip, gpio; /* the registers as last handed to the core */
  UINT8 solAcc[4];            /* WPC_SOLENOID1-4, ORed since the last smoothing (wpc.c's wpc_data) */
  int strobe, frames;
  UINT16 leds, ledsStable;    /* AFM's saucer LEDs: as the board has them, and once they hold still */
  int ledsSince;              /* milliseconds since they last changed */
  unsigned audioRate;
  unsigned shown;
  UINT32 drawn;               /* the picture drawn last (core_video_key) */
} locals;

static UINT8 wr_fram[WPC_REMAKE_FRAM_SIZE];
static int wr_framValid;

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char *format, ...);
static void wr_log(const char *line) { libpinmame_log_info("%s: %s", wr_cur ? wr_cur->title : "CGC WPC", line); }
#else
static void wr_log(const char *line) { logerror("%s: %s\n", wr_cur ? wr_cur->title : "CGC WPC", line); }
#endif

static int wr_read(UINT32 address, void *dst, unsigned size)
{
  return cgc_pinmame_read_memory(address, (unsigned char *)dst, size) == size;
}

/*-------------------------------------------------
/  switches: WPC's (1-8 the coin door, 11-88 the matrix, 111-118 the flipper switches), raw to the
/  board: as the ROM reads them
/-------------------------------------------------*/
static int wr_sw2m(int no) { return (no / 10) * 8 + (no % 10 - 1); } /* as wpc.c's */
static int wr_m2sw(int col, int row) { return col * 10 + row + 1; }

#define WR_COMPORTS \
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

static SWITCH_UPDATE(cgcwpc)
{
  if (!inports) return;
  CORE_SETKEYSW(inports[CORE_COREINPORT], 0xff, CORE_COINDOORSWCOL);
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

/* The raw matrix (swMatrix holds a switch's value XOR its inversion, which is what the ROM reads, as
   wpc.c hands it over): columns 1-8, the coin door (column 0) and the flipper switches (column 11) */
static void wr_sync_switches(void)
{
  UINT8 matrix[8], system[2];
  int c;
  for (c = 0; c < 8; c++) matrix[c] = coreGlobals.swMatrix[1 + c];
  system[0] = coreGlobals.swMatrix[CORE_COINDOORSWCOL];
  system[1] = coreGlobals.swMatrix[CORE_FLIPPERSWCOL];
  /* each cabinet flipper button closes two switches on a machine with upper flippers: a table without
     them never sets 116 and 118 (WPC.VBS), and the ROM then reports F6 and F8 */
  if (system[1] & 0x02) system[1] |= 0x20;
  if (system[1] & 0x08) system[1] |= 0x80;
  wpc_pinmame_set_switches(matrix, system);
}

/*-------------------------------------------------
/  the outputs, as wpc.c drives them from the ROM's register writes
/-------------------------------------------------*/

/* AFM's saucer: 16 LEDs on a shift register the ROM clocks on coil 37 (C37) with the data on 38 (C38),
   a shift a step of its patterns and, as it clears them, faster than a millisecond: more than a
   millisecond's look at the coils can see. emumm catches every clock (afm_led, from each write of
   WPC_SOLENOID1), queues the bit for its own board and keeps the register as the board has it
   (big_saucer_process: g_iocq + 0x34, the newest bit in bit 0, the queue of bits not sent yet at +0x1f,
   their count at +0x30). The LEDs are that register, the queued bits shifted in, as PinMAME's afm has
   them (its lamps 91-98, 101-108: tmpLampMatrix 8 and 9; on its physical outputs at each change, in its
   binary lamps once they have held still for 8 ms, as afm.c waits for them to settle). The remake's
   saucer is RGB: a set bit is queued as the colour the operator chose, 0 only for off */
#define WR_LEDS_SETTLE 8
static void wr_sync_saucer(void)
{
  UINT8 q[0x38];
  INT32 n;
  UINT32 reg;
  UINT16 leds;
  int i;
  if (!wr_read(wr_cur->saucer, q, sizeof(q))) return;
  memcpy(&n, q + 0x30, 4);
  memcpy(&reg, q + 0x34, 4);
  for (i = 0; i < n && i < 16; i++) reg = (reg << 1) | (q[0x1f + i] != 0);
  leds = (UINT16)reg;
  if (leds != locals.leds) {
    core_write_pwm_output_8b(CORE_MODOUT_LAMP0 + 8 * 8, (UINT8)(leds & 0xff));
    core_write_pwm_output_8b(CORE_MODOUT_LAMP0 + 9 * 8, (UINT8)(leds >> 8));
    locals.leds = leds;
    locals.ledsSince = 0;
  }
  else if (locals.ledsSince < WR_LEDS_SETTLE && ++locals.ledsSince == WR_LEDS_SETTLE)
    locals.ledsStable = leds;
}

static void wr_sync_outputs(void)
{
  const UINT8 *e = locals.emuio;
  UINT8 sol[4], solFlip, gi = 0, ff = 0;
  int k;
  if (!wr_read(wr_cur->emuio, locals.emuio, WR_EMUIO_SIZE)) return;
  /* emuio 9-13: WPC_SOLENOID2 (1-8), 4 (9-16), 3 (17-24), then SOLENOID1's low nibble (25-28) and
     high nibble (37-40, WPC-95's extra outputs) around WPC_FLIPPERCOIL95 (the flipper coils) */
  sol[0] = (e[12] & 0x0f) | (e[13] & 0xf0); /* WPC_SOLENOID1 */
  sol[1] = e[9];                            /* WPC_SOLENOID2 */
  sol[2] = e[11];                           /* WPC_SOLENOID3 */
  sol[3] = e[10];                           /* WPC_SOLENOID4 */
  solFlip = (UINT8)((e[12] >> 4) | ((e[13] & 0x0f) << 4));
  if (sol[0] != locals.sol[0]) {
    core_write_masked_pwm_output_8b(CORE_MODOUT_SOL0 + 25 - 1, sol[0], 0x0F);
    core_write_masked_pwm_output_8b(CORE_MODOUT_SOL0 + 33 - 1, sol[0], 0xF0);
  }
  if (sol[1] != locals.sol[1]) core_write_pwm_output_8b(CORE_MODOUT_SOL0, sol[1]);
  if (sol[2] != locals.sol[2]) core_write_pwm_output_8b(CORE_MODOUT_SOL0 + 17 - 1, sol[2]);
  if (sol[3] != locals.sol[3]) core_write_pwm_output_8b(CORE_MODOUT_SOL0 + 9 - 1, sol[3]);
  memcpy(locals.sol, sol, 4);
  coreGlobals.pulsedSolState = ((UINT32)sol[0] << 24) | ((UINT32)sol[2] << 16) | ((UINT32)sol[3] << 8) | sol[1];
  for (k = 0; k < 4; k++) locals.solAcc[k] |= sol[k];
  if (solFlip != locals.solFlip) {
    core_write_pwm_output(CORE_MODOUT_SOL0 + 45 - 1, 4, solFlip);
    core_write_pwm_output(CORE_MODOUT_SOL0 + 33 - 1, 4, solFlip >> 4);
    locals.solFlip = solFlip;
  }
  coreGlobals.solenoids2 = (coreGlobals.solenoids2 & 0xffffff00) | solFlip;
  /* GameOn and J111 (29-31): the GI register's top bits, the fast flip byte (wpc.c) */
  if (wr_read(wr_cur->cpuMemory + 0x3fe6, &gi, 1) && (wr_cur->fastFlip == 0 || wr_read(wr_cur->cpuMemory + wr_cur->fastFlip, &ff, 1))) {
    const UINT8 gpio = (UINT8)(((gi >> 5) & 3) | (wr_cur->fastFlip ? (ff > 0) << 2 : (gi >> 5) & 4));
    if (gpio != locals.gpio) core_write_pwm_output(CORE_MODOUT_SOL0 + 29 - 1, 3, gpio);
    locals.gpio = gpio;
  }
  if (wr_cur->saucer) wr_sync_saucer();
  /* the lamp matrix, a column a millisecond as the ROM strobes it (emumm keeps each column's rows) */
  core_write_pwm_output_lamp_matrix(CORE_MODOUT_LAMP0, (UINT8)(1u << locals.strobe), e[1 + locals.strobe], 8);
  locals.strobe = (locals.strobe + 1) & 7;
}

/* Once a frame, as wpc.c's interface update: the smoothed solenoids every 4 frames, the lamps every 2,
   GameOn, the GI */
#define WR_SOLSMOOTH 4
#define WR_LAMPSMOOTH 2
static void wr_sync_frame(void)
{
  UINT8 levels[WR_GI];
  int n;
  locals.frames++;
  if (locals.frames % WR_SOLSMOOTH == 0) {
    coreGlobals.solenoids = ((UINT32)locals.solAcc[0] << 24) | ((UINT32)locals.solAcc[2] << 16) | ((UINT32)locals.solAcc[3] << 8) | locals.solAcc[1];
    memcpy(locals.solAcc, locals.sol, 4);
  }
  coreGlobals.solenoids2 = (coreGlobals.solenoids2 & ~0x0700u) | ((UINT32)locals.gpio << 8);
  if (locals.frames % WR_LAMPSMOOTH == 0) {
    if (!(options.usemodsol & (CORE_MODOUT_ENABLE_PHYSOUT_LAMPS | CORE_MODOUT_FORCE_ON))) {
      /* the binary lamps: each column as emumm keeps it */
      for (n = 0; n < 8; n++) coreGlobals.tmpLampMatrix[n] |= locals.emuio[1 + n];
    }
    if (wr_cur->saucer) {
      coreGlobals.tmpLampMatrix[8] = (UINT8)(locals.ledsStable & 0xff);
      coreGlobals.tmpLampMatrix[9] = (UINT8)(locals.ledsStable >> 8);
    }
    memcpy((void *)coreGlobals.lampMatrix, (void *)coreGlobals.tmpLampMatrix, sizeof(coreGlobals.tmpLampMatrix));
    memset((void *)coreGlobals.tmpLampMatrix, 0, sizeof(coreGlobals.tmpLampMatrix));
  }
  for (n = 0; n < WR_GI; n++) {
    INT32 level = 0;
    if (!wr_read(wr_cur->gi + n * wr_cur->giStride, &level, 4) || level < 0) level = 0;
    if (level > 8) level = 8;
    levels[n] = (UINT8)level;
    coreGlobals.gi[n] = levels[n];
    coreGlobals.physicOutputState[CORE_MODOUT_GI0 + n].value = level / 8.0f;
  }
}

/*-------------------------------------------------
/  the I/O: switches in and outputs out every millisecond, the frame's outputs once a frame
/-------------------------------------------------*/
#define WR_IO_HZ 1000

static INTERRUPT_GEN(cgcwpc_io)
{
  if (!locals.running) return;
  wr_sync_switches();
  wr_sync_outputs();
}

static INTERRUPT_GEN(cgcwpc_vblank)
{
  char reason[128];
  if (locals.running) {
    wr_sync_frame();
    if (!locals.warned && !cgc_pinmame_running(reason, sizeof(reason))) {
      locals.warned = 1;
      usrintf_showmessage_secs(30, "%s: the game program stopped: %s", wr_cur->title, reason);
      wr_log(reason);
    }
  }
  core_updateSw(core_getSol(31));
}

/*-------------------------------------------------
/  the display: the DMD band of the program's DRM picture, fetched when it has shown a new one
/-------------------------------------------------*/
static PINMAME_VIDEO_UPDATE(wr_video)
{
  static UINT8 lcd[WR_LCD_W * WR_LCD_H * 4];
  static int have;
  const int top = wr_cur ? wr_cur->top : 0, height = layout->start;
  const UINT8 *bgra = lcd + (size_t)top * WR_LCD_W * 4;
  unsigned w = WR_LCD_W, h = WR_LCD_H, shown;
  int x, y;
  (void)cliprect;
  shown = wpc_pinmame_display(NULL, NULL, NULL);
  if (locals.running && shown && shown != locals.shown && wpc_pinmame_display(lcd, &w, &h) && w == WR_LCD_W && h == WR_LCD_H) {
    locals.shown = shown;
    have = 1;
  }
  if (core_video_key(&locals.drawn, have ? locals.shown : 0) && CORE_VIDEO_KEEP_UNCHANGED) return; /* the same picture: hosts skip it */
  if (!have) {
    struct rectangle r;
    r.min_x = layout->left; r.max_x = layout->left + WR_LCD_W - 1;
    r.min_y = layout->top; r.max_y = layout->top + height - 1;
    fillbitmap(bitmap, 0, &r);
    return;
  }
  for (y = 0; y < height && layout->top + y < bitmap->height; y++) {
    const UINT8 *src = bgra + (size_t)y * WR_LCD_W * 4;
    if (bitmap->depth == 32) {
      UINT32 *line = (UINT32 *)bitmap->line[layout->top + y] + layout->left;
      const int available = bitmap->width - layout->left;
      if (available > 0) memcpy(line, src, (size_t)(available < WR_LCD_W ? available : WR_LCD_W) * 4); /* b,g,r,x: the screen's own words */
    } else {
      UINT16 *line = (UINT16 *)bitmap->line[layout->top + y] + layout->left;
      for (x = 0; x < WR_LCD_W && layout->left + x < bitmap->width; x++, src += 4)
        line[x] = (UINT16)(((src[2] >> 3) << 10) | ((src[1] >> 3) << 5) | (src[0] >> 3));
    }
  }
}

/*-------------------------------------------------
/  sound: /dev/dsp's 16-bit stereo through a FIFO that starts playing once 1/30 s is waiting
/-------------------------------------------------*/
static int wr_stream = -1;
#define WR_FIFO 16384 /* stereo frames */
static struct { INT16 s[2 * WR_FIFO]; int head, count, primed; INT16 last[2]; int low, looked; } fifo;

/* Not VPMU's: here the game runs by the wall clock (src/cgc/cgc_native.cpp), so sound piles up while a host
   holds the machine (a table's loading, a pause) and would stay late from then on. Once a second, what
   was never needed in it beyond the starting mark is left out */
static void wr_catch_up(int length, int mark)
{
  if (!fifo.looked || fifo.count < fifo.low) fifo.low = fifo.count;
  fifo.looked += length;
  if (fifo.looked < 30 * mark) return;
  fifo.looked = 0;
  if (fifo.low <= 3 * mark) return;
  fifo.head = (fifo.head + fifo.low - mark) % WR_FIFO;
  fifo.count -= fifo.low - mark;
}

/* The engine mixes its sound channels at about half scale (each channel's level times the sample, then
   >> 14 and >> 16, at most 0.496 of the sample at volume 31) and its output leaves through Chicago
   Gaming's fader (audio_fader: each side 256 of 512 at its centre, never more): a quarter of the level
   PinMAME's DCS games play at. The machine's amplifier makes that up; here it is multiplied back,
   clamped. (The power-on bong bypasses the mixer, so it comes out louder by the same factor, as it does
   on the machine.) */
#define WR_OUTPUT_GAIN 4
static INT16 wr_gain(INT16 s)
{
  const int v = s * WR_OUTPUT_GAIN;
  return (INT16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static void wr_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  const unsigned rate = locals.running ? wpc_pinmame_audio_rate() : WR_AUDIO_RATE;
  const int mark = (int)(rate ? rate : WR_AUDIO_RATE) / 30;
  int i;
  (void)num;
  if (wr_stream >= 0 && rate && rate != locals.audioRate) {
    stream_set_sample_rate(wr_stream, rate);
    stream_set_sample_rate(wr_stream + 1, rate);
    locals.audioRate = rate;
  }
  while (locals.running && fifo.count < WR_FIFO) {
    const int room = WR_FIFO - fifo.count, want = room > 1024 ? 1024 : room;
    const int n = (int)wpc_pinmame_audio(tmp, want);
    for (i = 0; i < n; i++) {
      const int at = (fifo.head + fifo.count + i) % WR_FIFO;
      fifo.s[2 * at] = wr_gain(tmp[2 * i]);
      fifo.s[2 * at + 1] = wr_gain(tmp[2 * i + 1]);
    }
    fifo.count += n;
    if (n < want) break;
  }
  if (!fifo.primed && fifo.count >= length + mark) fifo.primed = 1;
  for (i = 0; i < length; i++) {
    if (fifo.primed && fifo.count) {
      fifo.last[0] = fifo.s[2 * fifo.head];
      fifo.last[1] = fifo.s[2 * fifo.head + 1];
      fifo.head = (fifo.head + 1) % WR_FIFO;
      fifo.count--;
    } else if (fifo.primed)
      fifo.primed = 0;
    buffer[0][i] = fifo.last[0];
    buffer[1][i] = fifo.last[1];
  }
  wr_catch_up(length, mark);
}

static int wr_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "Left", "Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  wr_stream = stream_init_multi(2, names, vol, WR_AUDIO_RATE, 0, wr_snd_update);
  return wr_stream < 0;
}

static void wr_sh_stop(void) { wr_stream = -1; }

static struct CustomSound_interface wr_sndInt = { wr_sh_start, wr_sh_stop, 0 };

/*-------------------------------------------------
/  the CPU (src/wpc/cgc.c): the game program, run for PinMAME's cycles
/-------------------------------------------------*/
static int wr_run(int cycles)
{
  if (locals.running) wpc_pinmame_run(cycles);
  return cycles;
}

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* the ROM set on PinMAME's ROM path: the folder <set>/, else <set>.zip. (osd_get_full_path answers 1 for
   a path in this fork, 0 in VPMU's) */
static int wr_find_set(char *path, int size)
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
   variables are in the subsystem's memory, not CPU 0's (core_readMemoryHook). 0x0000-0xffff are the
   6809's 64 KB, as PinMAME's WPC games have them; the program's own addresses from 0x10000 on */
static int wr_readMemory(UINT32 address, UINT8 *buffer, int size)
{
  if (size <= 0) return 0;
  if (wr_cur && address < 0x10000) {
    if (address + (UINT32)size > 0x10000) size = (int)(0x10000 - address);
    return (int)cgc_pinmame_read_memory(wr_cur->cpuMemory + address, buffer, (unsigned)size);
  }
  return (int)cgc_pinmame_read_memory(address, buffer, (unsigned)size);
}

#define WR_MAXFILES 128

static void wr_devices(void);

static void wr_start(const wr_build *build)
{
  static cgc_file files[WR_MAXFILES];
  static char set[1024];
  unsigned count = 0;
  const struct RomModule *region, *rom;
  char error[256];

  wr_cur = build;
  memset(&locals, 0, sizeof(locals));
  memset(&fifo, 0, sizeof(fifo));
  /* the small files, loaded as ROMs: each named by its path, root/ for the root of the filesystem */
  for (region = rom_first_region(Machine->gamedrv); region; region = rom_next_region(region)) {
    const int type = ROMREGION_GETTYPE(region);
    if (type < REGION_USER1 || type > REGION_USER8) continue;
    for (rom = rom_first_file(region); rom && count < WR_MAXFILES; rom = rom_next_file(rom)) {
      const char *name = ROM_GETNAME(rom);
      if (strncmp(name, "root/", 5)) continue;
      files[count].name = name;
      files[count].path = name + 4;
      files[count].data = memory_region(type) + ROM_GETOFFSET(rom);
      files[count].size = ROM_GETLENGTH(rom);
      count++;
    }
  }
  cgc_pinmame_set_log(wr_log);
  if (!wr_find_set(set, sizeof(set))) {
    usrintf_showmessage_secs(30, "%s: the set %s (folder or zip) is not on the ROM path", build->title, Machine->gamedrv->name);
    wr_log("the set (folder or zip) is not on the ROM path");
    return;
  }
  wr_log(set);
  /* the machine at rest: the coin door shut (the table moves the balls). Not VPMU's: before the start, since
     the program runs from there on (src/cgc/cgc_native.cpp) */
  core_setSw(22, 1);
  wr_sync_switches();
  if (!wpc_pinmame_start(&build->wpc, files, count, set, wr_framValid ? wr_fram : NULL, wr_framValid ? WPC_REMAKE_FRAM_SIZE : 0, error, sizeof(error))) {
    usrintf_showmessage_secs(30, "%s: the game program does not start: %s", build->title, error);
    wr_log(error);
    return;
  }
  locals.running = 1;
  cgc_title_run = wr_run;
  core_readMemoryHook = wr_readMemory;
  /* the outputs as wpc.c sets them up */
  coreGlobals.nLamps = 64 + core_gameData->hw.lampCol * 8;
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_BULB_44_18V_DC_WPC);
  coreGlobals.nSolenoids = CORE_FIRSTCUSTSOL - 1 + core_gameData->hw.custSol;
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_SOL_2_STATE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 29 - 1, 3, CORE_MODOUT_PULSE);
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 33 - 1, 16, CORE_MODOUT_LEGACY_SOL_2_STATE);
  coreGlobals.hasModulatedFlippers = TRUE;
  /* a flipper coil gives one power pulse, then holds steadily: its release is reported at once, not 60 ms later (wpc.c) */
  for (int i = 45; i <= 48; i++) coreGlobals.physicOutputState[CORE_MODOUT_SOL0 + i - 1].state.sol.switchDownLatency = 0.015f;
  if (build->outputs) build->outputs();
  /* the GI: the remake's own levels, 0-8, as they are */
  coreGlobals.nGI = WR_GI;
  core_set_pwm_output_type(CORE_MODOUT_GI0, coreGlobals.nGI, CORE_MODOUT_NONE);
  wr_log("the machine runs");
  if (cgc_devices_wanted()) wr_devices();
}

static MACHINE_STOP(cgcwpc)
{
  if (locals.running && wpc_pinmame_fram(wr_fram, sizeof(wr_fram)) == WPC_REMAKE_FRAM_SIZE) wr_framValid = 1;
  locals.running = 0;
  cgc_title_run = NULL;
  cgc_pinmame_stop();
  core_readMemoryHook = NULL; /* after the stop: a read meanwhile finds no machine and gets nothing */
}

/* the FRAM: 32 KB, as the game keeps it (the ROM's NVRAM, the remake's settings, audits) */
static NVRAM_HANDLER(cgcwpc)
{
  if (read_or_write) {
    if (file && wr_framValid) mame_fwrite(file, wr_fram, WPC_REMAKE_FRAM_SIZE);
    return;
  }
  wr_framValid = file && mame_fread(file, wr_fram, WPC_REMAKE_FRAM_SIZE) == WPC_REMAKE_FRAM_SIZE;
}

/* the CPU's bus: nothing on it, the machine keeps its own memory (src/cgc) */
static MEMORY_READ32_START(cgcwpc_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(cgcwpc_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

/*-------------------------------------------------
/  the games' own outputs, as wpc.c and PinMAME's sims have them
/-------------------------------------------------*/
static void wr_outputs_mm(void)
{
  static const int flashers[] = { 17, 18, 19, 20, 21, 22, 23, 24, 25 };
  int i;
  for (i = 0; i < (int)(sizeof(flashers) / sizeof(flashers[0])); i++)
    core_set_pwm_output_type(CORE_MODOUT_SOL0 + flashers[i] - 1, 1, CORE_MODOUT_BULB_89_20V_DC_WPC);
}

static void wr_outputs_afm(void)
{
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 17 - 1, 7, CORE_MODOUT_BULB_89_20V_DC_WPC);
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 25 - 1, 4, CORE_MODOUT_BULB_89_20V_DC_WPC);
  core_set_pwm_output_type(CORE_MODOUT_LAMP0 + 8 * 8, 16, CORE_MODOUT_LED); /* the saucer's LEDs */
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 39 - 1, 1, CORE_MODOUT_LED);  /* the Martian strobe light */
}

static void wr_outputs_mb(void)
{
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 17 - 1, 10, CORE_MODOUT_BULB_906_20V_DC_WPC);
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 18 - 1, 1, CORE_MODOUT_BULB_89_20V_DC_WPC);
  core_set_pwm_output_type(CORE_MODOUT_SOL0 + 20 - 1, 1, CORE_MODOUT_BULB_89_20V_DC_WPC);
}

/* AFM's custom solenoids 51-53, as PinMAME's afm has them: the left and right gates and the diverter, on
   the upper flipper outputs (WPC_FLIPPERCOIL95's bits 4, 5, 6-7) */
static int afmr_getSol(int solNo)
{
  if (solNo == CORE_CUSTSOLNO(1)) return (locals.solFlip & 0x10) > 0;
  if (solNo == CORE_CUSTSOLNO(2)) return (locals.solFlip & 0x20) > 0;
  if (solNo == CORE_CUSTSOLNO(3)) return (locals.solFlip & 0xc0) > 0;
  return 0;
}

/*-------------------------------------------------
/  the builds: the program's symbols (each is shipped unstripped)
/-------------------------------------------------*/
static const wr_build wr_mm300 = {
  "Medieval Madness",
  { "/home/debian/emumm/emumm", 0, 7, 1, 0x10,
    0x3429c, 48, 0, 0x57d60, 0, 0, 0,    /* rx_to_switch_matrix, in0/in1_to_switch_matrix */
    0x34694 },                           /* zero_keytable */
  0x3d3be0, 0x3c39a0,                    /* emuio, CPU1Memory */
  0x4d4868 + 0x254, 0x1c,                /* sam: GI levels */
  0x81,
  WR_TOP, WR_H,
  0, wr_outputs_mm
};

static const wr_build wr_afm100 = {
  "Attack From Mars",
  { "/home/debian/emumm/emumm", 1, 9, 1, 0x10,
    0x564a8, 49, 0, 0, 0x56630, 13, 8,   /* afm_switch_matrix, afm_switch_system */
    0x4b244 },                           /* zero_keytable */
  0x3ca10c, 0x3b9dcc,
  0x4cac04 + 0x14, 0x20,
  0x80,
  WR_TOP, WR_H,
  0x46a7a40, wr_outputs_afm              /* g_iocq */
};

static const wr_build wr_mb103 = {
  "Monster Bash",
  { "/home/debian/emumm/emumm", 1, 9, 1, 0x10,
    0x5c8c8, 59, 0x469b61c + 0x10, 0, 0x5cb8c, 14, 12, /* mb_switch_matrix, samio's table pointers, mb_switch_system */
    0x3c7ec },                           /* zero_keytable_le */
  0x4592780, 0x4582780,
  0x46bb97c + 0x14, 0x20,
  0x87,
  WR_TOP, WR_H,
  0, wr_outputs_mb
};

/* CORE_VIDEO_DMD is not VPMU's: this fork's word for a picture that stands where the DMD would, so that a host shows it there */
static core_tLCDLayout wr_disp[] = {
  { 0, 0, WR_H, WR_LCD_W, CORE_VIDEO | CORE_VIDEO_DMD, (genf *)wr_video, NULL },
  { 0 }
};

static MACHINE_INIT(cgcwpc_mm) { wr_start(&wr_mm300); }
static MACHINE_INIT(cgcwpc_afm) { wr_start(&wr_afm100); }
static MACHINE_INIT(cgcwpc_mb) { wr_start(&wr_mb103); }

#define WR_MACHINE(name) \
MACHINE_DRIVER_START(cgcwpc_##name) \
  MDRV_IMPORT_FROM(PinMAME) \
  MDRV_CORE_INIT_RESET_STOP(cgcwpc_##name, NULL, cgcwpc) \
  MDRV_CPU_ADD_TAG("mcpu", CGC, CGC_CPU_HZ) \
  MDRV_CPU_MEMORY(cgcwpc_readmem, cgcwpc_writemem) \
  MDRV_CPU_VBLANK_INT(cgcwpc_vblank, 1) \
  MDRV_CPU_PERIODIC_INT(cgcwpc_io, WR_IO_HZ) \
  MDRV_NVRAM_HANDLER(cgcwpc) \
  MDRV_SWITCH_UPDATE(cgcwpc) \
  MDRV_SWITCH_CONV(wr_sw2m, wr_m2sw) \
  MDRV_LAMP_CONV(wr_sw2m, wr_m2sw) \
  MDRV_SOUND_ADD(CUSTOM, wr_sndInt) \
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO) \
  MDRV_SCREEN_SIZE(WR_LCD_W, WR_H) \
  MDRV_VISIBLE_AREA(0, WR_LCD_W - 1, 0, WR_H - 1) \
  MDRV_VIDEO_ATTRIBUTES(VIDEO_TYPE_RASTER | VIDEO_RGB_DIRECT | VIDEO_NEEDS_6BITS_PER_GUN) /* 32-bit colour, as the display's */ \
MACHINE_DRIVER_END

WR_MACHINE(mm)
WR_MACHINE(afm)
WR_MACHINE(mb)

/*-------------------------------------------------
/  the games: numbers, flippers and inverted switches as PinMAME's Williams games have them
/-------------------------------------------------*/
INPUT_PORTS_START(mmr)
  CORE_PORTS
  WR_COMPORTS
INPUT_PORTS_END
#define input_ports_afmr input_ports_mmr
#define input_ports_mbr input_ports_mmr

/* The playfield mechs PinMAME's own drivers of these games simulate (sims/wpc/full/mm.c and afm.c,
   prelim/mb.c), the same way: a table that asks for one (HandleMechanics, a bit a mech) gets its switches
   worked by the core and its position from GetMech, as with the stock ROM. Monster Bash's VPW table
   (HandleMechanics 4) moves its Dracula by GetMech(2) */

/* Medieval Madness: the drawbridge (motor 41, switches 56 up / 57 down) and the trolls (coils 34/36,
   switches 74/75 up) */
#define MMR_DRAWBRIDGETICK 2 /* degrees a tick */
static int mmr_drawbridgePos;
static void mmr_handleMech(int mech)
{
  if (mech & 0x01) {
    if (core_getPulsedSol(41) > 0) mmr_drawbridgePos = (mmr_drawbridgePos + MMR_DRAWBRIDGETICK) % 500;
    core_setSw(56, (mmr_drawbridgePos >= 490) || (mmr_drawbridgePos <= 10));
    core_setSw(57, (mmr_drawbridgePos >= 240) && (mmr_drawbridgePos <= 260));
  }
  if (mech & 0x02) {
    core_setSw(74, core_getSol(34) != 0);
    core_setSw(75, core_getSol(36) != 0);
  }
}
static int mmr_getMech(int mechNo) { return mmr_drawbridgePos; }

/* Attack From Mars: the motor bank (motor 24, switches 66 down / 67 up) and the drop target (coil 16
   resets it, switch 77) */
#define AFMR_BANKTIME 300
#define AFMR_BANKSLACK 50
static int afmr_bankPos;
static void afmr_handleMech(int mech)
{
  if (mech & 0x01) {
    if (core_getSol(24)) afmr_bankPos = (afmr_bankPos + 1) % AFMR_BANKTIME;
    core_setSw(66, afmr_bankPos < AFMR_BANKSLACK);
    core_setSw(67, (afmr_bankPos >= AFMR_BANKTIME / 2) && (afmr_bankPos < AFMR_BANKTIME / 2 + AFMR_BANKSLACK));
  }
  if ((mech & 0x02) && core_getSol(16)) core_setSw(77, FALSE);
}
static int afmr_getMech(int mechNo) { return afmr_bankPos; }

/* Monster Bash: the up/down bank (motor 28, switches 81/82), Frankenstein's table (motor 27, 83/84) and
   Dracula (motor 41 one way, 42 the other; his position switches 78 to 74), in PinMAME's mech module */
#define MBR_BANKTIME 120
#define MBR_FRANKTIME 120
#define MBR_DRACTIME 90
static mech_tInitData mbr_mech[] = {{
  28, 0, MECH_LINEAR | MECH_REVERSE | MECH_ONESOL, MBR_BANKTIME, MBR_BANKTIME,
  {{81, 0, 10}, {82, MBR_BANKTIME - 10, MBR_BANKTIME - 1}}
},{
  27, 0, MECH_LINEAR | MECH_REVERSE | MECH_ONESOL, MBR_FRANKTIME, MBR_FRANKTIME,
  {{83, 0, 10}, {84, MBR_FRANKTIME - 10, MBR_FRANKTIME - 1}}
},{
  41, 42, MECH_LINEAR | MECH_STOPEND | MECH_TWODIRSOL, MBR_DRACTIME, MBR_DRACTIME,
  {{78, 0, 5}, {77, 18, 23}, {76, 36, 51}, {75, 64, 69}, {74, 85, 89}}
}, 0};
static int mbr_getMech(int mechNo) { return mech_getPos(mechNo); }

static core_tGameData mmrGameData = {
  GEN_WPC95, wr_disp,
  { FLIP_SOL(FLIP_L), 0, 0, 0, 0, 0, 0, 0, NULL, mmr_handleMech, mmr_getMech },
  NULL,
  {
    "559 123456 12345 123",
    /*Coin    1     2     3     4     5     6     7     8     9    10   Cab.  Cust */
    { 0x00, 0x00, 0x00, 0x7f, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* inverted switches */
    { 13, 14, 21, 22, 11 }
  }
};
static void init_mmr(void) { core_gameData = &mmrGameData; mmr_drawbridgePos = 0; }

static core_tGameData afmrGameData = {
  GEN_WPC95, wr_disp,
  { FLIP_SOL(FLIP_L), 0, 2, 3, 0, 0, 0, 0, afmr_getSol, afmr_handleMech, afmr_getMech }, /* 2 lamp columns for the saucer's LEDs, 3 custom solenoids */
  NULL,
  {
    "541 123456 12345 123",
    { 0x00, 0x00, 0x00, 0x7f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 13, 14, 21, 22, 11 }
  }
};
static void init_afmr(void) { core_gameData = &afmrGameData; afmr_bankPos = 0; }

static core_tGameData mbrGameData = {
  GEN_WPC95, wr_disp,
  { FLIP_SOL(FLIP_L), 0, 0, 0, 0, 0, 0, 0, NULL, NULL, mbr_getMech },
  NULL,
  {
    "565 123456 12345 123",
    { 0x00, 0x00, 0x00, 0x3f, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
    { 13, 14, 21, 22, 11 }
  }
};
static void init_mbr(void)
{
  core_gameData = &mbrGameData;
  mech_add(0, &mbr_mech[0]);
  mech_add(1, &mbr_mech[1]);
  mech_add(2, &mbr_mech[2]);
}

/*-------------------------------------------------
/  the device list (PINMAME_DEVICES, cgc.h): PinMAME's numbers, as above, named as the stock ROM's tests
/  name them (cgc_devnames.h: its switch, coil, flasher, flipper coil and lamp tests), the rest as VPX's
/  machine definitions do; the mechs the sims above report. Not listed: the upper flippers' switches 115
/  and 117 (none on these machines), the coin meter, what the ROM's tests call NOT USED
/-------------------------------------------------*/
#include "cgc_devnames.h"

#define WR_SRC(d) ((d)->src == 'd' ? "; name: VPX's machine definition (the manual)" : "")

static const char *wr_devname(const cgc_devname *t, const char *kinds, int no)
{
  const cgc_devname *d = cgc_devname_find(t, kinds, no);
  return d ? d->name : "";
}

static void wr_devices(void)
{
  /* the switches the sims work, and the HandleMechanics bit (or mech) that has them worked */
  static const struct { const cgc_wpc_title *game; int sw, mech; const char *what; } simSw[] = {
    { &wr_mm300.wpc, 56, 0, "bit" }, { &wr_mm300.wpc, 57, 0, "bit" }, { &wr_mm300.wpc, 74, 1, "bit" }, { &wr_mm300.wpc, 75, 1, "bit" },
    { &wr_afm100.wpc, 66, 0, "bit" }, { &wr_afm100.wpc, 67, 0, "bit" }, { &wr_afm100.wpc, 77, 1, "bit" },
    { &wr_mb103.wpc, 81, 0, "mech" }, { &wr_mb103.wpc, 82, 0, "mech" }, { &wr_mb103.wpc, 83, 1, "mech" }, { &wr_mb103.wpc, 84, 1, "mech" },
    { &wr_mb103.wpc, 74, 2, "mech" }, { &wr_mb103.wpc, 75, 2, "mech" }, { &wr_mb103.wpc, 76, 2, "mech" }, { &wr_mb103.wpc, 77, 2, "mech" },
    { &wr_mb103.wpc, 78, 2, "mech" }
  };
  const cgc_devname *t = wr_cur == &wr_mm300 ? cgc_devnames_mmr : wr_cur == &wr_afm100 ? cgc_devnames_afmr : cgc_devnames_mbr;
  const cgc_devname *d;
  char where[48], sim[64];
  int i;

  for (d = t; d->kind; d++) {
    const int no = d->no, col = no / 10, row = no % 10;
    switch (d->kind) {
    case 's':
      if (no == 115 || no == 117) break;
      if (no <= 8) snprintf(where, sizeof(where), "coin door D%d", no);
      else if (no >= 111) snprintf(where, sizeof(where), "flipper switch F%d", no - 110);
      else snprintf(where, sizeof(where), "matrix column %d, row %d", col, row);
      sim[0] = 0;
      for (i = 0; i < (int)(sizeof(simSw) / sizeof(simSw[0])); i++)
        if (simSw[i].game == &wr_cur->wpc && simSw[i].sw == no)
          snprintf(sim, sizeof(sim), simSw[i].what[0] == 'b' ? "; worked by PinMAME's simulation (HandleMechanics bit %d)" : "; worked by PinMAME's simulation (mech %d)", simSw[i].mech);
      cgc_devices_add(CGC_DEV_SWITCH, no, NULL, d->name, "%s%s%s%s", where,
        no >= 11 && no <= 88 && ((core_gameData->wpc.invSw[col] >> (row - 1)) & 1) ? "; opto: closed while something blocks it" : "",
        no == 22 ? "; closed at rest (the door shut)" : no == 24 ? "; always closed on the machine" :
        no == 116 ? "; closes with 112 (the driver)" : no == 118 ? "; closes with 114 (the driver)" : "", sim);
      break;
    case 'c': case 'f': case 'm': case 'k':
      cgc_devices_add(d->kind == 'm' ? CGC_DEV_MOTOR : CGC_DEV_COIL, no, NULL, d->name, "%s%s%s%s",
        no >= 45 ? "a lower flipper driver" : no >= 37 ? "a WPC-95 driver" : no >= 33 ? "an upper flipper driver" : no >= 21 ? "a general purpose driver" : no >= 17 ? "a flasher driver" : no >= 9 ? "a low power driver" : "a high power driver",
        d->kind == 'f' ? "; flasher" : d->kind == 'k' ? "; a control signal: the saucer LEDs' shift register (lamps 91-98, 101-108)" : "",
        no >= 37 && no <= 40 ? (no == 37 ? "; PinMAME also gives it as 41" : no == 38 ? "; PinMAME also gives it as 42" : no == 39 ? "; PinMAME also gives it as 43" : "; PinMAME also gives it as 44") : "",
        WR_SRC(d));
      break;
    case 'l':
      if (no <= 88) snprintf(where, sizeof(where), "lamp matrix column %d, row %d", col, row);
      else snprintf(where, sizeof(where), "the saucer's LED %d", no <= 98 ? no - 90 : no - 92);
      cgc_devices_add(CGC_DEV_LAMP, no, NULL, d->name, "%s%s", where, WR_SRC(d));
      break;
    case 'g':
      cgc_devices_add(CGC_DEV_GI, no, NULL, d->name, "string %d, 0-8 (the remake's triac level)%s", no + 1, WR_SRC(d));
      break;
    }
  }
  if (wr_cur == &wr_afm100) {
    cgc_devices_add(CGC_DEV_COIL, 51, NULL, wr_devname(t, "c", 33), "PinMAME's copy of 33 (afm's custom solenoid 1)");
    cgc_devices_add(CGC_DEV_COIL, 52, NULL, wr_devname(t, "c", 34), "PinMAME's copy of 34 (afm's custom solenoid 2)");
    cgc_devices_add(CGC_DEV_COIL, 53, NULL, wr_devname(t, "c", 35), "PinMAME's copy of 35 and 36, on while either is (afm's custom solenoid 3)");
    cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 0, NULL, wr_devname(t, "m", 24),
      "the motor bank's position, 0-%d (PinMAME's simulation: HandleMechanics bit 0); motor 24; limits 66 down / 67 up; any mech number gives it", AFMR_BANKTIME - 1);
  } else if (wr_cur == &wr_mm300) {
    cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 0, NULL, wr_devname(t, "m", 37),
      "the drawbridge's position, 0-499 (PinMAME's simulation: HandleMechanics bit 0); motor 37 (41); limits 56 up / 57 down; any mech number gives it");
  } else {
    cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 0, NULL, wr_devname(t, "m", 28),
      "the up/down bank's position, 0-%d (PinMAME's mech 0); motor 28; limits 81 up / 82 down", MBR_BANKTIME - 1);
    cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 1, NULL, wr_devname(t, "m", 27),
      "Frankenstein's table's position, 0-%d (PinMAME's mech 1); motor 27; limits 83 down / 84 up", MBR_FRANKTIME - 1);
    cgc_devices_add(CGC_DEV_MOTOR, CGC_DEV_MECH | 2, NULL, "DRACULA",
      "Dracula's position, 0-%d (PinMAME's mech 2); motors 37 forward / 38 backward (41 / 42); position switches 78, 77, 76, 75, 74; stops at the ends; name from the driver", MBR_DRACTIME - 1);
  }
  cgc_devices_write(Machine->gamedrv->name, wr_log);
}

/*-------------------------------------------------------------------
/ The ROM sets: scripts/cgc/make_wpc_romset.py builds them from the machine's eMMC image
/ (its ROM_START blocks below). The game folder's art, sounds and logos are mapped from the set
/-------------------------------------------------------------------*/
#include "cgcwpc_roms.h"

CORE_GAMEDEF(mmr, 300, "Medieval Madness (Chicago Gaming remake, 3.0.0)", 2020, "Chicago Gaming", cgcwpc_mm, 0)
CORE_GAMEDEF(afmr, 100, "Attack From Mars (Chicago Gaming remake, 1.0)", 2017, "Chicago Gaming", cgcwpc_afm, 0)
CORE_GAMEDEF(mbr, 103, "Monster Bash (Chicago Gaming remake, 1.0.3 B6)", 2019, "Chicago Gaming", cgcwpc_mb, 0)

#endif /* HAS_CGC */
