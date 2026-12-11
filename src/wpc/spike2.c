// license:BSD-3-Clause

/************************************************************************************************
  Stern SPIKE 2 (2017-: Guardians of the Galaxy, Iron Maiden, Deadpool, Godzilla, John Wick, ...)

  The game is a 32-bit ARM Linux program on an i.MX6 CPU board, with its own LCD, and talks to the
  node boards over an RS-485 node bus as a SPIKE 1 game does. On the RK3588 cabinets it runs
  natively, as itself, in a sandbox beside the host, with the hardware shim of the Pinball Asset
  Decryptor project loaded into it (src/spike2/spike2_public.h says how). This driver makes that a
  PinMAME machine, so a table drives it through the controller as it drives any other, and its
  sound comes through PinMAME's mixer.

  One set, spike2, runs any title. It has no ROM: the game is a directory the host names before
  it starts the machine (PinmameSetSpike2Game).

  A SPIKE 2 machine's numbers are not a matrix's - a switch is an id, a coil a board and an index
  on it, a lamp a board's LED channel or a group of them with a colour - so libpinmame hands a
  host's switch, lamp, solenoid and mech calls to src/spike2 as they are while this machine runs
  (spike2_machine_running), and the core's own matrices stay empty. The numbers are in
  src/spike2/spike2_public.h.

  The machine's LCD is drawn outside PinMAME, on the cabinet's own panel, by the LCD host the
  game's helper starts: the set has no display layout.

  Not here yet (the fork's notes, spike2-pinmame-driver-plan.md): the device model that replaces
  the shim (phase 2), the machine's saved data as NVRAM (it stays a file beside the title).
************************************************************************************************/

#include "driver.h"
#include "core.h"
#include "cpuintrf.h"
#include "usrintrf.h"
#include "spike2.h"
#include "../spike2/spike2_public.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAS_SPIKE2

#ifdef LIBPINMAME
extern void libpinmame_log_info(const char* format, ...);
extern void libpinmame_log_error(const char* format, ...);
#endif

#define SPIKE2_CPU_HZ     1000000 /* the CPU runs nothing; its clock only sizes MAME's slices */
#define SPIKE2_AUDIO_RATE 44100   /* the stream's rate until the game opens its sound device */

static struct {
  int running, warned, backbox;
  unsigned audioRate;
} locals;

static int spike2_stream = -1; /* the sound stream's first channel, the left; the right follows */
static char spike2_startError[320];

int spike2_machine_running(void) { return locals.running; }
const char *spike2_start_error(void) { return spike2_startError; }

/* What stops the game or keeps it from starting: on PinMAME's screen, and in the log of a
   libpinmame host, which does not show that screen */
static void spike2_problem(const char *text)
{
  usrintf_showmessage_secs(30, "SPIKE 2: %s", text);
#ifdef LIBPINMAME
  libpinmame_log_error("SPIKE 2: %s", text);
#else
  logerror("SPIKE 2: %s\n", text);
#endif
}

/*-------------------------------------------------
/  the CPU: nothing to run, the game is a process of its own
/-------------------------------------------------*/
int spike2cpu_ICount;

void spike2cpu_init(void) {}
void spike2cpu_reset(void *param) { (void)param; }
void spike2cpu_exit(void) {}

int spike2cpu_execute(int cycles)
{
  spike2cpu_ICount = 0;
  return cycles;
}

/* cpuintrf_init_cpu() refuses a CPU without a context, though this one has none */
unsigned spike2cpu_get_context(void *dst) { (void)dst; return sizeof(void *); }
void spike2cpu_set_context(void *src) { (void)src; }
unsigned spike2cpu_get_reg(int regnum) { (void)regnum; return 0; }
void spike2cpu_set_reg(int regnum, unsigned val) { (void)regnum; (void)val; }
void spike2cpu_set_irq_line(int irqline, int state) { (void)irqline; (void)state; }
void spike2cpu_set_irq_callback(int (*callback)(int irqline)) { (void)callback; }

const char *spike2cpu_info(void *context, int regnum)
{
  (void)context;
  switch (regnum) {
  case CPU_INFO_NAME: return "SPIKE 2 game";
  case CPU_INFO_FAMILY: return "Stern SPIKE 2";
  case CPU_INFO_VERSION: return "1.0";
  case CPU_INFO_FILE: return __FILE__;
  case CPU_INFO_CREDITS: return "The game runs as a process of its own";
  }
  return "";
}

unsigned spike2cpu_dasm(char *buffer, unsigned pc) { (void)pc; strcpy(buffer, "???"); return 4; }

static MEMORY_READ32_START(spike2_readmem)
  { 0x00000000, 0x00000003, MRA32_NOP },
MEMORY_END

static MEMORY_WRITE32_START(spike2_writemem)
  { 0x00000000, 0x00000003, MWA32_NOP },
MEMORY_END

/* the core wants a conversion for its (unused) matrix */
static int spike2_sw2m(int no) { return no; }
static int spike2_m2sw(int col, int row) { return col * 8 + row; }

static INTERRUPT_GEN(spike2_vblank)
{
  if (locals.running) {
    char reason[200];
    /* the sound stream at the game's rate, once it has opened its device */
    const unsigned rate = spike2_audio_rate();
    if (spike2_stream >= 0 && rate && rate != locals.audioRate) {
      stream_set_sample_rate(spike2_stream, rate);
      stream_set_sample_rate(spike2_stream + 1, rate);
      locals.audioRate = rate;
    }
    /* GI string 1 follows the CPU board's backbox light: on from half brightness (the game sets 255,
       and fades to 38 while the coin door is open); off until the game has lit it */
    {
      const int lit = spike2_backbox_level() >= 128;
      if (lit != locals.backbox) {
        locals.backbox = lit;
        coreGlobals.gi[0] = lit ? 9 : 0;
        core_write_pwm_output_8b(CORE_MODOUT_GI0, lit ? 1 : 0);
      }
    }
    if (!locals.warned && !spike2_running(reason, sizeof(reason))) {
      locals.warned = 1;
      spike2_problem(reason);
    }
  }
  core_updateSw(0); /* the flippers are the game's own: its boards fire them */
}

/*-------------------------------------------------
/  sound: what the game's sound board would play, 16-bit stereo, at the rate the game opened its
/  device with (spike2_vblank moves the stream to it, the mixer resamples)
/-------------------------------------------------*/

/* The game plays against the wall clock and the stream asks in emulated time, so the samples pass
   through a FIFO that starts playing only once 1/30 s is waiting; should it run dry anyway, the last
   sample is held - a gap of zeros would click - and the FIFO fills to its mark again. A backlog the
   game built up while the host stalled is dropped by the subsystem, not played late */
#define SPIKE2_FIFO 16384 /* stereo frames */
static struct { INT16 s[2 * SPIKE2_FIFO]; int head, count, primed; INT16 last[2]; } fifo;

static void spike2_snd_update(int num, INT16 **buffer, int length)
{
  static INT16 tmp[2 * 1024];
  const int mark = (int)(locals.audioRate ? locals.audioRate : SPIKE2_AUDIO_RATE) / 30;
  int i;
  (void)num;
  while (locals.running && spike2_audio_channels() && fifo.count < SPIKE2_FIFO) {
    const int room = SPIKE2_FIFO - fifo.count, want = room > 1024 ? 1024 : room;
    const int n = (int)spike2_audio(tmp, (unsigned)want);
    for (i = 0; i < n; i++) {
      const int at = (fifo.head + fifo.count + i) % SPIKE2_FIFO;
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
      fifo.head = (fifo.head + 1) % SPIKE2_FIFO;
      fifo.count--;
    } else if (fifo.primed) /* ran dry: hold, and wait for the mark again */
      fifo.primed = 0;
    buffer[0][i] = fifo.last[0];
    buffer[1][i] = fifo.last[1];
  }
}

static int spike2_sh_start(const struct MachineSound *msound)
{
  const char *names[] = { "SPIKE 2 Left", "SPIKE 2 Right" };
  const int vol[2] = { MIXER(100, MIXER_PAN_LEFT), MIXER(100, MIXER_PAN_RIGHT) };
  (void)msound;
  spike2_stream = stream_init_multi(2, names, vol, SPIKE2_AUDIO_RATE, 0, spike2_snd_update);
  return spike2_stream < 0;
}

static void spike2_sh_stop(void) { spike2_stream = -1; }

static struct CustomSound_interface spike2_sndInt = { spike2_sh_start, spike2_sh_stop, 0 };

/*-------------------------------------------------
/  start and stop
/-------------------------------------------------*/

/* The game's memory, for libpinmame's memory maps and PinmameReadMainCPUMemory: the game's variables
   are in its own process, not CPU 0's memory (core_readMemoryHook, as Spike 1 and Pinball 2000) */
static int spike2_readMemory(UINT32 address, UINT8 *buffer, int size)
{
  return spike2_read_memory(address, buffer, size);
}

static MACHINE_INIT(spike2)
{
  char error[300];

  memset(&locals, 0, sizeof(locals));
  memset(&fifo, 0, sizeof(fifo));

  /* no output is the core's: libpinmame reads them from src/spike2. The core keeps its usual
     counts, with nothing integrated behind them */
  coreGlobals.nSolenoids = CORE_MAXSOL;
  coreGlobals.nLamps = 8 * CORE_STDLAMPCOLS;
  /* one GI string, the machine's backbox light (spike2_vblank): what a backglass made for the ROM table
     binds its lit picture to ("GI string 1") */
  coreGlobals.nGI = 1;
  coreGlobals.gi[0] = 0;
  core_set_pwm_output_type(CORE_MODOUT_GI0, coreGlobals.nGI, CORE_MODOUT_LED);
  core_set_pwm_output_type(CORE_MODOUT_SOL0, coreGlobals.nSolenoids, CORE_MODOUT_NONE);
  core_set_pwm_output_type(CORE_MODOUT_LAMP0, coreGlobals.nLamps, CORE_MODOUT_NONE);

  spike2_startError[0] = 0;
  /* Returns once the game's process runs (or is adopted, when the host started it ahead); the
     game itself boots for most of a minute after that, and spike2_ready() says when it is alive */
  if (!spike2_start(error, sizeof(error))) {
    snprintf(spike2_startError, sizeof(spike2_startError), "%s", error[0] ? error : "the game did not start");
    spike2_problem(spike2_startError);
    return;
  }
  locals.running = 1;
  core_readMemoryHook = spike2_readMemory;
}

static MACHINE_STOP(spike2)
{
  core_readMemoryHook = NULL; /* before the stop: a read meanwhile finds no machine and gets nothing */
  locals.running = 0;
  spike2_stop(); /* the helper stops the game and saves the machine's data on the way out */
}

MACHINE_DRIVER_START(spike2)
  MDRV_IMPORT_FROM(PinMAME)
  MDRV_CORE_INIT_RESET_STOP(spike2, NULL, spike2)
  MDRV_CPU_ADD_TAG("mcpu", SPIKE2, SPIKE2_CPU_HZ)
  MDRV_CPU_MEMORY(spike2_readmem, spike2_writemem)
  MDRV_CPU_VBLANK_INT(spike2_vblank, 1)
  MDRV_SWITCH_CONV(spike2_sw2m, spike2_m2sw)
  MDRV_LAMP_CONV(spike2_sw2m, spike2_m2sw)
  MDRV_SOUND_ADD(CUSTOM, spike2_sndInt)
  MDRV_SOUND_ATTRIBUTES(SOUND_SUPPORTS_STEREO)
MACHINE_DRIVER_END

/*-------------------------------------------------
/  the set: no ROM file (one empty region, as the ROM loader wants one), no display
/-------------------------------------------------*/
INPUT_PORTS_START(spike2)
  CORE_PORTS
  PORT_START /* 2: CORE_COREINPORT, unused: the table owns the cabinet's buttons */
    COREPORT_BIT(0x0001, "Unused", KEYCODE_NONE)
INPUT_PORTS_END

static core_tLCDLayout spike2Disp[] = { {0} };
static core_tGameData spike2GameData = { GEN_SPIKE2, spike2Disp, { 0 } };
static void init_spike2(void) { core_gameData = &spike2GameData; }

ROM_START(spike2)
  ROM_REGION(0x100, REGION_USER1, 0)
ROM_END
CORE_GAMEDEFNV(spike2, "Stern SPIKE 2 game (native, RK3588 cabinets)", 2017, "Stern", spike2, 0)

#endif /* HAS_SPIKE2 */
