// license:BSD-3-Clause

// PinMAME procgame subsystem - the contract with src/wpc/procgame.c (procgame_public.h), over one
// ProcBridge. One machine runs at a time, so one bridge serves it.

#include "procgame_public.h"
#include "ProcBridge.h"
#include "ProcNames.h"
#include "ProcNumbers.h"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>

static_assert(PROCGAME_LAMPS == PROC_LAMP_COUNT && PROCGAME_COILS == PROC_COIL_COUNT && PROCGAME_GI == PROC_GI_COUNT,
              "the contract's output counts are the shared block's");
static_assert(PROCGAME_MAX_BYTES == PROC_HD_MAX_BYTES,
              "the contract's display limit is the shared block's");

namespace {

std::unique_ptr<procgame::ProcBridge> bridge;
// The game the host named for the next start
std::string gameDir;
// Set when the game process is seen gone or did not start, with why; procgame_running() keeps answering it
std::string stopped;
// The frame as the game drew it, before the palette (pyprocgame) or as RGB24 (SkeletonGame)
unsigned char frame[PROC_HD_MAX_BYTES];
// A game of its own machine: its names, and what a host asks by them. It outlives the bridge, so a
// host's call from another thread never meets a bridge that is being made or taken down
procgame::ProcNames names;
std::atomic<int> namesState { PROCGAME_NAMES_NO_GAME };
// The same game by VPMU's numbers, where it has them
procgame::ProcNumbers numbers;
std::atomic<bool> numbersSelected { false }, numbersRunning { false };
std::mutex eventsMutex;
std::deque<std::string> events; // procgame_screen_event

void copy_text(const std::string &text, char *dst, unsigned size)
{
   if (dst && size)
      snprintf(dst, size, "%s", text.c_str());
}

}

extern "C" int procgame_is_game_dir(const char *dir)
{
   return dir && procgame::ProcBridge::IsGameDir(dir) ? 1 : 0;
}

extern "C" int procgame_package_waiting(const char *proc_dir, const char *name)
{
   return proc_dir && name && procgame::ProcBridge::PackageWaiting(proc_dir, name) ? 1 : 0;
}

extern "C" int procgame_set_up(const char *proc_dir, const char *name, void (*progress)(const char *text, float fraction, void *context), void *context,
                               char *error, unsigned error_size)
{
   std::string why;
   const bool ok = procgame::ProcBridge::SetUpGame(proc_dir ? proc_dir : "", name ? name : "",
      [progress, context](const char *text, float fraction) { if (progress) progress(text, fraction, context); }, why);
   copy_text(why, error, error_size);
   return ok ? 1 : 0;
}

extern "C" void procgame_set_game_dir(const char *dir)
{
   const std::string named = dir ? dir : "";
   const bool american = !named.empty() && procgame::ProcBridge::IsAmericanPinball(named);
   // Named again before each start: what a table has said since the first time stands
   if (american && (named != gameDir || !numbersSelected))
      numbers.AtRest(procgame::ProcBridge::IsGalacticTankForce(named));
   numbersSelected = american;
   gameDir = named;
}

extern "C" const char *procgame_game_dir(void)
{
   return gameDir.c_str();
}

extern "C" int procgame_start(const char *game_dir, unsigned timeout_ms, char *error, unsigned error_size)
{
   procgame_stop();
   stopped.clear();
   procgame::ProcNames::RemoveStale();
   namesState = PROCGAME_NAMES_NOT_READY;
   bridge = std::make_unique<procgame::ProcBridge>();
   if (!bridge->Start(game_dir ? game_dir : "") || !bridge->WaitReady(timeout_ms)) {
      stopped = bridge->LastError(); /* procgame_running() answers it from now on */
      copy_text(stopped, error, error_size);
      bridge.reset();
      namesState = PROCGAME_NAMES_NO_GAME;
      return 0;
   }
   /* The game makes its name table before it reports ready: there now, or this game has none */
   const bool attached = names.Attach();
   if (attached && numbersSelected)
      numbersRunning = numbers.Begin(names);
   namesState = attached ? PROCGAME_NAMES_READY : PROCGAME_NAMES_NONE;
   return 1;
}

extern "C" void procgame_stop(void)
{
   numbersRunning = false;
   numbers.End();
   if (bridge) {
      bridge->Stop();
      bridge.reset();
   }
   namesState = PROCGAME_NAMES_NO_GAME;
   names.Detach();
   {
      const std::lock_guard<std::mutex> lock(eventsMutex);
      events.clear();
   }
   procgame::ProcNames::RemoveStale(); /* a game that was killed leaves its block */
}

extern "C" int procgame_running(char *reason, unsigned reason_size)
{
   if (bridge && stopped.empty()) {
      const bool alive = bridge->ChildAlive();
      if (alive && bridge->IsReady())
         return 1;
      stopped = alive ? "the game reported an error" : "the game process exited";
      numbers.End(); // it drives nothing any more
   }
   copy_text(stopped.empty() ? "not started" : stopped, reason, reason_size);
   return 0;
}

extern "C" int procgame_poll(void)
{
   return bridge && bridge->Poll() ? 1 : 0;
}

extern "C" int procgame_lamp(int number) { return bridge && bridge->GetLamp(number) ? 1 : 0; }
extern "C" int procgame_coil(int number) { return bridge && bridge->GetSolenoid(number) ? 1 : 0; }
extern "C" int procgame_gi(int index) { return bridge && bridge->GetGIString(index) ? 1 : 0; }

extern "C" void procgame_set_switch(int number, int closed)
{
   if (bridge)
      bridge->SetSwitch(number, closed != 0);
}

extern "C" void procgame_display_size(unsigned *width, unsigned *height)
{
   unsigned w = 0, h = 0;
   if (bridge) {
      w = bridge->HdWidth();
      h = bridge->HdHeight();
      if (!w || !h) {
         w = PROC_DMD_WIDTH;
         h = PROC_DMD_HEIGHT;
      }
   }
   if (width) *width = w;
   if (height) *height = h;
}

extern "C" int procgame_display_frame(unsigned char *rgb)
{
   if (!bridge || !rgb)
      return 0;
   if (bridge->HdWidth() && bridge->HdHeight()) {
      if (!bridge->CopyHdFrame(frame))
         return 0;
      memcpy(rgb, frame, (size_t)bridge->HdWidth() * bridge->HdHeight() * 3u);
      return 1;
   }
   uint32_t w = 0, h = 0;
   return bridge->CopyDmdFrameRGB24(rgb, w, h) ? 1 : 0;
}

extern "C" unsigned procgame_audio_rate(void) { return bridge ? bridge->AudioRate() : 0u; }
extern "C" unsigned procgame_audio_channels(void) { return bridge ? bridge->AudioChannels() : 0u; }

extern "C" unsigned procgame_audio(short *dst, unsigned frames)
{
   const unsigned channels = procgame_audio_channels();
   if (!bridge || !dst || !channels)
      return 0;
   const uint32_t frameBytes = channels * (uint32_t)sizeof(short);
   // ReadAudio counts bytes. The game writes whole frames and every bound it applies is a whole
   // number of them, so a frame is never split between two calls
   return bridge->ReadAudio((uint8_t *)dst, frames * frameBytes) / frameBytes;
}

extern "C" void procgame_stats(unsigned *heartbeat, unsigned *torn_reads, unsigned *audio_resyncs, unsigned *audio_dropped_bytes)
{
   if (heartbeat) *heartbeat = bridge ? bridge->Heartbeat() : 0u;
   if (torn_reads) *torn_reads = bridge ? bridge->TornReads() : 0u;
   if (audio_resyncs) *audio_resyncs = bridge ? bridge->AudioResyncs() : 0u;
   if (audio_dropped_bytes) *audio_dropped_bytes = bridge ? bridge->AudioDroppedBytes() : 0u;
}

// --- a game with names -------------------------------------------------------------------------------

namespace {

void say_unknown()
{
   for (const std::string &name : names.TakeUnknownNames()) {
      if (name == procgame::ProcNames::MoreUnknown())
         fprintf(stderr, "[procgame] further unknown switch names are not reported\n");
      else
         fprintf(stderr, "[procgame] the game has no switch named '%s'\n", name.c_str());
   }
}

int take_pairs(size_t (procgame::ProcNames::*take)(procgame::ProcNames::Change *, size_t), int *pairs, int max_pairs)
{
   if (namesState != PROCGAME_NAMES_READY || !pairs || max_pairs <= 0)
      return 0;
   procgame::ProcNames::Change rows[256];
   int total = 0;
   while (total < max_pairs) {
      const size_t want = (size_t)(max_pairs - total) < sizeof(rows) / sizeof(rows[0]) ? (size_t)(max_pairs - total) : sizeof(rows) / sizeof(rows[0]);
      const size_t got = (names.*take)(rows, want);
      for (size_t i = 0; i < got; i++) {
         pairs[2 * (total + (int)i)] = rows[i].index;
         pairs[2 * (total + (int)i) + 1] = rows[i].value;
      }
      total += (int)got;
      if (got < want)
         break;
   }
   return total;
}

}

extern "C" int procgame_names_state(void) { return namesState; }

extern "C" int procgame_name_count(int kind)
{
   if (namesState != PROCGAME_NAMES_READY || kind < 0 || kind > PROCGAME_NAME_LED)
      return 0;
   return (int)names.Count((procgame::ProcNames::Kind)kind);
}

extern "C" int procgame_name(int kind, int index, char *name, unsigned size)
{
   if (name && size)
      name[0] = '\0';
   if (namesState != PROCGAME_NAMES_READY || kind < 0 || kind > PROCGAME_NAME_LED || index < 0
       || (size_t)index >= names.Count((procgame::ProcNames::Kind)kind))
      return 0;
   copy_text(names.Name((procgame::ProcNames::Kind)kind, index), name, size);
   return 1;
}

extern "C" void procgame_set_named_switch(const char *name, int active)
{
   /* While the game starts too: the name table keeps it until the game is ready. Not for a game
      that speaks numbers, and not with no game at all */
   const int state = namesState;
   if (!name || state == PROCGAME_NAMES_NO_GAME || state == PROCGAME_NAMES_NONE)
      return;
   names.SetSwitch(std::string(name), active != 0);
   say_unknown();
}

extern "C" void procgame_set_named_switch_index(int index, int active)
{
   if (namesState == PROCGAME_NAMES_READY)
      names.SetSwitch(index, active != 0);
}

extern "C" int procgame_changed_coils(int *pairs, int max_pairs) { return take_pairs(&procgame::ProcNames::TakeCoilChanges, pairs, max_pairs); }
extern "C" int procgame_changed_leds(int *pairs, int max_pairs) { return take_pairs(&procgame::ProcNames::TakeLedChanges, pairs, max_pairs); }

extern "C" int procgame_changed_displays(int *pairs, int max_pairs)
{
   if (namesState != PROCGAME_NAMES_READY || !pairs || max_pairs <= 0)
      return 0;
   procgame::ProcNames::DisplayLine rows[64];
   const size_t got = names.TakeDisplayLines(rows, (size_t)max_pairs < sizeof(rows) / sizeof(rows[0]) ? (size_t)max_pairs : sizeof(rows) / sizeof(rows[0]));
   for (size_t i = 0; i < got; i++) {
      pairs[2 * i] = rows[i].display;
      pairs[2 * i + 1] = rows[i].command;
   }
   return (int)got;
}

extern "C" int procgame_display_text(int display, char *text, unsigned size)
{
   if (text && size)
      text[0] = '\0';
   if (namesState != PROCGAME_NAMES_READY)
      return 0;
   copy_text(names.DisplayText(display), text, size);
   return 1;
}

extern "C" int procgame_flippers_enabled(void)
{
   return namesState == PROCGAME_NAMES_READY && names.FlippersEnabled() ? 1 : 0;
}

extern "C" void procgame_pump_named_switches(void)
{
   /* On the bridge's thread, as every other call on it */
   static std::vector<std::pair<int, bool>> queued;
   if (!bridge || namesState != PROCGAME_NAMES_READY || !names.TakeSwitches(queued))
      return;
   for (const auto &sw : queued)
      bridge->SetSwitch(sw.first, sw.second);
}

// --- a game with VPMU's numbers ---------------------------------------------------------------------

extern "C" int procgame_numbers_selected(void) { return numbersSelected ? 1 : 0; }
extern "C" int procgame_numbers_running(void) { return numbersRunning ? 1 : 0; }
extern "C" void procgame_set_levels(int mode) { numbers.SetLevels(mode); }
extern "C" void procgame_set_number_switch(int number, int closed) { numbers.SetSwitch(number, closed != 0); }
extern "C" int procgame_get_number_switch(int number) { return numbers.GetSwitch(number) ? 1 : 0; }
extern "C" int procgame_get_number_solenoid(int number) { return numbers.GetSolenoid(number); }
extern "C" int procgame_get_number_lamp(int number) { return numbers.GetLamp(number); }
extern "C" int procgame_get_number_mech(int number) { return numbers.GetMech(number); }
extern "C" int procgame_changed_number_solenoids(int *n, int *states, int max) { return n && states ? numbers.ChangedSolenoids(n, states, max) : 0; }
extern "C" int procgame_changed_number_lamps(int *n, int *states, int max) { return n && states ? numbers.ChangedLamps(n, states, max) : 0; }

extern "C" int procgame_screen_event(char *text, unsigned size)
{
   const std::lock_guard<std::mutex> lock(eventsMutex);
   if (events.empty() || !text || !size)
      return 0;
   copy_text(events.front(), text, size);
   events.pop_front();
   return 1;
}

extern "C" void procgame_pump_screen_events(void)
{
   static std::vector<std::string> lines;
   if (!bridge)
      return;
   lines.clear();
   bridge->TakeScreenEvents(lines);
   if (lines.empty())
      return;
   const std::lock_guard<std::mutex> lock(eventsMutex);
   for (std::string &line : lines)
      events.push_back(std::move(line));
   while (events.size() > 1024)
      events.pop_front();
}
