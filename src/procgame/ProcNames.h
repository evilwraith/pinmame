// license:BSD-3-Clause

// PinMAME procgame subsystem - ProcNames reads the name table of a game made for its own machine.
//
// A game written for Visual Pinball speaks VPinMAME's numbers, which ProcShm carries (90 lamps, 64
// solenoids, 5 GI strings). A game written for a real machine on a P3-ROC (machineType pdb: an
// American Pinball game, Spooky's Total Nuclear Annihilation) has none: its switches, coils and RGB
// LEDs are what the names in its machine yaml say. For such a game the game process makes a second
// block beside ProcShm, /dev/shm/<ProcShm's name>.ap (the runtime's procbridge/apshm.py has the
// layout): the names once, each coil's level and how often it was driven, each LED's colour, the
// flipper-enable flag, and a ring of text lines for what the game sends to boards outside its
// P3-ROC (a score display's line).
//
// This is the host's side of that block, and all the bookkeeping a host needs on top of it, so
// that every host does it the same way: what changed since the last read, a coil pulse that began
// and ended between two reads, switches set before the game was ready, the score displays.
//
// Free of PinMAME headers, SDL and any logger, like ProcBridge. It does not own the game: a switch
// set here is handed out again by TakeSwitches() as (index, state) for ProcBridge::SetSwitch, on
// whichever thread owns the bridge.
//
// Threading: any method from any thread. One short lock guards the object's own state; nothing
// waits on the game, which is read under the block's seqlock. The "since the last read" answers
// are kept for ONE reader of each kind.

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace procgame {

class ProcNames final
{
public:
   enum Kind { Switch = 0, Coil = 1, Led = 2 };
   struct Change { int index; int value; };
   struct DisplayLine { int display; int command; };

   ~ProcNames();

   // Before a game is started: a block a killed game left behind is none of the next game's.
   static void RemoveStale();
   // Once, when the game has reported ready (it makes its block before that). False: this game
   // has no names, and nothing below answers until the next Attach().
   bool Attach();
   // The game stopped. Switches set from here on wait for the next Attach().
   void Detach();
   bool IsOpen() const;

   // The name table: the position of a name is the item's index everywhere else.
   size_t Count(Kind kind) const;
   std::string Name(Kind kind, int index) const; // empty outside the table
   std::vector<std::string> Names(Kind kind) const;
   int Index(Kind kind, const std::string& name) const; // -1 if unknown

   // A switch by name: true active, false inactive (normally-closed is the game side's business).
   // Before Attach() the newest state per name is kept and applied when the block opens, so a
   // table that sets its trough right after starting the game is not lost. A name the table does
   // not have is reported once by TakeUnknownNames(). A table may send anything here (Solters' Hot
   // Wheels table passes its plugin's own commands through SetSwitch, each one different), so what
   // is remembered is bounded: the first kUnknownMax distinct unknown names are reported, then
   // MoreUnknown() once, and nothing further is kept; before Attach() at most kEarlyMax names wait.
   static constexpr size_t kUnknownMax = 32, kEarlyMax = 4096;
   static const char* MoreUnknown() { return "(further unknown names are not reported)"; }
   void SetSwitch(const std::string& name, bool active);
   void SetSwitch(int index, bool active);
   // What to pass to ProcBridge::SetSwitch, in the order it was set.
   size_t TakeSwitches(std::vector<std::pair<int, bool>>& out);
   std::vector<std::string> TakeUnknownNames();

   // What changed since the last take, at most max rows; what does not fit comes at the next
   // take. The first take after Attach() or ResetChanges() gives every item once.
   //   coils: (index, level 0..100). A coil driven at any time since the last take is reported
   //          driven at this one, and its return to 0 at the next at the earliest, however short
   //          the pulse was (the block counts each drive).
   //   LEDs:  (index, colour as an OLE_COLOR, 0x00BBGGRR: what VBScript's RGB(r, g, b) gives and
   //          a VPX light's Color takes)
   size_t TakeCoilChanges(Change* out, size_t max);
   size_t TakeLedChanges(Change* out, size_t max);
   void ResetChanges();
   bool FlippersEnabled();

   // The raw state, for a host with a format of its own on top (HotWheels.Controller's Poll).
   bool Read(std::vector<uint8_t>& coils, std::vector<uint8_t>& leds, bool& flippers) const;

   // Score displays: the game's lines "D <display>:<command>:<text>". One row per line in the
   // order they came, (display, command); DisplayText() is that display's newest text.
   size_t TakeDisplayLines(DisplayLine* out, size_t max);
   std::string DisplayText(int display);
   // Event lines of any other kind, "<kind> <payload>", whole lines only.
   std::vector<std::string> TakeEvents();

private:
   void CloseLocked();
   bool ReadLocked(std::vector<uint8_t>& coils, std::vector<uint8_t>& leds, std::vector<uint8_t>& drives, bool& flippers) const;
   void ReadEventsLocked();
   void QueueSwitchLocked(const std::string& name, bool active);

   mutable std::mutex m_mutex;
   uint8_t* m_map = nullptr;
   size_t m_size = 0;
   bool m_writable = false; // the event ring's read counter is the host's to move
   std::vector<std::string> m_names[3];
   std::map<std::string, int> m_index[3];

   std::vector<std::pair<std::string, bool>> m_early; // switches set before the block opened
   std::vector<std::pair<int, bool>> m_switches;
   std::vector<std::string> m_unknown;
   std::map<std::string, bool> m_unknownSaid;
   bool m_unknownFull = false;

   // Coils: the level last reported, the drive count last seen, and whether a pulse's 0 is owed
   std::vector<int> m_coilReported;
   std::vector<uint8_t> m_coilDrives, m_coilOwesZero;
   std::vector<uint32_t> m_ledReported;
   bool m_coilsFirst = true, m_ledsFirst = true;
   std::deque<Change> m_coilPending, m_ledPending;

   std::deque<DisplayLine> m_displayLines;
   std::map<int, std::string> m_displayText;
   std::deque<std::string> m_events;
};

}
