// license:BSD-3-Clause

// PinMAME procgame subsystem - ProcNumbers lets a table drive a game made for its own machine by numbers.
//
// Such a game (ProcNames.h) has names and no VPinMAME numbers. American Pinball's two, Hot Wheels and Galactic Tank Force,
// have tables made for VPMU (github.com/VPMUnleashed/vpmu, its sets hotwheels_211024 and tank_260727b), which read them by
// VPMU's numbers. The game's side knows those (the runtime's procbridge/ap_numbers.py) and says them in event lines before it
// reports ready:
//    N S <index> <number>            a switch
//    N C <index> <number>            a coil, a solenoid number
//    N L <index> <red> <green> <blue>   an RGB light, three lamp numbers
// and, as a motor moves,
//    M <mech> <place>
// The index is the item's in the name table. To these come three solenoids the machine does not have but tables ask for:
// 33 the flippers are enabled, 46 and 48 the right and the left flipper, on with either winding of the coil.
//
// The numbers go past PinMAME's matrices (a lamp may be 490, a switch 0), so libpinmame hands its switch, lamp, solenoid and
// mech calls here as they are while such a game runs, as it does for a SPIKE 2 machine.
//
// Threading: any method from any thread, one lock. What has "changed" is kept for one caller.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace procgame {

class ProcNames;

class ProcNumbers final
{
public:
   static constexpr int kSwitches = 128, kSolenoids = 66;
   static constexpr int kGameOn = 33, kRightFlipper = 46, kLeftFlipper = 48;

   // The machine at rest, before the game starts: what a table says from here on is kept and told to the game when it is
   // there. tank: Galactic Tank Force, else Hot Wheels: the coils of the flippers differ
   void AtRest(bool tank);
   // The game is ready and its name table open: false when it said no numbers
   bool Begin(ProcNames& names);
   void End(); // everything it drove is off

   // SolMask(2) as VPinMAME has it: 0 on or off, 1 solenoids as levels of 0 to 255, 2 lamps too
   void SetLevels(int mode);

   void SetSwitch(int number, bool closed);
   bool GetSwitch(int number) const;
   int GetSolenoid(int number);
   int GetLamp(int number);
   int GetMech(int number);
   // Up to max numbers with their new states; the rest at the next call. A coil that was driven at any time since the last
   // call is reported driven, and off at the next at the earliest
   int ChangedSolenoids(int* numbers, int* states, int max);
   int ChangedLamps(int* numbers, int* states, int max);

private:
   struct Light { int index, channel; };

   void TakeLines();
   void Look();
   int CoilLevel(int number) const;
   int SolenoidLevel(int number) const;
   int LampLevel(const Light& light) const;
   int SolenoidState(int level) const { return m_mode > 0 ? level : level != 0; }
   int LampState(int level) const { return m_mode > 1 ? level : level != 0; }

   mutable std::mutex m_mutex;
   ProcNames* m_names = nullptr; // while a game runs
   int m_mode = 0;
   std::array<int, 2> m_left {}, m_right {}; // the solenoids of each flipper's main and hold winding

   std::array<uint8_t, kSwitches> m_closed {}, m_said {};
   std::map<int, int> m_switch;          // number -> index
   std::array<int, kSolenoids + 1> m_coil {}; // number -> index, -1 none
   std::vector<int> m_solenoid;          // index -> number, 0 none
   std::map<int, Light> m_lamp;          // number -> light
   std::map<int, int> m_place;           // mech -> place

   std::vector<uint8_t> m_coils, m_leds; // as last read
   bool m_flippers = false;

   std::array<int, kSolenoids + 1> m_toldSolenoid {};
   std::map<int, int> m_toldLamp;
};

}
