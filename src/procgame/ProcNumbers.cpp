// license:BSD-3-Clause

#include "ProcNumbers.h"
#include "ProcNames.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace procgame {

namespace {

// Closed while the machine rests: its six balls on the trough's switches and the coin door
constexpr int kAtRest[] = { 72, 73, 74, 75, 76, 77, 9 };

// A light's drive goes to the board as value ^ 1.5, of 4096; a lamp's level is that of 255
uint8_t LampCurve(uint8_t value)
{
   static const std::array<uint8_t, 256> curve = [] {
      std::array<uint8_t, 256> c {};
      for (int v = 0; v < 256; v++)
         c[(size_t)v] = (uint8_t)std::lround(std::floor(std::pow((double)v, 1.5)) * 255.0 / 4096.0);
      return c;
   }();
   return curve[value];
}

int Percent255(int percent) { return (percent * 255 + 50) / 100; }

}

void ProcNumbers::AtRest(bool tank)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   m_names = nullptr;
   m_left = tank ? std::array<int, 2> { 3, 4 } : std::array<int, 2> { 1, 2 };
   m_right = tank ? std::array<int, 2> { 16, 15 } : std::array<int, 2> { 19, 20 };
   m_closed.fill(0);
   m_said.fill(0);
   for (const int number : kAtRest)
      m_closed[(size_t)number] = 1;
}

bool ProcNumbers::Begin(ProcNames& names)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   m_names = &names;
   m_switch.clear();
   m_coil.fill(-1);
   m_solenoid.assign(names.Count(ProcNames::Coil), 0);
   m_lamp.clear();
   m_place.clear();
   m_coils.clear();
   m_leds.clear();
   m_flippers = false;
   m_toldSolenoid.fill(0);
   m_toldLamp.clear();
   TakeLines();
   if (m_switch.empty()) {
      m_names = nullptr;
      return false;
   }
   // The game itself starts from its machine at rest; what the table has said goes over that
   for (const auto& [number, index] : m_switch)
      if (number >= 0 && number < kSwitches && m_said[(size_t)number])
         names.SetSwitch(index, m_closed[(size_t)number] != 0);
   return true;
}

void ProcNumbers::End()
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   m_names = nullptr;
   std::fill(m_coils.begin(), m_coils.end(), (uint8_t)0);
   std::fill(m_leds.begin(), m_leds.end(), (uint8_t)0);
   m_flippers = false;
}

void ProcNumbers::SetLevels(int mode)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   m_mode = mode;
}

void ProcNumbers::TakeLines()
{
   for (const std::string& line : m_names->TakeEvents()) {
      char what = 0;
      int index = 0, n[3] = { 0, 0, 0 };
      if (sscanf(line.c_str(), "M %d %d", &index, &n[0]) == 2) {
         m_place[index] = n[0];
         continue;
      }
      const int got = sscanf(line.c_str(), "N %c %d %d %d %d", &what, &index, &n[0], &n[1], &n[2]);
      if (got < 3 || index < 0)
         continue;
      if (what == 'S')
         m_switch[n[0]] = index;
      else if (what == 'C' && n[0] >= 1 && n[0] <= kSolenoids && (size_t)index < m_solenoid.size()) {
         m_coil[(size_t)n[0]] = index;
         m_solenoid[(size_t)index] = n[0];
      }
      else if (what == 'L')
         for (int channel = 0; channel < got - 2; channel++)
            m_lamp.emplace(n[channel], Light { index, channel }); // the first light on an output answers for it
   }
}

// The outputs as they are now; when the game is writing them the last ones stand
void ProcNumbers::Look()
{
   if (!m_names)
      return;
   TakeLines();
   std::vector<uint8_t> coils, leds;
   bool flippers = false;
   if (m_names->Read(coils, leds, flippers)) {
      m_coils.swap(coils);
      m_leds.swap(leds);
      m_flippers = flippers;
   }
}

// ---------------------------------------------------------------------------

void ProcNumbers::SetSwitch(int number, bool closed)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   if (number < 0 || number >= kSwitches)
      return;
   m_closed[(size_t)number] = closed;
   m_said[(size_t)number] = 1;
   if (!m_names)
      return;
   if (const auto it = m_switch.find(number); it != m_switch.end())
      m_names->SetSwitch(it->second, closed);
}

bool ProcNumbers::GetSwitch(int number) const
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   return number >= 0 && number < kSwitches && m_closed[(size_t)number] != 0;
}

int ProcNumbers::CoilLevel(int number) const
{
   const int index = number >= 1 && number <= kSolenoids ? m_coil[(size_t)number] : -1;
   return index >= 0 && (size_t)index < m_coils.size() ? Percent255(m_coils[(size_t)index]) : 0;
}

int ProcNumbers::SolenoidLevel(int number) const
{
   if (number == kGameOn)
      return m_flippers ? 255 : 0;
   if (number == kLeftFlipper)
      return std::max(CoilLevel(m_left[0]), CoilLevel(m_left[1]));
   if (number == kRightFlipper)
      return std::max(CoilLevel(m_right[0]), CoilLevel(m_right[1]));
   return CoilLevel(number);
}

int ProcNumbers::LampLevel(const Light& light) const
{
   const size_t at = (size_t)light.index * 3 + (size_t)light.channel;
   return at < m_leds.size() ? LampCurve(m_leds[at]) : 0;
}

int ProcNumbers::GetSolenoid(int number)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   Look();
   return SolenoidState(SolenoidLevel(number));
}

int ProcNumbers::GetLamp(int number)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   Look();
   const auto it = m_lamp.find(number);
   return it == m_lamp.end() ? 0 : LampState(LampLevel(it->second));
}

int ProcNumbers::GetMech(int number)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   if (m_names)
      TakeLines();
   const auto it = m_place.find(number);
   return it == m_place.end() ? 0 : it->second;
}

int ProcNumbers::ChangedSolenoids(int* numbers, int* states, int max)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   int count = 0;
   const auto tell = [&](int number, int level) {
      const int state = SolenoidState(level);
      if (m_toldSolenoid[(size_t)number] == state || count >= max)
         return;
      m_toldSolenoid[(size_t)number] = state;
      numbers[count] = number;
      states[count++] = state;
   };
   if (!m_names) { // a game that is gone drives nothing
      for (int number = 1; number <= kSolenoids; number++)
         tell(number, 0);
      return count;
   }
   Look();
   for (const int number : { kGameOn, kRightFlipper, kLeftFlipper })
      tell(number, SolenoidLevel(number));
   // The coils by how often they were driven, so no pulse is lost however short
   ProcNames::Change changes[kSolenoids];
   while (count < max) {
      const size_t want = (size_t)std::min(max - count, kSolenoids);
      const size_t got = m_names->TakeCoilChanges(changes, want);
      for (size_t i = 0; i < got; i++)
         if ((size_t)changes[i].index < m_solenoid.size() && m_solenoid[(size_t)changes[i].index] > 0)
            tell(m_solenoid[(size_t)changes[i].index], Percent255(changes[i].value));
      if (got < want)
         break;
   }
   return count;
}

int ProcNumbers::ChangedLamps(int* numbers, int* states, int max)
{
   const std::lock_guard<std::mutex> lock(m_mutex);
   Look();
   int count = 0;
   for (const auto& [number, light] : m_lamp) {
      if (count >= max)
         break;
      const int state = LampState(LampLevel(light));
      int& told = m_toldLamp[number];
      if (told == state)
         continue;
      told = state;
      numbers[count] = number;
      states[count++] = state;
   }
   return count;
}

}
