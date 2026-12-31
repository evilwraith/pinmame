// license:BSD-3-Clause

#include "ProcNames.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace procgame {

// The block's layout (the runtime's procbridge/apshm.py, version 2)
static constexpr uint32_t kMagic = 0x50415056; // 'VPAP'
static constexpr uint32_t kVersion = 2;
static constexpr size_t kNamesAt = 64, kNamesMax = 32768, kCoilMax = 256, kLedMax = 512, kEventsMax = 16384;
static constexpr size_t kCoilsAt = kNamesAt + kNamesMax, kLedsAt = kCoilsAt + kCoilMax;
static constexpr size_t kEventsAt = kLedsAt + kLedMax * 3, kEdgesAt = kEventsAt + kEventsMax;
static constexpr size_t kSize = kEdgesAt + kCoilMax;
static constexpr size_t kSeq = 12, kNamesLen = 16, kFlags = 26, kEvWrite = 32, kEvRead = 36;
// Rows kept for a reader that does not come: the newest stay
static constexpr size_t kDisplayLinesMax = 256, kEventsKept = 1024; // (a game with numbers says one line for each of its items before it is ready)

static uint32_t U32(const uint8_t* p)
{
   uint32_t v;
   memcpy(&v, p, 4);
   return v;
}

// ProcShm's name is /vpx-proc-<pid of the host> (ProcBridge::MapShm); the game makes its block
// beside it
static std::string BlockPath() { return "/dev/shm/vpx-proc-" + std::to_string((int)getpid()) + ".ap"; }

ProcNames::~ProcNames()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   CloseLocked();
}

void ProcNames::RemoveStale() { unlink(BlockPath().c_str()); }

void ProcNames::CloseLocked()
{
   if (m_map)
      munmap(m_map, m_size);
   m_map = nullptr;
   m_size = 0;
   m_writable = false;
   for (int k = 0; k < 3; k++)
   {
      m_names[k].clear();
      m_index[k].clear();
   }
   m_switches.clear();
   m_coilReported.clear();
   m_coilDrives.clear();
   m_coilOwesZero.clear();
   m_ledReported.clear();
   m_coilsFirst = m_ledsFirst = true;
   m_coilPending.clear();
   m_ledPending.clear();
   m_displayLines.clear();
   m_displayText.clear();
   m_events.clear();
}

void ProcNames::Detach()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   CloseLocked();
   // The next game is told its own unknown names
   m_unknown.clear();
   m_unknownSaid.clear();
   m_unknownFull = false;
}

bool ProcNames::IsOpen() const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return m_map != nullptr;
}

bool ProcNames::Attach()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   CloseLocked();
   const std::string path = BlockPath();
   // Writable for the event ring's read counter; read only if that is refused (no events then)
   int fd = open(path.c_str(), O_RDWR | O_CLOEXEC);
   m_writable = fd >= 0;
   if (fd < 0)
      fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
   if (fd < 0)
      return false;
   struct stat st {};
   if (fstat(fd, &st) != 0 || (size_t)st.st_size < kSize)
   {
      close(fd);
      return false;
   }
   void* p = mmap(nullptr, (size_t)st.st_size, m_writable ? (PROT_READ | PROT_WRITE) : PROT_READ, MAP_SHARED, fd, 0);
   close(fd);
   if (p == MAP_FAILED)
      return false;
   m_map = static_cast<uint8_t*>(p);
   m_size = (size_t)st.st_size;
   const uint32_t len = U32(m_map + kNamesLen);
   if (U32(m_map) != kMagic || U32(m_map + 4) != kVersion || len == 0 || len > kNamesMax)
   {
      CloseLocked(); // another version's block, or one whose names are not written
      return false;
   }
   std::istringstream in(std::string(reinterpret_cast<const char*>(m_map + kNamesAt), len));
   std::string kind, name;
   int index;
   while (in >> kind >> index)
   {
      in.get();
      std::getline(in, name);
      std::vector<std::string>& list = m_names[kind == "S" ? Switch : kind == "C" ? Coil : Led];
      if (index >= 0 && index < 4096)
      {
         if ((int)list.size() <= index)
            list.resize(index + 1);
         list[index] = name;
      }
   }
   if (m_names[Coil].size() > kCoilMax)
      m_names[Coil].resize(kCoilMax);
   if (m_names[Led].size() > kLedMax)
      m_names[Led].resize(kLedMax);
   for (int k = 0; k < 3; k++)
      for (size_t i = 0; i < m_names[k].size(); i++)
         m_index[k][m_names[k][i]] = (int)i;
   // What the table set while the game was starting
   std::vector<std::pair<std::string, bool>> early;
   early.swap(m_early);
   for (const auto& [swName, active] : early)
      QueueSwitchLocked(swName, active);
   return true;
}

size_t ProcNames::Count(Kind kind) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return m_names[kind].size();
}

std::string ProcNames::Name(Kind kind, int index) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return index >= 0 && (size_t)index < m_names[kind].size() ? m_names[kind][index] : std::string();
}

std::vector<std::string> ProcNames::Names(Kind kind) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return m_names[kind];
}

int ProcNames::Index(Kind kind, const std::string& name) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   const auto it = m_index[kind].find(name);
   return it == m_index[kind].end() ? -1 : it->second;
}

// --- switches ---------------------------------------------------------------------------------------

void ProcNames::QueueSwitchLocked(const std::string& name, bool active)
{
   const auto it = m_index[Switch].find(name);
   if (it != m_index[Switch].end())
      m_switches.emplace_back(it->second, active);
   else if (m_unknownSaid.find(name) == m_unknownSaid.end())
   {
      // Bounded: a table can make up names without end
      if (m_unknownSaid.size() < kUnknownMax)
      {
         m_unknownSaid[name] = true;
         m_unknown.push_back(name);
      }
      else if (!m_unknownFull)
      {
         m_unknownFull = true;
         m_unknown.push_back(MoreUnknown());
      }
   }
}

void ProcNames::SetSwitch(const std::string& name, bool active)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   if (m_map)
   {
      QueueSwitchLocked(name, active);
      return;
   }
   // The newest state per name, in the order the names were first set
   for (auto& entry : m_early)
      if (entry.first == name)
      {
         entry.second = active;
         return;
      }
   if (m_early.size() < kEarlyMax) // no machine has more switches than its name table can number
      m_early.emplace_back(name, active);
}

void ProcNames::SetSwitch(int index, bool active)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   if (m_map && index >= 0 && (size_t)index < m_names[Switch].size())
      m_switches.emplace_back(index, active);
}

size_t ProcNames::TakeSwitches(std::vector<std::pair<int, bool>>& out)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   out.clear();
   out.swap(m_switches);
   return out.size();
}

std::vector<std::string> ProcNames::TakeUnknownNames()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   std::vector<std::string> out;
   out.swap(m_unknown);
   return out;
}

// --- state ------------------------------------------------------------------------------------------

bool ProcNames::ReadLocked(std::vector<uint8_t>& coils, std::vector<uint8_t>& leds, std::vector<uint8_t>& edges, bool& flippers) const
{
   if (!m_map)
      return false;
   coils.resize(m_names[Coil].size());
   edges.resize(m_names[Coil].size());
   leds.resize(m_names[Led].size() * 3);
   const auto* seq = reinterpret_cast<const std::atomic<uint32_t>*>(m_map + kSeq);
   for (int tries = 0; tries < 8; tries++)
   {
      const uint32_t s1 = seq->load(std::memory_order_acquire);
      if (s1 & 1)
         continue;
      memcpy(coils.data(), m_map + kCoilsAt, coils.size());
      memcpy(edges.data(), m_map + kEdgesAt, edges.size());
      memcpy(leds.data(), m_map + kLedsAt, leds.size());
      flippers = (m_map[kFlags] & 1) != 0;
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq->load(std::memory_order_relaxed) == s1)
         return true;
   }
   return false; // the game was writing: what was read before stands
}

bool ProcNames::Read(std::vector<uint8_t>& coils, std::vector<uint8_t>& leds, bool& flippers) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   std::vector<uint8_t> edges;
   return ReadLocked(coils, leds, edges, flippers);
}

bool ProcNames::FlippersEnabled()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return m_map && (m_map[kFlags] & 1) != 0;
}

void ProcNames::ResetChanges()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   m_coilsFirst = m_ledsFirst = true;
   m_coilPending.clear();
   m_ledPending.clear();
}

static size_t Take(std::deque<ProcNames::Change>& pending, ProcNames::Change* out, size_t max)
{
   size_t n = 0;
   while (n < max && !pending.empty())
   {
      out[n++] = pending.front();
      pending.pop_front();
   }
   return n;
}

size_t ProcNames::TakeCoilChanges(Change* out, size_t max)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   std::vector<uint8_t> coils, leds, edges;
   bool flippers = false;
   if (ReadLocked(coils, leds, edges, flippers))
   {
      const size_t n = coils.size();
      if (m_coilsFirst || m_coilReported.size() != n)
      {
         m_coilReported.assign(n, 0);
         m_coilOwesZero.assign(n, 0);
         m_coilDrives = edges; // drives before the first take are not this reader's
         m_coilPending.clear();
      }
      for (size_t i = 0; i < n; i++)
      {
         const int level = coils[i];
         // How often the coil went from off to driven since the last take. Each is reported as an
         // edge of its own: off first if the coil was last reported driven, then driven. A drive
         // that is over by now is reported at full level and its 0 is owed to the next take, so a
         // reader that acts on what it is given sees every pulse, however short
         int risen = m_coilsFirst ? 0 : (uint8_t)(edges[i] - m_coilDrives[i]);
         m_coilDrives[i] = edges[i];
         int reported = m_coilReported[i];
         bool justRaised = false;
         if (m_coilOwesZero[i] && risen == 0 && level == 0)
         {
            m_coilPending.push_back({ (int)i, 0 });
            reported = 0;
         }
         m_coilOwesZero[i] = 0;
         for (; risen > 0; risen--)
         {
            if (reported != 0)
               m_coilPending.push_back({ (int)i, 0 });
            reported = (risen == 1 && level != 0) ? level : 100;
            m_coilPending.push_back({ (int)i, reported });
            justRaised = true;
         }
         if (level == 0 && reported != 0)
         {
            if (justRaised)
               m_coilOwesZero[i] = 1;
            else
            {
               m_coilPending.push_back({ (int)i, 0 });
               reported = 0;
            }
         }
         else if (level != reported)
         {
            m_coilPending.push_back({ (int)i, level });
            reported = level;
         }
         else if (m_coilsFirst)
            m_coilPending.push_back({ (int)i, level });
         m_coilReported[i] = reported;
      }
      m_coilsFirst = false;
   }
   return Take(m_coilPending, out, max);
}

size_t ProcNames::TakeLedChanges(Change* out, size_t max)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   std::vector<uint8_t> coils, leds, edges;
   bool flippers = false;
   if (ReadLocked(coils, leds, edges, flippers))
   {
      const size_t n = leds.size() / 3;
      if (m_ledsFirst || m_ledReported.size() != n)
      {
         m_ledReported.assign(n, 0);
         m_ledPending.clear();
      }
      for (size_t i = 0; i < n; i++)
      {
         const uint32_t colour = (uint32_t)leds[i * 3] | ((uint32_t)leds[i * 3 + 1] << 8) | ((uint32_t)leds[i * 3 + 2] << 16);
         if (m_ledsFirst || colour != m_ledReported[i])
         {
            m_ledPending.push_back({ (int)i, (int)colour });
            m_ledReported[i] = colour;
         }
      }
      m_ledsFirst = false;
   }
   return Take(m_ledPending, out, max);
}

// --- events -----------------------------------------------------------------------------------------

void ProcNames::ReadEventsLocked()
{
   if (!m_map || !m_writable)
      return;
   // One writer (the game: the bytes first, then its counter, written as four bytes and not as one
   // word) and one reader (here). A write counter that reads further ahead than the ring is long,
   // or behind the read counter, is a counter caught half written: nothing is taken and nothing
   // moves, the next read finds it whole
   const uint32_t write = U32(m_map + kEvWrite);
   const uint32_t read = U32(m_map + kEvRead);
   const uint32_t pending = write - read;
   if (pending == 0 || pending > kEventsMax)
      return;
   std::string data(pending, '\0');
   const size_t pos = read % kEventsMax, first = std::min<size_t>(pending, kEventsMax - pos);
   memcpy(data.data(), m_map + kEventsAt + pos, first);
   if (first < pending)
      memcpy(data.data() + first, m_map + kEventsAt, pending - first);
   const size_t end = data.rfind('\n');
   if (end == std::string::npos)
      return; // a line the game has not finished
   for (size_t at = 0; at <= end;)
   {
      const size_t nl = data.find('\n', at);
      const std::string line(data, at, nl - at);
      at = nl + 1;
      if (line.size() > 2 && line[0] == 'D' && line[1] == ' ')
      {
         // "D <display>:<command>:<text>": the text last, it may hold anything
         const size_t c1 = line.find(':', 2), c2 = c1 == std::string::npos ? c1 : line.find(':', c1 + 1);
         if (c2 == std::string::npos)
            continue;
         const int display = atoi(line.c_str() + 2), command = atoi(line.c_str() + c1 + 1);
         m_displayText[display] = line.substr(c2 + 1);
         m_displayLines.push_back({ display, command });
         if (m_displayLines.size() > kDisplayLinesMax)
            m_displayLines.pop_front();
      }
      else if (!line.empty())
      {
         m_events.push_back(line);
         if (m_events.size() > kEventsKept)
            m_events.pop_front();
      }
   }
   reinterpret_cast<std::atomic<uint32_t>*>(m_map + kEvRead)->store(read + (uint32_t)(end + 1), std::memory_order_release);
}

size_t ProcNames::TakeDisplayLines(DisplayLine* out, size_t max)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   ReadEventsLocked();
   size_t n = 0;
   while (n < max && !m_displayLines.empty())
   {
      out[n++] = m_displayLines.front();
      m_displayLines.pop_front();
   }
   return n;
}

std::string ProcNames::DisplayText(int display)
{
   std::lock_guard<std::mutex> lock(m_mutex);
   ReadEventsLocked();
   const auto it = m_displayText.find(display);
   return it == m_displayText.end() ? std::string() : it->second;
}

std::vector<std::string> ProcNames::TakeEvents()
{
   std::lock_guard<std::mutex> lock(m_mutex);
   ReadEventsLocked();
   std::vector<std::string> out(m_events.begin(), m_events.end());
   m_events.clear();
   return out;
}

}
