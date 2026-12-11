// license:BSD-3-Clause

/* PinMAME spike2 subsystem - a title's memory map, written from the game program's own tables.

   A SPIKE 2 game is a fixed-address ARM executable (loaded at 0x8000) and stripped: its settings,
   audits and high scores sit at fixed addresses in its data, and the service menu's tables name
   them. This is a port, step for step, of scripts/spike2/spike2_memmap.py of the VPMU project
   (VPMUnleashed/vpmu, BSD-3-Clause), which found the tables' forms; the map it writes is a
   pinball-memory-maps file (_fileformat 0.9) on a platform of one RAM region, "stern-spike2".

   The tables are found by their structure: each has a 12-byte descriptor {data, count, entry size} in
   the program's writable segment, and its entries point at their names.
     adjustments     44-byte entries: +0 the value's block (an i32, then its check word), +0x18 the name
     audits          the menu's 28-byte entries: +0 a function (computed audits, left out), +4 the name,
                     +0x10 the audit's index << 16 | its kind; the index picks a 16-byte entry of the
                     audit table, whose first word is the audit's block (a u32 count first)
     high scores     36-byte entries: +0 the entry's block (initials at +0x20, the value at +0x48 as a
                     u64), +0x14 the title. GRAND CHAMPION and HIGH SCORE #n are the high scores, the
                     rest the mode champions
     game state      free play, balls per game and the credit limit from the adjustments; credits,
                     players, ball and scores only for the sets VPMU measured (spike2_memstate.inc: the
                     game keeps those in plain variables no table names)

   Where it goes: <table>/pinmame/memmaps/ (index.json, platforms/stern-spike2.json,
   maps/stern/spike2/<set>.map.json), the first place VPX's PinMAME plugin and the cabinets' score
   server and NVRAM editor look. index.json names the map under "spike2", the name libpinmame runs every
   SPIKE 2 game under, and under the set's own name. A folder that holds an index.json this code did not
   write is left alone. Values are read from the running game (spike2_read_memory). */

#include "spike2_memmap.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>

namespace {

using std::string;

// Raise when the map's content for an unchanged game would change: the folders written before are
// then written again
const int kGenerator = 1;

struct MemState { const char* set; uint32_t credits, playerCount, currentPlayer, currentBall, gameOver, gameOverMask, scores; };
#include "spike2_memstate.inc"

// A 32-bit little-endian ARM ELF: the bytes of its loaded segments
struct Program {
   const uint8_t* b = nullptr;
   size_t size = 0;
   struct Seg { uint32_t va, off, fsz, msz, flags; };
   std::vector<Seg> segs;
   Seg rw = {};

   std::vector<uint8_t> bytes;

   bool Open(const string& path, string& why)
   {
      const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
      struct stat st = {};
      if (fd < 0 || fstat(fd, &st) != 0 || st.st_size < 0x34) {
         why = path + ": " + (fd < 0 ? strerror(errno) : "not a program");
         if (fd >= 0)
            close(fd);
         return false;
      }
      // Read whole, in large pieces: the title is on a FUSE drive, where a mapped file comes in by page
      // faults at a tenth of the drive's speed (Metallica's program is 117 MB: 8.4 s mapped on the HDP).
      // The game reads the same file a moment later, so the pages are not read twice
      size = (size_t)st.st_size;
      bytes.resize(size);
      posix_fadvise(fd, 0, 0, POSIX_FADV_SEQUENTIAL);
      size_t got = 0;
      while (got < size) {
         const ssize_t n = read(fd, bytes.data() + got, std::min<size_t>(size - got, 8u << 20));
         if (n <= 0)
            break;
         got += (size_t)n;
      }
      close(fd);
      if (got != size) {
         why = path + ": cannot be read whole (" + strerror(errno) + ")";
         size = 0;
         return false;
      }
      b = bytes.data();
      if (memcmp(b, "\x7f" "ELF", 4) != 0 || b[4] != 1 || b[5] != 1) {
         why = path + ": not a 32-bit little-endian ELF";
         return false;
      }
      const uint32_t phoff = Raw32(0x1c);
      const unsigned phentsize = b[0x2a] | (b[0x2b] << 8), phnum = b[0x2c] | (b[0x2d] << 8);
      bool haveRw = false;
      for (unsigned i = 0; i < phnum; i++) {
         const size_t o = (size_t)phoff + (size_t)i * phentsize;
         if (o + 32 > size)
            break;
         if (Raw32(o) != 1) // PT_LOAD
            continue;
         const Seg s = { Raw32(o + 8), Raw32(o + 4), Raw32(o + 16), Raw32(o + 20), Raw32(o + 24) };
         if ((uint64_t)s.off + s.fsz > size)
            continue;
         segs.push_back(s);
         if ((s.flags & 2) && !haveRw) {
            rw = s;
            haveRw = true;
         }
      }
      if (!haveRw)
         why = path + ": no writable segment";
      return haveRw;
   }

   uint32_t Raw32(size_t o) const { return (uint32_t)b[o] | ((uint32_t)b[o + 1] << 8) | ((uint32_t)b[o + 2] << 16) | ((uint32_t)b[o + 3] << 24); }

   // the file offset of an address inside a segment's file bytes, or -1
   int64_t Off(uint32_t va) const
   {
      for (const Seg& s : segs)
         if (s.va <= va && (uint64_t)va < (uint64_t)s.va + s.fsz)
            return (int64_t)s.off + (va - s.va);
      return -1;
   }

   uint32_t U32(uint32_t va) const
   {
      const int64_t o = Off(va);
      return (o >= 0 && (size_t)o + 4 <= size) ? Raw32((size_t)o) : 0;
   }

   // A printable NUL-terminated string at va (under 96 bytes, characters 32 to 126 and newline): true
   // and the text, which may be empty; false for anything else
   bool Text(uint32_t va, string& out) const
   {
      out.clear();
      const int64_t o = va ? Off(va) : -1;
      if (o < 0)
         return false;
      const size_t end = std::min(size, (size_t)o + 96);
      size_t e = (size_t)o;
      while (e < end && b[e])
         e++;
      if (e >= end)
         return false;
      for (size_t i = (size_t)o; i < e; i++)
         if (!((b[i] >= 32 && b[i] < 127) || b[i] == '\n'))
            return false;
      out.assign(reinterpret_cast<const char*>(b) + o, e - (size_t)o);
      return true;
   }

   bool Named(uint32_t va) const
   {
      string s;
      return Text(va, s) && !s.empty();
   }

   string Label(uint32_t va) const
   {
      string s;
      if (!Text(va, s))
         return string();
      const char* const ws = " \t\n\r\f\v";
      const size_t a = s.find_first_not_of(ws);
      if (a == string::npos)
         return string();
      return s.substr(a, s.find_last_not_of(ws) - a + 1);
   }
};

struct Table { uint32_t data = 0, count = 0, size = 0; bool found = false; };

// Every {data, count, size} in the writable segment that describes a table inside it
std::vector<Table> Descriptors(const Program& p)
{
   std::vector<Table> out;
   const uint32_t va0 = p.rw.va, fsz = p.rw.fsz;
   if (fsz < 12)
      return out;
   for (size_t o = p.rw.off; o < (size_t)p.rw.off + fsz - 12; o += 4) {
      const uint32_t data = p.Raw32(o), count = p.Raw32(o + 4), size = p.Raw32(o + 8);
      if (count >= 2 && count <= 5000 && size >= 4 && size <= 0x100 && size % 4 == 0 && va0 <= data
         && (uint64_t)data + (uint64_t)count * size <= (uint64_t)va0 + fsz)
         out.push_back({ data, count, size, true });
   }
   return out;
}

// most of a table's first entries point at a name through this field
bool NamesAt(const Program& p, const Table& t, uint32_t field)
{
   const int n = (int)std::min<uint32_t>(t.count - 1, 40);
   if (n <= 0)
      return false;
   int named = 0;
   for (int i = 1; i <= n; i++)
      named += p.Named(p.U32(t.data + (uint32_t)i * t.size + field)) ? 1 : 0;
   return named * 10 >= 6 * n;
}

struct Tables { Table adjustments, auditDisplay, auditValues, hstd; };

Tables FindTables(const Program& p)
{
   Tables t;
   const std::vector<Table> descs = Descriptors(p);
   string s;
   for (const Table& d : descs) {
      if (d.size == 0x2c && !t.adjustments.found && NamesAt(p, d, 0x18) && p.Text(p.U32(d.data + 0x18), s) && s == "INVALID")
         t.adjustments = d;
      else if (d.size == 0x1c && !t.auditDisplay.found && NamesAt(p, d, 4) && p.Text(p.U32(d.data + 4), s) && s == "INVALID")
         t.auditDisplay = d;
      else if (d.size == 0x24 && !t.hstd.found && NamesAt(p, d, 0x14) && NamesAt(p, d, 4)) {
         for (uint32_t i = 1; i < std::min<uint32_t>(d.count, 4); i++)
            if (p.Text(p.U32(d.data + i * d.size + 0x14), s) && s == "GRAND CHAMPION") {
               t.hstd = d;
               break;
            }
      }
   }
   if (t.auditDisplay.found) {
      // the audit table: an entry for every index the menu uses (a title may keep a few audits its menu
      // does not show), each a block in the writable segment
      uint32_t top = 0;
      for (uint32_t i = 0; i < t.auditDisplay.count; i++)
         top = std::max(top, p.U32(t.auditDisplay.data + i * t.auditDisplay.size + 0x10) >> 16);
      for (const Table& d : descs) {
         if (!(top < d.count && d.count <= top + 64 && d.size == 0x10))
            continue;
         bool blocks = true;
         for (uint32_t i = 1; i < std::min<uint32_t>(d.count, 8) && blocks; i++) {
            const uint32_t v = p.U32(d.data + i * d.size);
            blocks = p.rw.va <= v && (uint64_t)v < (uint64_t)p.rw.va + p.rw.msz;
         }
         if (!blocks)
            continue;
         if (!t.auditValues.found || d.count < t.auditValues.count || (d.count == t.auditValues.count && d.data < t.auditValues.data))
            t.auditValues = d;
      }
   }
   return t;
}

// Python's str.title(): a letter after anything that is not a letter is upper case, the others lower
string Title(const string& s)
{
   string out = s;
   bool inWord = false;
   for (char& c : out) {
      const bool alpha = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
      if (alpha)
         c = inWord ? (char)(c | 0x20) : (char)(c & ~0x20);
      inWord = alpha;
   }
   return out;
}

string Quote(const string& s)
{
   string out = "\"";
   for (const char c : s) {
      if (c == '"' || c == '\\') {
         out += '\\';
         out += c;
      }
      else if (c == '\n')
         out += "\\n";
      else
         out += c;
   }
   return out + '"';
}

string Format(const char* format, ...) __attribute__((format(printf, 1, 2)));
string Format(const char* format, ...)
{
   char text[512];
   va_list args;
   va_start(args, format);
   vsnprintf(text, sizeof(text), format, args);
   va_end(args);
   return text;
}

string Field(const string& label, uint32_t start, const char* encoding, int length, const char* mask = nullptr)
{
   string f = "{\"label\": " + Quote(label) + Format(", \"start\": \"0x%08X\", \"encoding\": \"%s\", \"length\": %d", start, encoding, length);
   if (mask)
      f += string(", \"mask\": \"") + mask + '"';
   return f + '}';
}

struct Counts { int adjustments = 0, audits = 0, scores = 0, champions = 0, state = 0; };

string MapText(const Program& p, const Tables& t, const string& set, Counts& n)
{
   string m;
   m += "{\n";
   m += "  \"_notes\": [\n";
   m += "    \"Generated by PinMAME's src/spike2/spike2_memmap.cpp (a port of VPMU's spike2_memmap.py) from the game\",\n";
   m += "    \"program's own tables. Adjustments are keyed by the game's adjustment table index, audits by its audit\",\n";
   m += "    \"menu index (the service menu's order); values of list-type adjustments are their index in the list.\",\n";
   m += "    \"A mode champion's value is what that mode counts. Values are read live from the running game.\"\n";
   m += "  ],\n";
   m += "  \"_fileformat\": 0.9,\n";
   m += "  \"_metadata\": {\n";
   m += "    \"version\": 1,\n";
   m += "    \"license\": \"Open Data Commons Open Database License (ODbL) v1.0\",\n";
   m += "    \"platform\": \"stern-spike2\",\n";
   m += "    \"roms\": [" + Quote(set) + ", \"spike2\"]\n";
   m += "  },\n";

   // game state: three adjustments, then what was measured for the set
   m += "  \"game_state\": {";
   std::map<string, uint32_t> byName;
   for (uint32_t i = 1; i < t.adjustments.count; i++)
      byName.emplace(p.Label(p.U32(t.adjustments.data + i * t.adjustments.size + 0x18)), p.U32(t.adjustments.data + i * t.adjustments.size));
   static const struct { const char* key; const char* label; const char* encoding; } fromAdjustments[] = {
      { "free_play", "FREE PLAY", "bool" }, { "ball_count", "BALLS PER GAME", "int" }, { "max_credits", "CREDIT LIMIT", "int" } };
   const char* sep = "\n";
   for (const auto& a : fromAdjustments) {
      const auto it = byName.find(a.label);
      if (it == byName.end() || !it->second)
         continue;
      m += sep + Format("    \"%s\": ", a.key) + Field(Title(a.label), it->second, a.encoding, 4);
      sep = ",\n";
      n.state++;
   }
   for (const MemState& s : kMemState) {
      if (set != s.set)
         continue;
      m += sep + string("    \"credits\": ") + Field("Credits", s.credits, "int", 1);
      sep = ",\n";
      m += sep + string("    \"player_count\": ") + Field("Player Count", s.playerCount, "int", 4);
      m += sep + string("    \"current_player\": ") + Field("Player", s.currentPlayer, "int", 1);
      m += sep + string("    \"current_ball\": ") + Field("Ball", s.currentBall, "int", 1);
      m += sep + string("    \"game_over\": ") + Field("Game Over", s.gameOver, "bool", 1, Format("0x%02X", s.gameOverMask).c_str());
      m += sep + string("    \"scores\": [");
      for (int i = 0; i < 4; i++)
         m += string(i ? ", " : "") + Field(Format("Player %d", i + 1), s.scores + 8 * (uint32_t)i, "int", 8);
      m += "]";
      n.state += 9;
      break;
   }
   m += "\n  },\n";

   // high scores and mode champions
   string scores, champions;
   for (uint32_t i = 1; i < t.hstd.count; i++) {
      const uint32_t e = t.hstd.data + i * t.hstd.size, block = p.U32(e);
      const string title = p.Label(p.U32(e + 0x14));
      if (!block || title.empty() || title == "INVALID")
         continue;
      const bool high = title == "GRAND CHAMPION" || title.compare(0, 10, "HIGH SCORE") == 0;
      string& list = high ? scores : champions;
      list += (list.empty() ? "\n" : ",\n") + string("    {\"label\": ") + Quote(Title(title))
         + Format(", \"initials\": {\"start\": \"0x%08X\", \"encoding\": \"ch\", \"length\": 3, \"null\": \"terminate\"}", block + 0x20)
         + Format(", \"score\": {\"start\": \"0x%08X\", \"encoding\": \"int\", \"length\": 8}}", block + 0x48);
      (high ? n.scores : n.champions)++;
   }
   m += "  \"high_scores\": [" + scores + (scores.empty() ? "" : "\n  ") + "],\n";
   m += "  \"mode_champions\": [" + champions + (champions.empty() ? "" : "\n  ") + "],\n";

   // adjustments
   m += "  \"adjustments\": {\n    \"Adjustments\": {";
   sep = "\n";
   for (uint32_t i = 1; i < t.adjustments.count; i++) {
      const uint32_t e = t.adjustments.data + i * t.adjustments.size, block = p.U32(e);
      const string label = p.Label(p.U32(e + 0x18));
      if (!block || label.empty() || label == "INVALID")
         continue;
      m += sep + Format("      \"%03u\": ", i) + Field(label, block, "int", 4);
      sep = ",\n";
      n.adjustments++;
   }
   m += "\n    }\n  },\n";

   // audits
   m += "  \"audits\": {\n    \"Audits\": {";
   sep = "\n";
   for (uint32_t i = 1; i < t.auditDisplay.count; i++) {
      const uint32_t e = t.auditDisplay.data + i * t.auditDisplay.size;
      const uint32_t func = p.U32(e), index = p.U32(e + 0x10) >> 16;
      const string label = p.Label(p.U32(e + 4));
      if (func || !index || index >= t.auditValues.count || label.empty() || label.compare(0, 6, "HIDDEN") == 0)
         continue;
      const uint32_t block = p.U32(t.auditValues.data + index * t.auditValues.size);
      if (!block)
         continue;
      m += sep + Format("      \"%03u\": ", i) + Field(label, block, "int", 4);
      sep = ",\n";
      n.audits++;
   }
   m += "\n    }\n  }\n}\n";
   return m;
}

const char kPlatform[] =
   "{\n"
   "  \"_notes\": [\n"
   "    \"Stern Spike 2: a dynamically linked ARMv7 Linux program on an i.MX6 CPU board. PinMAME runs\",\n"
   "    \"it in its own memory (src/spike2), not as CPU 0, and reads it for a map through the driver\",\n"
   "    \"(core_readMemoryHook). The game's variables are at the program's fixed addresses: its data\",\n"
   "    \"and bss, from 0x8000, below the brk heap and the mmap area. Settings, audits and high scores\",\n"
   "    \"live there too, loaded from the game's NVRAM files at boot and saved as they change.\"\n"
   "  ],\n"
   "  \"cpu\": \"ARMv7\",\n"
   "  \"endian\": \"little\",\n"
   "  \"memory_layout\": [\n"
   "    {\"label\": \"Program data\", \"address\": \"0x00008000\", \"size\": \"0x37FF8000\", \"type\": \"ram\"}\n"
   "  ]\n"
   "}\n";

bool ReadAll(const string& path, string& text)
{
   FILE* const f = fopen(path.c_str(), "rb");
   if (!f)
      return false;
   char buf[4096];
   text.clear();
   for (size_t n; (n = fread(buf, 1, sizeof(buf), f)) > 0;)
      text.append(buf, n);
   fclose(f);
   return true;
}

bool WriteAll(const string& path, const string& text)
{
   FILE* const f = fopen(path.c_str(), "wb");
   if (!f)
      return false;
   const bool ok = fwrite(text.data(), 1, text.size(), f) == text.size();
   return fclose(f) == 0 && ok;
}

bool MakeDirs(const string& path)
{
   for (size_t at = 1; at <= path.size(); at++) {
      if (at != path.size() && path[at] != '/')
         continue;
      const string part = path.substr(0, at);
      if (mkdir(part.c_str(), 0755) != 0 && errno != EEXIST)
         return false;
   }
   return true;
}

} // namespace

int spike2_write_memmaps(const char* game_program, const char* memmaps_dir, const char* set_name, char* note, unsigned note_size)
{
   const auto say = [note, note_size](const string& text) { if (note && note_size) snprintf(note, note_size, "%s", text.c_str()); };
   say("");
   if (!game_program || !memmaps_dir || !set_name || !set_name[0])
      return -1;
   const string dir = memmaps_dir, set = set_name;
   struct stat game = {};
   if (stat(game_program, &game) != 0) {
      say(string(game_program) + ": " + strerror(errno));
      return -1;
   }
   // What this code wrote before, and for which game: the same again is nothing to do. An index.json
   // without that note beside it is somebody's own folder
   const string stamp = Format("pinmame spike2 memory map, generator %d, set %s, game program of %lld bytes\n", kGenerator, set.c_str(), (long long)game.st_size);
   const string stampPath = dir + "/spike2-generated.txt";
   string was;
   const bool ours = ReadAll(stampPath, was);
   if (access((dir + "/index.json").c_str(), F_OK) == 0) {
      if (!ours) {
         say("the folder " + dir + " has an index.json this library did not write: left as it is");
         return 0;
      }
      if (was == stamp)
         return 0;
   }

   Program p;
   string why;
   if (!p.Open(game_program, why)) {
      say(why);
      return -1;
   }
   const Tables t = FindTables(p);
   if (!t.adjustments.found || !t.auditDisplay.found || !t.auditValues.found || !t.hstd.found) {
      say(Format("%s: the service menu's tables are not all found (adjustments %s, audit menu %s, audit values %s, high scores %s): a title older than this table form?",
         set.c_str(), t.adjustments.found ? "yes" : "no", t.auditDisplay.found ? "yes" : "no", t.auditValues.found ? "yes" : "no", t.hstd.found ? "yes" : "no"));
      return -1;
   }
   Counts n;
   const string map = MapText(p, t, set, n);
   const string rel = "maps/stern/spike2/" + set + ".map.json";
   if (!MakeDirs(dir + "/maps/stern/spike2") || !MakeDirs(dir + "/platforms")
      || !WriteAll(dir + '/' + rel, map) || !WriteAll(dir + "/platforms/stern-spike2.json", kPlatform)
      || !WriteAll(dir + "/index.json", "{\n  \"spike2\": " + Quote(rel) + ",\n  " + Quote(set) + ": " + Quote(rel) + "\n}\n")
      || !WriteAll(stampPath, stamp)) {
      say("the memory map could not be written under " + dir + ": " + strerror(errno));
      return -1;
   }
   say(Format("memory map for %s written to %s: %d adjustments, %d audits, %d high scores, %d mode champions, %d game state values",
      set.c_str(), (dir + '/' + rel).c_str(), n.adjustments, n.audits, n.scores, n.champions, n.state));
   return 1;
}
