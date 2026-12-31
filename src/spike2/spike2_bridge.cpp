// license:BSD-3-Clause

/* PinMAME spike2 subsystem - the game process and its two shared blocks (spike2_public.h).

   This is the SPIKE 2 controller the ALP4K fork of Visual Pinball carried as a class of its own
   (standalone/inc/pad/PADController.h, itself PAD's vpx/padcontroller.py reduced to the exchange a
   table needs), moved here so that every host of libpinmame drives a SPIKE 2 game through the
   ordinary controller calls. The block layouts are PAD's padsw.h and padled.h (versions 5 to 9). */

#include "spike2_public.h"
#include "spike2_memmap.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <sys/wait.h>

namespace {

using std::string;

// ---- block layouts (PAD's padsw.h / padled.h) ---------------------------------------------------
constexpr int kSwBytes = 4096, kLedBytes = 16384, kMaxId = 256, kNodes = 16, kLedIdx = 96, kCoils = 16;
constexpr int kSwGen = 4, kSwScrGen = 276, kSwScrHeld = 280, kSwMrg = 540, kSwScrSrc = 800;
constexpr int kLedVal = 20, kLedCoil = 1556, kLedSeen = 3232;
constexpr int kDriveTps = 4780, kDriveUntil = 4784, kDrivePulseT = 5808, kDriveHoldT = 6320;
constexpr int kRulePwr = 15556, kRuleIn = 15812, kServo = 0x80; // rule_in kServo: a servo, rule_pwr its setpoint
constexpr int kStepCfg = 16072, kStepPos = 16088, kSteppers = 4; // version 8: a board's steppers, steps from home
constexpr int kMagMode = 16344;                                 // version 9: the Mag Sensor board's mode
constexpr int kVpmuMechs = 16348, kVpmuMech = 16352, kVpmuMechMax = 8; // ours, after PAD's layout: the mechs of VPMU's device model
constexpr int kCheckPulseMs = 2;   // a coil command this short is the game checking the driver, not a fire
constexpr int kMinPulseMs = 40;   // a coil pulse shorter than a frame still shows
constexpr int kSettleMs = 2500;   // the table's balls roll into its trough before the game is handed its switches
constexpr unsigned kLedMagic = 0x44454C50u; // 'PLED'
constexpr unsigned kAudioRing = 1u << 16;   // stereo frames

int64_t NowMs()
{
   return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
unsigned U32(const uint8_t* p, int off) { unsigned v; memcpy(&v, p + off, 4); return v; }
unsigned U16(const uint8_t* p, int off) { unsigned short v; memcpy(&v, p + off, 2); return v; }

void (*s_logInfo)(const char*) = nullptr;
void (*s_logError)(const char*) = nullptr;

void Log(bool error, const char* format, ...) __attribute__((format(printf, 2, 3)));
void Log(bool error, const char* format, ...)
{
   char text[1024];
   va_list arg;
   va_start(arg, format);
   vsnprintf(text, sizeof(text), format, arg);
   va_end(arg);
   void (*const sink)(const char*) = error ? s_logError : s_logInfo;
   if (sink)
      sink(text);
   else
      fprintf(stderr, "%s\n", text);
}
#define LOGI(...) Log(false, "[spike2] " __VA_ARGS__)
#define LOGE(...) Log(true, "[spike2] " __VA_ARGS__)

struct LampGroup {
   std::vector<std::pair<int, int>> leds;
   string order;
   bool rgb = false, mix = false; // mix: a GI's coloured strings, one letter each (R, G, B, or W for a white one)
};
struct Fake { // a motor the table has no object for: its coil, its two end stops, its travel time
   int node = 0, idx = 0, openId = 0, closedId = 0, travelMs = 400;
   bool open = false;
   int64_t movingUntil = 0;
};
struct Mech {
   int node = -1, motor = 0; // node -1: the Mag Sensor board's mode
};
// The helper process (s2game.py) of one run
struct Helper {
   pid_t pid = 0;
   string title, dir, stage, lcd;
   string set; // the set's name when the title is a set folder (SetLayout), else ""
   int64_t startMs = 0;
   time_t startWall = 0;
};
struct Setup {
   string dir, map, stage, lcd, wl, rt, gpu;
};

struct Bridge {
   std::mutex mx; // the host's script thread, the machine's thread (start, stop) and a host's loading screen

   bool selected = false;
   Setup setup;

   // the map
   string mapName;                       // what the table calls the game
   string title;                         // the Stern title it runs
   std::set<string> muted;               // lower-case names of the table's sounds that stay silent
   std::map<int, int> solNumbers;        // map number -> coil key (node * 16 + index)
   std::vector<int> coilNumbers[kNodes * kCoils];
   std::map<int, LampGroup> lampGroups;  // lamp number -> its LEDs
   std::map<int, std::vector<std::pair<int, int>>> rawLamps; // lamp number -> LEDs read as their level, 0..255 (PAD's raw_lamp_rewrite)
   std::map<string, int> cabinet;
   std::map<int, int> switchRewrite;
   std::map<int, int> swIds;             // node * 64 + input bit -> switch id
   std::vector<Fake> fakes;
   std::map<int, Mech> mechs;            // GetMech number -> what it reads
   int gameOnNumber = 0;
   std::vector<int> gameOnCoils;
   int solMax = 68;
   bool manual = false;                  // "face manual": the factory manual's numbers (VPMU's table format); nothing is numbered 1000+
   int levels = 0;                       // the host's output mode, PinMAME's SolMask(2): 2 = lamps and coils as levels, 0 to 255

   // the run
   Helper pre;                           // started ahead, not adopted by a machine yet
   pid_t setupPid = 0;                   // "spike2-run setup": a card image in the folder is being made into its set
   int64_t setupStartMs = 0;
   bool started = false;                 // between spike2_start() and spike2_stop()
   pid_t helperPid = 0;
   string stage;
   int64_t startMs = 0, nextAttachMs = 0, lastPollMs = -1;
   time_t startWall = 0;
   bool published = false;
   int64_t playStartMs = 0;              // when the table began to play
   uint8_t* sw = nullptr;
   uint8_t* led = nullptr;
   uint8_t held[kMaxId] = {};
   bool heldKnown[kMaxId] = {};

   std::map<int, int> lampState, solState;
   std::set<int> lampPending, solPending, solUnreadOn;
   std::map<int, std::vector<int>> ruleCoils; // switch id -> the coils its rule fires
   bool coilSeenValid[kNodes * kCoils] = {};
   int coilSeenCount[kNodes * kCoils] = {};
   unsigned coilSeenUntil[kNodes * kCoils] = {};
   int64_t coilOffAt[kNodes * kCoils] = {};
   std::set<int> servos;                 // numbers of coils that are servos: solState holds their setpoint, 0 to 255
   int servoLogBudget = 30, solLogBudget = 400, swLogBudget = 2000, fakeLogBudget = 40;
   int magModeSeen = 0;
   bool firstPollLogged = false;

   // sound: the reader thread fills the ring, the machine's stream empties it
   std::thread audioThread;
   std::atomic<bool> audioStop { false };
   std::mutex audioMx;
   std::vector<short> ring = std::vector<short>(2 * kAudioRing);
   unsigned ringHead = 0, ringCount = 0; // frames
   std::atomic<unsigned> audioRate { 0 }, audioChannels { 0 };
   uint64_t audioDropped = 0;
} g;

// ---- the title's map ----------------------------------------------------------------------------

// The Stern title a map file is for: its "game" line, or the file's own name.
string MapGame(const string& path, const string& name)
{
   std::ifstream f(path);
   string line;
   while (std::getline(f, line)) {
      std::istringstream in(line);
      string word, game;
      if ((in >> word) && word == "game" && (in >> game))
         return game;
   }
   return name;
}

// The set layout (plan 15): <dir> is a table's pinmame/roms folder and the map is named after the set.
// The card's game folder is <dir>/<set>/, its OS stage <dir>/<set>.os.tar, and the map's "game" line gives
// the folder's name on the card, which the game expects its directory to be called. A <dir> with
// <title>/ and stage-os.tar is the layout before it; the OS stage's place tells the two apart.
bool SetLayout(const string& dir, const string& map)
{
   struct stat st;
   return !map.empty() && access((dir + '/' + map + ".os.tar").c_str(), R_OK) == 0 && stat((dir + '/' + map).c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

// Some machines share a card and differ in what the machine's own memory says it is: Batman 66's Super LE is the LE's
// card byte for byte (VPMU's bm66_114s, 1.4.6). Such an edition is a set of its own by name, with saved data, logs and
// memory map of its own, that runs on the other set's files; a blank store gets its model code.
struct Edition { const char *set, *files, *cabinet, *description; };
constexpr Edition kEditions[] = {
   { "bm66_114s", "bm66_114h", "I3", "Batman 66 Super LE 1.14.0" },
};
const Edition* EditionOf(const string& set)
{
   for (const Edition& e : kEditions)
      if (set == e.set)
         return &e;
   return nullptr;
}

// The name a map's files go by in the folder: its own, but for an edition
string FilesOf(const string& dir, const string& map)
{
   const Edition* const e = EditionOf(map);
   return e && !SetLayout(dir, map) && SetLayout(dir, e->files) ? string(e->files) : map;
}
bool HasSet(const string& dir, const string& map) { return SetLayout(dir, FilesOf(dir, map)); }
string MapPath(const string& dir, const string& map) { return dir + '/' + FilesOf(dir, map) + ".padmap"; }

// Where a map's title tree is
string TreeDir(const string& dir, const string& map, const string& title) { return dir + '/' + (HasSet(dir, map) ? FilesOf(dir, map) : title); }

// The one title a directory holds: a <map>.padmap whose title has its tree beside it. "" for none or several.
string OnlyMap(const string& dir, int* count)
{
   string found;
   int titles = 0;
   if (DIR* const d = opendir(dir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const string name = e->d_name;
         if (name.size() <= 7 || name.compare(name.size() - 7, 7, ".padmap") != 0)
            continue;
         const string map = name.substr(0, name.size() - 7);
         struct stat st;
         if (stat(TreeDir(dir, map, MapGame(dir + '/' + name, map)).c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
            found = map;
            titles++;
         }
      }
      closedir(d);
   }
   if (count)
      *count = titles;
   return titles == 1 ? found : string();
}

string NativeHelper();

// A table patched by PAD's kit calls its game by PAD's title name (james_bond_le) and numbers the machine as
// PAD's map does, where the setup made a set and a map with the factory's numbers (VPMU's table format). Such
// a table runs the set of that title with PAD's own map: <dir>/<name>.padmap when somebody put one there, else
// the one that comes with this library, spike2/padmaps/<name>.padmap beside the helper.
struct PadTable {
   string map;  // PAD's map, "" for none
   string game; // the Stern title it is for
   string set;  // the set in the folder that is this title, "" for none or several
};

bool PadLookup(const string& dir, const string& name, PadTable& out)
{
   out = PadTable();
   const string helper = NativeHelper(); // the set layout is the native helper's only
   if (name.empty() || name.find('/') != string::npos || helper.empty() || HasSet(dir, name))
      return false;
   for (const string& path : { dir + '/' + name + ".padmap", helper.substr(0, helper.find_last_of('/')) + "/spike2/padmaps/" + name + ".padmap" })
      if (access(path.c_str(), R_OK) == 0) {
         out.map = path;
         break;
      }
   out.game = out.map.empty() ? name : MapGame(out.map, name);
   int sets = 0, same = 0;
   if (DIR* const d = opendir(dir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const string file = e->d_name;
         if (file.size() <= 7 || file.compare(file.size() - 7, 7, ".padmap") != 0)
            continue;
         const string set = file.substr(0, file.size() - 7);
         if (!SetLayout(dir, set))
            continue;
         sets++;
         if (MapGame(dir + '/' + file, set) == out.game) {
            out.set = set;
            same++;
         }
      }
      closedir(d);
   }
   if (same != 1)
      out.set.clear();
   // the name is a PAD table's when there is a map for it or a set of that title: not any name a table may ask for
   return sets > 0 && (!out.map.empty() || same > 0);
}

// Loads <path>, the map of what the table calls <name>. setMap: the map the setup made for the set that runs
// under PAD's map, which has what only the running card says: its switch ids by board and input.
void LoadMap(const string& name, const string& path, const string& setMap = string())
{
   g.mapName = name;
   g.title = name;
   g.solNumbers.clear();
   g.lampGroups.clear();
   g.rawLamps.clear();
   g.cabinet.clear();
   g.switchRewrite.clear();
   g.swIds.clear();
   g.gameOnNumber = 0;
   g.gameOnCoils.clear();
   g.solMax = 68;
   g.manual = false;
   g.muted.clear();
   g.fakes.clear();
   g.mechs.clear();
   std::ifstream f(path);
   if (!f.good())
      LOGE("no map at %s: only the 1000+ numbers will work", path.c_str());
   string line;
   while (std::getline(f, line)) {
      std::istringstream in(line);
      string word;
      if (!(in >> word) || word[0] == '#')
         continue;
      if (word == "solmax")
         in >> g.solMax;
      else if (word == "face") {
         // face manual: the map numbers the machine as its factory manual does (a table written for VPMU's
         // spike2.vbs): a switch number is looked up in the swrw lines whatever its size, and no LED or coil
         // is also reported under a 1000+ number (a light number can be past 1000 itself)
         string face;
         if (in >> face)
            g.manual = (face == "manual");
      }
      else if (word == "game") {
         string game;
         if (in >> game)
            g.title = game;
      }
      else if (word == "mech") {
         // mech <n> stepper <node> <motor> | mech <n> magmode
         Mech m;
         int n;
         string kind;
         if (in >> n >> kind) {
            if (kind == "magmode")
               g.mechs[n] = m;
            else if (kind == "stepper" && (in >> m.node >> m.motor) && m.node >= 0 && m.node < kNodes && m.motor >= 0 && m.motor < kSteppers)
               g.mechs[n] = m;
         }
      }
      else if (word == "sol") {
         int n, node, idx;
         if (in >> n >> node >> idx)
            g.solNumbers[n] = node * kCoils + idx;
      }
      else if (word == "gameon") {
         int node, idx;
         in >> g.gameOnNumber;
         while (in >> node >> idx)
            g.gameOnCoils.push_back(node * kCoils + idx);
      }
      else if (word == "lamp") {
         LampGroup grp;
         int n, node, idx;
         if (!(in >> n >> grp.order))
            continue;
         while (in >> node >> idx)
            grp.leds.emplace_back(node, idx);
         if (grp.order != "-" && grp.order.size() == grp.leds.size() && grp.leds.size() >= 2) {
            string sorted = grp.order;
            std::sort(sorted.begin(), sorted.end());
            grp.mix = sorted != "BGR" && sorted.find_first_not_of("BGRW") == string::npos;
         }
         grp.rgb = (!grp.mix && grp.order != "-" && grp.leds.size() == 3);
         g.lampGroups[n] = grp;
      }
      else if (word == "rawlamp") {
         // rawlamp <number> <node> <index> [<node> <index> ...]: the brightest of these LEDs as its level,
         // 0..255, where a lamp is otherwise off / on or a colour (a flasher a table fades by the level)
         std::vector<std::pair<int, int>> leds;
         int n, node, idx;
         if (!(in >> n))
            continue;
         while (in >> node >> idx)
            leds.emplace_back(node, idx);
         if (!leds.empty())
            g.rawLamps[n] = leds;
      }
      else if (word == "cab") {
         string what;
         int n;
         if (in >> what >> n)
            g.cabinet[what] = n;
      }
      else if (word == "swrw") {
         int from, to;
         if (in >> from >> to)
            g.switchRewrite[from] = to;
      }
      else if (word == "mute") {
         // the rest of the line is a sound's name (names have spaces)
         string sound;
         std::getline(in >> std::ws, sound);
         while (!sound.empty() && (sound.back() == '\r' || sound.back() == ' '))
            sound.pop_back();
         for (char& ch : sound)
            ch = (char)tolower((unsigned char)ch);
         if (!sound.empty())
            g.muted.insert(sound);
      }
      else if (word == "swid") {
         int node, bit, id;
         if (in >> node >> bit >> id)
            g.swIds[node * 64 + bit] = id;
      }
      else if (word == "fake") {
         // fake <coil node> <coil index> <open switch id> <closed switch id> <travel ms>
         Fake fk;
         if (in >> fk.node >> fk.idx >> fk.openId >> fk.closedId >> fk.travelMs && fk.openId > 0 && fk.openId < kMaxId && fk.closedId > 0 && fk.closedId < kMaxId)
            g.fakes.push_back(fk);
      }
   }
   if (!setMap.empty()) {
      g.swIds.clear();
      g.fakes.clear(); // stand-ins for motors PAD's shim does not run: the device model runs them and closes their end stops
      std::ifstream own(setMap);
      while (std::getline(own, line)) {
         std::istringstream in(line);
         string word, what;
         int node, bit, id;
         if (!(in >> word))
            continue;
         if (word == "swid" && (in >> node >> bit >> id))
            g.swIds[node * 64 + bit] = id;
         else if (word == "cab" && (in >> what >> id) && !g.cabinet.count(what))
            g.cabinet[what] = id; // some of PAD's maps name no cabinet switch; both kinds of map write 1000 + the id
      }
   }
   // every number a coil is reported under: its 1000+ number first, then the map's
   for (int key = 0; key < kNodes * kCoils; key++) {
      g.coilNumbers[key].clear();
      g.coilNumbers[key].push_back(1000 + key);
   }
   for (const auto& [n, key] : g.solNumbers)
      if (key >= 0 && key < kNodes * kCoils)
         g.coilNumbers[key].push_back(n);
   LOGI("game %s%s%s: map %s (%s), %d solenoids, %d lamp groups, %d raw lamps, %d switch ids, sol_max %d, %d sounds muted, %d mechs", name.c_str(),
      g.title != name ? " on " : "", g.title != name ? g.title.c_str() : "", !g.solNumbers.empty() ? "loaded" : "missing", path.c_str(),
      (int)g.solNumbers.size(), (int)g.lampGroups.size(), (int)g.rawLamps.size(), (int)g.swIds.size(), g.solMax, (int)g.muted.size(), (int)g.mechs.size());
}

// ---- the game process ---------------------------------------------------------------------------

// The helper that builds the game's sandbox and runs it: spike2-run, beside this library (src/spike2/
// spike2_run.cpp). A title prepared before it existed carries the script it was ported from, s2game.py,
// which is used when the library has no helper beside it.
string NativeHelper()
{
   Dl_info info = {};
   if (!dladdr((const void*)&spike2_set_log, &info) || !info.dli_fname)
      return string();
   string path = info.dli_fname;
   const size_t slash = path.find_last_of('/');
   path = (slash == string::npos ? string(".") : path.substr(0, slash)) + "/spike2-run";
   return access(path.c_str(), X_OK) == 0 ? path : string();
}

bool HaveHelper(const string& dir) { return !NativeHelper().empty() || access((dir + "/s2game.py").c_str(), R_OK) == 0; }

// ---- a card image waiting in the folder (plan 19) ------------------------------------------------------
// A table's roms folder may hold Stern's card image and nothing else of the title yet: the helper's "setup"
// makes the set from it (the game folder, the OS stage, the map with the factory numbers) and removes the
// image. That takes one to four minutes, once, and is started as early as the game would be.

// The card image in a folder: "*.sdcard.raw.zip", or the raw image. "" for none.
string CardIn(const string& dir)
{
   string found;
   if (DIR* const d = opendir(dir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const string name = e->d_name;
         const auto ends = [&](const char* tail) { const size_t n = strlen(tail); return name.size() > n && name.compare(name.size() - n, n, tail) == 0; };
         if (ends(".sdcard.raw.zip") || ends(".sdcard.raw")) {
            found = name;
            break;
         }
      }
      closedir(d);
   }
   return found;
}

// A card image waits to be set up: there is one, and the folder holds no set at all yet (an OS stage with
// its game folder beside it). A folder that has its set keeps running it, whatever else lies there.
bool CardWaits(const string& dir)
{
   if (CardIn(dir).empty())
      return false;
   bool any = false;
   if (DIR* const d = opendir(dir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const string name = e->d_name;
         if (name.size() > 7 && name.compare(name.size() - 7, 7, ".os.tar") == 0 && SetLayout(dir, name.substr(0, name.size() - 7)))
            any = true;
      }
      closedir(d);
   }
   return !any;
}

string LastLine(const string& path)
{
   std::ifstream f(path);
   string line, last;
   while (std::getline(f, line))
      if (!line.empty())
         last = line;
   return last;
}

// What a host that waits for the setup may read without the bridge's lock (spike2_start holds that for
// as long as the setup runs): whether one runs, and for which folder
std::atomic<bool> s_setupRunning { false };
std::mutex s_setupMx;
string s_setupDir, s_setupText; // the text and the fraction last read: the helper removes its file a moment before it ends
float s_setupFraction = -1.f;

string SetupLog(const string& dir)
{
   const size_t cut = dir.find_last_of('/');
   return (cut == string::npos ? string(".") : dir.substr(0, cut)) + "/spike2-log/setup.log";
}

void StartSetup(const string& dir)
{
   if (g.setupPid > 0)
      return;
   const string native = NativeHelper(), card = CardIn(dir);
   if (native.empty() || !CardWaits(dir))
      return;
   const char* const argv[] = { native.c_str(), "setup", dir.c_str(), nullptr };
   const char* const envp[] = { "PATH=/usr/bin:/bin:/usr/sbin:/sbin", "HOME=/tmp", nullptr };
   const pid_t pid = fork();
   if (pid == 0) {
      setsid();
      prctl(PR_SET_PDEATHSIG, SIGTERM);
      syscall(SYS_close_range, 3u, ~0u, 0u);
      const int null = open("/dev/null", O_WRONLY); // what it says is in its log (SetupLog), not in the host's output
      if (null >= 0)
         dup2(null, 1);
      execve(native.c_str(), const_cast<char* const*>(argv), const_cast<char* const*>(envp));
      _exit(127);
   }
   if (pid > 0) {
      g.setupPid = pid;
      g.setupStartMs = NowMs();
      {
         const std::lock_guard<std::mutex> lock(s_setupMx);
         s_setupDir = dir;
         s_setupText = "Reading the game card";
         s_setupFraction = -1.f;
      }
      s_setupRunning.store(true);
      LOGI("the card image %s in %s is being set up (pid %d): the game folder, the OS stage and the map are made from it, once; this takes one to four minutes", card.c_str(),
         dir.c_str(), (int)pid);
   }
   else
      LOGE("could not start the card's setup: fork failed (%s)", strerror(errno));
}

void StopSetup(const char* why)
{
   if (g.setupPid <= 0)
      return;
   LOGI("stopping the card's setup (pid %d): %s", (int)g.setupPid, why);
   kill(g.setupPid, SIGTERM);
   int status = 0;
   for (int i = 0; i < 50 && waitpid(g.setupPid, &status, WNOHANG) == 0; i++)
      usleep(100000);
   kill(g.setupPid, SIGKILL);
   waitpid(g.setupPid, &status, WNOHANG);
   g.setupPid = 0;
   s_setupRunning.store(false);
}

// Waits for the card's setup to end. "" when it made the set, else what its log says last
string FinishSetup(const string& dir)
{
   if (g.setupPid <= 0)
      return string();
   int status = 0;
   int64_t said = NowMs();
   for (;;) {
      const pid_t r = waitpid(g.setupPid, &status, WNOHANG);
      if (r == g.setupPid || (r < 0 && errno != EINTR))
         break;
      usleep(200000);
      if (NowMs() - said >= 15000) {
         said = NowMs();
         LOGI("the card is being set up, %.0f s so far: %s", (double)(NowMs() - g.setupStartMs) / 1000.0, LastLine(SetupLog(dir)).c_str());
      }
   }
   g.setupPid = 0;
   s_setupRunning.store(false);
   const string last = LastLine(SetupLog(dir));
   if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {
      LOGI("the card's setup is done after %.0f s", (double)(NowMs() - g.setupStartMs) / 1000.0);
      return string();
   }
   // the log's last line without its time and its FAILED mark: a host shows this text to a person
   size_t from = last.find_first_not_of(" 0123456789.");
   if (from == string::npos)
      from = 0;
   if (last.compare(from, 8, "FAILED: ") == 0)
      from += 8;
   return "the game card could not be set up: " + (last.empty() ? string("its helper ended with no log") : last.substr(from));
}

Helper Spawn(const string& title, const string& dir, const string& stage, const string& set)
{
   const string native = NativeHelper();
   const string script = native.empty() ? dir + "/s2game.py" : native;
   // Everything the child touches is prepared before the fork: the host has many threads, and between
   // fork and exec only async-signal-safe calls are allowed.
   // "nopcm": the helper leaves the game's PCM pipe alone, AudioThread() below is its reader
   const char* const argvScript[] = { "python3", script.c_str(), title.c_str(), dir.c_str(), stage.c_str(), "nopcm", nullptr };
   std::vector<string> nativeArgs { script, title, dir, stage, "nopcm" };
   const string files = FilesOf(dir, set);
   if (!set.empty()) { // the set layout is the native helper's only
      nativeArgs.push_back("set=" + set);
      if (files != set)
         nativeArgs.push_back("files=" + files);
      if (const Edition* const e = EditionOf(set))
         nativeArgs.push_back(string("cabinet=") + e->cabinet);
   }
   std::vector<const char*> argvNative;
   for (const string& a : nativeArgs)
      argvNative.push_back(a.c_str());
   argvNative.push_back(nullptr);
   const char* const program = native.empty() ? "/usr/bin/python3" : script.c_str();
   const char* const* const argv = native.empty() ? argvScript : argvNative.data();
   // The machine's LCD: PAD's GL host draws it as a client of the compositor the host runs under. The
   // helper starts it and needs to know where: the panel, the compositor's socket and the only GPU
   // userspace a process may load on these cabinets. They travel under S2_ names because the helper
   // itself (python3) must not run on that userspace.
   const bool lcd = !g.setup.lcd.empty() && !g.setup.wl.empty() && !g.setup.rt.empty();
   const string envLcd = "S2_LCD_OUTPUT=" + (lcd ? g.setup.lcd : string());
   const string envWl = "S2_WAYLAND_DISPLAY=" + g.setup.wl;
   const string envRt = "S2_XDG_RUNTIME_DIR=" + g.setup.rt;
   const string envGpu = "S2_CART_DIR=" + g.setup.gpu;
   const char* const envp[] = { "PATH=/usr/bin:/bin:/usr/sbin:/sbin", "HOME=/tmp", envLcd.c_str(), envWl.c_str(), envRt.c_str(), envGpu.c_str(), nullptr };
   const pid_t pid = fork();
   if (pid == 0) {
      setsid();
      prctl(PR_SET_PDEATHSIG, SIGTERM); // the helper goes with the thread that started it
      syscall(SYS_close_range, 3u, ~0u, 0u);
      execve(program, const_cast<char* const*>(argv), const_cast<char* const*>(envp));
      _exit(127);
   }
   Helper h;
   h.pid = pid > 0 ? pid : 0;
   h.title = title;
   h.dir = dir;
   h.set = set;
   h.stage = stage;
   h.lcd = lcd ? g.setup.lcd : "no panel";
   h.startMs = NowMs();
   h.startWall = time(nullptr);
   if (pid > 0)
      LOGI("started %s %s (pid %d), stage %s, LCD on %s", script.c_str(), title.c_str(), (int)pid, stage.c_str(), h.lcd.c_str());
   else
      LOGE("could not start %s: fork failed (%s)", script.c_str(), strerror(errno));
   // A set's memory map, in the table's pinmame/memmaps beside its pinmame/roms: written once from the game
   // program's own tables (spike2_memmap.cpp), while the helper builds the sandbox. A host that looked for
   // a map before this point finds it at the table's next start
   if (pid > 0 && !set.empty()) {
      const size_t cut = dir.find_last_of('/');
      const string memmaps = (cut == string::npos ? string(".") : dir.substr(0, cut)) + "/memmaps";
      char note[700];
      const int64_t t0 = NowMs();
      const int made = spike2_write_memmaps((dir + '/' + files + "/game").c_str(), memmaps.c_str(), set.c_str(), note, sizeof(note));
      if (made > 0)
         LOGI("%s (%lld ms)", note, (long long)(NowMs() - t0));
      else if (note[0])
         LOGI("no memory map written: %s", note);
   }
   return h;
}

// Helpers told to end and not seen ending yet (under g.mx). No thread of ours waits for them: the helper
// takes up to a second to stop the game, save and remove its stage, and the host unloads this library a few
// hundred ms after spike2_stop(). A detached thread in waitpid() then returned into std::thread's routine,
// which read the thread state's vtable in the unmapped library: a segfault of the host at its exit, two of
// four closes on the 4kp (2026-12-14). A helper that ends after our last call is collected by init when the
// host goes, or by the next call here while the host lives on
std::vector<pid_t> s_ending;

void ReapEnded()
{
   for (auto it = s_ending.begin(); it != s_ending.end();)
      it = waitpid(*it, nullptr, WNOHANG) != 0 ? s_ending.erase(it) : it + 1; // ended, or not a child of ours
}

void Reap(pid_t pid)
{
   kill(pid, SIGTERM); // the helper stops the game, saves its /data and goes
   s_ending.push_back(pid);
   ReapEnded();
}

void StopPrestarted(const char* why)
{
   StopSetup(why);
   if (g.pre.pid <= 0)
      return;
   LOGI("stopping the game started ahead (pid %d): %s", (int)g.pre.pid, why);
   Reap(g.pre.pid);
   g.pre = Helper();
}

// The same, for a start that follows at once: the helper that goes removes its stage last, which is the next one's too
void ReplacePrestarted(const char* why)
{
   const pid_t pid = g.pre.pid;
   StopPrestarted(why);
   const int64_t from = NowMs();
   while (pid > 0 && NowMs() - from < 15000) {
      ReapEnded();
      if (std::find(s_ending.begin(), s_ending.end(), pid) == s_ending.end()) {
         LOGI("it ended after %.1f s", (double)(NowMs() - from) / 1000.0);
         return;
      }
      usleep(20000);
   }
}

string StageDir() { return g.setup.stage.empty() ? string("/tmp/s2stage") : g.setup.stage; }

// ---- the two blocks -----------------------------------------------------------------------------

uint8_t* MapFile(const string& path, int bytes)
{
   const int fd = open(path.c_str(), O_RDWR | O_CLOEXEC);
   if (fd < 0)
      return nullptr;
   struct stat st;
   void* p = MAP_FAILED;
   if (fstat(fd, &st) == 0 && st.st_size >= bytes)
      p = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
   close(fd);
   return p == MAP_FAILED ? nullptr : (uint8_t*)p;
}

// The game's own process, for reads of its memory (spike2_read_memory): the helper's child named "game".
// The helper puts the game in no process namespace of its own, so the number is ours too. 0: not found
std::atomic<pid_t> s_gamePid { 0 };
int s_gameSearches = 0; // a helper whose child the game is not (the script helper of old folders) is asked thirty times, then left
int64_t s_nextGameSearchMs = 0;

pid_t FindGameProcess(pid_t helper)
{
   DIR* const d = opendir("/proc");
   if (!d)
      return 0;
   pid_t found = 0;
   while (const dirent* const e = readdir(d)) {
      if (e->d_name[0] < '1' || e->d_name[0] > '9')
         continue;
      char path[300], line[512];
      snprintf(path, sizeof(path), "/proc/%s/stat", e->d_name);
      const int fd = open(path, O_RDONLY | O_CLOEXEC);
      if (fd < 0)
         continue;
      const ssize_t n = read(fd, line, sizeof(line) - 1);
      close(fd);
      if (n <= 0)
         continue;
      line[n] = 0;
      // "<pid> (<name>) <state> <parent> ...": the name may hold anything, so it ends at the last ')'
      const char* const open_ = strchr(line, '(');
      const char* const close_ = strrchr(line, ')');
      int parent = 0;
      char state = 0;
      if (!open_ || !close_ || close_ - open_ != 5 || memcmp(open_ + 1, "game", 4) != 0)
         continue;
      if (sscanf(close_ + 1, " %c %d", &state, &parent) == 2 && parent == (int)helper) {
         found = (pid_t)atoi(e->d_name);
         break;
      }
   }
   closedir(d);
   return found;
}

// The game's process, looked for from the helper's start until it is found (a scan of /proc: made here, on
// the thread that waits for the machine, never by a reader of the game's memory). The helper starts the
// game two or three seconds after its own start, once the sandbox is built
void LookForGame()
{
   if (s_gamePid.load(std::memory_order_relaxed) || g.helperPid <= 0 || s_gameSearches >= 30 || NowMs() < s_nextGameSearchMs)
      return;
   s_nextGameSearchMs = NowMs() + 1000;
   s_gameSearches++;
   const pid_t game = FindGameProcess(g.helperPid);
   if (game > 0) {
      s_gamePid.store(game, std::memory_order_relaxed);
      LOGI("the game's process is %d: its memory can be read (memory maps, PinmameReadMainCPUMemory)", (int)game);
   }
   else if (s_gameSearches == 30)
      LOGI("no process named game under the helper (pid %d): the game's memory is not read", (int)g.helperPid);
}

bool Attach()
{
   LookForGame();
   if (g.sw && g.led)
      return true;
   if (g.helperPid <= 0)
      return false;
   const int64_t now = NowMs();
   if (now < g.nextAttachMs)
      return false;
   g.nextAttachMs = now + 250;
   if (!g.led) {
      uint8_t* const led = MapFile(g.stage + "/dump/padled", kLedBytes);
      if (!led)
         return false;
      if (U32(led, 0) != kLedMagic) { // the shim writes the magic when it maps the block
         munmap(led, kLedBytes);
         return false;
      }
      g.led = led;
   }
   if (!g.sw) {
      g.sw = MapFile(g.stage + "/dump/padsw", kSwBytes);
      if (!g.sw)
         return false;
   }
   LOGI("attached to the game %.1f s after its start: padled version %u", (double)(now - g.startMs) / 1000.0, U32(g.led, 4));
   return true;
}

// ---- the machine's other display -----------------------------------------------------------------
//
// The LCD host hands out what the game composes for the CPU board's second output (Star Wars' playfield
// LCD) in <stage>/dump/padfb2, at the panel's size (padglhost.c, PAD_GL2_SHM; the layout is said there):
// a header of 64 bytes, then R G B A rows from the top. Word 5 is odd while the host writes the pixels.
// A host's render thread reads it, so it has a lock of its own, held for one copy at most.
const uint32_t kFb2Magic = 0x32424650u; // 'PFB2'
const size_t kFb2Head = 64;
struct Display2 {
   std::mutex mx;
   string path;            // empty: no machine runs
   const uint8_t* p = nullptr;
   size_t bytes = 0;
   uint32_t width = 0, height = 0;
   int64_t nextTryMs = 0;
   time_t notBefore = 0;   // the game's start: a block made before it is a run's that ended without its stage removed
} s_fb2;

void Display2Close()
{
   if (s_fb2.p)
      munmap(const_cast<uint8_t*>(s_fb2.p), s_fb2.bytes);
   s_fb2.p = nullptr;
   s_fb2.bytes = 0;
   s_fb2.width = s_fb2.height = 0;
}

// Under s_fb2.mx. The file appears when the game first draws on that display, tens of seconds into its boot,
// and never for a title without one: looked for once a second
bool Display2Map()
{
   if (s_fb2.p)
      return true;
   if (s_fb2.path.empty())
      return false;
   const int64_t now = NowMs();
   if (now < s_fb2.nextTryMs)
      return false;
   s_fb2.nextTryMs = now + 1000;
   const int fd = open(s_fb2.path.c_str(), O_RDONLY | O_CLOEXEC);
   if (fd < 0)
      return false;
   struct stat st;
   uint32_t head[8] = {};
   if (fstat(fd, &st) != 0 || st.st_mtime < s_fb2.notBefore || st.st_size < (off_t)kFb2Head || pread(fd, head, sizeof(head), 0) != (ssize_t)sizeof(head)
      || head[0] != kFb2Magic || head[1] != 1 || head[2] < 16 || head[2] > 4096 || head[3] < 16 || head[3] > 4096 || head[4] != head[2] * 4
      || (uint64_t)st.st_size < kFb2Head + (uint64_t)head[4] * head[3]) {
      close(fd);
      return false;
   }
   const size_t bytes = kFb2Head + (size_t)head[4] * head[3];
   void* const p = mmap(nullptr, bytes, PROT_READ, MAP_SHARED, fd, 0);
   close(fd);
   if (p == MAP_FAILED)
      return false;
   s_fb2.p = (const uint8_t*)p;
   s_fb2.bytes = bytes;
   s_fb2.width = head[2];
   s_fb2.height = head[3];
   LOGI("the game's other display (its display %u) is drawn: %ux%u, handed to the table", head[7], head[2], head[3]);
   return true;
}

void Detach()
{
   s_gamePid.store(0, std::memory_order_relaxed);
   s_gameSearches = 0;
   s_nextGameSearchMs = 0;
   g.published = false;
   if (g.sw)
      munmap(g.sw, kSwBytes);
   if (g.led)
      munmap(g.led, kLedBytes);
   g.sw = nullptr;
   g.led = nullptr;
   {
      const std::lock_guard<std::mutex> lock(s_fb2.mx);
      Display2Close();
      s_fb2.path.clear();
   }
   // the next game counts its coil fires from zero again
   memset(g.coilSeenValid, 0, sizeof(g.coilSeenValid));
   g.firstPollLogged = false;
   g.playStartMs = 0;
   g.lastPollMs = -1;
}

void WriteSwitch(int sid)
{
   g.sw[kSwScrHeld + sid] = g.held[sid];
   const unsigned gen = U32(g.sw, kSwScrGen) + 1;
   memcpy(g.sw + kSwScrGen, &gen, 4);
}

// The hand-over. Until a host has spoken (gen != 0) the shim itself holds the machine at rest: coin door
// shut and every trough switch made, whatever the table's trough stack says, so a served ball would never
// leave the trough as far as the game can tell. This is the host: it owns the door (nothing on a table
// closes it) and hands over the trough as the table has it. Not before the table has played for kSettleMs:
// its balls roll into the trough during the first second, and a game that has been alive since the
// loading screen would watch its trough fill switch by switch.
void Publish()
{
   g.published = true;
   g.sw[kSwScrSrc] = 'v'; // padsw.h's writer tag for Visual Pinball
   const auto door = g.cabinet.find("coin_door_interlock");
   if (door != g.cabinet.end() && door->second > 1000 && door->second - 1000 < kMaxId && !g.heldKnown[door->second - 1000]) {
      g.held[door->second - 1000] = 1;
      g.heldKnown[door->second - 1000] = true;
   }
   for (Fake& f : g.fakes) { // a motor starts on its closed end stop, as the game left it
      f.open = false;
      f.movingUntil = 0;
      g.held[f.closedId] = 1;
      g.held[f.openId] = 0;
      g.heldKnown[f.closedId] = g.heldKnown[f.openId] = true;
   }
   int handed = 0;
   for (int sid = 1; sid < kMaxId; sid++)
      if (g.heldKnown[sid] && g.held[sid]) {
         WriteSwitch(sid);
         handed++;
      }
   const unsigned one = 1;
   memcpy(g.sw + kSwGen, &one, 4);
   LOGI("switches handed to the game %.1f s after its start: %d held", (double)(NowMs() - g.startMs) / 1000.0, handed);
}

// ---- switches -----------------------------------------------------------------------------------

int SwitchId(int n)
{
   if (g.manual) {
      const auto it = g.switchRewrite.find(n);
      return it != g.switchRewrite.end() ? it->second : 0;
   }
   if (n >= 9008 && n <= 9011) { // the coin door's service buttons: node 0, bits 8-11 on every SPIKE 2 machine
      static const char* const names[] = { "service_select", "service_plus", "service_minus", "service_back" };
      const auto own = g.cabinet.find(names[n - 9008]);
      if (own != g.cabinet.end())
         return own->second - 1000;
      const auto it = g.swIds.find(0 * 64 + (n - 9000));
      return it != g.swIds.end() ? it->second : 0;
   }
   if (n >= 1000)
      return n - 1000;
   const auto it = g.switchRewrite.find(n);
   return it != g.switchRewrite.end() ? it->second : 0;
}

bool Made(int sid)
{
   if (sid <= 0 || sid >= kMaxId)
      return false;
   return g.heldKnown[sid] ? g.held[sid] != 0 : (g.sw && g.sw[kSwMrg + sid] != 0);
}

// ---- lamps and coils ----------------------------------------------------------------------------

void LampSet(int n, int on)
{
   auto it = g.lampState.find(n);
   if (it == g.lampState.end()) {
      g.lampState[n] = on;
      if (on)
         g.lampPending.insert(n);
   }
   else if (it->second != on) {
      it->second = on;
      g.lampPending.insert(n);
   }
}

void SolSet(int n, int on)
{
   int& state = g.solState[n];
   if (state == on)
      return;
   state = on;
   g.solPending.insert(n);
   if (on)
      g.solUnreadOn.insert(n);
   int& budget = g.servos.count(n) ? g.servoLogBudget : g.solLogBudget; // a servo moves in steps, 50 a second
   if (n <= g.solMax && budget > 0) {
      budget--;
      LOGI("sol %d -> %d", n, on);
   }
}

void CoilSet(int key, int on)
{
   for (const int n : g.coilNumbers[key])
      SolSet(n, on);
}

void FakeSwitch(int sid, int level)
{
   g.held[sid] = (unsigned char)level;
   g.heldKnown[sid] = true;
   if (g.fakeLogBudget > 0) {
      g.fakeLogBudget--;
      LOGI("motor end stop: switch id %d -> %d", sid, level);
   }
   if (g.sw && g.published)
      WriteSwitch(sid);
}

// A lit RGB insert's lamp value: its colour as VBScript's RGB() makes it, brightest channel at 255, never
// 0 or 1, which a table reads as off / on.
int RgbValue(int r, int gr, int b)
{
   const int top = std::max({ r, gr, b, 1 });
   r = std::min(255, r * 255 / top);
   gr = std::min(255, gr * 255 / top);
   b = std::min(255, b * 255 / top);
   return std::max(r | (gr << 8) | (b << 16), 2);
}

void Poll()
{
   if (!Attach())
      return;
   const int64_t now = NowMs();
   if (!g.published) {
      if (g.playStartMs == 0)
         g.playStartMs = now;
      if (now - g.playStartMs >= kSettleMs)
         Publish();
   }
   if (now == g.lastPollMs)
      return;
   g.lastPollMs = now;
   const uint8_t* const led = g.led;
   const unsigned ver = U32(led, 4);

   // lamps: the map's raw levels first (as PAD's controller orders them), then the map's groups (several
   // LEDs = one insert, three = its R, G, B), then every LED by its own number
   for (const auto& [n, leds] : g.rawLamps) {
      int top = 0;
      for (const auto& [node, idx] : leds)
         if (node >= 0 && node < kNodes && idx >= 0 && idx < kLedIdx)
            top = std::max(top, (int)led[kLedVal + node * kLedIdx + idx]);
      // a manual map's lamps follow the host's output mode, as PinMAME's do: off / on until it asks for levels
      LampSet(n, g.manual && g.levels < 2 ? (top >= 64 ? 1 : 0) : top);
   }
   for (const auto& [n, grp] : g.lampGroups) {
      int lv[3] = { 0, 0, 0 }, top = 0;
      for (size_t i = 0; i < grp.leds.size(); i++) {
         const int node = grp.leds[i].first, idx = grp.leds[i].second;
         const int v = (node >= 0 && node < kNodes && idx >= 0 && idx < kLedIdx) ? led[kLedVal + node * kLedIdx + idx] : 0;
         if (i < 3)
            lv[i] = v;
         top = std::max(top, v);
      }
      if (top < 1)
         LampSet(n, 0);
      else if (grp.mix) {
         // A GI of red, white and blue strings: the colour they make together, a white string lighting all
         // three. All of them, or the white one alone, is plain on: the table keeps its own warm white
         // (as PAD's rgb_lamp_value)
         int rgb[3] = { 0, 0, 0 };
         bool all = true, whiteOnly = true;
         for (size_t i = 0; i < grp.leds.size(); i++) {
            const int node = grp.leds[i].first, idx = grp.leds[i].second;
            const int v = (node >= 0 && node < kNodes && idx >= 0 && idx < kLedIdx) ? led[kLedVal + node * kLedIdx + idx] : 0;
            const char c = grp.order[i];
            all = all && v > 0;
            whiteOnly = whiteOnly && (v > 0) == (c == 'W');
            for (int k = 0; k < 3; k++)
               if (c == 'W' || c == "RGB"[k])
                  rgb[k] += v;
         }
         LampSet(n, all || whiteOnly ? 1 : RgbValue(rgb[0], rgb[1], rgb[2]));
      }
      else if (grp.rgb) {
         // the LEDs are listed in grp.order ("RGB" when the map's rgb is plain true)
         int rgb[3] = { lv[0], lv[1], lv[2] };
         if (grp.order.size() == 3 && grp.order != "RGB")
            for (int c = 0; c < 3; c++) {
               const size_t at = grp.order.find("RGB"[c]);
               rgb[c] = (at != string::npos) ? lv[at] : 0;
            }
         LampSet(n, RgbValue(rgb[0], rgb[1], rgb[2]));
      }
      else
         LampSet(n, 1);
   }
   for (int node = 0; node < kNodes && !g.manual; node++)
      for (int idx = 0; idx < kLedIdx; idx++) {
         const int n = 1000 + node * 100 + idx;
         if (!g.lampGroups.empty() && g.lampGroups.count(n))
            continue;
         LampSet(n, led[kLedVal + node * kLedIdx + idx] >= 1 ? 1 : 0);
      }

   // coils
   const unsigned tps = (ver >= 5) ? U32(led, kDriveTps) : 0;
   std::map<int, std::vector<int>> ruleCoils;
   for (int key = 0; key < kNodes * kCoils; key++) {
      const int count = led[kLedCoil + key];
      const unsigned until = (ver >= 5) ? U32(led, kDriveUntil + 4 * key) : 0;
      int on = g.solState.count(1000 + key) ? g.solState[1000 + key] : 0;
      if (!g.coilSeenValid[key]) {
         g.coilSeenValid[key] = true;
         g.coilSeenCount[key] = count;
         g.coilSeenUntil[key] = until;
         continue;
      }
      // A drive command with a power and no time is the game configuring the coil, not firing it: at
      // about 38 s into its boot the machine sends one per coil (810b40 <idx> 2a 00 00 00 00 00 ...). The
      // shim keeps those out of its fire counter but they move drive_until, and read as fires they pulsed
      // every coil the moment a host attached: the trough served a ball into an attract-mode playfield.
      // Where the boards count 1000 ticks a second (VPMU's model) the same command says one tick.
      int length = 0;
      if (tps)
         length = (int)(U16(led, kDrivePulseT + 2 * key) * 1000u / tps + U16(led, kDriveHoldT + 2 * key) * 1000u / tps);
      if (count != g.coilSeenCount[key] || (until && until != g.coilSeenUntil[key] && length > kCheckPulseMs)) {
         // a fire landed: on for the command's pulse + hold
         g.coilOffAt[key] = now + std::max(length, kMinPulseMs);
         on = 1;
      }
      else if (until == 0 && g.coilSeenUntil[key] != 0) {
         // an OFF landed: it ends the command's time too, or a board-fired coil the game held and let go of early
         // stays up after its switch opens, until that time has run out (Jaws' mini flipper)
         on = 0;
         g.coilOffAt[key] = now;
      }
      else if (on && now >= g.coilOffAt[key])
         on = 0;
      g.coilSeenCount[key] = count;
      g.coilSeenUntil[key] = until;
      // A board-fired coil (padled v7): the game installed a rule naming the input that fires it and the
      // board does the rest - flippers, slingshots, pop bumpers. The coil is on exactly while that switch
      // is made and the rule is live; the switch is one this bridge wrote.
      if (ver >= 7) {
         const int power = led[kRulePwr + key], raw = led[kRuleIn + key];
         if (raw == kServo && g.manual) { // (a PAD map's table knows no levels)
            for (const int n : g.coilNumbers[key]) {
               g.servos.insert(n);
               SolSet(n, power);
               g.solUnreadOn.erase(n); // no pulse to keep for a read: the last setpoint is the one that counts
            }
            continue;
         }
         if (power && (raw & 0x40)) {
            const auto it = g.swIds.find((key / kCoils) * 64 + (raw & 0x3F));
            if (it != g.swIds.end() && it->second > 0) {
               ruleCoils[it->second].push_back(key);
               if (Made(it->second))
                  on = 1;
               else if (g.coilOffAt[key] <= now)
                  on = 0;
            }
         }
      }
      CoilSet(key, on);
   }
   g.ruleCoils.swap(ruleCoils);
   // A motor the table has no object for (the map's "fake"): when its coil fires, the end stop it leaves
   // opens at once and the other closes travel ms later.
   if (g.published)
      for (Fake& f : g.fakes) {
         const auto it = g.solState.find(1000 + f.node * kCoils + f.idx);
         const bool on = it != g.solState.end() && it->second != 0;
         if (on && !f.movingUntil) {
            f.movingUntil = now + f.travelMs;
            FakeSwitch(f.open ? f.openId : f.closedId, 0);
         }
         if (f.movingUntil && now >= f.movingUntil) {
            f.movingUntil = 0;
            f.open = !f.open;
            FakeSwitch(f.open ? f.openId : f.closedId, 1);
         }
      }
   if (g.gameOnNumber > 0) { // "flippers armed": any of the map's game-on coils has a live rule
      int armed = 0;
      for (const int key : g.gameOnCoils)
         if (key >= 0 && key < kNodes * kCoils && (ver < 7 || led[kRulePwr + key]))
            armed = 1;
      SolSet(g.gameOnNumber, armed);
   }
   if (!g.firstPollLogged) {
      g.firstPollLogged = true;
      int lit = 0;
      for (const auto& kv : g.lampState)
         lit += kv.second ? 1 : 0;
      LOGI("first poll: %d lamps lit, %d rule coils", lit, (int)g.ruleCoils.size());
   }
}

// A solenoid's state as the host's output mode has it: a coil is on or off, as a level 255, which core.vbs scales
// to 1; a servo's level is its setpoint (VPMU's rule: King Kong's body and arms, solenoids 24 to 26)
int SolValue(int n, int state)
{
   if (!g.manual || g.levels < 2)
      return g.servos.count(n) ? state != 0 : state;
   return g.servos.count(n) ? state : state ? 255 : 0;
}

// Everything pending, up to max entries. For solenoids: only numbers the table's core script can index
// (maxNumber), and a pulse that came and went between two reads is reported on now and off at the next.
int Changed(std::set<int>& pending, std::map<int, int>& state, int maxNumber, std::set<int>* unreadOn, int* numbers, int* states, int max)
{
   std::set<int> again;
   int count = 0;
   for (const int n : pending) {
      if (n > maxNumber)
         continue;
      if (count >= max) { // no room: it stays pending, as it is
         again.insert(n);
         continue;
      }
      int on = state[n];
      if (unreadOn && !on && unreadOn->count(n)) {
         on = 1;
         again.insert(n);
      }
      numbers[count] = n;
      states[count] = on;
      count++;
   }
   pending.swap(again);
   if (unreadOn)
      unreadOn->clear();
   return count;
}

// ---- the machine's sound ------------------------------------------------------------------------
// The game's ALSA is PAD's stub: it writes what the sound board would play (s16le, the rate and channel
// count in dump/audio.fmt) to dump/audio.fifo, without blocking, dropping what a reader does not take.
// This thread is that reader; the machine's sound stream takes the frames from the ring.
void AudioThread(string stage, time_t startWall, int64_t startMs)
{
   const string fifo = stage + "/dump/audio.fifo", fmt = stage + "/dump/audio.fmt";
   const time_t since = startWall - 2; // the helper may have been started well before this thread
   int fd = -1;
   // the helper wipes dump/ and makes the pipe anew for every run: wait for this run's
   while (!g.audioStop.load() && fd < 0) {
      struct stat st;
      if (stat(fifo.c_str(), &st) == 0 && S_ISFIFO(st.st_mode) && st.st_ctime >= since)
         fd = open(fifo.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
      if (fd < 0)
         std::this_thread::sleep_for(std::chrono::milliseconds(100));
   }
   std::vector<uint8_t> buf(32768);
   // The helper keeps the pipe open so the game's stub can open it whenever it likes; what the stub wrote
   // before this reader came (a pipe's worth at most) is stale.
   if (fd >= 0) {
      size_t stale = 0;
      for (ssize_t n; (n = read(fd, buf.data(), buf.size())) > 0;)
         stale += (size_t)n;
      if (stale > 0)
         LOGI("audio: dropped %zu bytes written before the reader", stale);
   }
   size_t held = 0; // bytes of an unfinished frame kept from the last read
   unsigned frameBytes = 4, channels = 0;
   uint64_t total = 0;
   int64_t nextLog = NowMs() + 30000;
   while (!g.audioStop.load()) {
      struct pollfd pfd = { fd, POLLIN, 0 };
      if (poll(&pfd, 1, 50) <= 0)
         continue;
      const ssize_t n = read(fd, buf.data() + held, buf.size() - held);
      if (n <= 0) {
         if (n == 0) // no writer (yet, or the game went): poll() would return at once
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
         continue;
      }
      if (!channels) {
         unsigned rate = 44100;
         channels = 2;
         if (FILE* const f = fopen(fmt.c_str(), "r")) {
            if (fscanf(f, "%u %u", &rate, &channels) != 2 || rate < 8000 || rate > 192000 || channels < 1 || channels > 2)
               rate = 44100, channels = 2;
            fclose(f);
         }
         frameBytes = channels * 2;
         g.audioRate.store(rate);
         g.audioChannels.store(channels);
         LOGI("audio: the game plays %.1f s after its start: %u Hz, %u channel(s)", (double)(NowMs() - startMs) / 1000.0, rate, channels);
      }
      const size_t have = held + (size_t)n, whole = have - have % frameBytes;
      {
         const std::lock_guard<std::mutex> lock(g.audioMx);
         const short* const src = (const short*)buf.data();
         const unsigned frames = (unsigned)(whole / frameBytes);
         for (unsigned i = 0; i < frames; i++) {
            if (g.ringCount == kAudioRing) { // the stream is not taking them: the oldest goes
               g.ringHead = (g.ringHead + 1) % kAudioRing;
               g.ringCount--;
               g.audioDropped++;
            }
            const unsigned at = (g.ringHead + g.ringCount) % kAudioRing;
            g.ring[2 * at] = src[channels * i];
            g.ring[2 * at + 1] = src[channels * i + channels - 1];
            g.ringCount++;
         }
      }
      total += whole;
      held = have - whole;
      if (held)
         memmove(buf.data(), buf.data() + whole, held);
      if (NowMs() >= nextLog) {
         nextLog = NowMs() + 30000; // from now: after a silence the old sum was in the past and every read logged
         LOGI("audio: %llu bytes so far", (unsigned long long)total);
      }
   }
   if (fd >= 0)
      close(fd);
}

void StopAudio()
{
   if (g.audioThread.joinable()) {
      g.audioStop.store(true);
      g.audioThread.join();
   }
   g.audioRate.store(0);
   g.audioChannels.store(0);
   const std::lock_guard<std::mutex> lock(g.audioMx);
   g.ringHead = g.ringCount = 0;
}

} // namespace

// ---- spike2_public.h ----------------------------------------------------------------------------

extern "C" {

void spike2_set_log(void (*info)(const char* text), void (*error)(const char* text))
{
   s_logInfo = info;
   s_logError = error;
}

int spike2_set_game(const spike2_setup* setup)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   ReapEnded();
   if (g.started)
      return 0;
   const auto str = [](const char* s) { return string(s ? s : ""); };
   if (!setup) {
      StopPrestarted("no game is named any more");
      g.selected = false;
      g.setup = Setup();
      return 1;
   }
   g.setup.dir = str(setup->dir);
   g.setup.map = str(setup->map);
   g.setup.stage = str(setup->stage);
   g.setup.lcd = str(setup->lcd_output);
   g.setup.wl = str(setup->wayland_display);
   g.setup.rt = str(setup->xdg_runtime_dir);
   g.setup.gpu = str(setup->gpu_dir);
   g.selected = !g.setup.dir.empty();
   return 1;
}

int spike2_find_game(const char* table_dir, const char* map_name, char* dir_out, unsigned dir_size)
{
   const string table = table_dir ? table_dir : "", map = map_name ? map_name : "";
   if (dir_out && dir_size)
      dir_out[0] = 0;
   if (table.empty())
      return 0;
   const auto give = [&](const string& dir) {
      if (dir_out && dir_size)
         snprintf(dir_out, dir_size, "%s", dir.c_str());
      return dir_out && dir.size() < dir_size ? 1 : 0;
   };
   // the set layout: a map with its OS stage and its game folder beside it
   const string roms = table + "/pinmame/roms";
   bool set = false;
   PadTable pad;
   if (!map.empty())
      set = (access(MapPath(roms, map).c_str(), R_OK) == 0 && HasSet(roms, map))
         || (CardWaits(roms) && !NativeHelper().empty()) // its card waits to be set up
         || PadLookup(roms, map, pad);                   // PAD's name for a title: spike2_start() says so when the set is another
   else if (DIR* const d = opendir(roms.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const string name = e->d_name;
         if (name.size() > 7 && name.compare(name.size() - 7, 7, ".padmap") == 0 && SetLayout(roms, name.substr(0, name.size() - 7))) {
            set = true;
            break;
         }
      }
      closedir(d);
      if (!set && CardWaits(roms) && !NativeHelper().empty())
         set = true; // a card image and no set yet: the folder is a SPIKE 2 game all the same
   }
   // the layout before sets
   const string old = table + "/spike2";
   const bool before = access((old + "/stage-os.tar").c_str(), R_OK) == 0 && (map.empty() || access((old + '/' + map + ".padmap").c_str(), R_OK) == 0);
   if (set && before) {
      static std::atomic<bool> said { false };
      if (!said.exchange(true))
         LOGI("%s holds a set in pinmame/roms and a game in spike2/: the set is the one that runs", table.c_str());
   }
   return set ? give(roms) : before ? give(old) : 0;
}

int spike2_selected(void) { return g.selected ? 1 : 0; }

int spike2_prestart(void)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (g.started || g.pre.pid > 0)
      return 1;
   if (!g.selected)
      return 0;
   const string& dir = g.setup.dir;
   if (!HaveHelper(dir))
      return 0;
   string map = g.setup.map;
   if (map.empty()) {
      int titles = 0;
      map = OnlyMap(dir, &titles);
      if (map.empty() && titles == 0 && CardWaits(dir)) {
         StartSetup(dir); // the game itself starts when the machine does, after the setup
         return g.setupPid > 0 ? 1 : 0;
      }
      if (map.empty()) {
         LOGI("%s holds %d titles: the game starts when the table names one", dir.c_str(), titles);
         return 0;
      }
   }
   const string title = MapGame(MapPath(dir, map), map);
   g.pre = Spawn(title, dir, StageDir(), HasSet(dir, map) ? map : string());
   if (g.pre.pid <= 0)
      return 0;
   LOGI("game %s started ahead of the machine", title.c_str());
   return 1;
}

void spike2_cancel_prestart(const char* why)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   StopPrestarted(why ? why : "cancelled");
}

int spike2_start(char* error, unsigned error_size)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (error && error_size)
      error[0] = 0;
   if (g.started)
      return 1;
   if (!g.selected) {
      if (error)
         snprintf(error, error_size, "no game is named (PinmameSetSpike2Game)");
      return 0;
   }
   const string& dir = g.setup.dir;
   string map = g.setup.map;
   // A card image and no set yet: the machine's start waits for the setup (started with the table's load when
   // the host starts games ahead, here otherwise). The host sees a machine that is still starting.
   {
      int titles = 0;
      const bool haveSet = !map.empty() ? HasSet(dir, map) : !OnlyMap(dir, &titles).empty();
      if (!haveSet && g.setupPid <= 0 && CardWaits(dir))
         StartSetup(dir);
      const string why = FinishSetup(dir);
      if (!why.empty()) {
         if (error)
            snprintf(error, error_size, "%s", why.c_str());
         return 0;
      }
   }
   if (map.empty()) {
      int titles = 0;
      map = OnlyMap(dir, &titles);
      if (map.empty()) {
         if (error)
            snprintf(error, error_size, "%s holds %d titles and no map is named", dir.c_str(), titles);
         return 0;
      }
   }
   struct stat st;
   string set = HasSet(dir, map) ? map : string();
   string mapPath = MapPath(dir, map), setMap;
   PadTable pad;
   if (set.empty() && (stat(TreeDir(dir, map, MapGame(mapPath, map)).c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) && PadLookup(dir, map, pad)) {
      if (pad.map.empty() || pad.set.empty()) {
         if (error) {
            const string other = OnlyMap(dir, nullptr);
            if (!pad.set.empty())
               snprintf(error, error_size, "the table is a PAD table for the title %s, and there is no PAD map for it (it would go into the table's pinmame/roms as %s.padmap)", map.c_str(), map.c_str());
            else if (!other.empty())
               snprintf(error, error_size, "the table is made for the title %s; the game card in its pinmame/roms is %s (set %s)", pad.game.c_str(),
                  MapGame(dir + '/' + other + ".padmap", other).c_str(), other.c_str());
            else
               snprintf(error, error_size, "the table is made for the title %s; its pinmame/roms does not hold exactly one set of it", pad.game.c_str());
         }
         StopPrestarted("the table is made for another title");
         return 0;
      }
      set = pad.set;
      mapPath = pad.map;
      setMap = dir + '/' + set + ".padmap";
      LOGI("%s is PAD's name for %s: the set %s runs under PAD's map", map.c_str(), pad.game.c_str(), set.c_str());
   }
   LoadMap(map, mapPath, setMap);
   if (stat(TreeDir(dir, set.empty() ? map : set, g.title).c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
      if (error) {
         const string other = OnlyMap(dir, nullptr);
         if (!other.empty() && other != map)
            snprintf(error, error_size, "the table asks for the set %s; the set in %s is %s (another version of the card?)", map.c_str(), dir.c_str(), other.c_str());
         else
            snprintf(error, error_size, "the title %s is not in %s", g.title.c_str(), dir.c_str());
      }
      return 0;
   }
   if (!set.empty() && NativeHelper().empty()) {
      if (error)
         snprintf(error, error_size, "the set %s needs spike2-run beside libpinmame", set.c_str());
      return 0;
   }
   if (!HaveHelper(dir)) {
      if (error)
         snprintf(error, error_size, "no spike2-run beside libpinmame and no s2game.py in %s", dir.c_str());
      return 0;
   }
   g.stage = StageDir();
   if (g.pre.pid > 0 && (g.pre.title != g.title || g.pre.dir != dir || g.pre.set != set || g.pre.stage != g.stage))
      ReplacePrestarted("the table runs another title");
   Helper h;
   if (g.pre.pid > 0) {
      h = g.pre;
      g.pre = Helper();
      LOGI("the game was started ahead of the machine, %.1f s ago", (double)(NowMs() - h.startMs) / 1000.0);
   }
   else
      h = Spawn(g.title, dir, g.stage, set);
   if (h.pid <= 0) {
      if (error)
         snprintf(error, error_size, "the game's helper did not start");
      return 0;
   }
   g.helperPid = h.pid;
   g.startMs = h.startMs;
   g.startWall = h.startWall;
   {
      const std::lock_guard<std::mutex> lock(s_fb2.mx);
      Display2Close();
      s_fb2.path = g.stage + "/dump/padfb2";
      s_fb2.notBefore = g.startWall - 2;
      s_fb2.nextTryMs = 0;
   }
   g.nextAttachMs = 0;
   g.started = true;
   g.audioStop.store(false);
   g.audioThread = std::thread(AudioThread, g.stage, g.startWall, g.startMs);
   return 1;
}

int spike2_read_memory(unsigned address, unsigned char* buffer, int size)
{
   // No lock: a host reads a map's entries from its own threads while the script thread polls. The
   // number is cleared before the helper is told to stop the game
   const pid_t pid = s_gamePid.load(std::memory_order_relaxed);
   if (pid <= 0 || !buffer || size <= 0)
      return 0;
   iovec local = { buffer, (size_t)size };
   iovec remote = { reinterpret_cast<void*>((uintptr_t)address), (size_t)size };
   return process_vm_readv(pid, &local, 1, &remote, 1, 0) == (ssize_t)size ? size : 0;
}

int spike2_display2_size(unsigned* width, unsigned* height)
{
   const std::lock_guard<std::mutex> lock(s_fb2.mx);
   if (!Display2Map() || __atomic_load_n(reinterpret_cast<const uint32_t*>(s_fb2.p) + 6, __ATOMIC_RELAXED) == 0)
      return 0;
   if (width)
      *width = s_fb2.width;
   if (height)
      *height = s_fb2.height;
   return 1;
}

int spike2_display2_copy(unsigned char* rgba, unsigned pitch, unsigned width, unsigned height, unsigned* serial)
{
   const std::lock_guard<std::mutex> lock(s_fb2.mx);
   if (!rgba || !serial || !Display2Map() || width != s_fb2.width || height != s_fb2.height || pitch < width * 4)
      return 0;
   const uint32_t* const head = reinterpret_cast<const uint32_t*>(s_fb2.p);
   const uint8_t* const px = s_fb2.p + kFb2Head;
   // The host writes a frame in under a millisecond, thirty times a second: a copy that met it is made once
   // more, and a second meeting leaves the caller the frame it has
   for (int attempt = 0; attempt < 2; attempt++) {
      const uint32_t gen = __atomic_load_n(head + 5, __ATOMIC_ACQUIRE), frames = __atomic_load_n(head + 6, __ATOMIC_RELAXED);
      if (gen & 1)
         continue;
      if (frames == 0 || frames == *serial)
         return 0;
      for (unsigned y = 0; y < height; y++)
         memcpy(rgba + (size_t)y * pitch, px + (size_t)y * width * 4, (size_t)width * 4);
      if (__atomic_load_n(head + 5, __ATOMIC_ACQUIRE) == gen) {
         *serial = frames;
         return 1;
      }
   }
   return 0;
}

void spike2_stop(void)
{
   s_gamePid.store(0, std::memory_order_relaxed);
   StopAudio(); // joins the reader: not under the lock a poll may hold
   const std::lock_guard<std::mutex> lock(g.mx);
   if (!g.started)
      return;
   g.started = false;
   if (g.helperPid > 0) {
      const pid_t pid = g.helperPid;
      g.helperPid = 0;
      Reap(pid);
      LOGI("stopped the game helper (pid %d)", (int)pid);
   }
   Detach();
}

int spike2_running(char* reason, unsigned reason_size)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   ReapEnded();
   if (reason && reason_size)
      reason[0] = 0;
   if (!g.started)
      return 0;
   if (g.helperPid > 0) {
      int status = 0;
      if (waitpid(g.helperPid, &status, WNOHANG) != g.helperPid)
         return 1;
      LOGE("the game helper ended by itself (status 0x%x)", status);
      g.helperPid = 0;
   }
   if (reason)
      snprintf(reason, reason_size, "the game has stopped (see the helper's log: %s/log/%s-helper.log, or for a set <table>/pinmame/spike2-log/)", g.setup.dir.c_str(), g.title.c_str());
   return 0;
}

int spike2_ready(void)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   return g.started && Attach() ? 1 : 0;
}

void spike2_play_starts(void)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   g.playStartMs = NowMs();
}

void spike2_set_switch(int number, int closed)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   const int sid = SwitchId(number);
   if (sid <= 0 || sid >= kMaxId)
      return;
   const unsigned char level = closed ? 1 : 0;
   if (g.held[sid] == level && g.heldKnown[sid])
      return;
   g.held[sid] = level;
   g.heldKnown[sid] = true;
   if (g.swLogBudget > 0) {
      g.swLogBudget--;
      LOGI("sw %d (id %d) -> %d", number, sid, level);
   }
   if (!g.sw || !g.published)
      return; // the game is not up yet, or the table has not settled: Publish() hands it over
   WriteSwitch(sid);
   // A board-fired coil (a flipper) follows its switch now, not at the next poll.
   const auto rc = g.ruleCoils.find(sid);
   if (rc != g.ruleCoils.end()) {
      const int64_t now = NowMs();
      for (const int key : rc->second) {
         if (level)
            CoilSet(key, 1);
         else if (g.coilOffAt[key] <= now)
            CoilSet(key, 0);
      }
   }
}

int spike2_get_switch(int number)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   return Made(SwitchId(number)) ? 1 : 0;
}

int spike2_get_lamp(int number)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   const auto it = g.lampState.find(number);
   return it != g.lampState.end() ? it->second : 0;
}

int spike2_backbox_level(void)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (!g.led || U32(g.led, 0) != kLedMagic || !g.led[kLedSeen])
      return -1;
   return g.led[kLedVal];
}

int spike2_get_solenoid(int number)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   const auto it = g.solState.find(number);
   return it == g.solState.end() ? 0 : g.servos.count(number) ? SolValue(number, it->second) : it->second;
}

int spike2_changed_lamps(int* numbers, int* states, int max)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (!g.started)
      return 0;
   Poll();
   return Changed(g.lampPending, g.lampState, 0x7FFFFFFF, nullptr, numbers, states, max);
}

int spike2_changed_solenoids(int* numbers, int* states, int max)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (!g.started)
      return 0;
   Poll();
   const int count = Changed(g.solPending, g.solState, g.solMax, &g.solUnreadOn, numbers, states, max);
   for (int i = 0; i < count; i++)
      states[i] = SolValue(numbers[i], states[i]);
   return count;
}

int spike2_setup_progress(char* text, unsigned size, float* fraction)
{
   if (text && size)
      text[0] = 0;
   if (fraction)
      *fraction = -1.f;
   if (!s_setupRunning.load())
      return 0;
   const std::lock_guard<std::mutex> lock(s_setupMx);
   // "<fraction> <text>", written by the helper about once a second (spike2_setup.cpp, Progress)
   const string log = SetupLog(s_setupDir);
   std::ifstream f(log.substr(0, log.size() - 3) + "progress");
   double value = -1;
   string line;
   if ((f >> value) && std::getline(f >> std::ws, line)) {
      s_setupFraction = (float)value;
      s_setupText = line;
   }
   if (fraction)
      *fraction = s_setupFraction;
   if (text && size)
      snprintf(text, size, "%s", s_setupText.c_str());
   return 1;
}

void spike2_set_levels(int mode)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   g.levels = mode;
}

int spike2_known_set(const char* name, char* description, unsigned size)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (description && size)
      description[0] = 0;
   const string map = name ? name : "";
   if (!g.selected || map.empty() || map.find('/') != string::npos)
      return 0;
   const string& dir = g.setup.dir;
   const string path = MapPath(dir, map);
   if (!HasSet(dir, map) && (g.setupPid > 0 || CardWaits(dir))) {
      // the set's card is in the folder and is set up when the machine starts: which set it is shows then
      if (description && size)
         snprintf(description, size, "Stern SPIKE 2 game, set %s (from the card image in the folder)", map.c_str());
      return 1;
   }
   if (access(path.c_str(), R_OK) != 0 || !HasSet(dir, map))
      return 0;
   if (description && size)
      snprintf(description, size, "Stern SPIKE 2 game, set %s (%s)", map.c_str(), MapGame(path, map).c_str());
   return 1;
}

// Where the game last sent a board's stepper (steps from home, 0 until it has been homed or moved), or the
// Mag Sensor board's mode (Metallica: 3 = grab, 0 = off), for a number the map names. For one it does not
// name: 0 on a PAD map, mech <number> of VPMU's device model on a map with "face manual".
int spike2_get_mech(int number)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   const auto it = g.mechs.find(number);
   if (!g.led)
      return 0;
   if (it == g.mechs.end()) {
      // A table written for VPMU (the map numbers the machine as its manual does) asks for VPMU's mechs by
      // VPMU's numbers, 0 on: the helper publishes them while VPMU's device model answers the boards
      if (!g.manual || number < 0 || number >= kVpmuMechMax || number >= (int)U32(g.led, kVpmuMechs))
         return 0;
      int pos;
      memcpy(&pos, g.led + kVpmuMech + number * 4, 4);
      return pos;
   }
   const Mech& m = it->second;
   if (m.node < 0) {
      const int mode = U32(g.led, 4) >= 9 ? (int)U32(g.led, kMagMode) : 0;
      // A mode lasts as long as a catch, a few a game: each change is said, it is the only record of one.
      if (mode != g.magModeSeen) {
         g.magModeSeen = mode;
         LOGI("mech %d: Mag Sensor mode -> %d", number, mode);
      }
      return mode;
   }
   if (U32(g.led, 4) < 8 || !(g.led[kStepCfg + m.node] & (1 << m.motor)))
      return 0;
   int pos;
   memcpy(&pos, g.led + kStepPos + (m.node * kSteppers + m.motor) * 4, 4);
   return pos;
}

int spike2_sound_muted(const char* name)
{
   const std::lock_guard<std::mutex> lock(g.mx);
   if (!name || g.muted.empty())
      return 0;
   string key = name;
   for (char& ch : key)
      ch = (char)tolower((unsigned char)ch);
   return g.muted.count(key) ? 1 : 0;
}

unsigned spike2_audio_rate(void) { return g.audioRate.load(); }
unsigned spike2_audio_channels(void) { return g.audioChannels.load() ? 2 : 0; } // the ring is stereo whatever the game plays

unsigned spike2_audio(short* dst, unsigned frames)
{
   const std::lock_guard<std::mutex> lock(g.audioMx);
   // a backlog the game built up while the host stalled is dropped, not played late
   const unsigned rate = g.audioRate.load(), most = rate ? rate / 5 : kAudioRing;
   if (g.ringCount > most + frames) {
      const unsigned drop = g.ringCount - most - frames;
      g.ringHead = (g.ringHead + drop) % kAudioRing;
      g.ringCount -= drop;
      g.audioDropped += drop;
   }
   const unsigned n = std::min(frames, g.ringCount);
   for (unsigned i = 0; i < n; i++) {
      const unsigned at = (g.ringHead + i) % kAudioRing;
      dst[2 * i] = g.ring[2 * at];
      dst[2 * i + 1] = g.ring[2 * at + 1];
   }
   g.ringHead = (g.ringHead + n) % kAudioRing;
   g.ringCount -= n;
   return n;
}

} // extern "C"
