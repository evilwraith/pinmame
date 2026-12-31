// license:BSD-3-Clause

// PinMAME Spooky subsystem - the game's process and the block shared with it (spooky_public.h)

#include "spooky_public.h"
#include "SpookyShm.h"
#include "../procgame/native/ChildLog.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <dlfcn.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

static_assert(offsetof(SpookyShm, text) == 32 && offsetof(SpookyShm, out_count) == 288 && offsetof(SpookyShm, level) == 296 && offsetof(SpookyShm, pulses) == 360
      && offsetof(SpookyShm, servo) == 616 && offsetof(SpookyShm, stepper_mm) == 744 && offsetof(SpookyShm, cabinet_lights) == 748 && offsetof(SpookyShm, led) == 752
      && offsetof(SpookyShm, sw_head) == 1520 && offsetof(SpookyShm, sw_ring) == 1528 && offsetof(SpookyShm, audio_rate) == 3576 && offsetof(SpookyShm, audio_asked) == 3588 && offsetof(SpookyShm, audio) == 3592
      && offsetof(SpookyShm, picture_newest) == 69128 && offsetof(SpookyShm, picture) == 69632 && sizeof(SpookyShm) == 69632 + 3 * 1280 * 720 * 4,
   "the offsets the game's process uses (Bridge.cs)");

extern char** environ;
extern "C" int libpinmame_time_to_quit(void);

namespace {

using Clock = std::chrono::steady_clock;

std::mutex s_switchMutex;           // table, input and emulation threads may set switches
std::atomic<SpookyShm*> s_shm { nullptr };
std::string s_shmPath;
pid_t s_pid = -1;
int s_status = 0;
std::atomic<bool> s_loading { false };
GameHost::native::ChildLog s_log; // standin.log: written behind the game, which does not wait for the drive it is on

// the outputs as spooky_game_frame took them, and what it takes them into
struct Outputs {
   uint32_t leds = 0, pulses[SPOOKY_SHM_OUTPUTS] = {};
   int16_t servo[SPOOKY_SHM_OUTPUTS];
   float stepper = 0.f;
   uint8_t cabinet = 0xff, sign = 0, led[SPOOKY_SHM_LEDS][3] = {};
   Outputs() { for (int16_t& s : servo) s = -1; }
} s_out;
uint32_t s_pictureShown = 0;

inline uint32_t Load(const volatile uint32_t& v) { return __atomic_load_n(&v, __ATOMIC_ACQUIRE); }
inline void Store(volatile uint32_t& v, uint32_t to) { __atomic_store_n(&v, to, __ATOMIC_RELEASE); }

bool IsFile(const std::string& path)
{
   struct stat st;
   return stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

std::string LibraryDir()
{
   Dl_info info;
   if (!dladdr(reinterpret_cast<const void*>(&LibraryDir), &info) || !info.dli_fname)
      return ".";
   const std::string path(info.dli_fname);
   const size_t slash = path.find_last_of('/');
   return slash == std::string::npos ? "." : path.substr(0, slash);
}

// once the process is gone, or never came
void Release()
{
   s_log.Close();
   SpookyShm* const shm = s_shm.exchange(nullptr);
   if (shm) {
      // a table's thread may still be in a getter: the pages go, their address stays readable
      mmap(shm, sizeof(SpookyShm), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0);
   }
   if (!s_shmPath.empty())
      unlink(s_shmPath.c_str());
   s_shmPath.clear();
}

// false once the process has ended; its status is then in s_status
bool Alive()
{
   if (s_pid <= 0)
      return false;
   int status = 0;
   const pid_t r = waitpid(s_pid, &status, WNOHANG);
   if (r == 0)
      return true;
   if (r < 0 && errno == EINTR)
      return true;
   s_status = r == s_pid ? status : -1;
   s_pid = -1;
   return false;
}

std::string EndedHow()
{
   const SpookyShm* const shm = s_shm.load();
   if (shm && Load(shm->stage) == SPOOKY_STAGE_FAILED && shm->text[0])
      return std::string(shm->text, strnlen(shm->text, sizeof(shm->text)));
   if (WIFSIGNALED(s_status))
      return "the game ended on signal " + std::to_string(WTERMSIG(s_status));
   if (WIFEXITED(s_status))
      return "the game ended by itself, status " + std::to_string(WEXITSTATUS(s_status));
   return "the game ended";
}

void Stop()
{
   if (SpookyShm* const shm = s_shm.load())
      Store(shm->host_stop, 1);
   // the game writes its settings, audits and scores on the way out
   const auto start = Clock::now();
   int step = 0;
   while (Alive()) {
      const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start).count();
      if (step == 0 && ms > 5000) {
         kill(-s_pid, SIGTERM);
         step = 1;
      }
      else if (step == 1 && ms > 6000) {
         kill(-s_pid, SIGKILL);
         step = 2;
      }
      else if (step == 2 && ms > 12000) { // held in the kernel by a dead drive: not waited for any longer
         s_pid = -1;
         break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
   }
   Release();
}

bool Spawn(const spooky_start_info& info, std::string& error)
{
   const char* const own = getenv("SPOOKY_HOST");
   const std::string lib = LibraryDir(), host = own && *own ? own : lib + "/spooky", dll = host + "/UnityStandin.dll";
   std::string dotnet = host + "/dotnet/dotnet";
   if (!IsFile(dll)) {
      error = "the game's host is not there: " + dll;
      return false;
   }
   if (!IsFile(dotnet)) {
      const char* const root = getenv("DOTNET_ROOT");
      dotnet = std::string(root ? root : "") + "/dotnet";
      if (!root || !IsFile(dotnet)) {
         error = "no .NET runtime: " + host + "/dotnet";
         return false;
      }
   }
   const std::string state(info.state);
   for (size_t slash = state.find('/', 1); slash != std::string::npos; slash = state.find('/', slash + 1))
      mkdir(state.substr(0, slash).c_str(), 0755); // a table's first machine: no nvram folder yet
   mkdir(info.state, 0755);

   std::vector<std::string> args = { dotnet, dll, "--bridge", s_shmPath, "--set", info.set, "--state", info.state, "--rest", info.rest, "--version", info.version, "--package", info.package };
   if (info.gain[0]) {
      args.push_back("--gain");
      args.push_back(info.gain);
   }
   std::vector<char*> argv;
   for (const std::string& a : args)
      argv.push_back(const_cast<char*>(a.c_str()));
   argv.push_back(nullptr);

   // everything is made before fork(): between it and exec only calls that take no lock
   const char* const old = getenv("LD_LIBRARY_PATH");
   std::vector<std::string> env;
   for (char** e = environ; *e; ++e)
      if (strncmp(*e, "LD_LIBRARY_PATH=", 16) != 0 && strncmp(*e, "DOTNET_ROOT=", 12) != 0)
         env.push_back(*e);
   env.push_back("LD_LIBRARY_PATH=" + host + ":" + lib + (old && *old ? std::string(":") + old : std::string()));
   env.push_back("DOTNET_ROOT=" + dotnet.substr(0, dotnet.find_last_of('/')));
   env.push_back("DOTNET_CLI_TELEMETRY_OPTOUT=1");
   env.push_back("DOTNET_gcServer=0");
   env.push_back("DOTNET_EnableDiagnostics=0"); // no debugger's pipes in /tmp
   std::vector<char*> envp;
   for (std::string& e : env)
      envp.push_back(e.data());
   envp.push_back(nullptr);

   const int out = s_log.Open(std::string(info.state) + "/standin.log");
   const int nothing = open("/dev/null", O_RDWR | O_CLOEXEC);
   const long top = std::min<long>(sysconf(_SC_OPEN_MAX), 4096);

   s_status = 0;
   const pid_t pid = fork();
   if (pid == 0) {
      setpgid(0, 0);
      dup2(nothing, 0);
      dup2(out >= 0 ? out : nothing, 1);
      dup2(out >= 0 ? out : nothing, 2);
      for (int fd = 3; fd < top; fd++) // the host's own files: its sound and display devices among them
         close(fd);
      sigset_t none;
      sigemptyset(&none);
      sigprocmask(SIG_SETMASK, &none, nullptr);
      execve(argv[0], argv.data(), envp.data());
      _exit(127);
   }
   s_log.Started();
   if (nothing >= 0)
      close(nothing);
   if (pid < 0) {
      error = std::string("fork: ") + strerror(errno);
      return false;
   }
   setpgid(pid, pid);
   s_pid = pid;
   return true;
}

bool Start(const spooky_start_info& info, std::string& error)
{
   Stop();
   s_out = Outputs();
   s_pictureShown = 0;
   static unsigned count = 0;
   s_shmPath = "/dev/shm/pinmame-spooky-" + std::to_string(getpid()) + "-" + std::to_string(count++);
   const int fd = open(s_shmPath.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
   if (fd < 0 || ftruncate(fd, sizeof(SpookyShm)) != 0) {
      error = "the shared memory " + s_shmPath + ": " + strerror(errno);
      if (fd >= 0)
         close(fd);
      Release();
      return false;
   }
   void* const at = mmap(nullptr, sizeof(SpookyShm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
   close(fd);
   if (at == MAP_FAILED) {
      error = std::string("the shared memory: ") + strerror(errno);
      Release();
      return false;
   }
   SpookyShm* const shm = static_cast<SpookyShm*>(at);
   shm->magic = SPOOKY_SHM_MAGIC;
   shm->version = SPOOKY_SHM_VERSION;
   shm->size = sizeof(SpookyShm);
   shm->fraction = -1.f;
   s_shm.store(shm);
   if (!Spawn(info, error)) {
      Release();
      return false;
   }

   uint32_t beat = 0;
   auto moved = Clock::now();
   while (Load(shm->stage) < SPOOKY_STAGE_READY) {
      if (!Alive()) {
         error = EndedHow();
         Release();
         return false;
      }
      const uint32_t now = Load(shm->heartbeat);
      if (now != beat) {
         beat = now;
         moved = Clock::now();
      }
      else if (Clock::now() - moved > std::chrono::milliseconds(info.timeout_ms)) {
         error = "the game stands still while it loads";
         Stop();
         return false;
      }
      if (libpinmame_time_to_quit()) { // the first start of a set takes minutes: a table may be closed meanwhile
         error = "stopped while the game loaded";
         Stop();
         return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
   }
   if (Load(shm->stage) == SPOOKY_STAGE_FAILED) {
      error = std::string(shm->text, strnlen(shm->text, sizeof(shm->text)));
      Stop();
      return false;
   }
   Store(shm->audio_read, Load(shm->audio_write)); // what was mixed while nobody listened
   return true;
}

} // namespace

extern "C" {

int spooky_game_start(const spooky_start_info* info, char* error, unsigned error_size)
{
   std::string why;
   s_loading = true;
   const bool ok = Start(*info, why);
   s_loading = false;
   if (error && error_size)
      snprintf(error, error_size, "%s", why.c_str());
   return ok;
}

void spooky_game_stop(void) { Stop(); }

int spooky_game_set_whole(const char* set)
{
   const std::string at(set);
   return (IsFile(at + "/game/code/version.txt") || IsFile(at + "/game/code/uptest/version.txt")) && IsFile(at + "/standin/scene.json") && IsFile(at + "/standin/look/sh/index.json");
}

int spooky_game_running(char* reason, unsigned reason_size)
{
   if (reason && reason_size)
      reason[0] = 0;
   if (Alive())
      return 1;
   if (reason && reason_size)
      snprintf(reason, reason_size, "%s", EndedHow().c_str());
   return 0;
}

int spooky_game_loading(char* text, unsigned text_size, float* fraction)
{
   const SpookyShm* const shm = s_shm.load();
   const bool on = s_loading && shm;
   if (text && text_size)
      snprintf(text, text_size, "%.*s", on ? (int)strnlen(shm->text, sizeof(shm->text)) : 0, on ? shm->text : "");
   if (fraction)
      *fraction = on ? shm->fraction : -1.f;
   if (!on)
      return 0;
   return Load(shm->stage) == SPOOKY_STAGE_STARTING && shm->text[0] ? 1 : 2;
}

void spooky_game_switch(int number, int active)
{
   if (number < 0 || number > 0x7fff)
      return;
   const std::lock_guard<std::mutex> lock(s_switchMutex);
   SpookyShm* const shm = s_shm.load();
   if (!shm)
      return;
   const uint32_t head = shm->sw_head;
   if (head - Load(shm->sw_tail) >= SPOOKY_SHM_SWRING) // the game stands still: a second's worth of changes waits already
      return;
   shm->sw_ring[head % SPOOKY_SHM_SWRING] = (uint16_t)(number * 2 + (active ? 1 : 0));
   Store(shm->sw_head, head + 1);
}

int spooky_game_output(int number)
{
   const SpookyShm* const shm = s_shm.load();
   return shm && number >= 0 && number < SPOOKY_SHM_OUTPUTS ? shm->level[number] : 0;
}

int spooky_game_flippers_on(void)
{
   const SpookyShm* const shm = s_shm.load();
   return shm && shm->flippers_on;
}

int spooky_game_slings_on(void)
{
   const SpookyShm* const shm = s_shm.load();
   return shm && shm->slings_on;
}

void spooky_game_frame(void)
{
   SpookyShm* const shm = s_shm.load();
   if (!shm)
      return;
   Store(shm->host_frames, shm->host_frames + 1);
   static Outputs next;
   const uint32_t count = Load(shm->out_count);
   if (count & 1)
      return;
   next.leds = shm->led_count < SPOOKY_SHM_LEDS ? shm->led_count : SPOOKY_SHM_LEDS;
   memcpy(next.pulses, shm->pulses, sizeof(next.pulses));
   memcpy(next.servo, shm->servo, sizeof(next.servo));
   memcpy(next.led, shm->led, sizeof(next.led));
   next.stepper = shm->stepper_mm;
   next.cabinet = shm->cabinet_lights;
   next.sign = shm->sign;
   __atomic_thread_fence(__ATOMIC_ACQUIRE);
   if (Load(shm->out_count) == count)
      s_out = next;
}

unsigned spooky_game_leds(void) { return s_out.leds; }
const unsigned char* spooky_game_led(unsigned index) { return s_out.led[index % SPOOKY_SHM_LEDS]; }
int spooky_game_cabinet_lights(void) { return s_out.cabinet; }
int spooky_game_servo(int output) { return output >= 0 && output < SPOOKY_SHM_OUTPUTS ? s_out.servo[output] : -1; }
float spooky_game_stepper(void) { return s_out.stepper; }
int spooky_game_sign(void) { return s_out.sign - 1; }
unsigned spooky_game_pulses(int output) { return output >= 0 && output < SPOOKY_SHM_OUTPUTS ? s_out.pulses[output] : 0; }

int spooky_game_picture(unsigned* dst, int pitch, int width, int height)
{
   const SpookyShm* const shm = s_shm.load();
   if (!shm || width != SPOOKY_SHM_WIDTH || height != SPOOKY_SHM_HEIGHT)
      return 0;
   const uint32_t newest = Load(shm->picture_newest);
   if (newest == s_pictureShown)
      return 0;
   const uint32_t slot = newest % SPOOKY_SHM_PICTURES, count = Load(shm->picture_count[slot]);
   if (count & 1)
      return 0;
   for (int y = 0; y < height; y++)
      memcpy(dst + (ptrdiff_t)y * pitch, shm->picture[slot] + (size_t)y * width, (size_t)width * 4);
   __atomic_thread_fence(__ATOMIC_ACQUIRE);
   if (Load(shm->picture_count[slot]) == count) // else the game went round the three meanwhile: the next call takes a whole one
      s_pictureShown = newest;
   return 1;
}

unsigned spooky_game_audio_rate(void)
{
   const SpookyShm* const shm = s_shm.load();
   return shm ? shm->audio_rate : 0;
}

unsigned spooky_game_audio(short* dst, unsigned frames)
{
   SpookyShm* const shm = s_shm.load();
   if (!shm)
      return 0;
   Store(shm->audio_asked, shm->audio_asked + frames);
   const uint32_t read = shm->audio_read, there = Load(shm->audio_write) - read;
   const unsigned n = there < frames ? there : frames;
   for (unsigned done = 0; done < n;) {
      const unsigned at = (read + done) % SPOOKY_SHM_AUDIO, run = n - done < SPOOKY_SHM_AUDIO - at ? n - done : SPOOKY_SHM_AUDIO - at;
      memcpy(dst + 2 * done, shm->audio[at], (size_t)run * 4);
      done += run;
   }
   Store(shm->audio_read, read + n);
   return n;
}

} // extern "C"
