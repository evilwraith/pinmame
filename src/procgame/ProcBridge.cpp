#include "ProcBridge.h"

#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>
#include <vector>

#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <strings.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace procgame {

// register_vpcom.py's ChangedSolenoids prefixes (0, True) before the first
// real change of every batch. It looks like an accident, but CCC's VP table
// was written and tested against it, so it is reproduced rather than quietly
// corrected. Flip this to drop it if a table is ever shown to mind.
static constexpr bool kEmulateRegisterVpcomCoilZero = true;

// The child is Python and starts a 40k-line game; setup() on a cabinet is far
// slower than in a devcontainer, and this runs behind the loading screen.
static constexpr uint32_t kDefaultReadyTimeoutMs = 30000;

static std::string EnvOr(const char* name, const char* fallback)
{
   const char* v = getenv(name);
   return (v && *v) ? std::string(v) : std::string(fallback);
}

// The game's last Python error, from the log the child writes beside it ("ImportError: No module
// named procgame"): the line a traceback ends with. Empty when there is none
static std::string LastPythonError(const std::string& gameDir)
{
   FILE* f = fopen((gameDir + "/procbridge_host.log").c_str(), "r");
   if (!f)
      return std::string();
   std::string last;
   char line[512];
   while (fgets(line, sizeof(line), f)) {
      std::string l(line);
      while (!l.empty() && (l.back() == '\n' || l.back() == '\r'))
         l.pop_back();
      // An exception line starts at column 0 with a dotted name, then ':' or the end
      size_t n = 0;
      while (n < l.size() && (isalnum((unsigned char)l[n]) || l[n] == '_' || l[n] == '.'))
         n++;
      if (n == 0 || (n < l.size() && l[n] != ':'))
         continue;
      const std::string name = l.substr(0, n);
      if (name.find("Error") != std::string::npos || name.find("Exception") != std::string::npos
          || name == "SystemExit" || name == "KeyboardInterrupt")
         last = l.substr(0, 300);
   }
   fclose(f);
   return last;
}

static bool DirExists(const std::string& path)
{
   struct stat st;
   return stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

static bool FileExists(const std::string& path)
{
   struct stat st;
   return stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

std::string ProcBridge::GameDir(const std::string& procRoot, const std::string& gameName)
{
   if (procRoot.empty() || gameName.empty())
      return std::string();
   std::string dir = procRoot;
   if (dir.back() != '/')
      dir += '/';
   dir += gameName;
   return dir;
}

// A machine on the Mission Pinball Framework (runtime/procbridge/mpf_game.py): its config names the format's version
// on the first line
static bool IsMpfDir(const std::string& dir)
{
   static const char kMark[] = "#config_version=";
   char line[sizeof(kMark)] = { 0 };
   if (FILE* f = fopen((dir + "/config/config.yaml").c_str(), "r")) {
      if (!fgets(line, sizeof(line), f))
         line[0] = 0;
      fclose(f);
   }
   return strcmp(line, kMark) == 0;
}

// American Pinball's game code as its package unpacks: the launcher beside the framework and the library that talks to its display program
static bool IsApDir(const std::string& dir)
{
   return FileExists(dir + "/launcher.py") && DirExists(dir + "/ApiLib") && DirExists(dir + "/procgame");
}

// Whose framework is written for Python 3 (Galactic Tank Force; Hot Wheels' is not): it imports by relative names
static bool IsPython3Framework(const std::string& dir)
{
   bool found = false;
   if (FILE* f = fopen((dir + "/procgame/game/skeletongame.py").c_str(), "r")) {
      char line[256];
      for (int n = 0; n < 100 && !found && fgets(line, sizeof(line), f); n++)
         found = strncmp(line, "from . import ", 14) == 0;
      fclose(f);
   }
   return found;
}

bool ProcBridge::IsAmericanPinball(const std::string& dir) { return IsApDir(dir); }

bool ProcBridge::IsGalacticTankForce(const std::string& dir) { return IsApDir(dir) && IsPython3Framework(dir); }

bool ProcBridge::IsGameDir(const std::string& dir)
{
   // A directory is a game if it holds a config the host can load. Four layouts
   // exist in the wild and none is more correct than the others:
   //
   //   config.yaml at the root      pyprocgame's own convention -- CCCforVP
   //   config/machine.yaml          Dutch Pinball's BOP 2.0 and its framework
   //   config/config.yaml           the Mission Pinball Framework -- Fathom Revisited
   //   config/<title>.yaml          American Pinball, beside its launcher.py and ApiLib
   //
   // Testing only the first made this check CCC-shaped, and BOP was rejected
   // with "no P-ROC game installed" when the directory was plainly there.
   if (dir.empty() || !DirExists(dir))
      return false;
   return FileExists(dir + "/config.yaml") || FileExists(dir + "/config/machine.yaml") || IsMpfDir(dir) || IsApDir(dir);
}

bool ProcBridge::GameInstalled(const std::string& procRoot, const std::string& gameName)
{
   return IsGameDir(GameDir(procRoot, gameName));
}

// `procbridge_host.py --settings <game>` prints one setting per line:
//   section US key US kind US value LF        (US = 0x1f; kind is i, f, b or s)
// Unit separators rather than tabs or '=' because SkeletonGame keys contain
// spaces ("VPTable Config Enabled") and nothing stops a value containing either.
static constexpr uint32_t kSettingsTimeoutMs = 15000;

bool ProcBridge::LoadSettings(const std::string& gameDir, ProcSettings& out, std::string& error)
{
   out.clear();
   const std::string python = EnvOr("VPX_PROC_PYTHON", "python3");
   const std::string host = FindHost(gameDir);
   if (host.empty()) {
      error = "procbridge_host.py not found beside libpinmame or " + gameDir;
      return false;
   }

   std::vector<std::string> envStrings = ChildEnvironment();
   std::vector<char*> envp;
   envp.reserve(envStrings.size() + 1);
   for (std::string& s : envStrings)
      envp.push_back(const_cast<char*>(s.c_str()));
   envp.push_back(nullptr);

   int fds[2];
   if (pipe2(fds, O_CLOEXEC) != 0) {
      error = std::string("pipe failed: ") + strerror(errno);
      return false;
   }

   const pid_t pid = fork();
   if (pid < 0) {
      close(fds[0]);
      close(fds[1]);
      error = std::string("fork failed: ") + strerror(errno);
      return false;
   }
   if (pid == 0) {
      // Async-signal-safe calls only, as in SpawnChild.
      dup2(fds[1], STDOUT_FILENO);
      const int devnull = open("/dev/null", O_WRONLY);
      if (devnull >= 0)
         dup2(devnull, STDERR_FILENO);
      const char* argv[] = { python.c_str(), host.c_str(), "--settings", gameDir.c_str(), nullptr };
      execvpe(python.c_str(), (char* const*)argv, envp.data());
      _exit(127);
   }
   close(fds[1]);

   // Bounded: a wedged interpreter must not hang table load forever.
   std::string text;
   char buf[4096];
   uint32_t waited = 0;
   bool timedOut = false;
   for (;;) {
      struct pollfd pfd = { fds[0], POLLIN, 0 };
      const int r = poll(&pfd, 1, 100);
      if (r < 0 && errno == EINTR)
         continue;
      if (r == 0) {
         waited += 100;
         if (waited >= kSettingsTimeoutMs) {
            timedOut = true;
            break;
         }
         continue;
      }
      const ssize_t n = read(fds[0], buf, sizeof(buf));
      if (n < 0 && errno == EINTR)
         continue;
      if (n <= 0)
         break;
      text.append(buf, (size_t)n);
   }
   close(fds[0]);
   if (timedOut)
      kill(pid, SIGKILL);
   int status = 0;
   while (waitpid(pid, &status, 0) < 0 && errno == EINTR) { }
   if (timedOut) {
      error = "settings helper timed out";
      return false;
   }
   if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      error = "settings helper failed (exit " + std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1) + ")";
      return false;
   }

   size_t start = 0;
   while (start < text.size()) {
      size_t end = text.find('\n', start);
      if (end == std::string::npos)
         end = text.size();
      const std::string line = text.substr(start, end - start);
      start = end + 1;
      std::string field[4];
      size_t f = 0, pos = 0;
      for (; f < 3; f++) {
         const size_t us = line.find('\x1f', pos);
         if (us == std::string::npos)
            break;
         field[f] = line.substr(pos, us - pos);
         pos = us + 1;
      }
      if (f != 3)
         continue;
      field[3] = line.substr(pos);
      ProcSetting v;
      switch (field[2].empty() ? 's' : field[2][0]) {
      case 'i': v.kind = ProcSetting::Kind::Integer; v.i = strtoll(field[3].c_str(), nullptr, 10); break;
      case 'f': v.kind = ProcSetting::Kind::Real; v.f = strtod(field[3].c_str(), nullptr); break;
      case 'b': v.kind = ProcSetting::Kind::Flag; v.i = (field[3] == "1") ? 1 : 0; break;
      default: v.kind = ProcSetting::Kind::Text; v.s = field[3]; break;
      }
      out[field[0]][field[1]] = v;
   }
   return true;
}

static std::string Lower(std::string s)
{
   for (char& c : s)
      c = (char)tolower((unsigned char)c);
   return s;
}

// Is this file a maker's package of a game, <game>-gamecode.pkg or <game>-gamecode-<version>.pkg (Spooky; American Pinball
// has an underscore before the version)? The game's part of
// the name, in small letters, with `plain` for a name without a version; empty: it is something else
static std::string PackageGame(const std::string& fileName, bool& plain)
{
   static const std::string mark = "-gamecode", end = ".pkg";
   const std::string file = Lower(fileName);
   const size_t at = file.find(mark);
   if (at == std::string::npos || at == 0 || file[0] == '.' || file.size() < at + mark.size() + end.size()
      || file.compare(file.size() - end.size(), end.size(), end) != 0)
      return std::string();
   const std::string version = file.substr(at + mark.size(), file.size() - end.size() - at - mark.size());
   plain = version.empty();
   return plain || version[0] == '-' || version[0] == '_' ? file.substr(0, at) : std::string();
}

// The package of the game, or with an empty gameName the first game's (by name): gameName is then the name in
// capitals, as Spooky's own machine has it for its folder: tna-gamecode.pkg, TNA. Of several versions the last by
// name (they are dates), but one with no version goes first. spooky_pkg.py finds the same one
static std::string FindPackage(const std::string& romsDir, std::string& gameName)
{
   std::string game = Lower(gameName), found;
   bool foundPlain = false;
   if (DIR* const d = opendir(romsDir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         bool plain = false;
         const std::string file = e->d_name, its = PackageGame(file, plain);
         if (its.empty() || (!gameName.empty() && its != game))
            continue;
         if (gameName.empty() && !found.empty() && its != game) {
            if (its > game)
               continue;
            found.clear();
         }
         if (found.empty() || plain > foundPlain || (plain == foundPlain && Lower(file) > Lower(found))) {
            game = its;
            found = file;
            foundPlain = plain;
         }
      }
      closedir(d);
   }
   if (gameName.empty()) {
      gameName = game;
      for (char& c : gameName)
         c = (char)toupper((unsigned char)c);
   }
   return found.empty() ? found : romsDir + '/' + found;
}

// Where a game could come from. False: no game is named and there is no package. gameName empty: becomes the first
// package's. pkg: the game's package, or empty
static bool PackageSource(const std::string& procRoot, std::string& gameName, std::string& romsDir, std::string& pkg)
{
   if (procRoot.empty() || gameName.find('/') != std::string::npos)
      return false;
   std::string root = procRoot;
   while (root.size() > 1 && root.back() == '/')
      root.pop_back();
   const size_t slash = root.find_last_of('/');
   romsDir = (slash == std::string::npos ? std::string(".") : root.substr(0, slash)) + "/roms";
   pkg = FindPackage(romsDir, gameName);
   return !gameName.empty();
}

static bool HasZip(const std::string& dir)
{
   bool found = false;
   if (DIR* const d = opendir(dir.c_str())) {
      while (const struct dirent* const e = readdir(d)) {
         const char* const end = strrchr(e->d_name, '.');
         if (e->d_name[0] != '.' && end != nullptr && strcasecmp(end, ".zip") == 0) {
            found = true;
            break;
         }
      }
      closedir(d);
   }
   return found;
}

bool ProcBridge::PackageWaiting(const std::string& procRoot, const std::string& name)
{
   std::string roms, pkg, gameName = name;
   return PackageSource(procRoot, gameName, roms, pkg) && !IsGameDir(GameDir(procRoot, gameName)) && (!pkg.empty() || HasZip(roms) || HasZip(procRoot));
}

// The helper is silent only while the drive takes what was written: far longer than that is a hang
static constexpr uint32_t kSetUpSilenceMs = 600000;

bool ProcBridge::SetUpGame(const std::string& procRoot, const std::string& name, const std::function<void(const char* text, float fraction)>& progress, std::string& error, const std::atomic<bool>* cancel)
{
   std::string roms, pkg, gameName = name;
   if (!PackageSource(procRoot, gameName, roms, pkg)) {
      error = "no game was named, and there is no package";
      return false;
   }
   const std::string gameDir = GameDir(procRoot, gameName);
   const std::string python = EnvOr("VPX_PROC_PYTHON3", "python3");
   const std::string host = FindHost(gameDir);
   if (host.empty()) {
      error = "procbridge_host.py not found beside libpinmame or " + gameDir;
      return false;
   }

   std::vector<std::string> envStrings = ChildEnvironment();
   std::vector<char*> envp;
   envp.reserve(envStrings.size() + 1);
   for (std::string& s : envStrings)
      envp.push_back(const_cast<char*>(s.c_str()));
   envp.push_back(nullptr);

   int fds[2];
   if (pipe2(fds, O_CLOEXEC) != 0) {
      error = std::string("pipe failed: ") + strerror(errno);
      return false;
   }
   const pid_t pid = fork();
   if (pid < 0) {
      error = std::string("fork failed: ") + strerror(errno);
      close(fds[0]);
      close(fds[1]);
      return false;
   }
   if (pid == 0) {
      // Async-signal-safe calls only, as in SpawnChild.
      dup2(fds[1], STDOUT_FILENO);
      const char* argv[] = { python.c_str(), host.c_str(), "--setup", roms.c_str(), gameDir.c_str(), nullptr };
      execvpe(python.c_str(), (char* const*)argv, envp.data());
      _exit(127);
   }
   close(fds[1]);

   std::string pending, why, text;
   float fraction = 0.f;
   bool nothing = false;
   uint32_t silent = 0;
   for (;;) {
      if (cancel != nullptr && *cancel) { // what is unpacked so far is no game yet: the next start begins again
         kill(pid, SIGKILL);
         why = "stopped";
         break;
      }
      if (progress && !text.empty()) // not before the helper has found something to unpack
         progress(text.c_str(), fraction);
      struct pollfd pfd = { fds[0], POLLIN, 0 };
      const int r = poll(&pfd, 1, 100);
      if (r < 0 && errno == EINTR)
         continue;
      if (r == 0) {
         if ((silent += 100) < kSetUpSilenceMs)
            continue;
         kill(pid, SIGKILL);
         why = "it stopped making progress";
         break;
      }
      char buf[4096];
      const ssize_t n = read(fds[0], buf, sizeof(buf));
      if (n < 0 && errno == EINTR)
         continue;
      if (n <= 0)
         break;
      silent = 0;
      pending.append(buf, (size_t)n);
      for (size_t end; (end = pending.find('\n')) != std::string::npos; pending.erase(0, end + 1)) {
         const std::string line = pending.substr(0, end);
         const size_t us = line.find('\x1f'), us2 = us == std::string::npos ? us : line.find('\x1f', us + 1);
         if (line[0] == 'P' && us2 != std::string::npos) {
            fraction = (float)strtod(line.c_str() + us + 1, nullptr);
            text = line.substr(us2 + 1);
         } else if (line[0] == 'E' && us != std::string::npos)
            why = line.substr(us + 1);
         else if (line == "N")
            nothing = true;
      }
   }
   close(fds[0]);
   int status = 0;
   while (waitpid(pid, &status, 0) < 0 && errno == EINTR) { }
   if (nothing) {
      error.clear();
      return false;
   }
   if (why.empty() && WIFEXITED(status) && WEXITSTATUS(status) == 0 && IsGameDir(gameDir))
      return true;
   error = !why.empty() ? why : "the helper that unpacks it failed (exit " + std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1) + ")";
   return false;
}

ProcBridge::ProcBridge() = default;

ProcBridge::~ProcBridge()
{
   Stop();
}

// ---------------------------------------------------------------------------
// setup and teardown
// ---------------------------------------------------------------------------

bool ProcBridge::MapShm()
{
   char name[64];
   snprintf(name, sizeof(name), "/vpx-proc-%d", (int)getpid());
   m_shmName = name;

   // Unlink first: a previous run that was killed leaves the segment behind,
   // and re-using it would inherit its state.
   shm_unlink(m_shmName.c_str());

   m_shmFd = shm_open(m_shmName.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
   if (m_shmFd < 0) {
      m_lastError = std::string("shm_open failed: ") + strerror(errno);
      return false;
   }
   if (ftruncate(m_shmFd, (off_t)sizeof(ProcShm)) != 0) {
      m_lastError = std::string("ftruncate failed: ") + strerror(errno);
      UnmapShm();
      return false;
   }

   void* p = mmap(nullptr, sizeof(ProcShm), PROT_READ | PROT_WRITE, MAP_SHARED, m_shmFd, 0);
   if (p == MAP_FAILED) {
      m_lastError = std::string("mmap failed: ") + strerror(errno);
      UnmapShm();
      return false;
   }

   m_pShm = (ProcShm*)p;
   memset(m_pShm, 0, sizeof(ProcShm));
   m_pShm->magic = PROC_SHM_MAGIC;
   m_pShm->version = PROC_SHM_VERSION;
   m_pShm->structSize = (uint32_t)sizeof(ProcShm);
   m_pShm->dmdWidth = PROC_DMD_WIDTH;
   m_pShm->dmdHeight = PROC_DMD_HEIGHT;
   return true;
}

void ProcBridge::UnmapShm()
{
   if (m_pShm) {
      munmap(m_pShm, sizeof(ProcShm));
      m_pShm = nullptr;
   }
   if (m_shmFd >= 0) {
      close(m_shmFd);
      m_shmFd = -1;
   }
   if (!m_shmName.empty()) {
      shm_unlink(m_shmName.c_str());
      m_shmName.clear();
   }
}

// The directory of the library this code is linked into: libpinmame, in the VPX cart's root.
static std::string OwnLibraryDir()
{
   Dl_info info;
   if (!dladdr((const void*)&OwnLibraryDir, &info) || !info.dli_fname)
      return std::string();
   const std::string path = info.dli_fname;
   const size_t slash = path.find_last_of('/');
   return (slash == std::string::npos) ? std::string(".") : path.substr(0, slash);
}

std::string ProcBridge::FindHost(const std::string& gameDir)
{
   // The runtime -- procbridge_host.py with procbridge/, the pygame and cv2 stand-ins, pySDL2 --
   // ships once, beside libpinmame, so a game tree holds only its game. A tree from before that
   // carried the runtime itself, beside the games or inside one; those are still found, after.
   // Resolved here rather than left to the child's cwd, because execvp resolves argv[1] against
   // the host's working directory, which is not the game's.
   std::string host = EnvOr("VPX_PROC_HOST", "");
   if (!host.empty())
      return host;
   const std::string libDir = OwnLibraryDir();
   if (!libDir.empty() && FileExists(libDir + "/procgame/procbridge_host.py"))
      return libDir + "/procgame/procbridge_host.py";
   const size_t slash = gameDir.find_last_of('/');
   const std::string procRoot = (slash == std::string::npos) ? gameDir : gameDir.substr(0, slash);
   const char* const candidates[] = { "/procbridge_host.py", "/../procbridge_host.py" };
   for (const char* suffix : candidates) {
      const std::string candidate = procRoot + suffix;
      if (FileExists(candidate))
         return candidate;
   }
   if (FileExists(gameDir + "/procbridge_host.py"))
      return gameDir + "/procbridge_host.py";
   return std::string();
}

// Built BEFORE fork: after fork in a multithreaded process only
// async-signal-safe calls are allowed, and building strings allocates.
std::vector<std::string> ProcBridge::ChildEnvironment()
{
   // The child must NOT inherit VPX's library path. VPX runs out of a cart
   // that ships its own libSDL2, and that build has no ALSA driver at all --
   // only "dummy" -- because VPX does not use SDL for audio on this device.
   // The child, which does, then loaded the cart's SDL2 and failed with
   // "No such audio device". The system libSDL2 has ALSA, and the child is an
   // ordinary python3 process with no business in the cart's Mali/SDL stack.
   //
   // Stripping LD_LIBRARY_PATH is only safe while the child touches no GL or
   // EGL. The cart's Mali blob must be first on that path for every process
   // that does: a bare eglInitialize through the system libmali Oopsed the
   // kernel in drm_setversion on an RK3588 cabinet and left it tainted until
   // a reboot.
   //
   // A SkeletonGame child does load an SDL2 (the cart's, by path -- see
   // procbridge_host.py guard_sdl) to draw its HD display, and SDL dlopens
   // libEGL for any GL renderer. So the
   // environment pins it to the paths that cannot reach one: the dummy video
   // driver, the software renderer, and EGL/GL library paths that do not
   // exist, so even a code path that asks for GL fails to load anything
   // rather than finding the system libmali. procbridge_host.py sets the same
   // again before SDL is imported; this is the copy that holds even if it
   // does not.
   //
   // LD_PRELOAD is the env var only; the virtiofs hole-bug workaround is
   // installed through /etc/ld.so.preload and is unaffected.
   static const char* const kStripped[] = {
      "LD_LIBRARY_PATH", "LD_PRELOAD", "SDL_AUDIODRIVER", "SDL_VIDEODRIVER",
      "SDL_RENDER_DRIVER", "SDL_VIDEO_EGL_DRIVER", "SDL_VIDEO_GL_DRIVER"
   };
   std::vector<std::string> envStrings;
   for (char** e = environ; e && *e; e++) {
      const char* const eq = strchr(*e, '=');
      const size_t nameLen = eq ? (size_t)(eq - *e) : strlen(*e);
      bool strip = false;
      for (const char* name : kStripped) {
         if (strlen(name) == nameLen && strncmp(*e, name, nameLen) == 0) {
            strip = true;
            break;
         }
      }
      if (!strip)
         envStrings.emplace_back(*e);
   }
   envStrings.emplace_back("SDL_VIDEODRIVER=dummy");
   envStrings.emplace_back("SDL_AUDIODRIVER=dummy");
   envStrings.emplace_back("SDL_RENDER_DRIVER=software");
   envStrings.emplace_back("SDL_VIDEO_EGL_DRIVER=/nonexistent/libEGL.so");
   envStrings.emplace_back("SDL_VIDEO_GL_DRIVER=/nonexistent/libGL.so");
   return envStrings;
}

// The Python 3 that games on the Mission Pinball Framework run on (tools/mpf_runtime.sh): beside the host script, or
// beside the games, since it is a fifth of a cart and one table's. Empty: neither
static std::string MpfPythonDir(const std::string& gameDir, const std::string& host)
{
   for (const std::string& file : { host, gameDir }) {
      const size_t slash = file.find_last_of('/');
      const std::string py3 = (slash == std::string::npos ? std::string(".") : file.substr(0, slash)) + "/py3";
      if (FileExists(py3 + "/bin/python3"))
         return py3;
   }
   return std::string();
}

// Such a game draws with the GPU, so it needs what every other child is kept from (ChildEnvironment): the GPU
// userspace VPX itself runs on, which a cart has beside VPX, and never the system's. Elsewhere, no names: its media
// process then takes the desktop's EGL.
static void AddMpfEnvironment(const std::string& py3, std::vector<std::string>& env)
{
   std::string libs;
   if (!py3.empty()) {
      libs = py3 + "/solib";
      env.push_back("VPX_PROC_MCAUDIO=" + libs + "/libmcaudio.so");
      env.push_back("VPX_PROC_EGLNOWHERE=" + libs + "/libeglnowhere.so");
   }
   char exe[4096];
   const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
   if (n > 0) {
      const std::string path(exe, (size_t)n), dir = path.substr(0, path.find_last_of('/'));
      if (FileExists(dir + "/libEGL.so.1")) {
         libs += (libs.empty() ? "" : ":") + dir;
         env.push_back("VPX_PROC_EGL=" + dir + "/libEGL.so.1");
      }
   }
   if (!libs.empty())
      env.push_back("LD_LIBRARY_PATH=" + libs);
   env.push_back("PYTHONNOUSERSITE=1");
}

// May nothing be started from the drive this folder is on? The USB drive of an ordinary cabinet is mounted so
static bool IsNoExec(const std::string& dir)
{
   struct statvfs v;
   return statvfs(dir.c_str(), &v) == 0 && (v.f_flag & ST_NOEXEC) != 0;
}

// The interpreter for a game. A port (skeleton/port.py, port.sh) says so on its config.yaml's
// first line and runs on the system's python3. Anything else is a game as it was distributed --
// pyprocgame and SkeletonGame were Python 2 frameworks -- and runs on the Python 2.7 the runtime
// carries beside the host script (py27/), when it carries one. VPX_PROC_PYTHON overrides both.
std::string ProcBridge::PythonFor(const std::string& gameDir, const std::string& host)
{
   const std::string forced = EnvOr("VPX_PROC_PYTHON", "");
   if (!forced.empty())
      return forced;
   if (IsMpfDir(gameDir)) {
      const std::string py3 = MpfPythonDir(gameDir, host);
      return py3.empty() ? "python3" : py3 + "/bin/python3";
   }
   bool ported = false;
   if (FILE* f = fopen((gameDir + "/config.yaml").c_str(), "r")) {
      char line[256] = { 0 };
      if (fgets(line, sizeof(line), f))
         ported = strstr(line, "Rewritten by backport/proc/") != nullptr;
      fclose(f);
   }
   if (!ported && !IsPython3Framework(gameDir)) {
      const size_t slash = host.find_last_of('/');
      const std::string py27 = (slash == std::string::npos ? std::string(".") : host.substr(0, slash)) + "/py27/bin/python2.7";
      if (FileExists(py27))
         return py27;
   }
   return "python3";
}

// The cores that are a tenth or more slower than the fastest one (an RK3588's A55), false where all are alike
static bool SlowCores(cpu_set_t& slow)
{
   std::vector<long> top;
   for (int core = 0; core < CPU_SETSIZE; core++) {
      long khz = 0;
      FILE* const f = fopen(("/sys/devices/system/cpu/cpu" + std::to_string(core) + "/cpufreq/cpuinfo_max_freq").c_str(), "r");
      if (!f)
         break;
      if (fscanf(f, "%ld", &khz) != 1)
         khz = 0;
      fclose(f);
      top.push_back(khz);
   }
   CPU_ZERO(&slow);
   int count = 0;
   for (size_t core = 0; core < top.size(); core++)
      if (top[core] > 0 && top[core] * 10 < *std::max_element(top.begin(), top.end()) * 9) {
         CPU_SET(core, &slow);
         count++;
      }
   return count > 0 && count < (int)top.size();
}

// An American Pinball game asks a program of its maker's for its films, texts and sounds, over a socket, from its setup on.
// The helper apav-run, beside this library, stands in for it: it writes the picture and the sound into the block, which this
// kind of game's own process leaves alone. The game plays without it, dark and silent, so nothing here fails the start
void ProcBridge::StartScreen()
{
   const std::string helper = EnvOr("VPX_PROC_SCREEN", (OwnLibraryDir() + "/apav-run").c_str());
   if (access(helper.c_str(), X_OK) != 0) {
      fprintf(stderr, "[procgame] %s is not there: the game runs with no picture and no sound\n", helper.c_str());
      return;
   }
   int events[2] = { -1, -1 };
   if (pipe2(events, O_CLOEXEC | O_NONBLOCK) != 0)
      return;
   const int logFd = m_screenLog.Open(m_gameDir + "/apav-run.log");
   const std::string args[] = { helper, "--shm", m_shmName, "--game", m_gameDir, "--log", "-", "--events", "3" };
   std::vector<char*> argv;
   for (const std::string& a : args)
      argv.push_back(const_cast<char*>(a.c_str()));
   argv.push_back(nullptr);

   const pid_t pid = fork();
   if (pid == 0) {
      // Async-signal-safe calls only, as in SpawnChild
      setpgid(0, 0);
      if (logFd >= 0) {
         dup2(logFd, STDOUT_FILENO);
         dup2(logFd, STDERR_FILENO);
      }
      if (events[1] == 3)
         fcntl(3, F_SETFD, 0);
      else
         dup2(events[1], 3);
      execv(argv[0], argv.data());
      _exit(127);
   }
   m_screenLog.Started();
   close(events[1]);
   if (pid < 0) {
      close(events[0]);
      m_screenLog.Close();
      return;
   }
   m_screenPid = (int)pid;
   m_screenEvents = events[0];
   m_screenLine.clear();
   // It names its size when it listens, which the game must find
   for (int i = 0; i < 1000; i++) {
      if (__atomic_load_n(&m_pShm->hdWidth, __ATOMIC_ACQUIRE) != 0)
         return;
      int status = 0;
      if (waitpid(m_screenPid, &status, WNOHANG) == m_screenPid) {
         m_screenPid = -1;
         break;
      }
      usleep(10 * 1000);
   }
   fprintf(stderr, "[procgame] apav-run did not start: the game runs with no picture and no sound (%s/apav-run.log)\n", m_gameDir.c_str());
   StopScreen();
}

void ProcBridge::StopScreen()
{
   if (m_screenPid > 0) {
      int status = 0;
      bool gone = false;
      kill(m_screenPid, SIGTERM);
      for (int i = 0; i < 200 && !gone; i++) {
         gone = waitpid(m_screenPid, &status, WNOHANG) == m_screenPid;
         if (!gone)
            usleep(10 * 1000);
      }
      if (!gone) {
         kill(-m_screenPid, SIGKILL);
         waitpid(m_screenPid, &status, 0);
      }
      m_screenPid = -1;
   }
   m_screenLog.Close();
   if (m_screenEvents >= 0)
      close(m_screenEvents);
   m_screenEvents = -1;
}

void ProcBridge::TakeScreenEvents(std::vector<std::string>& out)
{
   if (m_screenEvents < 0)
      return;
   char text[4096];
   ssize_t n;
   while ((n = read(m_screenEvents, text, sizeof(text))) > 0)
      m_screenLine.append(text, (size_t)n);
   size_t at = 0;
   for (size_t end; (end = m_screenLine.find('\n', at)) != std::string::npos; at = end + 1)
      out.push_back(m_screenLine.substr(at, end - at));
   m_screenLine.erase(0, at);
}

bool ProcBridge::SpawnChild(const std::string& gameDir)
{
   // Where the host script lives and which interpreter runs it are settings,
   // not constants: the cart layout differs between the trees and the desktop.
   const std::string host = FindHost(gameDir);
   const std::string python = PythonFor(gameDir, host);
   if (host.empty()) {
      m_lastError = "procbridge_host.py not found beside libpinmame or " + gameDir;
      return false;
   }
   // pyprocgame's run loop has no limiter and spins as fast as the CPU allows
   // (~20k iterations/s measured). The game only has to keep up with a 60 Hz
   // DMD, so cap it -- a whole core spent spinning is a core VPX does not get.
   // American Pinball's loops need no more than 120
   const bool ap = IsApDir(gameDir);
   const std::string tickHz = EnvOr("VPX_PROC_TICK_HZ", ap ? "120" : "250");

   // The child's stdout and stderr belong to VPX, which does not keep them --
   // so a Python traceback, or "sound disabled, SDL_mixer unavailable", goes
   // nowhere. Give it its own log beside the game: its output, through a pipe,
   // because the loop that prints also feeds the sound and must not wait for
   // the drive the log is on (ChildLog.h). "--log -" tells it that.
   const int logFd = m_log.Open(gameDir + "/procbridge_host.log");

   std::vector<std::string> envStrings = ChildEnvironment();
   std::vector<std::string> args;
   if (ap)
      envStrings.emplace_back("VPX_PROC_AP_NUMBERS=1"); // it says its numbers beside its names (ProcNumbers.h)
   // Hot Wheels' process is content on the slow cores, and VPX's threads want the fast ones. Galactic Tank Force's loop
   // needs two thirds of a fast one, so it stays where the scheduler puts it
   cpu_set_t slow;
   const bool toSlow = ap && !IsGalacticTankForce(gameDir) && SlowCores(slow);
   if (IsMpfDir(gameDir)) {
      const std::string py3 = MpfPythonDir(gameDir, host);
      AddMpfEnvironment(py3, envStrings);
      if (!py3.empty() && IsNoExec(py3)) {
         // Another interpreter, one that may run, puts this one in memory first. The library path is for the
         // game: the folder it names cannot be loaded from yet
         const std::string dir = host.substr(0, host.find_last_of('/')), py27 = dir + "/py27/bin/python2.7";
         std::string libs;
         for (size_t i = 0; i < envStrings.size(); i++)
            if (envStrings[i].compare(0, 16, "LD_LIBRARY_PATH=") == 0) {
               libs = envStrings[i].substr(16);
               envStrings.erase(envStrings.begin() + (std::ptrdiff_t)i--);
            }
         args = { FileExists(py27) ? py27 : std::string("python3"), dir + "/procbridge/exec_stage.py", py3, libs };
      }
   }
   for (const std::string& a : { python, host, std::string("--tree"), gameDir, std::string("--shm"), m_shmName, std::string("--tick-hz"), tickHz })
      args.push_back(a);
   if (logFd >= 0) {
      args.push_back("--log");
      args.push_back("-");
   }
   std::vector<char*> argv;
   for (std::string& a : args)
      argv.push_back(const_cast<char*>(a.c_str()));
   argv.push_back(nullptr);
   std::vector<char*> envp;
   envp.reserve(envStrings.size() + 1);
   for (std::string& s : envStrings)
      envp.push_back(const_cast<char*>(s.c_str()));
   envp.push_back(nullptr);

   const pid_t pid = fork();
   if (pid < 0) {
      m_lastError = std::string("fork failed: ") + strerror(errno);
      m_log.Close();
      return false;
   }

   if (pid == 0) {
      // Child. Nothing here may allocate or take a lock that the parent's
      // other threads might hold at fork time, so this is execvp and little
      // else. If exec fails there is nothing sensible to report: _exit.
      setpgid(0, 0);   // so Stop() can kill the whole group, not just python
      if (logFd >= 0) {
         dup2(logFd, STDOUT_FILENO);
         dup2(logFd, STDERR_FILENO);
      }
      if (toSlow)
         sched_setaffinity(0, sizeof(slow), &slow);
      execvpe(argv[0], argv.data(), envp.data());
      _exit(127);
   }

   m_log.Started();
   m_childPid = (int)pid;
   return true;
}

// The game did not get as far as being ready: its last words are in the log once it is gone and the log is written
void ProcBridge::EndedEarly(const char* what)
{
   ReapChild();
   m_log.Close();
   m_lastError = what;
   if (const std::string why = LastPythonError(m_gameDir); !why.empty())
      m_lastError += ": " + why;
}

void ProcBridge::LoadPalette(const std::string& gameDir)
{
   // Default: white, brightness in the low nibble, no colour. Correct for any
   // pyprocgame game that does not colour its dots.
   memset(m_palette, 0, sizeof(m_palette));
   for (int level = 0; level < 16; level++) {
      const uint8_t v = (uint8_t)((255 * level + 7) / 15);
      uint8_t* const p = &m_palette[(16 * 16 + level) * 3];
      p[0] = p[1] = p[2] = v;
   }

   const std::string path = gameDir + "/dmd_palette.bin";
   FILE* const f = fopen(path.c_str(), "rb");
   if (!f)
      return;
   uint8_t loaded[sizeof(m_palette)];
   const size_t got = fread(loaded, 1, sizeof(loaded), f);
   fclose(f);
   if (got == sizeof(loaded))
      memcpy(m_palette, loaded, sizeof(m_palette));
}

bool ProcBridge::Start(const std::string& gameDir)
{
   if (m_pShm)
      return true;
   if (!DirExists(gameDir)) {
      m_lastError = "game directory not found: " + gameDir;
      return false;
   }
   m_gameDir = gameDir;
   LoadPalette(gameDir);
   if (!MapShm())
      return false;
   if (IsApDir(gameDir))
      StartScreen();
   if (!SpawnChild(gameDir)) {
      StopScreen();
      UnmapShm();
      return false;
   }
   m_pShm->hostAlive = 1;
   return true;
}

bool ProcBridge::WaitReady(uint32_t timeoutMs)
{
   if (!m_pShm)
      return false;
   if (timeoutMs == 0)
      timeoutMs = kDefaultReadyTimeoutMs;

   // The only wait in this class, and it runs once, at table load, behind the
   // loading screen -- never on a frame.
   // A game that loads for longer than the timeout says that it is still at it with its heartbeat, though not for
   // ever: one that hangs can still beat
   constexpr uint32_t kLongestLoadMs = 180 * 1000;
   uint32_t beat = m_pShm->heartbeat;
   for (uint32_t waited = 0, all = 0; waited < timeoutMs && all < std::max(timeoutMs, kLongestLoadMs); waited += 10, all += 10) {
      if (const uint32_t now = m_pShm->heartbeat; now != beat) {
         beat = now;
         waited = 0;
      }
      if (m_pShm->gameError) {
         EndedEarly("the game reported an error during setup");
         return false;
      }
      if (m_pShm->gameReady) {
         // Again now: a game run as distributed derives its palette from its dot images during
         // setup (the runtime's procbridge/palette.py), after Start() first looked for one
         LoadPalette(m_gameDir);
         return true;
      }
      if (!ChildAlive()) {
         EndedEarly("the game process exited before the game was ready");
         return false;
      }
      usleep(10 * 1000);
   }
   m_lastError = "timed out waiting for the game to set up";
   return false;
}

bool ProcBridge::IsReady() const
{
   return m_pShm && m_pShm->gameReady && !m_pShm->gameError;
}

bool ProcBridge::HasFailed() const
{
   return m_pShm && m_pShm->gameError != 0;
}

bool ProcBridge::ChildAlive()
{
   if (m_childPid <= 0)
      return false;
   int status = 0;
   const pid_t r = waitpid(m_childPid, &status, WNOHANG);
   if (r == 0)
      return true;
   if (r == m_childPid)
      m_childPid = -1;
   return false;
}

void ProcBridge::ReapChild()
{
   if (m_childPid <= 0)
      return;

   // Ask first: hostStop lets the game leave its run loop and flush whatever
   // it keeps on disk (CCC writes high scores and settings on the way out).
   if (m_pShm)
      m_pShm->hostStop = 1;

   for (int i = 0; i < 200; i++) {   // up to 2s
      int status = 0;
      if (waitpid(m_childPid, &status, WNOHANG) == m_childPid) {
         m_childPid = -1;
         return;
      }
      usleep(10 * 1000);
   }

   kill(-m_childPid, SIGTERM);
   for (int i = 0; i < 100; i++) {
      int status = 0;
      if (waitpid(m_childPid, &status, WNOHANG) == m_childPid) {
         m_childPid = -1;
         return;
      }
      usleep(10 * 1000);
   }

   kill(-m_childPid, SIGKILL);
   int status = 0;
   waitpid(m_childPid, &status, 0);
   m_childPid = -1;
}

void ProcBridge::Stop()
{
   ReapChild();
   m_log.Close();
   StopScreen(); // after the game, which talks to it until its end
   UnmapShm();
   m_haveState = false;
}

// ---------------------------------------------------------------------------
// per frame
// ---------------------------------------------------------------------------

void ProcBridge::SetSwitch(int vpNumber, bool value)
{
   if (vpNumber < 0 || vpNumber >= (int)sizeof(m_switches))
      return;
   const uint8_t newValue = value ? 1 : 0;
   if (m_switches[vpNumber] != newValue)
      m_switchChanged[vpNumber] = 1;
   m_switches[vpNumber] = newValue;
   if (!m_pShm)
      return;

   const uint32_t head = m_pShm->swHead;
   const uint32_t tail = m_pShm->swTail;
   // Full means the child has fallen a whole ring behind. Dropping the event
   // is wrong, but blocking the frame to wait for it is worse, and 1024
   // pending switch changes means the game is already gone.
   if (head - tail >= PROC_SW_RING)
      return;

   m_pShm->swRing[head & PROC_SW_MASK] = PROC_SW_PACK((uint16_t)vpNumber, value);
   // The event must be visible before the index that publishes it.
   std::atomic_thread_fence(std::memory_order_release);
   m_pShm->swHead = head + 1;
}

bool ProcBridge::GetSwitch(int vpNumber) const
{
   if (vpNumber < 0 || vpNumber >= (int)sizeof(m_switches))
      return false;
   return m_switches[vpNumber] != 0;
}

bool ProcBridge::Poll()
{
   if (!m_pShm)
      return false;

   // Read-modify-write on a volatile is deprecated in C++20 and says less
   // than it looks: this is a liveness counter the child only compares
   // against its own last sample, so a lost increment costs nothing.
   m_pShm->hostAlive = m_pShm->hostAlive + 1;

   const uint32_t s0 = m_pShm->seq;
   if (s0 & 1u) {
      // Child is mid-write. Keep what we have; do not spin.
      m_tornReads++;
      return false;
   }
   std::atomic_thread_fence(std::memory_order_acquire);

   uint8_t lamps[PROC_LAMP_COUNT];
   uint8_t coils[PROC_COIL_COUNT];
   uint8_t gi[PROC_GI_COUNT];
   memcpy(lamps, (const void*)m_pShm->lamps, sizeof(lamps));
   memcpy(coils, (const void*)m_pShm->coils, sizeof(coils));
   memcpy(gi, (const void*)m_pShm->gi, sizeof(gi));

   std::atomic_thread_fence(std::memory_order_acquire);
   if (m_pShm->seq != s0) {
      m_tornReads++;
      return false;
   }

   memcpy(m_lamps, lamps, sizeof(lamps));
   memcpy(m_coils, coils, sizeof(coils));
   memcpy(m_gi, gi, sizeof(gi));
   m_haveState = true;
   return true;
}

const std::vector<Change>& ProcBridge::ChangedLamps()
{
   m_changedLamps.clear();
   if (m_haveState) {
      for (int i = 0; i < PROC_LAMP_COUNT; i++) {
         if (m_lamps[i] != m_reportedLamps[i]) {
            m_changedLamps.emplace_back(i, m_lamps[i] ? 1 : 0);
            m_reportedLamps[i] = m_lamps[i];
         }
      }
   }
   return m_changedLamps;
}

const std::vector<Change>& ProcBridge::ChangedSolenoids()
{
   m_changedCoils.clear();
   if (m_haveState) {
      bool first = true;
      for (int i = 0; i < PROC_COIL_COUNT; i++) {
         if (m_coils[i] != m_reportedCoils[i]) {
            if (first && kEmulateRegisterVpcomCoilZero) {
               m_changedCoils.emplace_back(0, 1);
               first = false;
            }
            m_changedCoils.emplace_back(i, m_coils[i] ? 1 : 0);
            m_reportedCoils[i] = m_coils[i];
         }
      }
   }
   return m_changedCoils;
}

const std::vector<Change>& ProcBridge::ChangedGIStrings()
{
   m_changedGi.clear();
   if (m_haveState) {
      for (int i = 0; i < PROC_GI_COUNT; i++) {
         if (m_gi[i] != m_reportedGi[i]) {
            m_changedGi.emplace_back(i, m_gi[i] ? 1 : 0);
            m_reportedGi[i] = m_gi[i];
         }
      }
   }
   return m_changedGi;
}

bool ProcBridge::GetLamp(int vpNumber) const
{
   return vpNumber >= 0 && vpNumber < PROC_LAMP_COUNT && m_lamps[vpNumber] != 0;
}

bool ProcBridge::GetSolenoid(int vpNumber) const
{
   return vpNumber >= 0 && vpNumber < PROC_COIL_COUNT && m_coils[vpNumber] != 0;
}

bool ProcBridge::GetGIString(int index) const
{
   return index >= 0 && index < PROC_GI_COUNT && m_gi[index] != 0;
}

bool ProcBridge::CopyDmdFrame(uint8_t* dst, uint32_t& width, uint32_t& height)
{
   if (!m_pShm || !dst)
      return false;

   const uint32_t s0 = m_pShm->dmdSeq;
   if ((s0 & 1u) || s0 == m_lastDmdSeq)
      return false;
   std::atomic_thread_fence(std::memory_order_acquire);

   const uint32_t w = m_pShm->dmdWidth;
   const uint32_t h = m_pShm->dmdHeight;
   if (w == 0 || h == 0 || w * h > PROC_DMD_BYTES)
      return false;
   memcpy(dst, (const void*)m_pShm->dmd, w * h);

   std::atomic_thread_fence(std::memory_order_acquire);
   if (m_pShm->dmdSeq != s0) {
      m_tornReads++;
      return false;
   }

   m_lastDmdSeq = s0;
   width = w;
   height = h;
   return true;
}

bool ProcBridge::CopyDmdFrameRGB24(uint8_t* dst, uint32_t& width, uint32_t& height)
{
   if (!dst || !CopyDmdFrame(m_dmdScratch, width, height))
      return false;

   // One byte per dot: low nibble brightness, high nibble colour index. The
   // bucketing is not ours -- it is what the game's own renderer does
   // (ep/ep_desktop_pygame.py draw()), and a dot only reads correctly if the
   // same thresholds are used.
   const uint32_t count = width * height;
   for (uint32_t i = 0; i < count; i++) {
      const uint8_t v = m_dmdScratch[i];
      if (v == 0) {
         dst[i * 3 + 0] = dst[i * 3 + 1] = dst[i * 3 + 2] = 0;
         continue;
      }
      const int lo = v & 0x0f;
      const int hi = v >> 4;

      int colour, level;
      if (hi == 0) {
         // No colour index: white, at the full 0-15 brightness.
         colour = 16;
         level = lo;
      }
      else {
         colour = hi;
         level = (lo <= 3) ? 0 : (lo <= 8) ? 1 : (lo <= 13) ? 2 : 3;
      }

      const uint8_t* const p = &m_palette[(colour * 16 + level) * 3];
      dst[i * 3 + 0] = p[0];
      dst[i * 3 + 1] = p[1];
      dst[i * 3 + 2] = p[2];
   }
   return true;
}

bool ProcBridge::CopyHdFrame(uint8_t* dst)
{
   if (!m_pShm || !dst)
      return false;

   const uint32_t s0 = m_pShm->hdSeq;
   if ((s0 & 1u) || s0 == m_lastHdSeq)
      return false;
   std::atomic_thread_fence(std::memory_order_acquire);

   const uint32_t w = m_pShm->hdWidth;
   const uint32_t h = m_pShm->hdHeight;
   if (w == 0 || h == 0 || (uint64_t)w * h * 3u > PROC_HD_MAX_BYTES) // any shape the block has room for
      return false;
   memcpy(dst, (const void*)m_pShm->hd, (size_t)w * h * 3u);

   std::atomic_thread_fence(std::memory_order_acquire);
   if (m_pShm->hdSeq != s0) {
      m_tornReads++;
      return false;
   }

   m_lastHdSeq = s0;
   return true;
}

uint32_t ProcBridge::ReadAudio(uint8_t* dst, uint32_t maxBytes)
{
   if (!m_pShm || !dst || maxBytes == 0)
      return 0;

   const uint32_t write = m_pShm->audioWrite;
   uint32_t read = m_pShm->audioRead;
   // Free-running counters, so this is the true fill even across a wrap.
   uint32_t available = write - read;
   if (available == 0)
      return 0;

   // A writer behind the reader is not an overrun, it is a counter caught while it was being written: nothing is
   // new, and the next poll reads it whole. The game's side wrote these words with Python's struct.pack_into,
   // which clears the destination before it packs, so now and then this read saw 0. Taken as "4 GB ahead", that
   // went into the resync below twice in a row (once on the 0, once on the real value against the read index the
   // first had left) and handed out 8 KB of the ring's oldest sound and then the newest 200 ms again: about
   // 225 ms more sound than was made, two to three times a minute on the cabinets (HDP, 2026-12-04). The runtime
   // writes the word in one piece since then; this guard is for a runtime that does not, and for any other tear.
   // A true overrun is far from this range: 2 GB is over three hours of sound against a ring of 370 ms.
   if (available > 0x80000000u) {
      m_tornReads++;
      return 0;
   }

   // Anything beyond a short backlog is stale and must be thrown away, not
   // played. When VPX's script thread stalls, the child keeps mixing at
   // wall-clock rate and the ring fills; handing all of that to the audio
   // stream on resume does not catch up, it becomes permanent latency --
   // every sound for the rest of the game arrives a ring-depth late. That is
   // the "audio was unsynced for the rest of the game" after a menu hang.
   // Dropping to the newest audio is what a device does after an underrun.
   const uint32_t rate = m_pShm->audioRate ? m_pShm->audioRate : 44100u;
   const uint32_t channels = m_pShm->audioChannels ? m_pShm->audioChannels : 2u;
   // 200 ms: comfortably above the child's 120 ms prebuffer, so ordinary
   // running never trips this, and well under the 370 ms the ring holds.
   const uint32_t maxBacklog = (rate * channels * 2u) / 5u;
   if (available > maxBacklog) {
      // Jump straight to the newest audio, in one step. An earlier version
      // clamped `available` to the ring size first and then advanced `read` by
      // only what that clamp allowed, so a gap larger than the ring was ground
      // down a ring-length at a time instead of resolved -- on the cabinet
      // that produced over a million resyncs and 1.8 GB "dropped" across one
      // session, at a steady ~8.9 MB/s, which is precisely the grind rate.
      // Setting read from write resolves any overrun, however large, at once.
      const uint32_t drop = available - maxBacklog;
      read = write - maxBacklog;
      m_pShm->audioRead = read;
      available = maxBacklog;
      m_audioResyncs++;
      m_audioDroppedBytes += drop;
   }

   // maxBacklog is well under the ring, so after a resync this always holds;
   // before one, the producer cannot have got ahead without tripping it.
   if (available > PROC_AUDIO_RING)
      available = PROC_AUDIO_RING;

   if (available > maxBytes)
      available = maxBytes;

   std::atomic_thread_fence(std::memory_order_acquire);

   const uint32_t start = read & PROC_AUDIO_MASK;
   const uint32_t first = std::min(available, (uint32_t)PROC_AUDIO_RING - start);
   memcpy(dst, (const void*)&m_pShm->audioRing[start], first);
   if (first < available)
      memcpy(dst + first, (const void*)&m_pShm->audioRing[0], available - first);

   // Publish the read index only after the copy, or the child may overwrite
   // bytes we have not taken yet.
   std::atomic_thread_fence(std::memory_order_release);
   m_pShm->audioRead = read + available;
   return available;
}

std::string ProcBridge::TakeSwitchTrace()
{
   std::string out;
   for (int i = 0; i < 256; i++) {
      if (!m_switchChanged[i])
         continue;
      m_switchChanged[i] = 0;
      if (!out.empty())
         out += ',';
      out += std::to_string(i);
      out += m_switches[i] ? '+' : '-';
   }
   return out;
}

uint32_t ProcBridge::Heartbeat() const
{
   return m_pShm ? m_pShm->heartbeat : 0u;
}

}
