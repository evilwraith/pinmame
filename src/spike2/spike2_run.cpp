// license:BSD-3-Clause

/* spike2-run - the helper process of PinMAME's spike2 set: it runs one Stern SPIKE 2 title.

       spike2-run <title> <dir> <stage dir> [nopcm]

   Started by src/spike2/spike2_bridge.cpp from beside libpinmame, as the user the host runs as, and stopped
   with SIGTERM. A process of its own, so that the game is stopped, its machine's data saved and the stage
   removed also when the host dies (it is sent SIGTERM then). <dir> is the title's place
   (spike2_public.h); everything Stern's stays there:

       <title>/                 the card's title tree, as it is
       stage-os.tar             the card's OS partition + PAD's shims + per-title tables (dump/tables/<title>/)
       <title>.conf             KEY=VALUE lines exported to the game as PAD_<KEY> (NB_SILENT=2,4 ...); the GL_ ones
                                go to the GL host as well, HOST_<X> ones to the GL host only as PAD_<X>
       host/                    PAD's GL host for the cabinet (padglhost, lib/libX11.so.6) and PAD's video host as
                                it is (padvidhost.py, padpath.py)
       data/<title>.tar         the machine's /data (adjustments, high scores), restored and saved around a run
       log/                     this helper's log and the last run's game log

   The stage (a tmpfs directory) holds what must be executable: the OS tree and a copy of the game's ELF.
   The game runs in its own user, mount and network namespaces; nothing is mounted outside it. The host maps
   <stage>/dump/padsw and <stage>/dump/padled and reads <stage>/dump/audio.fifo ("nopcm": this helper
   leaves the pipe to it).

   The LCD: the host names the panel, the compositor it runs under and the only GPU userspace a process may
   load on the cabinets (S2_LCD_OUTPUT, S2_WAYLAND_DISPLAY, S2_XDG_RUNTIME_DIR, S2_CART_DIR).

   This is the fork's s2game.py (backport/tools/spike2-probe, 2026-11-25..29) in C++, step for step, so a
   title no longer carries a helper script of its own. tar is the system's (stage and saved data). */

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sched.h>
#include <unistd.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>

namespace fs = std::filesystem;
using std::string;

static string g_title, g_base, g_stage;
static FILE* g_log = nullptr;
static std::chrono::steady_clock::time_point g_t0;
static volatile sig_atomic_t g_stop = 0;

static double Now() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count(); }

static void Log(const char* format, ...) __attribute__((format(printf, 1, 2)));
static void Log(const char* format, ...)
{
   if (!g_log)
      return;
   va_list arg;
   va_start(arg, format);
   fprintf(g_log, "%7.2f ", Now());
   vfprintf(g_log, format, arg);
   fputc('\n', g_log);
   fflush(g_log);
   va_end(arg);
}

static void OnTerm(int) { g_stop = 1; }

static bool IsDir(const string& p) { std::error_code ec; return fs::is_directory(p, ec); }
static bool Exists(const string& p) { std::error_code ec; return fs::exists(p, ec); }
static void RemoveAll(const string& p) { std::error_code ec; fs::remove_all(p, ec); }
static void MakeDirs(const string& p) { std::error_code ec; fs::create_directories(p, ec); }
// By read and write, not std::filesystem::copy_file: that one also copies the file's mode, and on the
// cabinets' USB drive (exFAT through FUSE) a user who is not root may not set one. It fails there with
// "Operation not permitted" and leaves the file it made empty (4kp, 2026-12-01: every log this helper copied
// out of the stage was 0 bytes).
static bool CopyFile(const string& from, const string& to)
{
   const int in = open(from.c_str(), O_RDONLY);
   if (in < 0)
      return false;
   struct stat st = {};
   fstat(in, &st);
   const int out = open(to.c_str(), O_WRONLY | O_CREAT | O_TRUNC, st.st_mode & 0777);
   if (out < 0) {
      close(in);
      return false;
   }
   std::vector<char> buf(1u << 20);
   bool ok = true;
   for (ssize_t n; ok && (n = read(in, buf.data(), buf.size())) != 0;) {
      if (n < 0) {
         ok = errno == EINTR;
         continue;
      }
      for (ssize_t done = 0; ok && done < n;) {
         const ssize_t w = write(out, buf.data() + done, (size_t)(n - done));
         if (w < 0)
            ok = errno == EINTR;
         else
            done += w;
      }
   }
   close(in);
   return close(out) == 0 && ok;
}
// A directory tree, symbolic links as links.
static void CopyTree(const string& from, const string& to)
{
   std::error_code ec;
   fs::create_directories(to, ec);
   for (fs::directory_iterator it(from, ec), end; !ec && it != end; it.increment(ec)) {
      const string name = it->path().filename().string(), src = from + '/' + name, dst = to + '/' + name;
      std::error_code e2;
      if (it->is_symlink(e2)) {
         const fs::path target = fs::read_symlink(it->path(), e2);
         if (!e2)
            fs::create_symlink(target, dst, e2);
      }
      else if (it->is_directory(e2))
         CopyTree(src, dst);
      else
         CopyFile(src, dst);
   }
}

// Runs a program and waits for it; its exit status, -1 when it could not be run.
static int Run(const std::vector<string>& args)
{
   std::vector<char*> argv;
   for (const string& a : args)
      argv.push_back(const_cast<char*>(a.c_str()));
   argv.push_back(nullptr);
   const pid_t pid = fork();
   if (pid == 0) {
      const int nul = open("/dev/null", O_RDWR);
      if (nul >= 0) {
         dup2(nul, 0);
         dup2(nul, 1);
         dup2(nul, 2);
      }
      execvp(argv[0], argv.data());
      _exit(127);
   }
   if (pid < 0)
      return -1;
   int status = 0;
   while (waitpid(pid, &status, 0) < 0 && errno == EINTR) { }
   return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

// Starts a host process in a session of its own, its output in a log file, and so that it goes when this
// helper does. 0 when it could not be started.
static pid_t Start(const std::vector<string>& args, const std::map<string, string>& env, const string& logPath)
{
   std::vector<string> envStrings;
   for (const auto& [k, v] : env)
      envStrings.push_back(k + '=' + v);
   std::vector<char*> argv, envp;
   for (const string& a : args)
      argv.push_back(const_cast<char*>(a.c_str()));
   argv.push_back(nullptr);
   for (const string& e : envStrings)
      envp.push_back(const_cast<char*>(e.c_str()));
   envp.push_back(nullptr);
   const pid_t pid = fork();
   if (pid == 0) {
      setsid();
      prctl(PR_SET_PDEATHSIG, SIGTERM);
      const int out = open(logPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      const int nul = open("/dev/null", O_RDONLY);
      if (nul >= 0)
         dup2(nul, 0);
      if (out >= 0) {
         dup2(out, 1);
         dup2(out, 2);
      }
      if (chdir("/") != 0) { }
      execve(argv[0], argv.data(), envp.data());
      _exit(127);
   }
   return pid > 0 ? pid : 0;
}

static bool Exited(pid_t pid, int* status = nullptr)
{
   int st = 0;
   if (waitpid(pid, &st, WNOHANG) != pid)
      return false;
   if (status)
      *status = st;
   return true;
}

static void Sleep(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }

// ---- the stage ----------------------------------------------------------------------------------

static void Prepare()
{
   const string tar = g_base + "/stage-os.tar";
   struct stat st = {};
   stat(tar.c_str(), &st);
   const string mark = g_stage + "/.stage-" + std::to_string((long long)st.st_size) + '-' + std::to_string((long long)st.st_mtime);
   if (!Exists(mark)) {
      RemoveAll(g_stage);
      MakeDirs(g_stage);
      const double t = Now();
      const int rc = Run({ "tar", "-xf", tar, "-C", g_stage });
      if (!Exists(g_stage + "/lib/hwshim.so"))
         Log("the stage did not extract from %s (tar status %d)", tar.c_str(), rc);
      else {
         fclose(fopen(mark.c_str(), "w"));
         Log("stage extracted in %.1f s", Now() - t);
      }
   }
   const string dump = g_stage + "/dump", tables = g_stage + "/tables"; // tables are kept beside dump/, which is wiped per run
   if (IsDir(dump + "/tables") && !IsDir(tables)) {
      std::error_code ec;
      fs::rename(dump + "/tables", tables, ec);
   }
   RemoveAll(dump);
   MakeDirs(dump);
   if (IsDir(tables))
      CopyTree(tables, dump + "/tables");
   if (FILE* const f = fopen((dump + "/padsw").c_str(), "wb")) {
      std::vector<unsigned char> block(4096, 0);
      const unsigned magic = 0x53444150u; // 'PADS'
      memcpy(block.data(), &magic, 4);
      fwrite(block.data(), 1, block.size(), f);
      fclose(f);
   }
   if (FILE* const f = fopen((dump + "/padled").c_str(), "wb")) {
      const std::vector<unsigned char> block(16384, 0);
      fwrite(block.data(), 1, block.size(), f);
      fclose(f);
   }
   mkfifo((dump + "/audio.fifo").c_str(), 0644);
   MakeDirs(g_stage + "/gamebin");
   CopyFile(g_base + '/' + g_title + "/game", g_stage + "/gamebin/game"); // the drive may be noexec; the stage is not
   chmod((g_stage + "/gamebin/game").c_str(), 0755);
   const string data = g_stage + "/data", saved = g_base + "/data/" + g_title + ".tar";
   RemoveAll(data);
   MakeDirs(data);
   if (Exists(saved)) {
      Run({ "tar", "-xf", saved, "-C", data });
      Log("restored /data from %s", saved.c_str());
   }
   else
      Log("no saved /data: the game will open in Guided Setup");
}

static void SaveData()
{
   const string data = g_stage + "/data", saved = g_base + "/data/" + g_title + ".tar";
   // the game writes as root of its user namespace, some files without owner read (FRRAM/00000000 on the 4kp,
   // 2026-11-26: "Permission denied" here). Outside they are ours, so the mode is ours to set.
   std::error_code ec;
   for (fs::recursive_directory_iterator it(data, fs::directory_options::skip_permission_denied, ec), end; !ec && it != end; it.increment(ec)) {
      const bool dir = it->is_directory(ec);
      chmod(it->path().c_str(), dir ? 0755 : 0644);
   }
   std::vector<string> names;
   for (fs::directory_iterator it(data, ec), end; !ec && it != end; it.increment(ec))
      names.push_back(it->path().filename().string());
   std::sort(names.begin(), names.end());
   std::vector<string> args = { "tar", "-cf", saved + ".tmp", "-C", data };
   args.insert(args.end(), names.begin(), names.end());
   if (names.empty() || Run(args) != 0 || rename((saved + ".tmp").c_str(), saved.c_str()) != 0) {
      Log("could not save /data (%s)", names.empty() ? "it is empty" : strerror(errno));
      return;
   }
   struct stat st = {};
   stat(saved.c_str(), &st);
   Log("saved /data (%lld bytes)", (long long)st.st_size);
}

static std::map<string, string> ConfEnv()
{
   std::map<string, string> env;
   std::ifstream f(g_base + '/' + g_title + ".conf");
   string line;
   const auto trim = [](string s) {
      while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back();
      size_t i = 0;
      while (i < s.size() && isspace((unsigned char)s[i])) i++;
      return s.substr(i);
   };
   while (std::getline(f, line)) {
      line = trim(line);
      const size_t eq = line.find('=');
      if (line.empty() || line[0] == '#' || eq == string::npos)
         continue;
      env["PAD_" + trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
   }
   return env;
}

// The game's libGLESv2/libEGL in the stage: PAD's bridge (GL calls into the ring, for the host) or the
// software stand-in (with PAD_GL_NORASTER=1: no picture, no GPU client).
static void GlLibs(bool bridge)
{
   const string lib = g_stage + "/usr/lib", keep = g_stage + "/padgl/bridge";
   if (!IsDir(keep)) { // the tar carries the bridge in place: keep a copy
      MakeDirs(keep);
      CopyFile(lib + "/libGLESv2.so.2.0.0", keep + "/libGLESv2.so.2");
      CopyFile(lib + "/libEGL.so.1.0", keep + "/libEGL.so.1");
   }
   const string src = bridge ? keep : g_stage + "/padgl/raster";
   if (IsDir(src)) {
      CopyFile(src + "/libGLESv2.so.2", lib + "/libGLESv2.so.2.0.0");
      CopyFile(src + "/libEGL.so.1", lib + "/libEGL.so.1.0");
   }
}

// ---- the hosts ----------------------------------------------------------------------------------

static string g_lcd, g_cart, g_wl, g_rt;

static string LcdImpossible()
{
   if (g_lcd.empty())
      return "no panel named by the controller";
   if (!Exists(g_base + "/host/padglhost"))
      return "no host/padglhost beside the title";
   if (g_wl.empty() || !Exists(g_rt + '/' + g_wl))
      return "no compositor socket";
   if (!Exists(g_cart + "/libmali.so.1"))
      return "no libmali.so.1 in the cart dir '" + g_cart + "'";
   return "";
}

// PAD's video host (padvidhost.py, as it is): the game has no H.264 decoder but the i.MX one, so its clips
// are decoded out here by the cabinet's own ffmpeg (/usr/bin, which links no GPU userspace) into the ring in
// dump/padvid; the game hands the GL host a slot of that ring per video frame.
static pid_t StartVid()
{
   const string py = g_base + "/host/padvidhost.py";
   if (!Exists(py) || !Exists("/usr/bin/ffmpeg") || !Exists("/usr/bin/python3")) {
      Log("no video host: %s", !Exists(py) ? "no host/padvidhost.py" : !Exists("/usr/bin/ffmpeg") ? "no /usr/bin/ffmpeg" : "no /usr/bin/python3");
      return 0;
   }
   const string ring = g_stage + "/dump/padvid";
   const pid_t vid = Start({ "/usr/bin/python3", py, ring },
      { { "PATH", "/usr/bin:/bin" }, { "HOME", "/tmp" }, { "PAD_ROOT", g_stage }, { "PAD_GAME", g_title }, { "PAD_VID_ROOT", g_base + '/' + g_title } },
      g_stage + "/dump/vid.log");
   if (!vid)
      return 0;
   // As long as the process lives it is starting: its interpreter and ffmpeg come off the USB drive, and a
   // stalled drive (a UAS reset is 30 s) once left a whole Munsters session without videos because this gave
   // up after 4 s (4kp, 2026-11-26).
   const double t0 = Now();
   while (Now() - t0 < 120 && !g_stop) {
      Sleep(0.05);
      int status = 0;
      if (Exited(vid, &status)) {
         Log("video host exited with %d before it was up", WIFEXITED(status) ? WEXITSTATUS(status) : -1);
         return 0;
      }
      struct stat st = {};
      if (stat(ring.c_str(), &st) == 0 && st.st_size > 0) {
         Log("video host up (pid %d) after %.1f s", (int)vid, Now() - t0);
         return vid;
      }
   }
   Log("video host did not start in 120 s");
   kill(-vid, SIGKILL);
   return 0;
}

// PAD's GL host, outside the game's namespaces: it replays the game's GL calls from the ring in dump/padgl
// on the cabinet's Mali and shows them on the panel as a client of the compositor. It must only ever load the
// cart's libmali: LD_LIBRARY_PATH starts with the cart, and the host itself refuses to initialise EGL unless
// the libmali it has mapped lies under PAD_GL_MALI_DIR.
static pid_t StartHost(std::map<string, string> extra)
{
   const string dst = g_stage + "/host";
   RemoveAll(dst);
   CopyTree(g_base + "/host", dst); // the drive may be noexec; the stage is not
   chmod((dst + "/padglhost").c_str(), 0755);
   std::map<string, string> env = { { "PATH", "/usr/bin:/bin" }, { "HOME", "/tmp" }, { "LD_LIBRARY_PATH", g_cart + ':' + dst + "/lib" },
      { "WAYLAND_DISPLAY", g_wl }, { "XDG_RUNTIME_DIR", g_rt }, { "PAD_GL_WINDOW", "1" }, { "PAD_GL_WAYLAND", "1" }, { "PAD_WL_OUTPUT", g_lcd },
      { "PAD_GL_MALI_DIR", g_cart }, { "PAD_GAME", g_title } };
   for (const auto& [k, v] : extra) {
      if (k.rfind("PAD_GL_", 0) == 0)
         env[k] = v;
      else if (k.rfind("PAD_HOST_", 0) == 0) // the conf's HOST_X=: for the host only
         env["PAD_" + k.substr(9)] = v;
   }
   MakeDirs(g_stage + "/dump/frames"); // for a conf's GL_DUMP / HOST_VID_SNAP_DIR
   if (env.erase("PAD_GL_VIDRING")) // the same ring, by the path this side sees it under
      env["PAD_VID_SHM"] = g_stage + "/dump/padvid";
   const string hlog = g_stage + "/dump/host.log";
   const pid_t host = Start({ dst + "/padglhost", g_stage + "/dump/padgl" }, env, hlog);
   if (!host)
      return 0;
   const auto logText = [&hlog]() {
      std::ifstream f(hlog, std::ios::binary);
      return string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
   };
   for (int i = 0; i < 100; i++) {
      Sleep(0.1);
      if (Exited(host))
         break;
      if (logText().find("ready") != string::npos && Exists(g_stage + "/dump/padgl")) {
         Log("GL host up on %s (pid %d)", g_lcd.c_str(), (int)host);
         return host;
      }
   }
   string tail = logText();
   if (tail.size() > 300)
      tail = tail.substr(tail.size() - 300);
   std::replace(tail.begin(), tail.end(), '\n', '|');
   Log("GL host did not start: %s", tail.c_str());
   kill(host, SIGKILL);
   return 0;
}

// ---- the game -----------------------------------------------------------------------------------

// Read the title's image.bin through once, in order. The game maps nearly all of its 1.3 GB and faults it in
// at random; from a cold page cache on the USB drive's FUSE exFAT that took its boot from 13 s to 86 s
// (node boards identified, 4kp, first launch after a reboot, 2026-11-26).
static void Prefetch()
{
   const string path = g_base + '/' + g_title + "/image.bin";
   const int fd = open(path.c_str(), O_RDONLY);
   if (fd < 0) {
      Log("image.bin prefetch: %s", strerror(errno));
      return;
   }
   posix_fadvise(fd, 0, 0, POSIX_FADV_SEQUENTIAL);
   std::vector<char> buf(8u << 20);
   const double t = Now();
   long long total = 0;
   for (ssize_t n; !g_stop && (n = read(fd, buf.data(), buf.size())) > 0;)
      total += n;
   close(fd);
   Log("image.bin read through: %lld MB in %.1f s", total >> 20, Now() - t);
}

static bool WriteFile(const char* path, const char* text)
{
   const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
   if (fd < 0)
      return false;
   const ssize_t n = write(fd, text, strlen(text));
   close(fd);
   return n == (ssize_t)strlen(text);
}

// The child between fork and exec: system calls only, on strings made before the fork (the prefetch thread
// may hold the allocator's lock at the moment of the fork).
struct ChildPlan {
   string uidMap, gidMap, treeSrc, treeDst, elfSrc, elfDst, procDst, stage, ttyDst, slave, gameDir;
   std::vector<std::pair<string, string>> devBinds; // /dev/<n> -> <stage>/dev/<n>
   std::vector<string> nullBinds, mkdirs;
   std::vector<char*> envp;
};

[[noreturn]] static void Child(const ChildPlan& p)
{
   const auto fail = [](const char* what) {
      const int e = errno;
      dprintf(2, "spike2-run child: %s: %s\n", what, strerror(e));
      _exit(111);
   };
   prctl(PR_SET_PDEATHSIG, SIGKILL);
   setsid();
   if (unshare(CLONE_NEWUSER | CLONE_NEWNS | CLONE_NEWNET) != 0)
      fail("unshare");
   WriteFile("/proc/self/setgroups", "deny");
   if (!WriteFile("/proc/self/uid_map", p.uidMap.c_str()) || !WriteFile("/proc/self/gid_map", p.gidMap.c_str()))
      fail("uid_map");
   if (mount("none", "/", nullptr, MS_REC | MS_PRIVATE, nullptr) != 0)
      fail("make / private");
   mkdir(p.treeDst.c_str(), 0755);
   if (mount(p.treeSrc.c_str(), p.treeDst.c_str(), nullptr, MS_BIND, nullptr) != 0)
      fail("bind the title tree");
   if (mount(p.elfSrc.c_str(), p.elfDst.c_str(), nullptr, MS_BIND, nullptr) != 0)
      fail("bind the game");
   if (mount("/proc", p.procDst.c_str(), nullptr, MS_BIND | MS_REC, nullptr) != 0)
      fail("bind /proc");
   for (const auto& [src, dst] : p.devBinds) {
      close(open(dst.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644));
      if (mount(src.c_str(), dst.c_str(), nullptr, MS_BIND, nullptr) != 0)
         fail(dst.c_str());
   }
   for (const string& dst : p.nullBinds) {
      close(open(dst.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644));
      if (mount("/dev/null", dst.c_str(), nullptr, MS_BIND, nullptr) != 0)
         fail(dst.c_str());
   }
   close(open(p.ttyDst.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644));
   if (mount(p.slave.c_str(), p.ttyDst.c_str(), nullptr, MS_BIND, nullptr) != 0)
      fail("bind the node bus tty");
   if (chroot(p.stage.c_str()) != 0 || chdir("/") != 0)
      fail("chroot");
   for (const string& d : p.mkdirs)
      mkdir(d.c_str(), 0755);
   WriteFile("/var/run/resolv.conf", "nameserver 127.0.0.2\n");
   if (chdir(p.gameDir.c_str()) != 0)
      fail("chdir to the title");
   const int out = open("/dump/game.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
   if (out >= 0) {
      dup2(out, 1);
      dup2(out, 2);
   }
   char* const argv[] = { const_cast<char*>("./game"), nullptr };
   execve("./game", argv, p.envp.data());
   fail("exec ./game");
   _exit(111);
}

int main(int argc, char** argv)
{
   if (argc < 4) {
      fprintf(stderr, "usage: spike2-run <title> <dir> <stage dir> [nopcm]\n");
      return 2;
   }
   g_title = argv[1];
   g_base = argv[2];
   g_stage = argv[3];
   bool nopcm = false; // the host reads the game's PCM pipe itself
   for (int i = 4; i < argc; i++)
      nopcm |= !strcmp(argv[i], "nopcm");
   const auto env = [](const char* name) { const char* const v = getenv(name); return string(v ? v : ""); };
   g_lcd = env("S2_LCD_OUTPUT");
   g_cart = env("S2_CART_DIR");
   g_wl = env("S2_WAYLAND_DISPLAY");
   g_rt = env("S2_XDG_RUNTIME_DIR");
   g_t0 = std::chrono::steady_clock::now();
   MakeDirs(g_base + "/log");
   MakeDirs(g_base + "/data");
   g_log = fopen((g_base + "/log/" + g_title + "-helper.log").c_str(), "w");

   struct sigaction sa = {};
   sa.sa_handler = OnTerm;
   sigaction(SIGTERM, &sa, nullptr);
   sigaction(SIGINT, &sa, nullptr);
   Log("title %s, base %s, stage %s, uid %d (spike2-run)", g_title.c_str(), g_base.c_str(), g_stage.c_str(), (int)getuid());
   std::thread(Prefetch).detach();
   Prepare();
   std::map<string, string> extra = ConfEnv();
   {
      string all;
      for (const auto& [k, v] : extra)
         all += (all.empty() ? "" : ", ") + k + '=' + v;
      Log("game environment from the conf: %s", all.c_str());
   }
   pid_t host = 0, vid = 0;
   const string why = LcdImpossible();
   if (why.empty()) {
      GlLibs(true);
      vid = StartVid();
      if (vid)
         extra["PAD_GL_VIDRING"] = g_stage + "/dump/padvid";
      host = StartHost(extra);
   }
   else
      Log("no LCD: %s", why.c_str());
   extra.erase("PAD_GL_VIDRING");
   if (host) {
      extra["PAD_GL_BRIDGE"] = "/dump/padgl";
      if (vid) {
         extra["PAD_VID"] = "1";
         extra["PAD_VID_SHM"] = "/dump/padvid";
      }
   }
   else {
      if (vid) {
         kill(-vid, SIGKILL);
         vid = 0;
      }
      GlLibs(false);
      extra["PAD_GL_NORASTER"] = "1";
   }
   // Without a reader the game's ALSA stub cannot open the pipe and drops its sound. "nopcm": the host is the
   // reader, and the pipe is still held open here (read-write, never read): the host's reader may come later
   // than the game's snd_pcm_open, and what the stub writes before it is dropped once the pipe is full.
   const string fifo = g_stage + "/dump/audio.fifo";
   const int afd = nopcm ? -1 : open(fifo.c_str(), O_RDONLY | O_NONBLOCK);
   const int hold = nopcm ? open(fifo.c_str(), O_RDWR | O_NONBLOCK) : -1;
   (void)hold;
   Log("PCM pipe: %s", nopcm ? "held open for the controller" : "drained here");

   // the node bus: a pty the shim opens as /dev/ttymxc1 and answers itself
   const int master = posix_openpt(O_RDWR | O_NOCTTY);
   char slave[128] = {};
   if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0 || ptsname_r(master, slave, sizeof(slave)) != 0) {
      Log("no pty for the node bus: %s", strerror(errno));
      return 1;
   }
   chmod(slave, 0666);
   fcntl(master, F_SETFL, O_NONBLOCK);

   // everything the child needs, made before the fork
   ChildPlan plan;
   plan.uidMap = "0 " + std::to_string((int)getuid()) + " 1";
   plan.gidMap = "0 " + std::to_string((int)getgid()) + " 1";
   plan.treeSrc = g_base + '/' + g_title;
   plan.treeDst = g_stage + "/games/" + g_title;
   MakeDirs(plan.treeDst);
   plan.elfSrc = g_stage + "/gamebin/game";
   plan.elfDst = plan.treeDst + "/game";
   plan.procDst = g_stage + "/proc";
   plan.stage = g_stage;
   plan.ttyDst = g_stage + "/dev/ttymxc1";
   plan.slave = slave;
   plan.gameDir = "/games/" + g_title;
   for (const char* const n : { "null", "zero", "urandom", "random" })
      plan.devBinds.emplace_back(string("/dev/") + n, g_stage + "/dev/" + n);
   for (const char* const n : { "spidev1.0", "i2c-1", "ttymxc0", "rtc", "mxc_vpu", "console", "tty" })
      plan.nullBinds.push_back(g_stage + "/dev/" + n);
   plan.mkdirs = { "/var", "/var/tmp", "/var/run", "/run", "/dev/shm" };
   std::map<string, string> genv = { { "PATH", "/bin:/sbin:/usr/bin:/usr/sbin" }, { "LD_PRELOAD", "/lib/hwshim.so" }, { "PAD_GAME", g_title },
      { "PAD_LOG_TIME", "1" }, { "PAD_SEGV_REPORT", "1" }, { "PAD_THREAD_ENTRY", "1" }, { "PAD_AUDIO_UNGATE", "1" }, { "PAD_SW_SHM", "/dump/padsw" },
      { "PAD_LED_SHM", "/dump/padled" }, { "PAD_AUDIO_PLAY", "/dump/audio.fifo" }, { "PAD_AUDIO_FMT", "/dump/audio.fmt" } };
   for (const auto& [k, v] : extra)
      genv[k] = v;
   std::vector<string> envStrings;
   for (const auto& [k, v] : genv)
      envStrings.push_back(k + '=' + v);
   for (const string& e : envStrings)
      plan.envp.push_back(const_cast<char*>(e.c_str()));
   plan.envp.push_back(nullptr);

   pid_t pid = fork();
   if (pid == 0)
      Child(plan);
   if (pid < 0) {
      Log("fork: %s", strerror(errno));
      pid = 0;
   }
   else
      Log("game started, pid %d", (int)pid);
   long long pcm = 0;
   double last = Now();
   std::vector<char> buf(65536);
   while (!g_stop && pid) {
      Sleep(0.02);
      for (ssize_t n; afd >= 0 && (n = read(afd, buf.data(), buf.size())) > 0;)
         pcm += n;
      while (read(master, buf.data(), 4096) > 0) { }
      int status = 0;
      if (Exited(pid, &status)) {
         Log("the game exited by itself, status %d", WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status));
         pid = 0;
         break;
      }
      if (Now() - last >= 30) {
         last = Now();
         Log("alive, %lld PCM bytes so far", pcm);
      }
   }
   if (pid) {
      kill(-pid, SIGKILL);
      while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR) { }
      Log("game stopped");
   }
   if (host) {
      kill(host, SIGTERM);
      const double t = Now();
      while (!Exited(host) && Now() - t < 3)
         Sleep(0.05);
      if (Now() - t >= 3)
         kill(host, SIGKILL);
      Log("GL host stopped");
   }
   if (vid)
      kill(-vid, SIGKILL); // the host and the ffmpegs it started
   SaveData();
   for (const char* const name : { "game", "host", "vid" })
      CopyFile(g_stage + "/dump/" + name + ".log", g_base + "/log/" + g_title + '-' + name + ".log");
   RemoveAll(g_stage); // give the RAM back
   Log("done");
   return 0;
}
