// license:BSD-3-Clause

/* spike2-run - the helper process of PinMAME's spike2 set: it runs one Stern SPIKE 2 title.

       spike2-run <title> <dir> <stage dir> [nopcm] [set=<name>] [model=bus[,changed]] [shim=<file>|none] [sound=card] [video=card] [pcmout=<file>] [seconds=<n>]

   With no model=, shim=, sound= or video= argument and no HELPER_ line in the title's conf, the run is
   model=vpmu shim=none sound=card video=card (plan 21: VPMU's device model answers the boards, the user's
   choice of 2026-12-12; Phase 4 made the fork's own path the default), if the two plug-ins that path needs
   are found (Res() below); HELPER_MODEL=dev in the conf keeps this fork's own model (PAD-derived), and
   HELPER_MODEL=shim keeps PAD's shim for everything.

   model=vpmu: model=dev, with the node bus and the CPU board's devices answered by VPMU's device model
   (src/spike2/vpmu, as VPMUnleashed wrote it) through spike2_vpmu; this model still reads the frames for
   the lights and coils it publishes in PAD's block. If VPMU's model does not start, this model answers. The pieces that are ours and not the title's (the two plug-ins and host/) are looked for
   beside the title first, then in "spike2/" beside this program, which is where a cart carries them.

   model=dev (in development): model=bus, and the CPU board's own devices as well: /dev/spidev1.0 (the
   cabinet switches) and /dev/i2c-1 (the machine's store) are opened here and their ioctl calls answered
   by spike2_devices, each answer held for the time the transfer takes on the machine (which is all that
   paces the game's switch thread). Needs a shim that leaves both devices alone.
   model=bus (Phase 2 of the plan, in development): the node bus is answered here, by spike2_devices. The
   game's read and write calls on /dev/ttymxc1 are handed to this process by the kernel (a seccomp user
   notification; the descriptor is placed at BUS_FD when the game opens the path, so nothing else is
   trapped but its open calls); the pty stays behind the descriptor for the tty calls. It needs a shim
   that leaves that path alone (shim=<file> puts one into the stage for the run;
   backport/tools/spike2-probe/phase0/p0patch.py nobus). ",changed": a poll names a board only when its
   inputs changed. model=pty: the same model on the master side of the pty, with no trap: it works, but
   the game reads the bus with a 0.3 s tty time-out, so every frame to a board that is not there costs
   0.3 s, and it sends 3,150 of them at start (4kp, 2026-12-05). seconds=<n> ends the run by itself.

   Started by src/spike2/spike2_bridge.cpp from beside libpinmame, as the user the host runs as, and stopped
   with SIGTERM. A process of its own, so that the game is stopped, its machine's data saved and the stage
   removed also when the host dies (it is sent SIGTERM then). <dir> is the title's place
   (spike2_public.h); everything Stern's stays there:

       <title>/                 the card's title tree, as it is
       stage-os.tar             the card's OS partition + PAD's shims + per-title tables (dump/tables/<title>/)
       <title>.conf             KEY=VALUE lines exported to the game as PAD_<KEY> (NB_SILENT=2,4 ...); the GL_ ones
                                go to the GL host as well, HOST_<X> ones to the GL host only as PAD_<X>
       host/                    PAD's GL host for the cabinet (padglhost, lib/libX11.so.6) and PAD's video host as
                                it is (padvidhost.py, padpath.py); only for a title that carries its own: the
                                cart's is in spike2/host beside this program
       data/<title>.tar         the machine's /data (adjustments, high scores), restored before a run, saved
                                while it runs (after a change, at most once a minute: save=<seconds> or
                                HELPER_SAVE=<seconds> in the conf, 0 for the end only) and at its end; the
                                archive before the last stays beside it as .prev
       log/                     this helper's log and the last run's game log

   The stage (a tmpfs directory) holds what must be executable: the OS tree and a copy of the game's ELF.
   The game runs in its own user, mount and network namespaces; nothing is mounted outside it. The host maps
   <stage>/dump/padsw and <stage>/dump/padled and reads <stage>/dump/audio.fifo ("nopcm": this helper
   leaves the pipe to it).

   sound=card (Phase 3, with a shim built without PAD's ALSA stub): the game's sound comes through the
   alsa-lib of its own card image, see CardSoundThread. <dir>/libasound_module_ctl_spike2.so is the control
   plug-in (spike2_sndctl.c).

   video=card (Phase 3, with a shim built without PAD's GStreamer stubs): the game's clips play in the
   GStreamer 0.10 of its own card image, see StartCardVideo. <dir>/libgstspike2vpudec.so is the element that
   stands where the i.MX6 decoder stands (spike2_vpudec.c).

   The LCD: the host names the panel, the compositor it runs under and the only GPU userspace a process may
   load on the cabinets (S2_LCD_OUTPUT, S2_WAYLAND_DISPLAY, S2_XDG_RUNTIME_DIR, S2_CART_DIR).

   This is the fork's s2game.py (backport/tools/spike2-probe, 2026-11-25..29) in C++, step for step, so a
   title no longer carries a helper script of its own. tar is the system's (stage and saved data). */

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sched.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <poll.h>
#include <termios.h>
#include <stddef.h>
#include <linux/audit.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/uio.h>

#include "spike2_boards.h"
#include "spike2_devices.h"
#include "spike2_vpmu.h"

namespace fs = std::filesystem;
using std::string;

static string g_title, g_base, g_stage;
// The set layout (plan 15, "set=<name>" from the library): <dir> is a table's pinmame/roms folder, the
// card's game folder is <dir>/<set>/ (a MAME-style set as a folder), and what is ours lies beside it, not
// in it, so the game's own directory holds nothing the card did not: <dir>/<set>.os.tar (the OS stage),
// <dir>/<set>.conf (optional), the saved data as <dir>/../nvram/<set>.tar beside the other machines'
// NVRAM, and the logs in <dir>/../spike2-log/. <title> stays the folder's name on the card.
static string g_set;
static string Up(const string& p) { const size_t i = p.find_last_of('/'); return i == string::npos || i == 0 ? string(".") : p.substr(0, i); }
static string TreePath() { return g_base + '/' + (g_set.empty() ? g_title : g_set); }
static string OsTarPath() { return g_set.empty() ? g_base + "/stage-os.tar" : g_base + '/' + g_set + ".os.tar"; }
static string ConfPath() { return g_base + '/' + (g_set.empty() ? g_title : g_set) + ".conf"; }
static string SavedPath() { return g_set.empty() ? g_base + "/data/" + g_title + ".tar" : Up(g_base) + "/nvram/" + g_set + ".tar"; }
static string LogDir() { return g_set.empty() ? g_base + "/log" : Up(g_base) + "/spike2-log"; }
static const string& LogName() { return g_set.empty() ? g_title : g_set; }
static FILE* g_log = nullptr;
static std::chrono::steady_clock::time_point g_t0;
static volatile sig_atomic_t g_stop = 0;

static double Now() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - g_t0).count(); }

// Nothing that answers the game may wait for the drive. The log is on the table's drive, the cabinets' USB drive
// behind a one-threaded FUSE file system: while VPX loads a large table there (HDP, 2026-12-21: 1.2 GB of texture
// cache), a line's write took up to 8 s, the thread that answers the node bus stood in it (598 polls for half a
// minute, a six line report spread over 17 s), and the game, with boards that did not answer, switched the bus off
// and exited (status 5). So a line is stamped where it is logged and written by a thread of its own, as is every
// other file written to that drive while the game runs (OnDrive). A child between fork and exec has no such
// thread: it writes at once.
static std::mutex g_driveMutex;
static std::condition_variable g_driveCv;
static std::deque<std::function<void()>> g_driveJobs;
static bool g_driveEnd = false;
static std::thread g_driveThread;
static pid_t g_drivePid = 0;
static unsigned g_driveDropped = 0;

static void DriveWriter()
{
   std::unique_lock<std::mutex> lock(g_driveMutex);
   for (;;) {
      g_driveCv.wait(lock, [] { return g_driveEnd || !g_driveJobs.empty(); });
      if (g_driveJobs.empty())
         break; // the end, and nothing left
      std::deque<std::function<void()>> jobs;
      jobs.swap(g_driveJobs);
      const unsigned dropped = g_driveDropped;
      g_driveDropped = 0;
      lock.unlock();
      for (const auto& job : jobs)
         job();
      if (g_log) {
         if (dropped)
            fprintf(g_log, "%7.2f %u log lines were dropped: the drive took none for too long\n", Now(), dropped);
         fflush(g_log);
      }
      lock.lock();
   }
}

// Run a write to the drive on the writer thread, in order with the log's lines
static void OnDrive(std::function<void()> job)
{
   {
      const std::lock_guard<std::mutex> lock(g_driveMutex);
      if (g_driveEnd || !g_driveThread.joinable()) { // before the thread or after it: here and now
         job();
         return;
      }
      if (g_driveJobs.size() >= 20000) { // a drive that takes nothing for minutes: the run goes on, lines are lost
         g_driveDropped++;
         return;
      }
      g_driveJobs.push_back(std::move(job));
   }
   g_driveCv.notify_one();
}

static void LogClose()
{
   if (getpid() != g_drivePid)
      return;
   {
      const std::lock_guard<std::mutex> lock(g_driveMutex);
      g_driveEnd = true;
   }
   g_driveCv.notify_one();
   if (g_driveThread.joinable())
      g_driveThread.join();
   if (g_log)
      fflush(g_log);
}

static void LogOpen(const string& path)
{
   g_log = fopen(path.c_str(), "w");
   g_drivePid = getpid();
   g_driveThread = std::thread(DriveWriter);
   atexit(LogClose); // every way out of main() writes what is queued
}

static void Log(const char* format, ...) __attribute__((format(printf, 1, 2)));
static void Log(const char* format, ...)
{
   if (!g_log)
      return;
   char text[4096];
   const int head = snprintf(text, sizeof(text), "%7.2f ", Now());
   va_list arg;
   va_start(arg, format);
   const int body = vsnprintf(text + head, sizeof(text) - head - 1, format, arg);
   va_end(arg);
   size_t n = size_t(head) + (body < 0 ? 0 : std::min(size_t(body), sizeof(text) - head - 2));
   text[n++] = '\n';
   if (getpid() != g_drivePid) { // a child before its exec
      if (write(fileno(g_log), text, n) < 0) { }
      return;
   }
   OnDrive([line = string(text, n)] { fwrite(line.data(), 1, line.size(), g_log); });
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

static string Res(const string& name);
static double g_tableWait = 0; // "tablewait=<s>": the first search for the switch table that much later (a test: the game's heap has grown by then)

static string DataState();   // below, with the saving of /data
static string g_savedState; // DataState() of the archive on the drive; empty: not known to be whole

static void Prepare()
{
   const string tar = OsTarPath();
   struct stat st = {};
   stat(tar.c_str(), &st);
   const string mark = g_stage + "/.stage-" + std::to_string((long long)st.st_size) + '-' + std::to_string((long long)st.st_mtime);
   if (!Exists(mark)) {
      RemoveAll(g_stage);
      MakeDirs(g_stage);
      const double t = Now();
      const int rc = Run({ "tar", "-xf", tar, "-C", g_stage });
      // A stage made by "setup" is the card's own OS partition and nothing else (spike2_setup.cpp): what the game
      // needs off its machine and no card has - PAD's two GL stand-ins, the /sys files it reads - comes from
      // the cart, stage-extra.tar beside the plug-ins, over what was unpacked. A stage of the kind before
      // (PAD's tools made it) holds them already; the same files over it change nothing.
      const string extra = Res("stage-extra.tar");
      const int rcExtra = extra.empty() ? 0 : Run({ "tar", "-xf", extra, "-C", g_stage });
      if (!Exists(g_stage + "/lib/ld-linux.so.3"))
         Log("the stage did not extract from %s (tar status %d)", tar.c_str(), rc);
      else {
         fclose(fopen(mark.c_str(), "w"));
         Log("stage extracted in %.1f s%s", Now() - t, extra.empty() ? "" : rcExtra ? "; stage-extra.tar did NOT extract over it" : ", stage-extra.tar over it");
         if (extra.empty() && !Exists(g_stage + "/padgl/raster/libEGL.so.1"))
            Log("the stage has no GL stand-ins and there is no stage-extra.tar beside the helper's plug-ins: the game will not draw");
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
   CopyFile(TreePath() + "/game", g_stage + "/gamebin/game"); // the drive may be noexec; the stage is not
   chmod((g_stage + "/gamebin/game").c_str(), 0755);
   const string data = g_stage + "/data", saved = SavedPath();
   RemoveAll(data);
   MakeDirs(data);
   // A run that ended without its last save (power off, a kill) can leave the newest archive cut short or
   // only its temporary file: the newest archive that reads in full is taken, else the one before it
   remove((saved + ".tmp").c_str());
   string from;
   for (const string& one : { saved, saved + ".prev" }) {
      if (!Exists(one))
         continue;
      if (Run({ "tar", "-tf", one }) == 0) {
         from = one;
         break;
      }
      Log("saved /data: %s does not read as an archive, left as it is", one.c_str());
   }
   if (!from.empty()) {
      Run({ "tar", "-xf", from, "-C", data });
      if (from == saved)
         g_savedState = DataState();
      Log("restored /data from %s%s", from.c_str(), from == saved ? "" : " (the archive before the last: the last one is damaged or missing)");
   }
   else
      Log("no saved /data: the game will open in Guided Setup");
}

// What the stage's /data holds now: every file's name, size and time of its last write
static string DataState()
{
   std::vector<string> lines;
   std::error_code ec;
   for (fs::recursive_directory_iterator it(g_stage + "/data", fs::directory_options::skip_permission_denied, ec), end; !ec && it != end; it.increment(ec)) {
      struct stat st = {};
      if (lstat(it->path().c_str(), &st) != 0 || !S_ISREG(st.st_mode))
         continue;
      char tail[64];
      snprintf(tail, sizeof(tail), " %lld %lld.%09ld\n", (long long)st.st_size, (long long)st.st_mtim.tv_sec, (long)st.st_mtim.tv_nsec);
      lines.push_back(it->path().string() + tail);
   }
   std::sort(lines.begin(), lines.end());
   string all;
   for (const string& line : lines)
      all += line;
   return all;
}

// The machine's /data goes to the drive as one archive, and never as a half-written one: written beside the
// last one, flushed, read back, and only then put in its place; the archive it replaces stays as .prev.
// Called from the watcher below while the game runs and once more at the run's end. Nothing is written when
// /data is as the archive on the drive has it, so .prev stays the state before the last change.
static std::mutex g_saveMutex;

static string SavedState()
{
   const std::lock_guard<std::mutex> lock(g_saveMutex);
   return g_savedState;
}

static bool SaveData(const char* when = "")
{
   const std::lock_guard<std::mutex> lock(g_saveMutex);
   const string data = g_stage + "/data", saved = SavedPath();
   const string state = DataState();
   if (!state.empty() && state == g_savedState && Exists(saved)) {
      Log("saved /data: nothing written since the last save%s", when);
      return true;
   }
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
   const string tmp = saved + ".tmp";
   // tar's status 1 is "a file changed or went while it was read" (the game writing a record's next generation):
   // the archive is whole then, and it is read back below before it replaces anything
   const int packed = names.empty() ? -1 : Run(args);
   if (packed != 0 && packed != 1) {
      Log("could not save /data (%s)", names.empty() ? "it is empty" : "tar failed");
      remove(tmp.c_str());
      return false;
   }
   if (const int fd = open(tmp.c_str(), O_RDONLY); fd >= 0) { // on the drive before it takes the last one's place
      fsync(fd);
      close(fd);
   }
   if (Run({ "tar", "-tf", tmp }) != 0) {
      Log("could not save /data: the new archive does not read back, the last one stays");
      remove(tmp.c_str());
      return false;
   }
   // only an archive known to be whole (restored from, or written here) becomes .prev: a damaged one that the
   // start passed over must not take the place of the archive the data was restored from
   if (Exists(saved) && !g_savedState.empty() && rename(saved.c_str(), (saved + ".prev").c_str()) != 0)
      Log("saved /data: the last archive could not be kept as .prev (%s)", strerror(errno));
   if (rename(tmp.c_str(), saved.c_str()) != 0) {
      Log("could not save /data (%s): the last archive is %s.prev", strerror(errno), saved.c_str());
      return false;
   }
   g_savedState = state;
   struct stat st = {};
   stat(saved.c_str(), &st);
   Log("saved /data (%lld bytes)%s", (long long)st.st_size, when);
   return true;
}

// The game's data used to reach the drive only at the run's end, so a cabinet switched off with the table up,
// or a killed run, lost the session's adjustments, high scores and a first launch's Guided Setup. The watcher
// looks at /data every 5 s and saves what has changed since the last archive: once nothing was written between
// two looks (the game writes its records in bursts), or after two periods when the writing never pauses, and
// not more often than `every` seconds. The game keeps each record as numbered generations with a checksum, so
// an archive taken while it writes still holds the generation before.
static std::atomic<bool> g_saveStop{false};

static void SaveWatch(double every)
{
   string seen = DataState();
   double lastSave = Now(), changedAt = 0;
   int saves = 0;
   while (!g_saveStop) {
      for (int i = 0; i < 50 && !g_saveStop; i++)
         Sleep(0.1);
      if (g_saveStop)
         break;
      const string now = DataState();
      if (now == SavedState()) { // as the archive on the drive has it
         seen = now;
         changedAt = 0;
         continue;
      }
      if (!changedAt)
         changedAt = Now();
      const bool quiet = now == seen;
      seen = now;
      if (Now() - lastSave < every || (!quiet && Now() - changedAt < 2 * every))
         continue;
      char when[64];
      snprintf(when, sizeof(when), ", %.0f s into the run%s", Now(), quiet ? "" : " (still being written)");
      if (SaveData(when))
         saves++;
      lastSave = Now(); // a failed save is tried again a period later, not every 5 s
      changedAt = 0;
   }
   Log("saved /data %d time%s while the game ran", saves, saves == 1 ? "" : "s");
}

static std::map<string, string> ConfEnv()
{
   std::map<string, string> env;
   std::ifstream f(ConfPath());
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
static const char* const kSoundPlugin = "libasound_module_ctl_spike2.so"; // spike2_sndctl.c
static const char* const kVideoPlugin = "libgstspike2vpudec.so";          // spike2_vpudec.c

// Where a piece that is ours lives: beside the title when the title carries its own (a build being tried,
// a table folder from before the cart had them), else in "spike2/" beside this program (the cart). "" when
// it is in neither place.
static string g_res;
static string Res(const string& name)
{
   if (Exists(g_base + '/' + name))
      return g_base + '/' + name;
   if (!g_res.empty() && Exists(g_res + '/' + name))
      return g_res + '/' + name;
   return "";
}

static string LcdImpossible()
{
   if (g_lcd.empty())
      return "no panel named by the controller";
   if (Res("host/padglhost").empty())
      return "no host/padglhost beside the title or in spike2/ beside the helper";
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
   const string py = Res("host/padvidhost.py");
   if (py.empty() || !Exists("/usr/bin/ffmpeg") || !Exists("/usr/bin/python3")) {
      Log("no video host: %s", py.empty() ? "no host/padvidhost.py" : !Exists("/usr/bin/ffmpeg") ? "no /usr/bin/ffmpeg" : "no /usr/bin/python3");
      return 0;
   }
   const string ring = g_stage + "/dump/padvid";
   const pid_t vid = Start({ "/usr/bin/python3", py, ring },
      { { "PATH", "/usr/bin:/bin" }, { "HOME", "/tmp" }, { "PAD_ROOT", g_stage }, { "PAD_GAME", g_title }, { "PAD_VID_ROOT", TreePath() } },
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

// ---- Phase 3: the game's sound through the card's own libasound ---------------------------------------
// "video=card" (or HELPER_VIDEO=card in the title's conf), with a shim built without PAD's GStreamer stubs:
// the game's pipelines (filesrc ! qtdemux ! queue ! vpudec ! fakesink) run in the GStreamer 0.10 of its own
// card image, and the one element that cannot work there, the i.MX6 decoder, is replaced by ours of the same
// name (spike2_vpudec.c, built for the game's 32-bit ARM, beside the title's conf). Two plug-ins that both
// register "vpudec" leave the registry with a mix of the two, so the i.MX one is taken out of the stage.
// The element decodes nothing itself: for every run of units between two seeks it writes one line
// "start <id> <width> <height>" into the pipe dump/vpudec.ctl and makes two pipes, dump/vpu-<id>.in (the
// run's H.264 as a byte stream) and dump/vpu-<id>.out (I420 frames back). CardVideoThread starts one decoder
// per line: the cabinet's own ffmpeg (/usr/bin, which links no GPU userspace). Its options are measured
// ones (backport tools/spike2-probe/phase3/declag.py): without -probesize 32 -analyzeduration 0 it gives no
// frame before its input ends, with -fflags nobuffer -flags low_delay it runs 32 units behind and loses a
// third of the frames; as below it stays two units behind its input.
struct CardVideo
{
   std::thread thread;
   int ctl = -1;
   volatile sig_atomic_t stop = 0;
};

static void CardVideoThread(CardVideo* v)
{
   const string dump = g_stage + "/dump";
   std::vector<pid_t> running;
   string pending;
   unsigned started = 0, failed = 0;
   while (!v->stop && !g_stop) {
      struct pollfd p = { v->ctl, POLLIN, 0 };
      if (poll(&p, 1, 200) > 0 && (p.revents & POLLIN)) {
         char b[1024];
         const ssize_t n = read(v->ctl, b, sizeof(b));
         if (n > 0)
            pending.append(b, (size_t)n);
      }
      for (size_t nl; (nl = pending.find('\n')) != string::npos; pending.erase(0, nl + 1)) {
         char id[64] = {};
         int w = 0, h = 0;
         // the id becomes part of two paths: digits and dashes only
         if (sscanf(pending.substr(0, nl).c_str(), "start %63[0-9-] %d %d", id, &w, &h) != 3 || w < 16 || h < 16) {
            Log("video: a line on vpudec.ctl that is not a start (%.40s)", pending.substr(0, nl).c_str());
            continue;
         }
         const pid_t pid = Start({ "/usr/bin/ffmpeg", "-loglevel", "error", "-probesize", "32", "-analyzeduration", "0", "-threads", "1",
               "-f", "h264", "-i", dump + "/vpu-" + id + ".in", "-f", "rawvideo", "-pix_fmt", "yuv420p", "-vsync", "passthrough",
               "-y", dump + "/vpu-" + id + ".out" },
            { { "PATH", "/usr/bin:/bin" }, { "HOME", "/tmp" } }, dump + "/vpudec-ffmpeg.log");
         if (pid) {
            running.push_back(pid);
            if (++started <= 3)
               Log("video: decoder %u for run %s, %dx%d (pid %d)%s", started, id, w, h, (int)pid, started == 3 ? "; further ones are counted" : "");
         }
         else
            Log("video: no decoder for run %s: %s", id, strerror(errno));
      }
      for (size_t i = 0; i < running.size();) {
         int status = 0;
         if (!Exited(running[i], &status)) {
            i++;
            continue;
         }
         if ((!WIFEXITED(status) || WEXITSTATUS(status) != 0) && ++failed <= 5)
            Log("video: a decoder (pid %d) ended with %d", (int)running[i], WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status));
         running.erase(running.begin() + (long)i);
      }
   }
   for (const pid_t pid : running)
      kill(-pid, SIGKILL);
   Log("video: %u decoders started, %u ended with an error, %zu still running at the end", started, failed, running.size());
}

static bool StartCardVideo(CardVideo& v, const string& plugin)
{
   const string dir = g_stage + "/usr/lib/gstreamer-0.10";
   if (!CopyFile(plugin, dir + "/libgstspike2vpudec.so")) {
      Log("video=card: %s could not be copied into the stage", plugin.c_str());
      return false;
   }
   const string imx = dir + "/libmfw_vpu.so";
   const bool gone = unlink(imx.c_str()) == 0 || errno == ENOENT;
   // read-write: the pipe never reads as ended between two of the element's lines, and the element's
   // non-blocking open finds a reader from the game's first clip on
   const string ctl = g_stage + "/dump/vpudec.ctl";
   unlink(ctl.c_str());
   if (mkfifo(ctl.c_str(), 0666) == 0) {
      chmod(ctl.c_str(), 0666);
      v.ctl = open(ctl.c_str(), O_RDWR | O_NONBLOCK);
   }
   const bool decoder = v.ctl >= 0 && Exists("/usr/bin/ffmpeg");
   if (decoder)
      v.thread = std::thread(CardVideoThread, &v);
   Log("video=card: the card's GStreamer with our vpudec element; the i.MX one is %s; %s", gone ? "out of the stage" : "STILL THERE",
      decoder ? "decoders are started here" : v.ctl < 0 ? "no control pipe, the element shows test frames" : "no /usr/bin/ffmpeg, the element shows test frames");
   if (!decoder && v.ctl >= 0) { // without a reader the element falls back at once
      close(v.ctl);
      v.ctl = -1;
      unlink(ctl.c_str());
   }
   return gone;
}

static void StopCardVideo(CardVideo& v)
{
   v.stop = 1;
   if (v.thread.joinable())
      v.thread.join();
   if (v.ctl >= 0)
      close(v.ctl);
   v.ctl = -1;
}

// "sound=card" (or HELPER_SOUND=card in the title's conf), with a shim built without PAD's ALSA stub: the
// game's snd_* calls reach the alsa-lib of its own card image. A configuration file in the stage sends each
// of its two PCMs (sgtl5000main, the backbox speakers; sgtl5000center, the cabinet speaker) to a pipe, and
// a control plug-in of ours (spike2_sndctl.c, built for the game's 32-bit ARM) gives its two mixers the
// elements they look up and writes down what the game sets. alsa-lib's "file" PCM has no clock: it writes
// as fast as the pipe takes, and blocks when it is full (measured, plan section 9, 0c). This thread is the
// sound device's clock: it takes 44,100 frames a second from each pipe and no more, scales the main PCM by
// the volume the game set on the backbox mixer (192 = 0 dB, 0.5 dB a step, 0 = mute: the SGTL5000's own
// scale, as PAD's stub reads it) and passes it on to dump/audio.fifo, the pipe the controller reads, without
// blocking. The cabinet speaker's PCM is taken at the same pace and counted, not played: PAD plays the main
// one alone, and the two are separate mixes.
static const char* const s_cardSoundConf =
   "# written by spike2-run for this run (sound=card)\n"
   "pcm.!sysdefault {\n\t@args [ CARD ]\n\t@args.CARD { type string }\n\ttype file\n\tformat \"raw\"\n"
   "\tfile { @func concat strings [ \"/dump/pcm-\" $CARD \".fifo\" ] }\n\tslave.pcm \"null\"\n}\n"
   "pcm.!default { type null }\n"
   "ctl.backbox { type spike2 name \"backbox\" }\n"
   "ctl.cabinet { type spike2 name \"cabinet\" }\n"
   "ctl.!default { type spike2 name \"default\" }\n";

struct CardSound {
   string dump;
   int in[2] = { -1, -1 }; // the read ends: main, centre
   int out = -1;           // dump/audio.fifo, write end
   std::atomic<bool> stop { false };
   std::atomic<long long> played { 0 }, dropped { 0 }, centre { 0 };
   std::atomic<int> volume { -1 }; // the backbox mixer's PCM volume as the game last set it; -1: not set yet
   FILE* centreOut = nullptr;      // pcmout=: the cabinet speaker's PCM is kept as well, as the game wrote it
   std::thread thread;
};

// 192 = the game's full level, every step below 0.5 dB quieter, 0 = mute
static int CardSoundGainQ16(long v)
{
   if (v <= 0)
      return 0;
   if (v >= 192)
      return 65536;
   double g = 65536.0;
   for (long k = v; k < 192; k++)
      g *= 0.94406087628592;
   return (int)(g + 0.5);
}

static void CardSoundThread(CardSound* const s)
{
   constexpr double rate = 44100.0;
   constexpr long long credit = 2205; // 50 ms: what a late tick may catch up; time lost beyond it is not played later
   const string ctlLog = s->dump + "/ctl-backbox.log";
   long ctlAt = 0;
   int gain = 65536;
   double nextCtl = 0;
   const double t0 = Now();
   long long done[2] = { 0, 0 };
   std::vector<unsigned char> buf(credit * 4 + 4);
   size_t carry[2] = { 0, 0 };
   unsigned char carried[2][4];
   while (!s->stop.load()) {
      Sleep(0.005);
      const double now = Now();
      if (now >= nextCtl) { // what the game wrote to the backbox mixer since the last look
         nextCtl = now + 0.2;
         if (FILE* const f = fopen(ctlLog.c_str(), "r")) {
            fseek(f, ctlAt, SEEK_SET);
            char line[160];
            while (fgets(line, sizeof(line), f)) {
               if (!strchr(line, '\n'))
                  break; // a line still being written
               ctlAt = ftell(f);
               long l = 0, r = 0;
               if (sscanf(line, "write PCM Playback Volume = %ld %ld", &l, &r) == 2 && l != s->volume.load()) {
                  s->volume.store((int)l);
                  gain = CardSoundGainQ16(l);
                  Log("sound: the game set the backbox volume to %ld of 192 (gain %.3f)", l, gain / 65536.0);
               }
            }
            fclose(f);
         }
      }
      const long long due = (long long)((now - t0) * rate);
      for (int c = 0; c < 2; c++) {
         if (s->in[c] < 0)
            continue;
         if (due - done[c] > credit)
            done[c] = due - credit;
         const long long want = due - done[c];
         if (want <= 0)
            continue;
         memcpy(buf.data(), carried[c], carry[c]);
         const ssize_t n = read(s->in[c], buf.data() + carry[c], (size_t)want * 4 - carry[c]);
         if (n <= 0)
            continue; // nothing written yet, or no writer
         const size_t have = carry[c] + (size_t)n, whole = have - have % 4;
         carry[c] = have - whole;
         memcpy(carried[c], buf.data() + whole, carry[c]);
         done[c] += (long long)(whole / 4);
         if (c == 1) {
            s->centre += (long long)whole;
            if (s->centreOut)
               fwrite(buf.data(), 1, whole, s->centreOut);
            continue;
         }
         if (gain < 65536) {
            short* const p = (short*)buf.data();
            for (size_t i = 0; i < whole / 2; i++)
               p[i] = (short)(((long long)p[i] * gain + 32768) >> 16);
         }
         const ssize_t w = s->out >= 0 ? write(s->out, buf.data(), whole) : -1;
         const size_t wrote = w > 0 ? (size_t)w - (size_t)w % 4 : 0; // a pipe takes whole frames or the reader re-frames
         s->played += (long long)wrote;
         s->dropped += (long long)(whole - wrote);
      }
   }
}

// Before the game starts: the configuration and the plug-in into the stage, the pipes, the clock thread.
static bool StartCardSound(CardSound& s, const string& plugin)
{
   s.dump = g_stage + "/dump";
   MakeDirs(g_stage + "/usr/lib/alsa-lib");
   if (!CopyFile(plugin, g_stage + "/usr/lib/alsa-lib/libasound_module_ctl_spike2.so")) {
      Log("sound: %s could not be copied into the stage", plugin.c_str());
      return false;
   }
   if (FILE* const f = fopen((g_stage + "/etc/asound.conf").c_str(), "w")) {
      fputs(s_cardSoundConf, f);
      fclose(f);
   }
   else {
      Log("sound: no etc/asound.conf in the stage: %s", strerror(errno));
      return false;
   }
   static const char* const cards[2] = { "sgtl5000main", "sgtl5000center" };
   for (int c = 0; c < 2; c++) {
      const string path = s.dump + "/pcm-" + cards[c] + ".fifo";
      unlink(path.c_str());
      if (mkfifo(path.c_str(), 0666) != 0 || (s.in[c] = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC)) < 0) {
         Log("sound: no pipe %s: %s", path.c_str(), strerror(errno));
         return false;
      }
      fcntl(s.in[c], F_SETPIPE_SZ, 8192); // what the game is ahead of the clock by: 46 ms
   }
   unlink((s.dump + "/ctl-backbox.log").c_str());
   unlink((s.dump + "/ctl-cabinet.log").c_str());
   if (FILE* const f = fopen((s.dump + "/audio.fmt").c_str(), "w")) {
      fputs("44100 2\n", f);
      fclose(f);
   }
   s.out = open((s.dump + "/audio.fifo").c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC);
   if (s.out < 0) {
      Log("sound: dump/audio.fifo has no reader to write to: %s", strerror(errno));
      return false;
   }
   s.thread = std::thread(CardSoundThread, &s);
   Log("sound: the card's own libasound, two PCMs taken at 44100 frames a second each (%s)", plugin.c_str());
   return true;
}

static void StopCardSound(CardSound& s)
{
   if (!s.thread.joinable())
      return;
   s.stop.store(true);
   s.thread.join();
   if (s.centreOut)
      fclose(s.centreOut);
   Log("sound: %lld bytes passed on, %lld not taken by the reader, %lld bytes of the cabinet speaker's PCM, last volume %d",
      s.played.load(), s.dropped.load(), s.centre.load(), s.volume.load());
}

// PAD's GL host, outside the game's namespaces: it replays the game's GL calls from the ring in dump/padgl
// on the cabinet's Mali and shows them on the panel as a client of the compositor. It must only ever load the
// cart's libmali: LD_LIBRARY_PATH starts with the cart, and the host itself refuses to initialise EGL unless
// the libmali it has mapped lies under PAD_GL_MALI_DIR.
static pid_t StartHost(std::map<string, string> extra)
{
   const string dst = g_stage + "/host";
   RemoveAll(dst);
   const string glhost = Res("host/padglhost"); // the whole host/ from where its program is
   CopyTree(glhost.substr(0, glhost.rfind('/')), dst); // the drive may be noexec; the stage is not
   chmod((dst + "/padglhost").c_str(), 0755);
   std::map<string, string> env = { { "PATH", "/usr/bin:/bin" }, { "HOME", "/tmp" }, { "LD_LIBRARY_PATH", g_cart + ':' + dst + "/lib" },
      { "WAYLAND_DISPLAY", g_wl }, { "XDG_RUNTIME_DIR", g_rt }, { "PAD_GL_WINDOW", "1" }, { "PAD_GL_WAYLAND", "1" }, { "PAD_WL_OUTPUT", g_lcd },
      { "PAD_GL_MALI_DIR", g_cart }, { "PAD_GAME", g_title } };
   // A title with a second display (Star Wars' playfield LCD) draws it for a panel the cabinet does not have: the
   // host opens no window for it and hands its picture out in dump/padfb2, at the size of the panel the game's own
   // program sets up for /dev/fb2, for the library to give the table (spike2_display2_copy). A conf line wins
   unsigned panelW = 0, panelH = 0;
   if (spike2_read_panel(TreePath() + "/game", "/dev/fb2", panelW, panelH)) {
      env["PAD_GL2_SHM"] = g_stage + "/dump/padfb2";
      env["PAD_GL2_OFF"] = "1";
      env["PAD_GL2_WIN_W"] = std::to_string(panelW);
      env["PAD_GL2_WIN_H"] = std::to_string(panelH);
      Log("the game has a second display, a %ux%u panel: its picture goes to the table (dump/padfb2)", panelW, panelH);
   }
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

// ---- the node bus, answered here (model=bus) ----------------------------------------------------

static std::atomic<bool> g_busStop { false };
static bool g_devices = false; // model=dev: the CPU board's own devices are answered here as well
// model=vpmu (plan 21): the node bus is answered by VPMU's device model (src/spike2/vpmu, as it is); the CPU
// board's own devices stay this model's, and this model still reads every frame for what it publishes to a
// table (lights, coils), its answers thrown away
static uint64_t MonoNs();
static bool g_vpmu = false;
static spike2_vpmu* g_vpmuModel = nullptr;
static uint32_t g_fitted = 0;  // the boards that are there, a bit a node address
static int g_busMaster = -1;   // the pty's master side: the game's read timing is read from it

// The boards are read from the title: its game binary names them and its firmware files say what they
// run (spike2_boards.h). The boards a machine lacks are the conf's NB_SILENT and NB_SILENT_FF, as the
// shim reads them.
static bool BusBoards(spike2_devices& dev, const std::map<string, string>& conf)
{
   string error;
   spike2_board_list title;
   const string tree = TreePath();
   if (spike2_read_boards(tree + "/game", tree, title, error)) {
      for (const spike2_board_list::row& r : title.boards) {
         dev.add_board(r.board);
         Log("node bus model: node %u %s (%s), %u.%u.%u variant %02x from %s", r.board.node, r.board.type.c_str(), r.board.name.c_str(), r.board.version[0], r.board.version[1],
            r.board.version[2], r.board.variant, r.file.c_str());
      }
      for (const string& s : title.left_out)
         Log("node bus model: left out: %s", s.c_str());
   } else {
      // A binary the search does not read: the list PAD's nbdir.py wrote into the stage, when there is one
      Log("node bus model: the title's boards were not read (%s)", error.c_str());
      const string list = g_stage + "/dump/tables/" + g_title + "/node_ident.txt";
      if (!dev.load_node_list(list, error)) {
         Log("node bus model: %s", error.c_str());
         return false;
      }
      Log("node bus model: boards from %s", list.c_str());
   }
   const auto list = [&](const char* key) {
      std::vector<int> out;
      const auto it = conf.find(key);
      if (it == conf.end())
         return out;
      for (const char* p = it->second.c_str(); *p;) {
         char* e;
         const long v = strtol(p, &e, 10);
         if (e == p)
            break;
         out.push_back((int)v);
         p = *e ? e + 1 : e;
      }
      return out;
   };
   const std::vector<int> absent = list("PAD_NB_SILENT"), status = list("PAD_NB_SILENT_FF");
   string names;
   for (const int n : absent) {
      dev.set_absent((uint8_t)n, std::find(status.begin(), status.end(), n) != status.end());
      names += ' ' + std::to_string(n);
   }
   Log("node bus model: %zu boards, absent:%s", dev.boards().size(), names.empty() ? " none" : names.c_str());
   g_fitted = 0;
   for (const auto& b : dev.boards())
      if (b.node < 32 && std::find(absent.begin(), absent.end(), (int)b.node) == absent.end())
         g_fitted |= 1u << b.node;
   return true;
}

// model=vpmu: the map's mech lines ("mech <n> stepper <node> <k>"), read here so VPMU's mech n is published
// where the library reads it. VPMU numbers a title's mechs itself; the setup's maps number them the same way
struct VpmuMech { unsigned n, node, k; };
static std::vector<VpmuMech> ReadVpmuMechs(std::vector<unsigned>& boardOwned)
{
   std::vector<VpmuMech> out;
   if (g_set.empty())
      return out;
   std::ifstream f(g_base + "/" + g_set + ".padmap");
   string line;
   while (std::getline(f, line)) {
      unsigned n = 0, node = 0, k = 0, open = 0, closed = 0;
      char kind[16] = {};
      if (sscanf(line.c_str(), "mech %u %15s %u %u", &n, kind, &node, &k) == 4 && !strcmp(kind, "stepper") && node < 16 && k < 4)
         out.push_back({ n, node, k });
      // fake <coil node> <coil index> <open switch id> <closed switch id> <travel ms>: PAD's stand-in for a
      // motor its shim does not run (the bridge closes the end stops by the coil). VPMU's boards run that
      // motor and close its end stops themselves, so what the bridge writes for them is not passed on.
      if (sscanf(line.c_str(), "fake %u %u %u %u", &node, &k, &open, &closed) == 4) {
         for (const unsigned id : { open, closed })
            if (id > 0 && id < 256)
               boardOwned.push_back(id);
      }
   }
   string said, owned;
   for (const VpmuMech& v : out)
      said += " " + std::to_string(v.n) + "->" + std::to_string(v.node) + "/" + std::to_string(v.k);
   for (const unsigned id : boardOwned)
      owned += " " + std::to_string(id);
   Log("model=vpmu: the map's mechs%s; its fake end stops%s", said.empty() ? ": none" : said.c_str(),
      owned.empty() ? ": none" : (owned + " are the boards' (the host's writes to them are not passed on)").c_str());
   return out;
}

// What the game does on the bus, for the helper's log
struct BusWatch {
   std::map<unsigned, unsigned long long> coils; // (node << 8 | coil)
   bool versionAsked = false, lights = false;
   double last = 0;
   unsigned long long calls = 0, bytesIn = 0, bytesOut = 0, opens = 0;
   unsigned long long spiCalls = 0, i2cCalls = 0, i2cOpens = 0, storeWrites = 0, heldMost = 0;

   void Install(spike2_devices* dev)
   {
      last = Now();
      dev->on_note = [](const string& s) { Log("%s", s.c_str()); };
      dev->mechanisms().on_note = [](const string& s) { Log("node bus model: mechanism: %s", s.c_str()); };
      // The toys the model moves itself, a title each. Dungeons & Dragons' topper chest (from 1.10; 1.01 has
      // no Topper Closed and runs its lid another way): channel 2 of the topper board, node 12, its lid open on
      // the teeth at one end and on the gold at the other, shut between: Topper Teeth (input 5), Topper Closed
      // (6), Topper Gold (4), the title's own device table. A table reads the lid's place as that channel's
      // position ("mech 2 stepper 12 2": 0 teeth, 500 shut, 1000 gold, what VPMU's spike2.vbs follows)
      {
         const string& name = g_set.empty() ? g_title : g_set;
         if (!g_vpmu && ((name.compare(0, 4, "dnd_") == 0 && name.compare(0, 7, "dnd_101") != 0) || name.compare(0, 20, "dungeons_and_dragons") == 0)) {
            static const int8_t chest[3] = { 5, 6, 4 };
            dev->mechanisms().add_toy(12, 2, chest, 3, 400, 0.08, 0.5, "the topper chest's lid");
         }
      }
      dev->on_frame = [this](uint64_t, uint8_t node, uint8_t cmd, const uint8_t* data, size_t n) {
         if (cmd == 0x40 && n >= 1)
            coils[(unsigned(node) << 8) | data[0]]++;
         if (cmd == 0xfe && !versionAsked) {
            versionAsked = true;
            Log("node bus model: the game asks the boards for their versions");
         }
         if (cmd >= 0x80 && cmd <= 0xbf && !lights) {
            lights = true;
            Log("node bus model: first light frame (node %d, command %02x)", (int)node, (unsigned)cmd);
         }
      };
   }
   void Report(const spike2_devices* dev)
   {
      if (Now() - last < 30)
         return;
      last = Now();
      if (g_vpmuModel) {
         Log("VPMU's model: %s", g_vpmuModel->report(MonoNs()).c_str());
         // The lights a table reads (this model's decoder) beside VPMU's own levels, every LED the game has
         // addressed: how far the two agree, before the block is filled from VPMU's (plan 21, step 3)
         const spike2_padled& b = dev->published().block();
         if (b.magic == spike2_padled::MAGIC) {
            const uint64_t t = MonoNs();
            unsigned same = 0, near = 0, far = 0, onlyOurs = 0, onlyTheirs = 0;
            string examples;
            for (unsigned node = 0; node < spike2_padled::NODES; node++)
               for (unsigned i = 0; i < spike2_padled::IDX; i++) {
                  if (!b.seen[node][i])
                     continue;
                  const int ours = b.val[node][i], theirs = g_vpmuModel->led_level((uint8_t)node, (uint16_t)i, t);
                  const int d = ours > theirs ? ours - theirs : theirs - ours;
                  if (!d) same++;
                  else if (d <= 16) near++;
                  else {
                     far++;
                     if (!theirs) onlyOurs++;
                     if (!ours) onlyTheirs++;
                     if (examples.size() < 3000) {
                        const string name = g_vpmuModel->led_name((uint8_t)node, (uint16_t)i);
                        examples += " " + std::to_string(node) + "/" + std::to_string(i) + ":" + std::to_string(ours) + "|" + std::to_string(theirs) + (name.empty() ? string("(unnamed)") : "(" + name + ")");
                     }
                  }
               }
            Log("lights, this decoder | VPMU's model, LEDs the game addressed: %u equal, %u within 16, %u apart (%u lit only here, %u only there);%s",
               same, near, far, onlyOurs, onlyTheirs, examples.c_str());
         }
      }
      const spike2_devices::counters& c = dev->stats();
      string fired;
      for (const auto& [k, v] : coils)
         fired += " (" + std::to_string(k >> 8) + ',' + std::to_string(k & 0xff) + ")x" + std::to_string(v);
      Log("node bus model: %llu polls, %llu frames, %llu bridge, %llu to absent boards, %llu bad checksum, %llu unframed, %llu not modelled; "
          "%llu calls, %llu bytes in, %llu out, %llu open calls seen; coils fired:%s",
         (unsigned long long)c.polls, (unsigned long long)c.frames, (unsigned long long)c.bridge, (unsigned long long)c.unanswered,
         (unsigned long long)c.bad_checksum, (unsigned long long)c.unframed, (unsigned long long)c.not_modelled, calls, bytesIn, bytesOut, opens,
         fired.empty() ? " none" : fired.c_str());
      timespec cpu;
      clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &cpu);
      Log("node bus model: this helper has used %.1f s of CPU so far", cpu.tv_sec + cpu.tv_nsec / 1e9);
      if (g_devices) {
         const uint8_t* const in = dev->inputs(0);
         Log("CPU board model: %llu SPI calls (%llu transfers), %llu I2C calls (%llu messages, %llu opens), %llu writes of the store, cabinet word "
             "%02x%02x%02x%02x%02x%02x%02x%02x, at most %llu answers held at once",
            spiCalls, (unsigned long long)c.spi, i2cCalls, (unsigned long long)c.i2c, i2cOpens, storeWrites, in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7], heldMost);
      }
      const spike2_padled& b = dev->published().block();
      unsigned lit = 0, seen = 0, rules = 0;
      for (unsigned node = 0; node < spike2_padled::NODES; node++) {
         for (unsigned i = 0; i < spike2_padled::IDX; i++) {
            lit += b.val[node][i] ? 1 : 0;
            seen += b.seen[node][i] ? 1 : 0;
         }
         for (unsigned i = 0; i < spike2_padled::COILS; i++)
            rules += b.rule_pwr[node][i] && b.rule_in[node][i] != spike2_padled::SERVO ? 1 : 0;
      }
      Log("node bus model published: magic %s, %u LED levels decoded (%u frames of the wide family, %u refused, %u skipped), %u of %u LEDs lit, "
          "%u coil fires, %u coil commands, %u offs, %u coils under a board rule",
         b.magic == spike2_padled::MAGIC ? "written" : "not yet", b.decoded, b.wide_decoded, b.wide_skipped, b.skipped, lit, seen,
         b.coil_decoded, b.drive_fires, b.drive_offs, rules);
   }
};

static uint64_t MonoNs()
{
   timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}

// model=pty: the master side of the pty
static void BusThread(int master, spike2_devices* dev)
{
   BusWatch watch;
   watch.Install(dev);
   unsigned char in[4096], out[4096];
   while (!g_busStop) {
      pollfd pf = { master, POLLIN, 0 };
      const int r = poll(&pf, 1, 100);
      if (r > 0 && (pf.revents & POLLIN)) {
         const ssize_t n = read(master, in, sizeof(in));
         if (n > 0) {
            watch.calls++;
            watch.bytesIn += (unsigned long long)n;
            dev->bus_write(in, (size_t)n, MonoNs());
            for (size_t have; (have = dev->bus_read(out, sizeof(out))) > 0;) {
               for (size_t at = 0; at < have;) {
                  const ssize_t w = write(master, out + at, have - at);
                  if (w > 0)
                     at += (size_t)w;
                  else if (errno != EAGAIN && errno != EINTR)
                     break;
               }
               watch.bytesOut += have;
            }
         }
      }
      else if (r > 0)
         Sleep(0.05); // POLLHUP: the game has not opened the bus yet, or has gone
      watch.Report(dev);
   }
}

// model=bus: the game's calls on the bus descriptor, handed over by the kernel. The filter is for the
// game's own system calls only (32-bit ARM numbers); this helper's calls up to the exec pass.
// The numbers are high because the trap goes by number alone, whatever the game has behind it: D&D LE
// keeps 187 of its LCD scene files open, so its own descriptors ran past 200, where the bus used to
// sit. On a launch where one of them reached 200 before the game opened the bus, a file's read call
// was answered as a bus read and the game ended in an exception 12 s in (4kp, 2026-12-10). Below 1024:
// the usual limit of open files, and what select() takes.
constexpr int BUS_FD = 1000;
// model=dev: the CPU board's devices sit at the numbers above it, and their ioctl and close calls come here too
constexpr int SPI_FD = 1001, I2C_FD = 1002, I2C_FDS = 8, DEV_FD_LAST = I2C_FD + I2C_FDS - 1;
constexpr uint64_t SPI_TRANSFER_NS = 640000; // 8 bytes at 100 kHz: PAD's PAD_SPI_US
constexpr uint64_t I2C_BYTE_NS = 90000;      // PAD's PAD_I2C_US, a byte (each message counts two more)

static std::vector<sock_filter> BusFilter()
{
   // ARM EABI numbers
   const uint32_t NR_READ = 3, NR_WRITE = 4, NR_OPEN = 5, NR_CLOSE = 6, NR_IOCTL = 54, NR_SCHED_SETPARAM = 154, NR_SCHED_SETSCHEDULER = 156, NR_OPENAT = 322;
   const uint32_t arg0 = offsetof(seccomp_data, args); // its low word: the 32-bit argument
   std::vector<sock_filter> f;
   const auto stmt = [&](uint16_t code, uint32_t k) { f.push_back(BPF_STMT(code, k)); };
   const auto jump = [&](uint16_t test, uint32_t k, uint8_t jt, uint8_t jf) { f.push_back(BPF_JUMP(BPF_JMP | test | BPF_K, k, jt, jf)); };
   const auto retIf = [&](uint32_t n, uint32_t action) { jump(BPF_JEQ, n, 0, 1); stmt(BPF_RET | BPF_K, action); };
   stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, arch));
   jump(BPF_JEQ, AUDIT_ARCH_ARM, 1, 0);
   stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
   stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, nr));
   retIf(NR_OPEN, SECCOMP_RET_USER_NOTIF);
   retIf(NR_OPENAT, SECCOMP_RET_USER_NOTIF);
   // The game makes its threads with a real-time policy (pthread_create with an explicit SCHED_RR
   // attribute: the C library sets it with sched_setscheduler on the new thread), guest may not have
   // one, and the game ends on the refusal ("error 229 (Thread create failed)"). The call returns 0 and
   // does nothing, as PAD's shim answered it and as spike1_native's filter does: the threads run under
   // the ordinary policy, which is what they did under the shim.
   retIf(NR_SCHED_SETSCHEDULER, SECCOMP_RET_ERRNO | 0);
   retIf(NR_SCHED_SETPARAM, SECCOMP_RET_ERRNO | 0);
   std::vector<size_t> toBus, toDev;
   for (const uint32_t n : { NR_READ, NR_WRITE }) {
      toBus.push_back(f.size());
      jump(BPF_JEQ, n, 0, 0);
   }
   if (g_devices)
      for (const uint32_t n : { NR_IOCTL, NR_CLOSE }) {
         toDev.push_back(f.size());
         jump(BPF_JEQ, n, 0, 0);
      }
   stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
   const size_t bus = f.size(); // read, write: the bus descriptor only
   stmt(BPF_LD | BPF_W | BPF_ABS, arg0);
   retIf((uint32_t)BUS_FD, SECCOMP_RET_USER_NOTIF);
   stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
   const size_t dev = f.size(); // ioctl, close: the devices' descriptors only
   stmt(BPF_LD | BPF_W | BPF_ABS, arg0);
   jump(BPF_JGE, (uint32_t)SPI_FD, 0, 2);
   jump(BPF_JGT, (uint32_t)DEV_FD_LAST, 1, 0);
   stmt(BPF_RET | BPF_K, SECCOMP_RET_USER_NOTIF);
   stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
   for (const size_t i : toBus)
      f[i].jt = uint8_t(bus - i - 1);
   for (const size_t i : toDev)
      f[i].jt = uint8_t(dev - i - 1);
   return f;
}

static bool GameRead(pid_t tid, uint32_t addr, void* dst, size_t len)
{
   iovec local { dst, len }, remote { reinterpret_cast<void*>(uintptr_t(addr)), len };
   return len == 0 || process_vm_readv(tid, &local, 1, &remote, 1, 0) == (ssize_t)len;
}

static bool GameWrite(pid_t tid, uint32_t addr, const void* src, size_t len)
{
   iovec local { const_cast<void*>(src), len }, remote { reinterpret_cast<void*>(uintptr_t(addr)), len };
   return len == 0 || process_vm_writev(tid, &local, 1, &remote, 1, 0) == (ssize_t)len;
}

// A path the game passed to open: page by page, a string may end just before memory that is not there
static bool GameString(pid_t tid, uint32_t addr, string& out)
{
   out.clear();
   while (out.size() < 1024) {
      char chunk[4096];
      const uint32_t n = 4096 - (addr & 4095);
      if (!GameRead(tid, addr, chunk, n))
         return false;
      for (uint32_t i = 0; i < n; i++) {
         if (!chunk[i])
            return true;
         out.push_back(chunk[i]);
      }
      addr += n;
   }
   return false;
}

// ---- the title's switch table, read from the running game ----------------------------------------
//
// No file carries which board input a switch is on or which level is its rest: the game builds a table
// of 32-byte records on its heap some seconds into its start, at another address every run. PAD's shim
// finds it by its shape from inside the game (hwshim.c, sw_find_table_scan and sw_dump: MIT, David
// Vanderburgh and contributors); this is that search from outside, on a copy of the game's memory.
//   record: +8 a pointer to the switch's configuration, +12 a pointer to its name object,
//           +18 u16 the board input (0-63), +20 the board's address (under 16), +24 the level last read
//   configuration: +20 u16 Stern's switch number, +28 u16 flags, bit 2: closed is the high level
// The table is a run of at least 24 such records with no (board, input) twice, on 2 to 10 boards. The
// record before the run is the game's unused entry 0, so a switch's id is its index from there.
struct GameSwitch {
   uint8_t node = 0, input = 0;
   bool restHigh = false; // the level of the open switch
   uint16_t number = 0;
   uint32_t config = 0;   // the game's address of the switch's configuration
};

// A switch's number and resting level, from its configuration. The game fills these in after it has
// built the table (Metallica, 4kp: the table has its shape at 4 s, seven switches on boards 8 and 11
// turn "closed is high" some seconds later), so they are read again while the game runs.
static bool ReadSwitchConfig(pid_t pid, GameSwitch& sw)
{
   unsigned char cfg[32] = {};
   if (!sw.config || !GameRead(pid, sw.config, cfg, sizeof(cfg)))
      return false;
   uint16_t number, flags;
   memcpy(&number, cfg + 20, 2);
   memcpy(&flags, cfg + 28, 2);
   const bool restHigh = !(flags & 4), changed = restHigh != sw.restHigh || number != sw.number;
   sw.number = number;
   sw.restHigh = restHigh;
   return changed;
}

static bool FindSwitchTable(pid_t pid, std::vector<GameSwitch>& table, uint32_t& base)
{
   struct Region { uint32_t lo, hi; bool write; };
   std::vector<Region> regions;
   {
      std::ifstream maps("/proc/" + std::to_string((int)pid) + "/maps");
      string line;
      while (std::getline(maps, line)) {
         unsigned long long lo = 0, hi = 0;
         char perms[8] = {};
         if (sscanf(line.c_str(), "%llx-%llx %7s", &lo, &hi, perms) != 3 || perms[0] != 'r' || hi > 0xf0000000ull || lo < 0x8000)
            continue;
         regions.push_back({ (uint32_t)lo, (uint32_t)hi, perms[1] == 'w' });
      }
   }
   const auto readable = [&](uint32_t p) {
      if (p < 0x8000u || p >= 0xf0000000u)
         return false;
      size_t a = 0, b = regions.size();
      while (a < b) {
         const size_t m = (a + b) / 2;
         if (p >= regions[m].hi) a = m + 1;
         else if (p < regions[m].lo) b = m;
         else return true;
      }
      return false;
   };
   const auto u32 = [](const unsigned char* e) { uint32_t v; memcpy(&v, e, 4); return v; };
   const auto u16 = [](const unsigned char* e) { uint16_t v; memcpy(&v, e, 2); return v; };
   const auto entryOk = [&](const unsigned char* e) {
      return u16(e + 18) < 64 && e[20] < 16 && e[24] <= 1 && readable(u32(e + 8)) && readable(u32(e + 12));
   };
   std::vector<unsigned char> mem, best;
   uint32_t bestAt = 0;
   // A large region is read in windows that overlap by more than the longest table: the game's heap passes
   // 64 MB within a minute of a slow start (D&D on the 4kp at its first launch, the drive busy: 69 MB when the
   // table was looked for), and a search that left such a region out never found the table, so the machine
   // read every cabinet input as closed.
   constexpr size_t kWindow = 32u << 20, kOverlap = 2048 * 32 + 64;
   std::vector<Region> windows;
   for (const Region& r : regions) {
      const size_t size = r.hi - r.lo;
      if (!r.write || size >= 0x40000000u || size < 33 * 32)
         continue;
      for (size_t at = 0; at < size; at += kWindow - kOverlap) {
         windows.push_back({ r.lo + (uint32_t)at, r.lo + (uint32_t)std::min(size, at + kWindow), true });
         if (at + kWindow >= size)
            break;
      }
   }
   for (const Region& r : windows) {
      const size_t size = r.hi - r.lo;
      mem.assign(size, 0);
      for (size_t at = 0; at < size; at += 1u << 20) { // a megabyte a call; what cannot be read stays 0
         const size_t n = std::min<size_t>(size - at, 1u << 20);
         iovec local { mem.data() + at, n }, remote { reinterpret_cast<void*>(uintptr_t(r.lo + at)), n };
         if (process_vm_readv(pid, &local, 1, &remote, 1, 0) < 0)
            for (size_t page = 0; page < n; page += 4096) {
               iovec l { mem.data() + at + page, std::min<size_t>(4096, n - page) }, rm { reinterpret_cast<void*>(uintptr_t(r.lo + at + page)), l.iov_len };
               process_vm_readv(pid, &l, 1, &rm, 1, 0);
            }
      }
      for (size_t a = 0; a + 32 * 32 < size; a += 4) {
         if (!entryOk(mem.data() + a))
            continue;
         size_t len = 0;
         while (len < 2048 && a + (len + 1) * 32 <= size && entryOk(mem.data() + a + len * 32))
            len++;
         bool seen[16][64] = {};
         bool distinct = true;
         int boards = 0;
         for (size_t i = 0; i < len && distinct; i++) {
            const unsigned char* const e = mem.data() + a + i * 32;
            bool& s = seen[e[20]][u16(e + 18)];
            distinct = !s;
            s = true;
         }
         for (int nd = 0; nd < 16; nd++)
            boards += std::any_of(std::begin(seen[nd]), std::end(seen[nd]), [](bool b) { return b; }) ? 1 : 0;
         if (len >= 24 && distinct && boards >= 2 && boards <= 10 && len * 32 > best.size()) {
            best.assign(mem.begin() + (long)a, mem.begin() + (long)(a + len * 32));
            bestAt = r.lo + (uint32_t)a;
         }
         a += len * 32;
      }
   }
   if (best.empty())
      return false;
   base = bestAt - 32;
   table.assign(best.size() / 32 + 1, GameSwitch());
   for (size_t i = 0; i < best.size() / 32; i++) {
      const unsigned char* const e = best.data() + i * 32;
      GameSwitch& sw = table[i + 1];
      sw.node = e[20];
      sw.input = (uint8_t)u16(e + 18);
      sw.config = u32(e + 8);
      sw.restHigh = true;
      ReadSwitchConfig(pid, sw);
   }
   return true;
}

// The table as a file beside the logs, <name>-switches.txt: a title's map needs its "swid <board>
// <input> <id>" lines (which button a board-fired coil follows), and until now they came from a run
// of PAD's shim. Written when the table is found and again when the game has filled in the numbers.
static void WriteSwitchFile(const std::vector<GameSwitch>& now)
{
   // on the writer thread (OnDrive): the caller reads the game's memory once a second and must not wait for the drive
   OnDrive([table = now] {
   FILE* const f = fopen((LogDir() + '/' + LogName() + "-switches.txt").c_str(), "w");
   if (!f)
      return;
   fprintf(f, "# %s: the game's switch table, read from the running game. swid <board> <input> <id>; then Stern's number and the level of the open switch\n", g_title.c_str());
   for (size_t id = 1; id < table.size(); id++)
      fprintf(f, "swid %d %d %d   # number %d, rest %s\n", (int)table[id].node, (int)table[id].input, (int)id, (int)table[id].number, table[id].restHigh ? "high" : "low");
   fclose(f);
   });
}

// ---- a projector's alignment --------------------------------------------------------------------
//
// Stranger Things LE throws one 848x480 picture over the playfield, and its service menu ("Projector
// Control") moves the piece of each surface to where that surface stands in the machine: a machine is
// aligned by hand when it is set up. A table cuts the pieces out at fixed places (Community Master v1.4:
// flashers linked to VPMU's display 1), so its machine has to be aligned the way the author's was. From the
// factory every offset is 0, and then the drop and side targets' pieces lie outside the table's cuts.
//
// The game keeps an offset per surface in a record of its settings (84 bytes, found here by the names the
// program gives them, so in any version of it):
//   -32 the address of the value, -24 its size (4), -20 the surface's name, -16 the type's name (coord_t),
//   0 the value: i8 x, i8 y in pixels of the picture, i16 a rotation, +8 the setting's name with its source file
// The values below are written while all of them are still 0: a machine somebody aligned stays as it is.
// HELPER_ALIGN=0 in the title's conf leaves them alone.
struct ProjectorOffset { const char* setting; int8_t x, y; };
static const ProjectorOffset kStrangerThings[] = {
   { "projector.cpp:drivein", 0, -11 },
   { "projector.cpp:left_ramp_lt_standup", -44, -88 },
   { "projector.cpp:left_ramp_rt_standup", -64, -90 },
   { "projector.cpp:drop_targets", -2, -63 },
   { "projector.cpp:right_ramp_lt_standup", 55, -90 },
   { "projector.cpp:right_ramp_rt_standup", 36, -97 },
};
static bool g_align = true;

class ProjectorAlign {
public:
   // Once a second while the machine starts: the game may load its saved settings after the first look
   void Tick(pid_t game)
   {
      if (!m_left)
         return;
      m_left--;
      if (!m_searched) {
         m_searched = true;
         if (!Find(game)) {
            Log("projector: its alignment settings were not found in the game, the pieces stay where the factory put them");
            m_left = 0;
            return;
         }
      }
      for (const uint32_t at : m_at) {
         uint32_t v = 0;
         if (!GameRead(game, at, &v, 4) || v != 0) // aligned, by its owner or by this before
            return;
      }
      for (size_t i = 0; i < m_at.size(); i++) {
         const uint32_t v = uint8_t(kStrangerThings[i].x) | uint32_t(uint8_t(kStrangerThings[i].y)) << 8;
         if (!GameWrite(game, m_at[i], &v, 4)) {
            Log("projector: the alignment could not be written: %s", strerror(errno));
            m_left = 0;
            return;
         }
      }
      Log("projector: not aligned yet, set to the places the table shows (%zu surfaces)", m_at.size());
   }

private:
   bool Find(pid_t game)
   {
      // the program as it lies in memory: its text from 0x8000, then its data
      uint32_t textHi = 0, dataLo = 0, dataHi = 0;
      std::ifstream maps("/proc/" + std::to_string((int)game) + "/maps");
      string line;
      while (std::getline(maps, line)) {
         unsigned long long lo = 0, hi = 0;
         char perms[8] = {};
         if (sscanf(line.c_str(), "%llx-%llx %7s", &lo, &hi, perms) != 3 || hi > 0x10000000ull)
            continue;
         if (lo == 0x8000)
            textHi = (uint32_t)hi;
         else if (textHi && perms[1] == 'w' && (!dataLo || lo == dataHi) && line.find("[heap]") == string::npos) {
            if (!dataLo)
               dataLo = (uint32_t)lo;
            dataHi = (uint32_t)hi;
         }
      }
      if (!textHi || !dataLo || textHi > 0x8000000u || dataHi - dataLo > 0x4000000u)
         return false;
      string text(textHi - 0x8000, '\0'), data(dataHi - dataLo, '\0');
      if (!GameRead(game, 0x8000, &text[0], text.size()) || !GameRead(game, dataLo, &data[0], data.size()))
         return false;
      const auto word = [&data](size_t at) { uint32_t v; memcpy(&v, &data[at], 4); return v; };
      const size_t type = text.find(string("\0coord_t\0", 9));
      if (type == string::npos)
         return false;
      m_at.clear();
      for (const ProjectorOffset& o : kStrangerThings) {
         const size_t name = text.find('/' + string(o.setting) + '\0');
         if (name == string::npos)
            return false;
         const uint32_t nameAt = 0x8000 + (uint32_t)name + 1;
         uint32_t found = 0;
         for (size_t at = 40; at + 4 <= data.size() && !found; at += 4) {
            const uint32_t value = dataLo + (uint32_t)at - 8;
            if (word(at) == nameAt && word(at - 40) == value && word(at - 32) == 4 && word(at - 24) == 0x8000 + (uint32_t)type + 1)
               found = value;
         }
         if (!found)
            return false;
         m_at.push_back(found);
      }
      return true;
   }

   std::vector<uint32_t> m_at; // the values' addresses, in the table's order
   int m_left = g_align && g_title == "stranger_things_le" ? 120 : 0;
   bool m_searched = false;
};

// The host's switches: the block the library writes (PAD's padsw: a byte per switch id at 8 for the
// keys and at 280 for everything else, 1 = closed), turned into the boards' input levels. A board's own
// mechanisms move switches as well (a motor's end stops: spike2_motors); as in PAD's shim the last edge
// stands, whoever made it. An edge a mechanism makes before the table is found is kept until it is.
// The result goes back into the block (mrg at 540, its generation at 536), where the library reads the
// switches the host did not set itself: that is how a table follows a mechanism (Iron Maiden's ramp and
// Guardian). The shim wrote it while it ran the bus; a shim built without its bus leaves it to this.
//
// Until the host has published (the block's first generation, at 4: the library sets it when it hands
// the table's switches over, after the machine is alive) the block is all zeroes, which reads as a
// machine with its coin door open. The game latches the door (board 0 input 23, on every title) while
// it starts, and with the door open it leaves the 48 V off and brings up no board, so the host never
// sees it alive. PAD's shim holds the door shut until that generation is set (sw_rest_pending); so
// does this. (The shim's set also has six trough switches, by PAD's switch list or Godzilla's ids
// without one; they are not held here: the game takes its trough when the host hands it.)
struct SwitchFeed {
   std::vector<GameSwitch> table;
   unsigned char* block = nullptr;
   unsigned char host[256] = {};    // what the host last said
   unsigned char applied[256] = {}; // what the boards were given
   signed char moved[64][64];       // a mechanism's edge not applied yet: 1 closed, 0 open, -1 none
   bool first = true, started = false, hostSpoke = false;
   bool boardOwned[256] = {};       // model=vpmu: the map's fake end stops, which VPMU's boards close themselves
   bool magnetBoard[64] = {};       // model=vpmu: a magnet sensor board, whose inputs 1-3 are its own answers
   int said = 0;

   SwitchFeed() { memset(moved, -1, sizeof(moved)); }
   void Moved(uint8_t node, uint8_t input, bool made) { moved[node & 63][input & 63] = made ? 1 : 0; }
   unsigned Id(uint8_t node, uint8_t input) const
   {
      for (size_t id = 1; id < table.size() && id < 256; id++)
         if (table[id].node == node && table[id].input == input)
            return (unsigned)id;
      return 0;
   }

   void Map(const string& path)
   {
      const int fd = open(path.c_str(), O_RDWR);
      if (fd < 0)
         return;
      void* const m = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
      close(fd);
      block = m == MAP_FAILED ? nullptr : static_cast<unsigned char*>(m);
   }
   void Apply(spike2_devices* dev)
   {
      if (!block || table.empty())
         return;
      bool changed = false;
      unsigned hostGen;
      memcpy(&hostGen, block + 4, 4);
      if (hostGen && !hostSpoke) {
         hostSpoke = true;
         Log("node bus model: the host has published its switches, the coin door is its own from here");
      }
      for (size_t id = 1; id < table.size() && id < 256; id++) {
         const GameSwitch& sw = table[id];
         unsigned char h = (block[8 + id] | block[280 + id]) ? 1 : 0;
         if (!hostSpoke && sw.node == 0 && sw.input == 23)
            h = 1; // the coin door, shut until the host has spoken
         unsigned char closed = started ? applied[id] : h;
         if (started && h != host[id])
            closed = h;
         const unsigned char was = host[id];
         host[id] = h;
         signed char& edge = moved[sw.node & 63][sw.input & 63];
         bool byMechanism = edge >= 0;
         if (byMechanism) {
            closed = (unsigned char)edge;
            edge = -1;
         }
         if (g_vpmuModel) {
            // model=vpmu: the host's changes go to VPMU's model, which keeps its own rest state (a trough full
            // of balls) until a switch is closed or changes here; what the game sees is the model's, the host's
            // switches and what its boards' mechanisms close, and that is the merged state a table reads
            // A magnet sensor board (Metallica's coffin) grabs and holds a ball by itself and says so on its
            // inputs 1-3 (grab success, the status' two bits); a table gives it input 0, a ball at the magnet.
            // A PAD table writes those three from its script, as PAD's shim needs it to: not passed on
            const bool boardsOwn = boardOwned[id] || (magnetBoard[sw.node & 63] && sw.input >= 1 && sw.input <= 3);
            if ((started ? h != was : h != 0) && !boardsOwn)
               g_vpmuModel->set_switch(sw.node, sw.input, h != 0, MonoNs());
            const unsigned char seen = g_vpmuModel->switch_closed(sw.node, sw.input) ? 1 : 0;
            byMechanism = started && seen != h;
            closed = seen;
         }
         if (!first && closed == applied[id])
            continue;
         changed = changed || closed != applied[id] || !started;
         applied[id] = closed;
         if ((closed || !first) && said < 80) { // the first changes by name, to check the feed against the game
            said++;
            Log("node bus model: switch id %zu (number %u, board %d input %d, rest %s) %s%s", id, (unsigned)sw.number, (int)sw.node, (int)sw.input,
               sw.restHigh ? "high" : "low", closed ? "closed" : "open", byMechanism ? ", by the board's mechanism" : "");
         }
         if (sw.node || g_devices) // board 0 is the CPU board's own inputs, the SPI word: the shim's unless model=dev
            dev->set_input(sw.node, sw.input, closed ? !sw.restHigh : sw.restHigh);
      }
      first = false;
      started = true;
      if (changed) {
         for (size_t id = 1; id < table.size() && id < 256; id++)
            block[540 + id] = applied[id];
         __sync_synchronize();
         unsigned gen;
         memcpy(&gen, block + 536, 4);
         gen++;
         memcpy(block + 536, &gen, 4);
      }
   }
};

// The machine's store (I2C slave 0x50) lives in the stage's /data as PAD's shim kept it, one file a
// title, so the saved-data tar of a run is the same whoever answered the device
static string StorePath() { return g_stage + "/data/nvram-" + g_title + ".bin"; }

static void StoreLoad(spike2_devices* dev)
{
   string from = StorePath();
   int fd = open(from.c_str(), O_RDONLY);
   if (fd < 0) {
      from = g_stage + "/data/nvram.bin"; // the shim's seed for a title with no store of its own
      fd = open(from.c_str(), O_RDONLY);
   }
   if (fd < 0) {
      Log("CPU board model: no saved store (%s), starting blank", StorePath().c_str());
      return;
   }
   uint8_t* const bytes = dev->i2c_bytes(spike2_devices::I2C_STORE);
   size_t got = 0;
   for (ssize_t n; got < spike2_devices::I2C_BYTES && (n = read(fd, bytes + got, spike2_devices::I2C_BYTES - got)) > 0;)
      got += (size_t)n;
   close(fd);
   Log("CPU board model: store loaded from %s (%zu bytes)", from.c_str(), got);
}

// model=vpmu: the machine's store is VPMU's model's EEPROM 0x50, kept in the same file as this model's (the
// game's own bytes either way), and 0x51 beside it when the game ever wrote to it
static std::vector<uint8_t> s_vpmuSaved[2];
static void VpmuStoreLoad()
{
   const string paths[2] = { StorePath(), g_stage + "/data/nvram-" + g_title + "-51.bin" };
   for (int k = 0; k < 2; k++) {
      string from = paths[k];
      FILE* f = fopen(from.c_str(), "rb");
      if (!f && k == 0) {
         from = g_stage + "/data/nvram.bin"; // the shim's seed for a title with no store of its own
         f = fopen(from.c_str(), "rb");
      }
      if (!f) {
         if (!k)
            Log("VPMU's model: no saved store (%s): the board's EEPROM starts blank", paths[k].c_str());
         g_vpmuModel->store(uint16_t(0x50 + k), s_vpmuSaved[k]);
         continue;
      }
      std::vector<uint8_t> bytes(65536);
      const size_t got = fread(bytes.data(), 1, bytes.size(), f);
      fclose(f);
      if (got != bytes.size()) {
         Log("VPMU's model: %s holds %zu bytes, not 65536: not loaded", from.c_str(), got);
         g_vpmuModel->store(uint16_t(0x50 + k), s_vpmuSaved[k]);
         continue;
      }
      g_vpmuModel->set_store(uint16_t(0x50 + k), bytes);
      s_vpmuSaved[k] = bytes;
      Log("VPMU's model: EEPROM %02x loaded from %s", 0x50 + k, from.c_str());
   }
}

static void VpmuStoreSave(bool last)
{
   const string paths[2] = { StorePath(), g_stage + "/data/nvram-" + g_title + "-51.bin" };
   for (int k = 0; k < 2; k++) {
      std::vector<uint8_t> now;
      if (!g_vpmuModel->store(uint16_t(0x50 + k), now) || now == s_vpmuSaved[k])
         continue;
      FILE* const f = fopen(paths[k].c_str(), "wb");
      if (!f || fwrite(now.data(), 1, now.size(), f) != now.size()) {
         Log("VPMU's model: %s could not be written", paths[k].c_str());
         if (f)
            fclose(f);
         continue;
      }
      fclose(f);
      s_vpmuSaved[k] = now;
      Log("VPMU's model: EEPROM %02x saved to %s%s", 0x50 + k, paths[k].c_str(), last ? " (the game's end)" : "");
   }
}

static void StoreSave(spike2_devices* dev)
{
   const int fd = open(StorePath().c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
   if (fd < 0)
      return;
   const uint8_t* const bytes = dev->i2c_bytes(spike2_devices::I2C_STORE);
   for (size_t put = 0; put < spike2_devices::I2C_BYTES;) {
      const ssize_t n = write(fd, bytes + put, spike2_devices::I2C_BYTES - put);
      if (n <= 0)
         break;
      put += (size_t)n;
   }
   close(fd);
}

static void NotifyThread(int listener, string slave, spike2_devices* dev)
{
   SwitchFeed feed;
   feed.Map(g_stage + "/dump/padsw");
   double nextSearch = 0, nextInputs = 0, nextConfig = 0;
   std::vector<unsigned> boardOwned;
   const std::vector<VpmuMech> vpmuMechs = g_vpmuModel ? ReadVpmuMechs(boardOwned) : std::vector<VpmuMech>();
   for (const unsigned id : boardOwned)
      feed.boardOwned[id] = true;
   if (g_vpmuModel) {
      for (const spike2_devices::board& b : dev->boards()) {
         if (b.type != "magsensornode" || b.node >= 64 || !(g_fitted & (1u << (b.node & 31))))
            continue;
         feed.magnetBoard[b.node] = true;
         Log("model=vpmu: board %d is a magnet sensor board: its inputs 1-3 (grab success, status) are the board's, the host's writes to them are not passed on; input 0 (a ball at the magnet) is the table's",
            (int)b.node);
      }
   }
   uint64_t nextMechNs = 0;
   std::vector<std::pair<uint8_t, uint8_t>> servos; // (board, coil), once the model has read the game's tables
   pid_t game = 0;
   BusWatch watch;
   watch.Install(dev);
   // a mechanism's switch goes to its board at once: the read that made the mechanism arrive answers with it
   dev->mechanisms().on_switch = [&feed, dev](uint8_t node, uint8_t input, bool made) {
      feed.Moved(node, input, made);
      feed.Apply(dev);
   };
   dev->mechanisms().switch_id = [&feed](uint8_t node, uint8_t input) { return feed.Id(node, input); };
   seccomp_notif_sizes sizes = {};
   syscall(SYS_seccomp, SECCOMP_GET_NOTIF_SIZES, 0, &sizes);
   std::vector<unsigned char> reqBuf(std::max<size_t>(sizes.seccomp_notif, sizeof(seccomp_notif)));
   std::vector<unsigned char> respBuf(std::max<size_t>(sizes.seccomp_notif_resp, sizeof(seccomp_notif_resp)));
   unsigned char data[4096];
   bool opened = false, failed = false;
   // model=dev: an answer to a device call is held for the time the transfer takes on the machine. The
   // caller waits in its call meanwhile; this thread goes on serving the others
   struct Held { uint64_t due; std::vector<unsigned char> resp; };
   std::vector<Held> held;
   // model=vpmu: a read of the bus that the model has nothing for yet (the game reads with a time-out)
   struct Waiting { uint64_t due; uint64_t id; pid_t tid; uint32_t buf, len; };
   std::vector<Waiting> waiting;
   bool i2cOpen[I2C_FDS] = {};
   const auto send = [&](const unsigned char* resp) {
      if (ioctl(listener, SECCOMP_IOCTL_NOTIF_SEND, resp) < 0 && errno != ENOENT && !failed) {
         failed = true; // ENOENT: the caller has gone (a signal); anything else is worth one line
         Log("node bus model: answering a call failed: %s", strerror(errno));
      }
   };
   // a descriptor of this helper's placed in the game at a number of its choosing, as the call's result
   const auto place = [&](uint64_t id, const char* path, int number) {
      const int fd = open(path, O_RDWR | O_NOCTTY);
      seccomp_notif_addfd add = {};
      add.id = id;
      add.srcfd = (uint32_t)fd;
      add.flags = SECCOMP_ADDFD_FLAG_SETFD;
      add.newfd = (uint32_t)number;
      const int got = fd < 0 ? -1 : ioctl(listener, SECCOMP_IOCTL_NOTIF_ADDFD, &add);
      const int e = errno;
      if (fd >= 0)
         close(fd);
      errno = e;
      return got == number;
   };
   ProjectorAlign projector;
   uint64_t vpmuStoreDue = 0;
   if (g_vpmuModel)
      VpmuStoreLoad();
   if (g_devices) {
      StoreLoad(dev);
      dev->on_store_written = [&watch, dev] {
         watch.storeWrites++;
         StoreSave(dev);
      };
   }
   while (!g_busStop) {
      uint64_t now = MonoNs(), wake = now + 100000000ull;
      for (size_t i = 0; i < held.size();) {
         if (held[i].due <= now) {
            send(held[i].resp.data());
            held.erase(held.begin() + (long)i);
         }
         else
            wake = std::min(wake, held[i++].due);
      }
      if (vpmuStoreDue && now >= vpmuStoreDue) {
         vpmuStoreDue = 0;
         VpmuStoreSave(false);
      }
      for (size_t i = 0; i < waiting.size();) {
         if (waiting[i].due > now) {
            wake = std::min(wake, waiting[i++].due);
            continue;
         }
         uint64_t waitNs = 0;
         const long got = g_vpmuModel->bus_read(waiting[i].tid, waiting[i].buf, waiting[i].len, now, waitNs);
         if (got == spike2_vpmu::WAIT) {
            waiting[i].due = now + std::max<uint64_t>(waitNs > now ? waitNs - now : waitNs, 50000);
            wake = std::min(wake, waiting[i++].due);
            continue;
         }
         std::vector<unsigned char> resp(respBuf.size(), 0);
         seccomp_notif_resp& wr = *reinterpret_cast<seccomp_notif_resp*>(resp.data());
         wr.id = waiting[i].id;
         if (got < 0)
            wr.error = (int32_t)got;
         else
            wr.val = got;
         send(resp.data());
         waiting.erase(waiting.begin() + (long)i);
      }
      now = MonoNs();
      const uint64_t wait = wake > now ? wake - now : 0;
      const timespec timeout = { time_t(wait / 1000000000ull), long(wait % 1000000000ull) };
      pollfd pf = { listener, POLLIN, 0 };
      if (ppoll(&pf, 1, &timeout, nullptr) <= 0) {
         watch.Report(dev);
         continue;
      }
      if (pf.revents & (POLLHUP | POLLERR)) // every task under the filter has gone
         break;
      std::fill(reqBuf.begin(), reqBuf.end(), 0);
      if (ioctl(listener, SECCOMP_IOCTL_NOTIF_RECV, reqBuf.data()) < 0)
         continue;
      const seccomp_notif& n = *reinterpret_cast<const seccomp_notif*>(reqBuf.data());
      std::fill(respBuf.begin(), respBuf.end(), 0);
      seccomp_notif_resp& r = *reinterpret_cast<seccomp_notif_resp*>(respBuf.data());
      r.id = n.id;
      uint64_t holdNs = 0;
      const uint32_t a0 = (uint32_t)n.data.args[0], a1 = (uint32_t)n.data.args[1], a2 = (uint32_t)n.data.args[2];
      const pid_t tid = (pid_t)n.pid;
      if (opened && feed.table.empty() && Now() >= nextSearch && game) {
         const double t = Now();
         uint32_t base = 0;
         if (FindSwitchTable(game, feed.table, base)) {
            int boards[16] = {}, high = 0;
            for (size_t id = 1; id < feed.table.size(); id++) {
               boards[feed.table[id].node & 15]++;
               high += feed.table[id].restHigh ? 1 : 0;
            }
            string per;
            for (int b = 0; b < 16; b++)
               if (boards[b])
                  per += ' ' + std::to_string(b) + ':' + std::to_string(boards[b]);
            Log("node bus model: switch table at 0x%08x, %zu switches (board:count%s), %d rest high; search took %.0f ms",
               base, feed.table.size() - 1, per.c_str(), high, (Now() - t) * 1000);
            WriteSwitchFile(feed.table);
         }
         nextSearch = Now() + 1.0;
      }
      if (!feed.table.empty() && Now() >= nextConfig) {
         nextConfig = Now() + 1.0;
         projector.Tick(game);
         int changed = 0;
         for (size_t id = 1; id < feed.table.size(); id++)
            changed += ReadSwitchConfig(game, feed.table[id]) ? 1 : 0;
         if (changed) {
            feed.first = true; // every input again, at its new level
            int high = 0;
            for (size_t id = 1; id < feed.table.size(); id++)
               high += feed.table[id].restHigh ? 1 : 0;
            Log("node bus model: %d switches changed their configuration, %d rest high now", changed, high);
            WriteSwitchFile(feed.table);
         }
      }
      feed.Apply(dev);
      if (g_vpmuModel) // the coils its boards run by a rule of their own: no command of the game's says so
         dev->published().board_runs(uint32_t(MonoNs() / 1000000u),
            [](uint8_t node, uint8_t coil, uint32_t ahead) { return g_vpmuModel->coil_level(node, coil, MonoNs() + ahead * 1000000ull); },
            [](unsigned node, unsigned coil, bool on) {
               static int said = 0;
               if (said++ < 60)
                  Log("node bus model: coil %u of board %u %s", coil, node, on ? "fired by the board's own rule" : "let go");
            });
      if (g_vpmuModel && MonoNs() >= nextMechNs) {
         nextMechNs = MonoNs() + 20000000ull;
         // VPMU's mechs under VPMU's own numbers (0 on), which a table written for VPMU asks for: GetMech(n)
         int16_t at[spike2_padled::VPMU_MECHS] = {};
         unsigned count = 0;
         bool moving = false;
         while (count < spike2_padled::VPMU_MECHS && g_vpmuModel->mech(count, at[count], moving, MonoNs()))
            count++;
         for (unsigned i = 0; i < count; i++)
            dev->published().vpmu_mech(i, count, at[i]);
         // a servo's drive is its setpoint, not a pulse: its level as the board has it
         if (servos.empty())
            servos = g_vpmuModel->servos();
         for (const auto& s : servos)
            dev->published().servo(s.first, s.second, g_vpmuModel->coil_level(s.first, s.second, MonoNs()));
         // the map's "mech <n> stepper <node> <k>": VPMU's mech n, where the library reads that place
         for (const VpmuMech& v : vpmuMechs) {
            int16_t pos = 0;
            if (g_vpmuModel->mech(v.n, pos, moving, MonoNs()))
               dev->published().stepper(v.node, v.k, pos);
         }
      }
      if (!feed.table.empty() && Now() >= nextInputs) { // the boards' input bytes, to set beside the shim's answers
         nextInputs = Now() + 30;
         string all;
         for (const spike2_devices::board& b : dev->boards()) {
            char text[40];
            const uint8_t* const in = dev->inputs(b.node);
            snprintf(text, sizeof(text), " %d=%02x%02x%02x%02x%02x%02x%02x%02x", (int)b.node, in[0], in[1], in[2], in[3], in[4], in[5], in[6], in[7]);
            all += text;
         }
         Log("node bus model: board inputs%s", all.c_str());
      }
      if (n.data.nr == 5 || n.data.nr == 322) { // open(path, ...), openat(dir, path, ...)
         watch.opens++;
         string path;
         r.flags = SECCOMP_USER_NOTIF_FLAG_CONTINUE; // every other file is the kernel's business
         const bool named = GameString(tid, n.data.nr == 5 ? a0 : a1, path);
         if (named && g_devices && path.find("/dev/spidev") != string::npos) {
            r.flags = 0;
            if (place(n.id, "/dev/null", SPI_FD)) {
               r.val = SPI_FD;
               Log("CPU board model: the game opened %s (descriptor %d)", path.c_str(), SPI_FD);
            }
            else {
               r.error = -EIO;
               Log("CPU board model: the SPI descriptor could not be placed: %s", strerror(errno));
            }
         }
         else if (named && g_devices && path.find("/dev/i2c") != string::npos) {
            int slot = 0;
            while (slot < I2C_FDS && i2cOpen[slot])
               slot++;
            r.flags = 0;
            if (slot < I2C_FDS && place(n.id, "/dev/null", I2C_FD + slot)) {
               i2cOpen[slot] = true;
               r.val = I2C_FD + slot;
               if (!watch.i2cOpens++)
                  Log("CPU board model: the game opened %s (descriptor %d)", path.c_str(), I2C_FD + slot);
            }
            else {
               r.error = slot < I2C_FDS ? -EIO : -EMFILE;
               Log("CPU board model: an I2C descriptor could not be placed: %s", slot < I2C_FDS ? strerror(errno) : "all of them are open");
            }
         }
         else if (named && path == "/dev/ttymxc1") {
            const bool got = place(n.id, slave.c_str(), BUS_FD);
            const int e = errno;
            r.flags = 0;
            if (got) {
               r.val = BUS_FD;
               if (!opened)
                  Log("node bus model: the game opened the bus (descriptor %d)", BUS_FD);
               opened = true;
               // any thread of the game names its memory; the table search starts a little later
               game = tid;
               nextSearch = Now() + 2.0 + g_tableWait;
            }
            else {
               r.error = -EIO;
               Log("node bus model: the bus descriptor could not be placed: %s", strerror(e));
            }
         }
      }
      else if (n.data.nr == 4) { // write(BUS_FD, buf, len)
         const size_t len = std::min<size_t>(a2, sizeof(data));
         if (GameRead(tid, a1, data, len)) {
            dev->bus_write(data, len, MonoNs());
            watch.bytesIn += len;
            r.val = (int64_t)len;
            if (g_vpmuModel) { // VPMU's model answers; this one has read the frame for what it publishes
               unsigned char drop[256];
               while (dev->bus_read(drop, sizeof(drop)) > 0) { }
               const long wrote = g_vpmuModel->bus_write(tid, a1, (uint32_t)len, MonoNs());
               if (wrote < 0) {
                  r.val = 0;
                  r.error = (int32_t)wrote;
               }
               else
                  r.val = wrote;
            }
         }
         else
            r.error = -EFAULT;
         watch.calls++;
      }
      else if (n.data.nr == 3 && g_vpmuModel) { // read(BUS_FD): VPMU's model, with the game's own read timing
         termios tio = {};
         if (g_busMaster >= 0 && tcgetattr(g_busMaster, &tio) == 0)
            g_vpmuModel->set_read_timing(tio.c_cc[VMIN], tio.c_cc[VTIME]);
         uint64_t waitNs = 0;
         const long got = g_vpmuModel->bus_read(tid, a1, (uint32_t)std::min<uint64_t>(a2, 4096), MonoNs(), waitNs);
         watch.calls++;
         if (got == spike2_vpmu::WAIT) { // nothing yet: the caller stays in its read, asked again when the model says
            waiting.push_back({ MonoNs() + std::max<uint64_t>(waitNs > MonoNs() ? waitNs - MonoNs() : waitNs, 50000), n.id, tid, a1, (uint32_t)std::min<uint64_t>(a2, 4096) });
            watch.Report(dev);
            continue;
         }
         if (got < 0)
            r.error = (int32_t)got;
         else {
            r.val = got;
            watch.bytesOut += (unsigned long long)got;
         }
      }
      else if (n.data.nr == 3) { // read(BUS_FD, buf, len): what the boards answered, at once; nothing when no board did
         const size_t len = dev->bus_read(data, std::min<size_t>(a2, sizeof(data)));
         if (GameWrite(tid, a1, data, len)) {
            watch.bytesOut += len;
            r.val = (int64_t)len;
         }
         else
            r.error = -EFAULT;
         watch.calls++;
      }
      else if (n.data.nr == 6 && g_devices) { // close(fd): the kernel's to do; an I2C number is free again
         if ((int)a0 >= I2C_FD && (int)a0 <= DEV_FD_LAST) {
            i2cOpen[(int)a0 - I2C_FD] = false;
            if (g_vpmuModel)
               g_vpmuModel->i2c_closed((int)a0 - I2C_FD);
         }
         r.flags = SECCOMP_USER_NOTIF_FLAG_CONTINUE;
      }
      else if (n.data.nr == 54 && g_vpmuModel && (int)a0 >= SPI_FD && (int)a0 <= DEV_FD_LAST) {
         // model=vpmu: the CPU board's SPI and I2C are VPMU's model's too
         const int slot = (int)a0 == SPI_FD ? -1 : (int)a0 - I2C_FD;
         uint64_t hold = 0;
         const long got = g_vpmuModel->cpu_ioctl(slot, tid, a1, a2, MonoNs(), hold);
         (slot < 0 ? watch.spiCalls : watch.i2cCalls)++;
         if (got < 0)
            r.error = (int32_t)got;
         else
            r.val = got;
         holdNs = hold;
         if (slot >= 0 && got >= 0 && vpmuStoreDue == 0)
            vpmuStoreDue = MonoNs() + 1000000000ull; // a store write is saved within a second
      }
      else if (n.data.nr == 54 && g_devices && (int)a0 == SPI_FD) { // ioctl(SPI_FD, SPI_IOC_MESSAGE(n), transfers)
         watch.spiCalls++;
         if (((a1 >> 8) & 0xffu) == 0x6b && (a1 & 0xffu) == 0 && ((a1 >> 16) & 0x3fffu) >= 32 && a2) {
            // struct spi_ioc_transfer, 32 bytes: [tx, u64][rx, u64][len, u32] ...
            const uint32_t msgs = std::min<uint32_t>(((a1 >> 16) & 0x3fffu) / 32, 8);
            unsigned char xfer[8 * 32];
            if (GameRead(tid, a2, xfer, msgs * 32)) {
               for (uint32_t k = 0; k < msgs; k++) {
                  uint32_t tx, rx, len;
                  memcpy(&tx, xfer + k * 32, 4);
                  memcpy(&rx, xfer + k * 32 + 8, 4);
                  memcpy(&len, xfer + k * 32 + 16, 4);
                  if (!rx || !len)
                     continue;
                  len = std::min<uint32_t>(len, 8); // the cabinet word is all there is to read
                  uint8_t out[8] = {}, in[8] = {};
                  if (tx)
                     GameRead(tid, tx, out, len);
                  dev->spi_transfer(out, in, len);
                  if (!GameWrite(tid, rx, in, len))
                     r.error = -EFAULT;
               }
               holdNs = SPI_TRANSFER_NS;
            }
            else
               r.error = -EFAULT;
         } // mode, word size, speed: accepted
      }
      else if (n.data.nr == 54 && g_devices) { // ioctl on an I2C descriptor
         watch.i2cCalls++;
         if (a1 == 0x0705 && a2) { // I2C_FUNCS: plain I2C, the SMBus byte and word calls
            const uint32_t funcs = 0x0001 | 0x00080000 | 0x00200000 | 0x03000000;
            if (!GameWrite(tid, a2, &funcs, 4))
               r.error = -EFAULT;
         }
         else if (a1 == 0x0707 && a2) { // I2C_RDWR: struct i2c_rdwr_ioctl_data [msgs][nmsgs], struct i2c_msg [addr, u16][flags, u16][len, u16][buf] in 12 bytes
            uint32_t rdwr[2] = {};
            if (GameRead(tid, a2, rdwr, 8) && rdwr[1] <= 42) {
               uint32_t bytes = 0;
               for (uint32_t i = 0; i < rdwr[1] && !r.error; i++) {
                  unsigned char m[12];
                  if (!GameRead(tid, rdwr[0] + i * 12, m, 12)) {
                     r.error = -EFAULT;
                     break;
                  }
                  uint16_t addr, flags, len;
                  uint32_t buf;
                  memcpy(&addr, m, 2);
                  memcpy(&flags, m + 2, 2);
                  memcpy(&len, m + 4, 2);
                  memcpy(&buf, m + 8, 4);
                  std::vector<uint8_t> b(len);
                  if (flags & 1) { // I2C_M_RD
                     dev->i2c_message(addr, true, b.data(), len);
                     if (!GameWrite(tid, buf, b.data(), len))
                        r.error = -EFAULT;
                  }
                  else if (GameRead(tid, buf, b.data(), len))
                     dev->i2c_message(addr, false, b.data(), len);
                  else
                     r.error = -EFAULT;
                  bytes += len + 2u;
               }
               if (!r.error)
                  r.val = rdwr[1];
               holdNs = I2C_BYTE_NS * bytes;
            }
            else
               r.error = -EFAULT;
         } // I2C_SLAVE and the SMBus calls of the slave at 0x5b: accepted, nothing to hand back
      }
      else
         r.flags = SECCOMP_USER_NOTIF_FLAG_CONTINUE;
      if (holdNs) {
         held.push_back({ MonoNs() + holdNs, respBuf });
         watch.heldMost = std::max<unsigned long long>(watch.heldMost, held.size());
      }
      else
         send(respBuf.data());
      watch.Report(dev);
   }
   for (const Held& h : held) // nobody is left waiting in a call
      send(h.resp.data());
   if (g_vpmuModel)
      VpmuStoreSave(true);
   dev->on_store_written = nullptr; // these name this thread's own objects
   dev->mechanisms().on_switch = nullptr;
   dev->mechanisms().switch_id = nullptr;
   close(listener);
}

// ---- the game -----------------------------------------------------------------------------------

// Read the title's image.bin through once, in order. The game maps nearly all of its 1.3 GB and faults it in
// at random; from a cold page cache on the USB drive's FUSE exFAT that took its boot from 13 s to 86 s
// (node boards identified, 4kp, first launch after a reboot, 2026-11-26).
static void Prefetch()
{
   const string path = TreePath() + "/image.bin";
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
   int notifySock = -1;                // model=bus: where the child sends the filter's listener
   std::vector<sock_filter> filter;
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
   if (p.notifySock >= 0) {
      // the filter, and its listener to the helper. From here every 32-bit call of this process is
      // judged by it; this code and the exec are 64-bit and pass
      sock_fprog prog = { (unsigned short)p.filter.size(), const_cast<sock_filter*>(p.filter.data()) };
      if (prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0)
         fail("no_new_privs");
      const int listener = (int)syscall(SYS_seccomp, SECCOMP_SET_MODE_FILTER, SECCOMP_FILTER_FLAG_NEW_LISTENER, &prog);
      if (listener < 0)
         fail("seccomp");
      char byte = 0;
      iovec iov = { &byte, 1 };
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
      msghdr msg = {};
      msg.msg_iov = &iov;
      msg.msg_iovlen = 1;
      msg.msg_control = control;
      msg.msg_controllen = sizeof(control);
      cmsghdr* const c = CMSG_FIRSTHDR(&msg);
      c->cmsg_level = SOL_SOCKET;
      c->cmsg_type = SCM_RIGHTS;
      c->cmsg_len = CMSG_LEN(sizeof(int));
      memcpy(CMSG_DATA(c), &listener, sizeof(int));
      if (sendmsg(p.notifySock, &msg, 0) < 0)
         fail("send the listener");
      close(listener);
      close(p.notifySock);
   }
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

int spike2_setup_main(int argc, char** argv); // spike2_setup.cpp

int main(int argc, char** argv)
{
   // "setup <roms dir> [keep]": a card image in a table's roms folder becomes its set (spike2_setup.cpp)
   if (argc >= 3 && (!strcmp(argv[1], "setup") || !strcmp(argv[1], "devtab") || !strcmp(argv[1], "padmap")))
      return spike2_setup_main(argc, argv);
   if (argc < 4) {
      fprintf(stderr, "usage: spike2-run <title> <dir> <stage dir> [nopcm]\n");
      return 2;
   }
   g_title = argv[1];
   g_base = argv[2];
   g_stage = argv[3];
   {
      // the game's bus and device descriptors are placed at BUS_FD and above: the limit must allow the numbers
      rlimit lim {};
      if (getrlimit(RLIMIT_NOFILE, &lim) == 0 && lim.rlim_cur < 1024 && lim.rlim_max >= 1024) {
         lim.rlim_cur = 1024;
         setrlimit(RLIMIT_NOFILE, &lim);
      }
   }
   bool nopcm = false; // the host reads the game's PCM pipe itself
   bool modelBus = false, modelPty = false, pollChanged = false;
   bool said = false; // an argument or a conf line names the model, the shim, the sound or the video path
   string shimFile;
   string pcmOut;          // pcmout=<file>: what this helper drains from the PCM pipe is kept (a test aid; not with nopcm)
   bool cardSound = false; // sound=card: the game's own libasound and this helper as its clock (Phase 3)
   bool cardVideo = false; // video=card: the game's own GStreamer with our vpudec element (Phase 3)
   double seconds = 0, saveEvery = -1; // saveEvery: save=<s> or the conf's HELPER_SAVE, else a minute
   for (int i = 4; i < argc; i++) {
      nopcm |= !strcmp(argv[i], "nopcm");
      said |= !strncmp(argv[i], "model=", 6) || !strncmp(argv[i], "shim=", 5) || !strncmp(argv[i], "sound=", 6) || !strncmp(argv[i], "video=", 6);
      if (!strncmp(argv[i], "model=", 6)) {
         g_vpmu = strstr(argv[i] + 6, "vpmu") != nullptr;
         g_devices = g_vpmu || strstr(argv[i] + 6, "dev") != nullptr;
         modelBus = g_devices || strstr(argv[i] + 6, "bus") != nullptr;
         modelPty = strstr(argv[i] + 6, "pty") != nullptr;
         pollChanged = strstr(argv[i] + 6, "changed") != nullptr;
      }
      if (!strncmp(argv[i], "shim=", 5))
         shimFile = argv[i] + 5;
      cardSound |= !strcmp(argv[i], "sound=card");
      cardVideo |= !strcmp(argv[i], "video=card");
      if (!strncmp(argv[i], "pcmout=", 7))
         pcmOut = argv[i] + 7;
      if (!strncmp(argv[i], "tablewait=", 10))
         g_tableWait = atof(argv[i] + 10);
      if (!strncmp(argv[i], "save=", 5))
         saveEvery = atof(argv[i] + 5);
      if (!strncmp(argv[i], "seconds=", 8))
         seconds = atof(argv[i] + 8);
      if (!strncmp(argv[i], "set=", 4))
         g_set = argv[i] + 4;
   }
   const auto env = [](const char* name) { const char* const v = getenv(name); return string(v ? v : ""); };
   g_lcd = env("S2_LCD_OUTPUT");
   g_cart = env("S2_CART_DIR");
   g_wl = env("S2_WAYLAND_DISPLAY");
   g_rt = env("S2_XDG_RUNTIME_DIR");
   {
      char self[4096] = {};
      const ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);
      const string exe(self, n > 0 ? size_t(n) : 0);
      if (const size_t slash = exe.rfind('/'); slash != string::npos)
         g_res = exe.substr(0, slash) + "/spike2";
   }
   g_t0 = std::chrono::steady_clock::now();
   MakeDirs(LogDir());
   MakeDirs(Up(SavedPath()));
   LogOpen(LogDir() + '/' + LogName() + "-helper.log");

   struct sigaction sa = {};
   sa.sa_handler = OnTerm;
   sigaction(SIGTERM, &sa, nullptr);
   sigaction(SIGINT, &sa, nullptr);
   Log("title %s, base %s, stage %s, uid %d (spike2-run)", g_title.c_str(), g_base.c_str(), g_stage.c_str(), (int)getuid());
   if (!g_set.empty())
      Log("set %s: the game folder %s, the OS stage %s, saved data %s", g_set.c_str(), TreePath().c_str(), OsTarPath().c_str(), SavedPath().c_str());
   std::thread(Prefetch).detach();
   Prepare();
   std::map<string, string> extra = ConfEnv();
   // A title can opt into the device model from its own folder (<title>.conf: HELPER_MODEL=bus and
   // HELPER_SHIM=<a file in that folder>, the shim that leaves the node bus alone), so that no cart
   // and no library has to change while the model is being proven. Arguments win.
   for (const char* const key : { "PAD_HELPER_MODEL", "PAD_HELPER_SHIM", "PAD_HELPER_SOUND", "PAD_HELPER_VIDEO" })
      said |= extra.count(key) != 0;
   if (const auto it = extra.find("PAD_HELPER_MODEL"); it != extra.end()) {
      if (!modelBus && !modelPty) {
         g_vpmu = it->second.find("vpmu") != string::npos;
         g_devices = g_vpmu || it->second.find("dev") != string::npos;
         modelBus = g_devices || it->second.find("bus") != string::npos;
         modelPty = it->second.find("pty") != string::npos;
         pollChanged = it->second.find("changed") != string::npos;
      }
      extra.erase(it);
   }
   if (const auto it = extra.find("PAD_HELPER_SHIM"); it != extra.end()) {
      if (shimFile.empty() && !it->second.empty())
         shimFile = g_base + '/' + it->second;
      extra.erase(it);
   }
   if (const auto it = extra.find("PAD_HELPER_SOUND"); it != extra.end()) {
      cardSound |= it->second == "card";
      extra.erase(it);
   }
   if (const auto it = extra.find("PAD_HELPER_VIDEO"); it != extra.end()) {
      cardVideo |= it->second == "card";
      extra.erase(it);
   }
   if (const auto it = extra.find("PAD_HELPER_ALIGN"); it != extra.end()) {
      g_align = it->second != "0";
      extra.erase(it);
   }
   if (const auto it = extra.find("PAD_HELPER_SAVE"); it != extra.end()) {
      if (saveEvery < 0)
         saveEvery = atof(it->second.c_str());
      extra.erase(it);
   }
   if (saveEvery < 0)
      saveEvery = 60;
   // Nothing said: the fork's own path, when its two plug-ins are there (a cart without them, or a helper
   // run from a build folder, keeps PAD's shim and says so)
   if (!said) {
      const bool snd = !Res(kSoundPlugin).empty(), vdo = !Res(kVideoPlugin).empty();
      if (snd && vdo) {
         g_vpmu = g_devices = modelBus = cardSound = cardVideo = true;
         shimFile = "none";
         Log("no model, shim, sound or video named: the default, model=vpmu shim=none sound=card video=card");
      }
      else
         Log("no model, shim, sound or video named, and no %s beside the title or in %s: PAD's shim answers the machine",
            !snd ? kSoundPlugin : kVideoPlugin, g_res.c_str());
   }
   // shim=none (HELPER_SHIM=none): nothing is preloaded into the game. It wants model=dev, sound=card and
   // video=card, or the game's calls go to devices that are not there.
   const bool noShim = shimFile == "none" || shimFile == g_base + "/none";
   if (noShim)
      Log("shim for this run: none, nothing is preloaded into the game");
   else if (!shimFile.empty()) {
      const bool ok = CopyFile(shimFile, g_stage + "/lib/hwshim.so");
      Log("shim for this run: %s%s", shimFile.c_str(), ok ? "" : " (COULD NOT BE COPIED)");
      if (!ok && (modelBus || modelPty)) {
         Log("node bus: the stage's own shim answers it, the device model is not used");
         modelBus = modelPty = g_devices = false;
      }
   }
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
      // video=card: PAD's video host has no reader (its ring is filled for the stub this run's shim lacks)
      vid = cardVideo ? 0 : StartVid();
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
   // sound=card needs a shim without PAD's ALSA stub (shim= / HELPER_SHIM): with the stub in, the game never
   // reaches the library and the pipes made here stay empty.
   CardSound cardSnd;
   if (cardSound && !pcmOut.empty() && !nopcm)
      cardSnd.centreOut = fopen((pcmOut + ".center").c_str(), "wb");
   if (cardSound && !StartCardSound(cardSnd, Res(kSoundPlugin)))
      Log("sound: the card's library is not set up; a shim without the ALSA stub will play nothing");
   CardVideo cardVid;
   if (cardVideo && !StartCardVideo(cardVid, Res(kVideoPlugin)))
      Log("video: the card's GStreamer is not set up; a shim without the GStreamer stubs will show no clip");

   // the node bus: a pty the shim opens as /dev/ttymxc1 and answers itself
   const int master = posix_openpt(O_RDWR | O_NOCTTY);
   char slave[128] = {};
   if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0 || ptsname_r(master, slave, sizeof(slave)) != 0) {
      Log("no pty for the node bus: %s", strerror(errno));
      return 1;
   }
   chmod(slave, 0666);
   fcntl(master, F_SETFL, O_NONBLOCK);
   // model=bus: the game's bytes must cross the pty as they are from its first write on (a pty starts
   // cooked: it would echo, wait for a line end and turn the bridge command 0a into 0d 0a)
   static spike2_devices dev;
   std::thread busThread;
   if ((modelBus || modelPty) && BusBoards(dev, extra)) {
      const int s = open(slave, O_RDWR | O_NOCTTY);
      termios tio = {};
      if (s >= 0 && tcgetattr(s, &tio) == 0) {
         cfmakeraw(&tio);
         tio.c_cc[VMIN] = 0;
         tio.c_cc[VTIME] = 0;
         tcsetattr(s, TCSANOW, &tio);
      }
      if (s >= 0)
         close(s);
      if (pollChanged)
         dev.set_poll_mode(spike2_devices::poll_mode::changed);
      // what the boards are told (LED levels, coils, coil rules) goes into the block the library reads:
      // written here now, where PAD's shim wrote it from inside the game
      {
         const string path = g_stage + "/dump/padled";
         const int fd = open(path.c_str(), O_RDWR);
         void* const m = fd >= 0 ? mmap(nullptr, spike2_padled::BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
         if (fd >= 0)
            close(fd);
         if (m != MAP_FAILED)
            dev.published().attach(static_cast<spike2_padled*>(m));
         else
            Log("node bus model: %s could not be mapped (%s): lights and coils are not published", path.c_str(), strerror(errno));
      }
      Log("node bus: answered here by the device model, %s (%s)", modelBus ? "its calls trapped" : "over the pty",
         pollChanged ? "a poll names a board whose inputs changed" : "a poll names every board in turn");
      if (g_vpmu && modelBus) {
         static spike2_vpmu vpmu;
         string why;
         g_busMaster = master;
         if (vpmu.start(TreePath() + "/game", TreePath(), g_fitted, [](const string& s) { Log("VPMU's model: %s", s.c_str()); }, why)) {
            g_vpmuModel = &vpmu;
            dev.published().set_vpmu_boards();
            // this model's mechanisms stand still: the boards' are VPMU's
            dev.mechanisms().cfg.motors = dev.mechanisms().cfg.steppers = dev.mechanisms().cfg.coil_motors = false;
            Log("node bus: model=vpmu, the boards are VPMU's device model (fitted boards %08x); this model only reads the frames for what it publishes", g_fitted);
         }
         else {
            g_vpmu = false;
            Log("node bus: VPMU's model did not start (%s): this model answers", why.c_str());
         }
      }
      if (modelPty)
         busThread = std::thread(BusThread, master, &dev);
   }
   else
      modelBus = modelPty = false;

   // everything the child needs, made before the fork
   ChildPlan plan;
   plan.uidMap = "0 " + std::to_string((int)getuid()) + " 1";
   plan.gidMap = "0 " + std::to_string((int)getgid()) + " 1";
   plan.treeSrc = TreePath();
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
   if (noShim)
      genv.erase("LD_PRELOAD");
   std::vector<string> envStrings;
   for (const auto& [k, v] : genv)
      envStrings.push_back(k + '=' + v);
   for (const string& e : envStrings)
      plan.envp.push_back(const_cast<char*>(e.c_str()));
   plan.envp.push_back(nullptr);

   int notify[2] = { -1, -1 };
   if (modelBus && socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, notify) == 0) {
      plan.notifySock = notify[1];
      plan.filter = BusFilter();
   }
   else if (modelBus) {
      Log("no socket pair for the listener: %s", strerror(errno));
      return 1;
   }
   pid_t pid = fork();
   if (pid == 0)
      Child(plan);
   if (modelBus) {
      close(notify[1]);
      int listener = -1;
      char byte = 0;
      iovec iov = { &byte, 1 };
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
      msghdr msg = {};
      msg.msg_iov = &iov;
      msg.msg_iovlen = 1;
      msg.msg_control = control;
      msg.msg_controllen = sizeof(control);
      pollfd pf = { notify[0], POLLIN, 0 };
      if (pid > 0 && poll(&pf, 1, 10000) > 0 && recvmsg(notify[0], &msg, 0) == 1)
         for (cmsghdr* c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c))
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS)
               memcpy(&listener, CMSG_DATA(c), sizeof(int));
      close(notify[0]);
      if (listener < 0) {
         Log("the game's system call filter gave no listener: stopping");
         if (pid > 0)
            kill(-pid, SIGKILL);
         return 1;
      }
      busThread = std::thread(NotifyThread, listener, string(slave), &dev);
   }
   if (pid < 0) {
      Log("fork: %s", strerror(errno));
      pid = 0;
   }
   else
      Log("game started, pid %d", (int)pid);
   std::thread saveThread;
   if (pid && saveEvery > 0)
      saveThread = std::thread(SaveWatch, std::max(saveEvery, 10.0));
   long long pcm = 0;
   FILE* const pcmFile = (afd >= 0 && !pcmOut.empty()) ? fopen(pcmOut.c_str(), "wb") : nullptr;
   double last = Now();
   std::vector<char> buf(65536);
   while (!g_stop && pid) {
      Sleep(0.02);
      for (ssize_t n; afd >= 0 && (n = read(afd, buf.data(), buf.size())) > 0;) {
         pcm += n;
         if (pcmFile)
            fwrite(buf.data(), 1, (size_t)n, pcmFile);
      }
      while (!modelPty && read(master, buf.data(), 4096) > 0) { }
      if (seconds > 0 && Now() >= seconds) {
         Log("the run's %.0f s are over", seconds);
         break;
      }
      int status = 0;
      if (Exited(pid, &status)) {
         Log("the game exited by itself, status %d", WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status));
         pid = 0;
         break;
      }
      if (Now() - last >= 30) {
         last = Now();
         if (cardSnd.thread.joinable())
            Log("alive, sound: %lld bytes passed on, %lld not taken, %lld of the cabinet speaker's", cardSnd.played.load(), cardSnd.dropped.load(),
               cardSnd.centre.load());
         else
            Log("alive, %lld PCM bytes so far", pcm);
      }
   }
   if (pid) {
      kill(-pid, SIGKILL);
      while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR) { }
      Log("game stopped");
   }
   StopCardSound(cardSnd);
   StopCardVideo(cardVid);
   if (pcmFile) {
      fclose(pcmFile);
      Log("PCM pipe: %lld bytes kept in %s", pcm, pcmOut.c_str());
   }
   if (busThread.joinable()) {
      g_busStop = true;
      busThread.join();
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
   if (saveThread.joinable()) {
      g_saveStop = true;
      saveThread.join();
   }
   SaveData(" at the run's end");
   for (const char* const name : { "game", "host", "vid", "vpudec" }) // vpudec: our element's own log (video=card)
      CopyFile(g_stage + "/dump/" + name + ".log", LogDir() + '/' + LogName() + '-' + name + ".log");
   RemoveAll(g_stage); // give the RAM back
   Log("done");
   return 0;
}
