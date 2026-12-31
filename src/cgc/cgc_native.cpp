// license:BSD-3-Clause

/* The Chicago Gaming subsystem, native form: the functions src/wpc/cgcpf.c, cgcwpc.c, cgccc.c and cgctotan.c call (cgc_public.h),
   answered from the block shared with the helper process that runs the game program (cgc_run.cpp, cgc_native.h).

   VPMU, where the driver and the board model come from, emulates the ARM the program is for and implements
   these functions in cgc_pinmame.cpp. Here the program runs as the native process it is, at the time of the
   wall clock: pf_pinmame_run() and its like have nothing to run, and what the host is late with is late for the game. */

#include "cgc_cc_board.h"
#include "cgc_native.h"
#include "cgc_fh2_shared.h"
#include "cgc_pf_program.h"
#include "cgc_public.h"
#include "cgc_native_public.h"
#include "cgc_unpack.h"
#include "cgc_installer.h"

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

namespace {

using std::string;

void (*g_log_sink)(const char *line);

void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
void say(const char *format, ...)
{
	char line[1400];
	va_list ap;
	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (g_log_sink) g_log_sink(line);
}

// The machine at rest: empty, the coin door shut (VPMU's pf_rest; the helper starts its board the same way)
const int pf_rest[] = { 0, 5, 6, 7, 8, 9, 10, 28, 32, 33, 34, 35, 67 };

struct machine
{
	cgc_native_block *block = nullptr;
	pid_t helper = 0;
	const pf_program *program = nullptr;
	string ended;        // why the helper ended, once it has
	string names[PF_SWITCHES];
	// the WPC remakes: how far emuio's copies are handed out (next_watch), and the picture's band (looked_at)
	uint32_t watch_tail = 0, watch_low = 0, watch_looks = 0;
	unsigned char watch[cgc_native_block::WATCH_SIZE] = {};
	unsigned char *dumb = nullptr;
	uint32_t pictures = 0, shown = 0;
	cgc_native_block::shown picture = {};
	std::vector<unsigned char> band;
	// Cactus Canyon: the board its packets are run through again, for the outputs' histories, and the time not yet looked at
	std::unique_ptr<cgc_cc_board> cc;
	int cycles = 0;
	uint32_t pulses[FH2_DRIVERS] = {};      // FunHouse 2.0: each driver's as the last look had them
	const cgc_fh2_shared *lcds() const { return reinterpret_cast<const cgc_fh2_shared *>(dumb); }
};

machine g;
string g_error; // why the last machine did not start, or stopped by itself (cgc_native_error)
std::atomic<int> g_starting;       // the host's setup progress (cgc_native_loading): 1 unpacking, 2 starting
std::atomic<uint32_t> g_unpacked, g_unpack_all; // MB
std::atomic<bool> g_installer;     // what is unpacked is the maker's installer
unsigned char g_wpc_matrix[8], g_wpc_system[2];  // the remakes' switches, kept for the next start
unsigned char g_cc_contacts[CC_SWITCHES];         // Cactus Canyon's
unsigned char g_totan_closed[TOTAN_SWITCHES];     // Arabian Nights'
unsigned char g_fh2_closed[FH2_SWITCHES];         // FunHouse 2.0's and Whirlwind's, by roster number - 1
std::atomic<bool> g_over;     // the machine ended by itself: its outputs are off, whatever the block last said
std::mutex g_switches;
std::mutex g_lock; // the machine coming and going against a memory read on another thread

std::vector<pid_t> g_ending; // helpers told to end; no thread waits for them (the host may unload this library)

void reap_ended()
{
	for (auto it = g_ending.begin(); it != g_ending.end();)
		it = waitpid(*it, nullptr, WNOHANG) != 0 ? g_ending.erase(it) : it + 1;
}

// cgc-run, beside this library
string helper_path()
{
	Dl_info info = {};
	if (!dladdr(reinterpret_cast<const void *>(&pf_pinmame_start), &info) || !info.dli_fname) return string();
	const string path = info.dli_fname;
	const size_t slash = path.find_last_of('/');
	return (slash == string::npos ? string(".") : path.substr(0, slash)) + "/cgc-run";
}

// The helper's log: <table>/pinmame/cgc-log/<set>-helper.log beside the roms folder, or /tmp's
string log_path(const string &set)
{
	const size_t name = set.find_last_of('/');
	const string roms = name == string::npos ? "." : set.substr(0, name), title = name == string::npos ? set : set.substr(name + 1);
	const size_t up = roms.find_last_of('/');
	const string folder = (up == string::npos ? string(".") : roms.substr(0, up)) + "/cgc-log";
	if (mkdir(folder.c_str(), 0755) == 0 || errno == EEXIST) {
		const string path = folder + "/" + title + "-helper.log";
		if (FILE *f = fopen(path.c_str(), "w")) { fclose(f); return path; }
	}
	return "/tmp/" + title + "-helper.log";
}

bool helper_gone(int *status)
{
	return g.helper > 0 && waitpid(g.helper, status, WNOHANG) != 0; // ended, or no child of ours any more
}

bool read_game(uint32_t address, void *dst, size_t size)
{
	const pid_t pid = g.block ? g.block->game_pid.load(std::memory_order_acquire) : 0;
	if (pid <= 0) return false;
	uint64_t at = address;
	if (const uint64_t loaded = g.block->program_at.load(std::memory_order_relaxed)) { // a 64-bit program, which is somewhere else each time: VPMU has it at 0x10000000
		if (address < 0x10000000u) return false;
		at = address - 0x10000000u + loaded;
	}
	const iovec to = { dst, size }, from = { reinterpret_cast<void *>(uintptr_t(at)), size };
	return process_vm_readv(pid, &to, 1, &from, 1, 0) == ssize_t(size);
}

/* The game's state for a memory map, which names fixed addresses: the program keeps a game's ball, its player
   up and that player's score in a block it allocates as a game starts. So a few words are answered at 0x1000,
   which a Linux program never has mapped, as VPMU's cgc_pinmame.cpp answers them:
     +0x00  1 while no game is on        +0x04  the ball in play, from 1; 0 while no game is on
     +0x08  the player up, from 1; 0     +0x10  the four players' scores */
constexpr uint32_t PF_STATE = 0x1000, PF_STATE_SIZE = 0x20, PF_IN_GAME = 2;

void pf_state(uint32_t *state)
{
	const pf_program &p = *g.program;
	memset(state, 0, PF_STATE_SIZE);
	uint32_t now = 0, block = 0, players = 0, ball = 0, up = 0;
	read_game(p.state, &now, 4);
	read_game(p.game_block, &block, 4);
	const bool game = now == PF_IN_GAME && block && read_game(block, &ball, 4) && read_game(block + 4, &up, 4) && up < 4;
	if (game) read_game(p.players, &players, 4);
	state[0] = now == PF_IN_GAME ? 0 : 1;
	state[1] = game ? ball + 1 : 0;
	state[2] = game ? up + 1 : 0;
	for (uint32_t n = 0; n < 4; n++) {
		if (game && n >= players) continue;
		read_game(game && n == up ? block + p.game_score : p.player_score + n * p.player_size, &state[4 + n], 4);
	}
}

void end_helper()
{
	if (g.helper > 0) {
		kill(g.helper, SIGTERM); // it ends the game and takes its surroundings away
		g_ending.push_back(g.helper);
		g.helper = 0;
	}
	reap_ended();
}

/* Starts the helper on a set and waits until the program talks to its controller board. `set` is a folder, or a zip
   whose files are first unpacked into the folder of its name; `prepare` fills in what is the machine's own of
   the block. 0, with the reason in g_error */
int launch(const char *kind, const string &found, const std::vector<string> &options, bool pictures, const unsigned char *fram, unsigned fram_size,
           unsigned fram_wanted, const pf_program *program, const std::function<void (cgc_native_block &)> &prepare)
{
	g_starting = 2;
	struct done { ~done() { g_starting = 0; } } const when_done;
	const auto fail = [&](const string &why) { g_error = why; return 0; };
	struct stat st;
	const string helper = helper_path();
	if (access(helper.c_str(), X_OK) != 0) return fail("cgc-run is not beside libpinmame");
	string set = found;
	if (stat(set.c_str(), &st) != 0) return fail("the set cannot be read: " + set);
	if (!S_ISDIR(st.st_mode)) {
		if (set.size() < 5 || set.compare(set.size() - 4, 4, ".zip") != 0) return fail("the set is neither a folder nor a zip: " + set);
		set.resize(set.size() - 4);
		say("unpacking %s", found.c_str());
		g_unpacked = g_unpack_all = 0;
		g_starting = 1;
		string error;
		timespec a, b;
		clock_gettime(CLOCK_MONOTONIC, &a);
		if (!cgc_unpack(found, set, [](uint64_t n, uint64_t all) { g_unpacked = uint32_t(n >> 20); g_unpack_all = uint32_t(all >> 20); }, error)) return fail(error);
		clock_gettime(CLOCK_MONOTONIC, &b);
		g_starting = 2;
		say("unpacked into %s, %u MB in %.1f s; the zip is not needed any more", set.c_str(), g_unpack_all.load(), double(b.tv_sec - a.tv_sec) + double(b.tv_nsec - a.tv_nsec) / 1e9);
	}

	const int fd = memfd_create("cgc-block", MFD_CLOEXEC), dumb = pictures ? memfd_create("cgc-dumb", MFD_CLOEXEC) : -1;
	void *const at = fd >= 0 && ftruncate(fd, sizeof(cgc_native_block)) == 0
		? mmap(nullptr, sizeof(cgc_native_block), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
	void *const pixels = dumb >= 0 && ftruncate(dumb, off_t(cgc_native_block::DUMB_SIZE)) == 0
		? mmap(nullptr, cgc_native_block::DUMB_SIZE, PROT_READ, MAP_SHARED, dumb, 0) : MAP_FAILED;
	const auto close_both = [&] { if (fd >= 0) close(fd); if (dumb >= 0) close(dumb); };
	const auto unmap = [&] { if (at != MAP_FAILED) munmap(at, sizeof(cgc_native_block)); if (pixels != MAP_FAILED) munmap(pixels, cgc_native_block::DUMB_SIZE); };
	if (at == MAP_FAILED || (pictures && pixels == MAP_FAILED)) { close_both(); unmap(); return fail("no memory to share with cgc-run"); }
	cgc_native_block *const b = static_cast<cgc_native_block *>(at); // all zero: STARTING
	b->magic = b->MAGIC;
	b->size = sizeof(*b);
	b->audio_rate = 48000;
	b->briefcase = -1;
	if (fram && fram_size == fram_wanted) { memcpy(b->fram, fram, fram_wanted); b->fram_valid = 1; }
	prepare(*b);

	// Everything the child touches is made before the fork: between fork and exec of a program with threads only
	// async-signal-safe calls are allowed. The block is its descriptor 3, the pictures' memory 4
	const string log = log_path(set);
	std::vector<string> args = { helper, kind, set, "block=/proc/self/fd/3", "log=" + log };
	if (dumb >= 0) args.push_back("dumb=/proc/self/fd/4");
	args.insert(args.end(), options.begin(), options.end());
	std::vector<char *> argv;
	for (string &a : args) argv.push_back(a.data());
	argv.push_back(nullptr);
	const char *const envp[] = { "PATH=/usr/bin:/bin", "HOME=/tmp", getenv("CGC_LOG_DISPLAYS") ? "CGC_LOG_DISPLAYS=1" : nullptr, nullptr };
	const int high = fcntl(fd, F_DUPFD_CLOEXEC, 10), high_dumb = dumb >= 0 ? fcntl(dumb, F_DUPFD_CLOEXEC, 10) : -1; // out of the way of 3 and 4
	const pid_t pid = fork();
	if (pid == 0) {
		setsid();
		prctl(PR_SET_PDEATHSIG, SIGTERM); // the helper goes with the emulation thread
		dup2(high, 3);
		if (high_dumb >= 0) dup2(high_dumb, 4);
		syscall(SYS_close_range, high_dumb >= 0 ? 5u : 4u, ~0u, 0u);
		execve(argv[0], argv.data(), const_cast<char *const *>(envp));
		_exit(127);
	}
	const int why_not = errno;
	close_both();
	if (high >= 0) close(high);
	if (high_dumb >= 0) close(high_dumb);
	if (pid < 0) { unmap(); return fail(string("cgc-run does not start: ") + strerror(why_not)); }
	{
		const std::lock_guard<std::mutex> lock(g_lock);
		g = machine();
		g.block = b;
		g.helper = pid;
		g.program = program;
		g.dumb = pictures ? static_cast<unsigned char *>(pixels) : nullptr;
	}
	say("cgc-run started (process %d), its log: %s", int(pid), log.c_str());

	// until the program talks to its controller board: from here on it hears of every switch
	const timespec nap = { 0, 5000000 };
	for (int ms = 0; b->status.load(std::memory_order_acquire) == b->STARTING; ms += 5) {
		int status = 0;
		if (ms > 60000 || helper_gone(&status)) {
			if (ms <= 60000) g.helper = 0;
			cgc_pinmame_stop();
			return fail(ms > 60000 ? "the game program does not get going" : "cgc-run ended (its log: " + log + ")");
		}
		nanosleep(&nap, nullptr);
	}
	if (b->status == b->STOPPED) {
		const string why = b->reason;
		cgc_pinmame_stop();
		return fail(why);
	}
	return 1;
}

int start(char *error, unsigned error_size, const std::function<int ()> &what)
{
	cgc_pinmame_stop();
	g_error.clear();
	g_over = false;
	const int ok = what();
	if (!ok) snprintf(error, error_size, "%s", g_error.c_str());
	return ok;
}

unsigned fram_out(unsigned char *dst, unsigned capacity, unsigned size)
{
	const cgc_native_block *const b = g.block;
	if (!b || !b->fram_valid) return 0;
	if (!dst || capacity < size) return size;
	const timespec nap = { 0, 100000 };
	for (int tries = 0; tries < 1000; tries++, nanosleep(&nap, nullptr)) {
		const uint32_t seq = b->fram_seq.load(std::memory_order_acquire);
		if (seq & 1) continue;
		memcpy(dst, b->fram, size);
		std::atomic_thread_fence(std::memory_order_acquire);
		if (b->fram_seq.load(std::memory_order_relaxed) == seq) break;
	}
	return size;
}

// The picture last shown, where it lies whole in the pictures' memory
cgc_native_block::shown newest_picture(const cgc_native_block *b)
{
	cgc_native_block::shown p = {};
	for (int tries = 0; tries < 1000; tries++) {
		const uint32_t seq = b->picture_seq.load(std::memory_order_acquire);
		if (seq & 1) continue;
		p = b->picture;
		std::atomic_thread_fence(std::memory_order_acquire);
		if (b->picture_seq.load(std::memory_order_relaxed) == seq) break;
	}
	return p;
}

void rgb565_row(const unsigned char *row, unsigned char *to, uint32_t width) // to b,g,r,x
{
	for (uint32_t x = 0; x < width; x++) {
		const unsigned c = row[2 * x] | unsigned(row[2 * x + 1]) << 8, r = c >> 11, gr = c >> 5 & 63, bl = c & 31;
		to[4 * x] = static_cast<unsigned char>(bl << 3 | bl >> 2);
		to[4 * x + 1] = static_cast<unsigned char>(gr << 2 | gr >> 4);
		to[4 * x + 2] = static_cast<unsigned char>(r << 3 | r >> 2);
		to[4 * x + 3] = 0;
	}
}

/* The copies of a remake's emuio, or Cactus Canyon's packets, one a look. The helper makes one with each of the
   program's packets, about 1050 a second; the driver looks once an emulated millisecond, a host's frame of them at
   a time. So they wait here, as many as that needs: what was never needed over 64 looks is to be skipped */
constexpr uint32_t N = cgc_native_block::WATCHES;
uint32_t watches_waiting(uint32_t &skip)
{
	constexpr uint32_t SPARE = 2, LOOKS = 64;
	const uint32_t waiting = g.block->watch_head.load(std::memory_order_acquire) - g.watch_tail;
	skip = 0;
	g.watch_low = g.watch_looks ? std::min(g.watch_low, waiting) : waiting;
	if (waiting > N / 2) { skip = waiting - 1; g.watch_looks = 0; }        // the host was away
	else if (++g.watch_looks >= LOOKS) { skip = g.watch_low > SPARE ? g.watch_low - SPARE : 0; g.watch_looks = 0; }
	return waiting;
}

// emuio's next copy, with the solenoids' bits of those skipped
bool next_watch(unsigned char *dst, unsigned size)
{
	cgc_native_block *const b = g.block;
	uint32_t skip = 0;
	const uint32_t waiting = watches_waiting(skip);
	if (waiting) {
		unsigned char on[5] = {};
		for (; skip; skip--, g.watch_tail++)
			if (waiting <= N / 2) for (int i = 0; i < 5; i++) on[i] |= b->watch[g.watch_tail % N][9 + i];
		memcpy(g.watch, b->watch[g.watch_tail++ % N], sizeof(g.watch));
		for (int i = 0; i < 5; i++) g.watch[9 + i] |= on[i];
	}
	memcpy(dst, g.watch, size);
	return true;
}

} // anonymous namespace

void cgc_pinmame_set_log(void (*sink)(const char *line)) { g_log_sink = sink; }

int pf_pinmame_start(const cgc_file *files, unsigned count, const char *set, const unsigned char *fram,
                     unsigned fram_size, char *error, unsigned error_size)
{
	return start(error, error_size, [&] {
		const pf_program *program = nullptr;
		for (unsigned i = 0; i < count; i++)
			if (!strcmp(files[i].path, "/home/ubuntu/pin/pin")) program = pf_program_for(pf_crc32(files[i].data, size_t(files[i].size)));
		if (!program) { g_error = "the game program is not a Pulp Fiction release this knows"; return 0; }
		return launch("pulpf", set, {}, false, fram, fram_size, PF_FRAM_SIZE, program, [](cgc_native_block &) {});
	});
}

void cgc_pinmame_stop(void)
{
	const std::lock_guard<std::mutex> lock(g_lock);
	end_helper();
	if (g.block) munmap(g.block, sizeof(*g.block));
	if (g.dumb) munmap(g.dumb, cgc_native_block::DUMB_SIZE);
	g.block = nullptr;
	g.dumb = nullptr;
	g.program = nullptr;
}

int cgc_pinmame_running(char *reason, unsigned reason_size)
{
	int status = 0;
	if (g.block && g.ended.empty()) {
		if (g.block->status.load(std::memory_order_acquire) == g.block->STOPPED) g.ended = g.block->reason;
		else if (helper_gone(&status)) { // killed: the block still says it runs
			g.helper = 0;
			g.ended = WIFSIGNALED(status) ? "cgc-run ended with signal " + std::to_string(WTERMSIG(status)) : "cgc-run ended";
		}
	}
	if (g.block && g.ended.empty()) return 1;
	if (g.block) g_error = g.ended;
	g_over = true;
	if (reason && reason_size) snprintf(reason, reason_size, "%s", g.block ? g.ended.c_str() : "not started");
	return 0;
}

const char *cgc_native_error(void) { return g_error.c_str(); }

int cgc_native_loading(char *text, unsigned size, float *fraction)
{
	const int doing = g_starting;
	const uint32_t done = g_unpacked, all = g_unpack_all;
	if (doing && text && size) {
		text[0] = 0;
		if (doing == 1) snprintf(text, size, g_installer ? "from the maker's installer (%u of %u MB)" : "Unpacking the game's files (%u of %u MB)", done, all);
	}
	if (doing && fraction) *fraction = doing == 1 && all ? float(done) / float(all) : -1.f;
	return doing;
}

int cgc_native_has_installer(const char *set) { return cgc_has_installer(set); }

int cgc_native_from_installer(const char *roms, const char *set, char *message, unsigned size)
{
	const auto tell = [&](const string &what) { snprintf(message, size, "%s", what.c_str()); return 1; };
	string folder = roms, unknown, error;
	while (folder.size() > 1 && folder.back() == '/') folder.pop_back();
	const string found = cgc_find_installer(folder, set, unknown);
	if (found.empty()) {
		if (unknown.empty()) return 0;
		return tell(unknown + " is not the installer this knows for " + set + " (another release, or a download that is not whole)");
	}
	g_unpacked = g_unpack_all = 0;
	g_installer = true;
	g_starting = 1;
	const auto start = std::chrono::steady_clock::now();
	const bool made = cgc_unpack_installer(found, set, folder + "/" + set, [](uint64_t n, uint64_t all) {
		g_unpacked = uint32_t(n >> 20);
		g_unpack_all = uint32_t(all >> 20);
		return true;
	}, error);
	g_starting = 0;
	g_installer = false;
	if (!made) return tell(string(set) + " could not be made: " + error);
	const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	return tell(string(set) + " made from " + found.substr(found.find_last_of('/') + 1) + " in " + std::to_string(int(took + 0.5)) + " s, which is not needed any more");
}

void pf_pinmame_lock(void) { g_switches.lock(); }
void pf_pinmame_unlock(void) { g_switches.unlock(); }

unsigned cgc_pinmame_read_memory(unsigned address, unsigned char *buffer, unsigned size)
{
	const std::lock_guard<std::mutex> lock(g_lock);
	if (!buffer || !size || !g.block) return 0;
	if (g.block->watched && address == g.block->watched && size <= cgc_native_block::WATCH_SIZE) return next_watch(buffer, size) ? size : 0;
	return read_game(address, buffer, size) ? size : 0;
}

unsigned pf_pinmame_read_memory(unsigned address, unsigned char *buffer, unsigned size)
{
	const std::lock_guard<std::mutex> lock(g_lock);
	if (!buffer || !size || !g.block || !g.program) return 0;
	if (address >= PF_STATE && uint64_t(address) + size <= PF_STATE + PF_STATE_SIZE) {
		uint32_t state[PF_STATE_SIZE / 4];
		pf_state(state);
		memcpy(buffer, reinterpret_cast<const unsigned char *>(state) + (address - PF_STATE), size);
		return size;
	}
	return read_game(address, buffer, size) ? size : 0;
}

int pf_pinmame_run(int cycles) { return cycles; }

unsigned pf_pinmame_fram(unsigned char *dst, unsigned capacity) { return fram_out(dst, capacity, PF_FRAM_SIZE); }

int pf_pinmame_tables(unsigned *words, unsigned *coil_test, unsigned *lamp_test)
{
	if (!g.program) return 0;
	*words = g.program->words;
	*coil_test = g.program->coil_test;
	*lamp_test = g.program->lamp_test;
	return 1;
}

const char *pf_pinmame_switch_name(int index)
{
	if (index < 0 || index >= PF_SWITCHES || !g.program) return "";
	string &name = g.names[index];
	uint32_t at = 0;
	char c = 0;
	if (name.empty() && read_game(g.program->switch_names + 4 * uint32_t(index), &at, 4) && at)
		while (name.size() < 63 && read_game(at++, &c, 1) && c) name += c;
	return name.c_str();
}

int pf_pinmame_switch_closed(int index)
{
	if (!g.block || index < 0 || index >= PF_SWITCHES) return 0;
	if (g.block->packets.load(std::memory_order_acquire)) return g.block->closed[index];
	for (const int i : pf_rest) if (i == index) return 1;
	return 0;
}

void pf_pinmame_set_switch(int index, int closed)
{
	cgc_native_block *const b = g.block;
	if (!b || index < 0 || index >= PF_SWITCHES) return;
	const uint32_t head = b->sw_head.load(std::memory_order_relaxed);
	if (head - b->sw_tail.load(std::memory_order_acquire) >= b->SWITCH_RING) return; // the game takes none any more
	b->sw_ring[head % b->SWITCH_RING] = uint16_t(index | (closed ? 0x100 : 0));
	b->sw_head.store(head + 1, std::memory_order_release);
}

// the block for what the board drives; none once the game has ended, so no coil, lamp or digit stays on
static const cgc_native_block *driven()
{
	return g.block && !g_over && g.block->status.load(std::memory_order_acquire) != g.block->STOPPED ? g.block : nullptr;
}

void pf_pinmame_outputs(unsigned char *image, unsigned char *bbox, unsigned char *pwm)
{
	const cgc_native_block *const b = driven();
	if (image) memset(image, 0, 39);
	if (bbox) memset(bbox, 0, 3);
	if (pwm) memset(pwm, 0, 80);
	if (b) b->read_outputs([&] {
		if (image) memcpy(image, b->image, 39);
		if (bbox) memcpy(bbox, b->bbox, 3);
		if (pwm) memcpy(pwm, b->pwm, 80);
	});
}

void pf_pinmame_lamp_levels(unsigned char *levels)
{
	const cgc_native_block *const b = driven();
	memset(levels, 0, cgc_native_block::LEVELS);
	if (b) b->read_outputs([&] { memcpy(levels, b->levels, b->LEVELS); });
}

void pf_pinmame_digits(int display, unsigned *segments)
{
	const cgc_native_block *const b = driven();
	memset(segments, 0, 7 * sizeof(unsigned));
	if (b && display >= 1 && display <= 5) b->read_outputs([&] { memcpy(segments, b->digits[display], 7 * sizeof(unsigned)); });
}

int pf_pinmame_briefcase(void) { return g.block ? g.block->briefcase : -1; }

unsigned pf_pinmame_audio_rate(void) { return g.block ? g.block->audio_rate.load(std::memory_order_relaxed) : 48000; }

unsigned pf_pinmame_audio(short *dst, unsigned frames)
{
	cgc_native_block *const b = g.block;
	if (!b || !dst) return 0;
	const uint32_t tail = b->audio_tail.load(std::memory_order_relaxed);
	uint32_t n = b->audio_head.load(std::memory_order_acquire) - tail;
	if (n > frames) n = frames;
	for (uint32_t i = 0; i < n; i++) {
		dst[2 * i] = b->audio[2 * ((tail + i) % b->AUDIO_FRAMES)];
		dst[2 * i + 1] = b->audio[2 * ((tail + i) % b->AUDIO_FRAMES) + 1];
	}
	b->audio_tail.store(tail + n, std::memory_order_release);
	return n;
}

// ---------------------------------------------------------------- the WPC remakes

int wpc_pinmame_start(const cgc_wpc_title *title, const cgc_file *files, unsigned count, const char *set,
                      const unsigned char *fram, unsigned fram_size, char *error, unsigned error_size)
{
	(void)files;
	(void)count;
	char build[256];
	snprintf(build, sizeof(build), "build=%x,%x,%x,%x,%x,%x,%x,%x,%x,%x,%x,%x", unsigned(title->map_format), unsigned(title->pic_data),
		unsigned(title->pic_switch_first), unsigned(title->pic_first), title->pic_map, title->pic_map_count, title->map_pointers,
		title->cabinet_map, title->system_map, title->system_map_count, title->entry_size, title->cp_key);
	return start(error, error_size, [&] {
		return launch("wpc", set, { string("program=") + title->program, build }, true, fram, fram_size, WPC_REMAKE_FRAM_SIZE, nullptr, [](cgc_native_block &b) {
			for (int i = 0; i < 8; i++) b.matrix[i] = g_wpc_matrix[i];
			for (int i = 0; i < 2; i++) b.system[i] = g_wpc_system[i];
		});
	});
}

int wpc_pinmame_run(int cycles) { return cycles; }

unsigned wpc_pinmame_fram(unsigned char *dst, unsigned capacity) { return fram_out(dst, capacity, WPC_REMAKE_FRAM_SIZE); }

void wpc_pinmame_set_switches(const unsigned char *matrix, const unsigned char *system)
{
	memcpy(g_wpc_matrix, matrix, 8);
	memcpy(g_wpc_system, system, 2);
	if (!g.block) return;
	for (int i = 0; i < 8; i++) g.block->matrix[i].store(matrix[i], std::memory_order_relaxed);
	for (int i = 0; i < 2; i++) g.block->system[i].store(system[i], std::memory_order_relaxed);
}

/* The program shows a picture 60 times a second, most of them as the one before: here a picture is new when its band
   with the dots is. (The rest of it, which no host shows, stays black.) */
constexpr uint32_t WPC_W = 1280, WPC_H = 768, WPC_TOP = 150, WPC_ROWS = 320; // as cgcwpc.c's

unsigned wpc_pinmame_display(unsigned char *bgra, unsigned *width, unsigned *height)
{
	const cgc_native_block *const b = driven();
	if (!b || !g.dumb) return 0;
	const uint32_t n = b->pictures.load(std::memory_order_acquire);
	if (n != g.pictures) {
		const cgc_native_block::shown p = newest_picture(b);
		const size_t bytes = size_t(p.pitch) * WPC_ROWS;
		const uint64_t from = (uint64_t(p.handle) << 24) + uint64_t(p.pitch) * WPC_TOP;
		g.pictures = n;
		if (p.width == WPC_W && p.height == WPC_H && (p.bpp == 16 || p.bpp == 32) && p.pitch >= WPC_W * p.bpp / 8 && from + bytes <= b->DUMB_SIZE
			&& (p.bpp != g.picture.bpp || p.pitch != g.picture.pitch || g.band.size() != bytes || memcmp(g.band.data(), g.dumb + from, bytes) != 0)) {
			g.band.assign(g.dumb + from, g.dumb + from + bytes);
			g.picture = p;
			g.shown++;
		}
	}
	if (!bgra) return g.shown;
	if (g.band.empty() || !width || !height || *width < WPC_W || *height < WPC_H) return 0;
	*width = WPC_W;
	*height = WPC_H;
	memset(bgra, 0, size_t(WPC_W) * WPC_H * 4);
	for (uint32_t y = 0; y < WPC_ROWS; y++) {
		const unsigned char *const row = g.band.data() + size_t(y) * g.picture.pitch;
		unsigned char *const to = bgra + size_t(WPC_TOP + y) * WPC_W * 4;
		if (g.picture.bpp == 32) memcpy(to, row, WPC_W * 4);
		else rgb565_row(row, to, WPC_W);
	}
	return g.shown;
}

unsigned wpc_pinmame_audio_rate(void) { return pf_pinmame_audio_rate(); }
unsigned wpc_pinmame_audio(short *dst, unsigned frames) { return pf_pinmame_audio(dst, frames); }

// ---------------------------------------------------------------- Cactus Canyon

int cc_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                     const unsigned char *fram, unsigned fram_size, char *error, unsigned error_size)
{
	string program = "program=/home/debian/pin/pin"; // 1.1.7: on CGC OS, at /opt/pin
	for (unsigned i = 0; i < count; i++) if (files[i].path && !strcmp(files[i].path, "/opt/pin/pin")) program = "program=/opt/pin/pin";
	return start(error, error_size, [&] {
		const int ok = launch("cc", set, { program }, true, fram, fram_size, CC_FRAM_SIZE, nullptr, [](cgc_native_block &b) {
			for (int i = 0; i < CC_SWITCHES; i++) b.contacts[i] = g_cc_contacts[i];
		});
		if (ok) {
			g.cc = std::make_unique<cgc_cc_board>(nullptr, nullptr);
			g.cc->power_up();
		}
		return ok;
	});
}

// A look at the outputs each millisecond of the emulation's: the board here gets the packets due by then. After a
// host's absence the last 32 are enough: a history is no longer
int cc_pinmame_run(int cycles)
{
	constexpr int LOOK = CGC_CPU_HZ / 1000;
	const cgc_native_block *const b = driven();
	if (!b || !g.cc) return cycles;
	for (g.cycles += cycles; g.cycles >= LOOK; g.cycles -= LOOK) {
		uint32_t skip = 0;
		const uint32_t waiting = watches_waiting(skip);
		if (!waiting) continue;
		if (waiting > N / 2) { g.watch_tail += waiting - 32; skip = 31; }
		for (uint32_t i = 0; i <= skip; i++, g.watch_tail++) {
			const uint8_t *const p = b->watch[g.watch_tail % N];
			g.cc->cabinet_out(p + CC_PIC_PACKET);
			g.cc->aux(p[CC_PIC_PACKET + 2]);
			g.cc->packet(p, nullptr, CC_PIC_PACKET);
		}
	}
	return cycles;
}

unsigned cc_pinmame_fram(unsigned char *dst, unsigned capacity) { return fram_out(dst, capacity, CC_FRAM_SIZE); }

int cc_pinmame_adjustment(int n)
{
	const cgc_native_block *const b = g.block;
	const int at = 0xC00 + 2 * n;
	return b && b->fram_valid && n >= 0 && at + 1 < CC_FRAM_SIZE ? b->fram[at] | b->fram[at + 1] << 8 : -1;
}

void cc_pinmame_set_switch(int no, int closed)
{
	if (no < 0 || no >= CC_SWITCHES) return;
	g_cc_contacts[no] = closed ? 1 : 0;
	if (g.block) g.block->contacts[no].store(g_cc_contacts[no], std::memory_order_relaxed);
}

int cc_pinmame_switch_closed(int no) { return no >= 0 && no < CC_SWITCHES ? g_cc_contacts[no] : 0; }

void cc_pinmame_outputs(unsigned char *pic, unsigned char *cabinet)
{
	const cgc_cc *const cc = driven() ? g.cc.get() : nullptr;
	if (pic) { if (cc) memcpy(pic, cc->pic_packet(), CC_PIC_PACKET); else memset(pic, 0, CC_PIC_PACKET); }
	if (cabinet) { if (cc) memcpy(cabinet, cc->cabinet_outputs(), 2); else memset(cabinet, 0, 2); }
}

void cc_pinmame_output_history(unsigned *history)
{
	const cgc_cc *const cc = driven() ? g.cc.get() : nullptr;
	for (int n = 0; n < CC_OUTPUTS; n++) history[n] = cc ? cc->history(n) : 0;
}

void cc_pinmame_rgb(unsigned char *rgb)
{
	const cgc_native_block *const b = driven();
	for (int n = 0; n < CC_RGB_CHANNELS; n++) rgb[n] = b ? b->rgb[n].load(std::memory_order_relaxed) : 0;
}

int cc_pinmame_command(int cmd) { return g.block && cmd >= 0 && cmd < 256 ? g.block->command[cmd].load(std::memory_order_relaxed) - 1 : -1; }

void cc_pinmame_j118(unsigned char *rgb)
{
	const cgc_native_block *const b = driven();
	for (int c = 0; c < 3; c++) rgb[c] = b ? b->j118[c].load(std::memory_order_relaxed) : 0;
}

void cc_pinmame_saloon(unsigned char *state)
{
	const cgc_native_block *const b = driven();
	for (int n = 0; n < CC_SALOON_STATE; n++) state[n] = b ? b->saloon[n].load(std::memory_order_relaxed) : 0;
}

unsigned cc_pinmame_display(unsigned char *bgra, unsigned *width, unsigned *height) { return wpc_pinmame_display(bgra, width, height); }
unsigned cc_pinmame_audio_rate(void) { return pf_pinmame_audio_rate(); }
unsigned cc_pinmame_audio(short *dst, unsigned frames) { return pf_pinmame_audio(dst, frames); }

// ---------------------------------------------------------------- Tales of the Arabian Nights

namespace {

/* The NVRAM as VPMU keeps it (cgc_vfs::save()): "S1NV", a version, then each file: 1, its path's length (2 bytes),
   its path, its size (4 bytes) and its bytes. The block has the two files' bytes alone, fram.bin first */
constexpr uint32_t TOTAN_FRAM = cgc_native_block::TOTAN_FRAM, TOTAN_NV = cgc_native_block::TOTAN_NV;
struct kept_file { const char *path; uint32_t at, size; };
constexpr kept_file totan_kept[] = { { "/home/pi/pp/BIOS.bin", TOTAN_FRAM, TOTAN_NV - TOTAN_FRAM }, { "/home/pi/pp/fram.bin", 0, TOTAN_FRAM } };

std::vector<unsigned char> totan_pack(const unsigned char *files)
{
	std::vector<unsigned char> out = { 'S', '1', 'N', 'V', 1 };
	for (const kept_file &f : totan_kept) {
		const size_t length = strlen(f.path);
		out.insert(out.end(), { 1, static_cast<unsigned char>(length), static_cast<unsigned char>(length >> 8) });
		out.insert(out.end(), f.path, f.path + length);
		for (int i = 0; i < 4; i++) out.push_back(static_cast<unsigned char>(f.size >> 8 * i));
		out.insert(out.end(), files + f.at, files + f.at + f.size);
	}
	return out;
}

bool totan_unpack(const unsigned char *nv, size_t size, unsigned char *files)
{
	if (size < 5 || memcmp(nv, "S1NV\1", 5) != 0) return false;
	bool fram = false;
	for (size_t p = 5; p + 3 <= size;) {
		const size_t length = nv[p + 1] | nv[p + 2] << 8;
		const unsigned char kind = nv[p];
		p += 3;
		if (size - p < length + 4) return false;
		const string path(reinterpret_cast<const char *>(nv + p), length);
		p += length;
		const size_t bytes = nv[p] | nv[p + 1] << 8 | nv[p + 2] << 16 | size_t(nv[p + 3]) << 24;
		p += 4;
		if (size - p < bytes) return false;
		for (const kept_file &f : totan_kept)
			if (kind == 1 && path == f.path && bytes == f.size) { memcpy(files + f.at, nv + p, bytes); fram |= f.at == 0; }
		p += bytes;
	}
	return fram;
}

} // anonymous namespace

int totan_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                        const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size)
{
	(void)files;
	(void)count;
	std::vector<unsigned char> kept(TOTAN_NV);
	const bool have = nv && nv_size && totan_unpack(nv, nv_size, kept.data());
	if (nv && nv_size && !have) say("the NVRAM is not this game's: a new machine");
	return start(error, error_size, [&] {
		return launch("totan", set, {}, true, have ? kept.data() : nullptr, TOTAN_NV, TOTAN_NV, nullptr, [](cgc_native_block &b) {
			for (int i = 0; i < TOTAN_SWITCHES; i++) b.fast_switch[i] = g_totan_closed[i];
		});
	});
}

int totan_pinmame_run(int cycles) { return cycles; }

unsigned totan_pinmame_nvram(unsigned char *dst, unsigned capacity)
{
	unsigned char files[TOTAN_NV];
	if (!fram_out(files, sizeof(files), sizeof(files))) return 0;
	const std::vector<unsigned char> block = totan_pack(files);
	if (dst && block.size() <= capacity) memcpy(dst, block.data(), block.size());
	return unsigned(block.size());
}

// Each change is counted, for the board to see one that is over before its next packet (cgc_totan_board.cpp)
void totan_pinmame_set_switch(int id, int closed)
{
	if (id < 0 || id >= TOTAN_SWITCHES) return;
	const unsigned char now = closed ? 1 : 0;
	const bool changed = g_totan_closed[id] != now;
	g_totan_closed[id] = now;
	if (g.block && changed) g.block->fast_switch[id].store((g.block->fast_switch[id].load(std::memory_order_relaxed) + 2) ^ 1, std::memory_order_release);
}

int totan_pinmame_switch_closed(int id) { return id >= 0 && id < TOTAN_SWITCHES ? g_totan_closed[id] : 0; }

unsigned totan_pinmame_driver(int n)
{
	const cgc_native_block *const b = driven();
	if (!b || n < 0 || n >= TOTAN_DRIVERS) return 0;
	timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	const uint64_t now = uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec), last = b->packet_ns.load(std::memory_order_acquire);
	return now > last + 100000000ull ? 0 : b->driver[n].load(std::memory_order_relaxed);
}

unsigned totan_pinmame_led(int n)
{
	const cgc_native_block *const b = driven();
	return b && n >= 0 && n < TOTAN_LEDS ? b->led[n].load(std::memory_order_relaxed) : 0;
}

int totan_pinmame_shaker(void) { const cgc_native_block *const b = driven(); return b ? int(b->shaker.load(std::memory_order_relaxed)) : 0; }
int totan_pinmame_flippers(void) { const cgc_native_block *const b = driven(); return b && b->flippers.load(std::memory_order_relaxed) ? 1 : 0; }

// The program's picture is nine lines taller than the panel it shows it on
unsigned totan_pinmame_display(unsigned char *bgra)
{
	const cgc_native_block *const b = driven();
	if (!b || !g.dumb) return 0;
	const uint32_t n = b->pictures.load(std::memory_order_acquire);
	if (!bgra || !n) return n;
	const cgc_native_block::shown p = newest_picture(b);
	const uint64_t from = uint64_t(p.handle) << 24;
	if (p.width != TOTAN_LCD_W || p.height < TOTAN_LCD_H || (p.bpp != 16 && p.bpp != 32) || p.pitch < p.width * p.bpp / 8 || from + uint64_t(p.pitch) * p.height > b->DUMB_SIZE) return 0;
	for (uint32_t y = 0; y < TOTAN_LCD_H; y++) {
		const unsigned char *const row = g.dumb + from + size_t(y) * p.pitch;
		unsigned char *const to = bgra + size_t(y) * TOTAN_LCD_W * 4;
		if (p.bpp == 32) memcpy(to, row, TOTAN_LCD_W * 4);
		else rgb565_row(row, to, TOTAN_LCD_W);
	}
	return n;
}

unsigned totan_pinmame_audio(short *dst, unsigned frames) { return pf_pinmame_audio(dst, frames); }

// ---------------------------------------------------------------- FunHouse 2.0, Whirlwind: Total Chaos

static int kit_start(const char *kind, const char *set, const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size)
{
	constexpr uint32_t SIZE = cgc_native_block::FRAM;
	std::vector<unsigned char> kept(SIZE);
	const bool have = nv && nv_size > 5 && nv_size <= SIZE - 4 && !memcmp(nv, "S1NV\1", 5);
	if (nv && nv_size && !have) say("the NVRAM is not this game's: a new machine");
	if (have) {
		for (int i = 0; i < 4; i++) kept[i] = static_cast<unsigned char>(nv_size >> 8 * i);
		memcpy(kept.data() + 4, nv, nv_size);
	}
	return start(error, error_size, [&] {
		return launch(kind, set, {}, true, have ? kept.data() : nullptr, SIZE, SIZE, nullptr, [](cgc_native_block &b) {
			for (int i = 0; i < FH2_SWITCHES; i++) b.fast_switch[i] = g_fh2_closed[i];
		});
	});
}

int fh2_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                      const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size)
{
	(void)files;
	(void)count;
	return kit_start("fh2", set, nv, nv_size, error, error_size);
}

int ww_pinmame_start(const cgc_file *files, unsigned count, const char *set,
                     const unsigned char *nv, unsigned nv_size, char *error, unsigned error_size)
{
	(void)files;
	(void)count;
	memset(g_fh2_closed + 64, 0, sizeof(g_fh2_closed) - 64); // the matrix is all that the host gives before the start
	return kit_start("ww", set, nv, nv_size, error, error_size);
}

int fh2_pinmame_run(int cycles) { return cycles; }

unsigned fh2_pinmame_nvram(unsigned char *dst, unsigned capacity)
{
	std::vector<unsigned char> kept(cgc_native_block::FRAM);
	if (!fram_out(kept.data(), unsigned(kept.size()), unsigned(kept.size()))) return 0;
	const uint32_t size = kept[0] | kept[1] << 8 | kept[2] << 16 | uint32_t(kept[3]) << 24;
	if (size > kept.size() - 4) return 0;
	if (dst && size <= capacity) memcpy(dst, kept.data() + 4, size);
	return size;
}

// Each change is counted, for the board to see one that is over before its next look (cgc_run_fh2.cpp)
void fh2_pinmame_set_switch(int roster, int closed)
{
	if (roster < 1 || roster > FH2_SWITCHES) return;
	const int i = roster - 1;
	const unsigned char now = closed ? 1 : 0;
	const bool changed = g_fh2_closed[i] != now;
	g_fh2_closed[i] = now;
	if (g.block && changed) g.block->fast_switch[i].store((g.block->fast_switch[i].load(std::memory_order_relaxed) + 2) ^ 1, std::memory_order_release);
}

int fh2_pinmame_switch_closed(int roster) { return roster >= 1 && roster <= FH2_SWITCHES ? g_fh2_closed[roster - 1] : 0; }

int fh2_pinmame_driver(int n)
{
	const cgc_native_block *const b = driven();
	if (!b || n < 0 || n >= FH2_DRIVERS) return 0;
	const uint32_t v = b->driver[n].load(std::memory_order_relaxed);
	const bool pulsed = v >> 2 != g.pulses[n];
	g.pulses[n] = v >> 2;
	return (v & 1) || pulsed ? 1 : 0;
}

int fh2_pinmame_driver_held(int n)
{
	const cgc_native_block *const b = driven();
	return b && n >= 0 && n < FH2_DRIVERS && (b->driver[n].load(std::memory_order_relaxed) & 2) ? 1 : 0;
}

int fh2_pinmame_lamp(int n) { return n >= 0 && n < FH2_LAMPS ? fh2_pinmame_classic_lamps(n / 8) >> (n % 8) & 1 : 0; }

int fh2_pinmame_gi(int n)
{
	const cgc_native_block *const b = driven();
	return b && n >= 0 && n < FH2_GIS ? b->kit_gi[n].load(std::memory_order_relaxed) : 0;
}

unsigned fh2_pinmame_watchdogs(void) { return g.block ? g.block->packets.load(std::memory_order_relaxed) : 0; }

/* The 1990 game's board. The helper gives a switch to whichever board has the playfield, so its numbers are only
   turned into the kit's here; and its outputs come where the kit's do */
int fh2_pinmame_classic(void) { const cgc_native_block *const b = driven(); return b ? b->kit_classic.load(std::memory_order_acquire) : 0; }

void fh2_pinmame_classic_switch(int no, int active)
{
	const int column = no / 10, row = no % 10;
	if (column < 1 || column > 8 || row < 1 || row > 8) return;
	fh2_pinmame_set_switch(no == 11 ? 2 : no == 12 ? 1 : (column - 1) * 8 + row, active);
}

void fh2_pinmame_classic_cabinet(int bits) { for (int n = 0; n < 8; n++) fh2_pinmame_set_switch(81 + n, bits >> n & 1); }

int fh2_pinmame_classic_solenoid(int no)
{
	const cgc_native_block *const b = driven();
	return b && no >= 1 && no <= FH2_DRIVERS ? int(b->driver[no - 1].load(std::memory_order_relaxed) & 1) : 0;
}

int fh2_pinmame_classic_lamps(int column)
{
	const cgc_native_block *const b = driven();
	return b && column >= 0 && column < 8 ? b->kit_lamps[column].load(std::memory_order_relaxed) : 0;
}

int fh2_pinmame_classic_gi(int n) { return fh2_pinmame_gi(n); }
int fh2_pinmame_classic_flippers(void) { const cgc_native_block *const b = driven(); return b && b->flippers.load(std::memory_order_relaxed) ? 1 : 0; }

// Whirlwind's own; what it has with FunHouse 2.0 comes and goes the same way, and its matrix has the roster's numbers
int ww_pinmame_aux(void) { const cgc_native_block *const b = driven(); return b ? b->kit_aux.load(std::memory_order_relaxed) : 0; }
int ww_pinmame_in_menu(void) { const cgc_native_block *const b = driven(); return b ? b->kit_menu.load(std::memory_order_relaxed) : 0; }
int ww_pinmame_classic(void) { return fh2_pinmame_classic(); }
void ww_pinmame_classic_switch(int no, int closed) { if (no <= 64) fh2_pinmame_set_switch(no, closed); }
void ww_pinmame_classic_door(int buttons)
{
	for (int n = 0; g.block && n < 4; n++) {
		std::atomic<uint32_t> &s = g.block->fast_switch[cgc_native_block::KIT_DOOR + n];
		const uint32_t was = s.load(std::memory_order_relaxed);
		if ((was & 1) != (uint32_t(buttons) >> n & 1)) s.store((was + 2) ^ 1, std::memory_order_release);
	}
}
int ww_pinmame_classic_solenoid(int no) { return fh2_pinmame_classic_solenoid(no); }
int ww_pinmame_classic_lamps(int column) { return fh2_pinmame_classic_lamps(column); }

unsigned fh2_pinmame_display(int display, unsigned char *bgra, unsigned *width, unsigned *height)
{
	if (!driven() || !g.dumb || display < 0 || display >= FH2_DISPLAYS) return 0;
	const auto &lcd = g.lcds()->lcd[display];
	const unsigned frames = __atomic_load_n(&lcd.frames, __ATOMIC_ACQUIRE);
	if (!frames) return 0;
	const uint64_t from = uint64_t(__atomic_load_n(&lcd.handle, __ATOMIC_ACQUIRE)) << 24, bytes = uint64_t(lcd.width) * lcd.height * 4;
	if (from < 1u << 24 || bytes > FH2_LCD_MAX || from + bytes > cgc_native_block::DUMB_SIZE) return 0;
	if (width) *width = lcd.width;
	if (height) *height = lcd.height;
	if (bgra) memcpy(bgra, g.dumb + from, bytes);
	return frames;
}

void fh2_pinmame_audio(short *dst, unsigned frames)
{
	const unsigned n = pf_pinmame_audio(dst, frames);
	memset(dst + 2 * n, 0, size_t(frames - n) * 4);
}
