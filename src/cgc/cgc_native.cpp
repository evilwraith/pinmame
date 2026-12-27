// license:BSD-3-Clause

/* The Chicago Gaming subsystem, native form: the functions src/wpc/cgcpf.c calls (cgc_public.h), answered from
   the block shared with the helper process that runs the game program (cgc_run.cpp, cgc_native.h).

   VPMU, where the driver and the board model come from, emulates the ARM the program is for and implements
   these functions in cgc_pinmame.cpp. Here the program runs as the native process it is, at the time of the
   wall clock: pf_pinmame_run() has nothing to run, and what the host is late with is late for the game. */

#include "cgc_native.h"
#include "cgc_pf_program.h"
#include "cgc_public.h"
#include "cgc_native_public.h"

#include <cerrno>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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
};

machine g;
string g_error; // why the last machine did not start, or stopped by itself (cgc_native_error)
std::atomic<bool> g_starting; // the host's setup progress (cgc_native_loading)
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
	const iovec to = { dst, size }, from = { reinterpret_cast<void *>(uintptr_t(address)), size };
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

} // anonymous namespace

void cgc_pinmame_set_log(void (*sink)(const char *line)) { g_log_sink = sink; }

int pf_pinmame_start(const cgc_file *files, unsigned count, const char *set, const unsigned char *fram,
                     unsigned fram_size, char *error, unsigned error_size)
{
	cgc_pinmame_stop();
	g_error.clear();
	g_over = false;
	struct starting { starting() { g_starting = true; } ~starting() { g_starting = false; } } const while_here;
	const auto fail = [&](const string &why) { g_error = why; snprintf(error, error_size, "%s", why.c_str()); return 0; };
	struct stat st;
	const string helper = helper_path();
	if (access(helper.c_str(), X_OK) != 0) return fail("cgc-run is not beside libpinmame");
	if (stat(set, &st) != 0 || !S_ISDIR(st.st_mode)) return fail(string("the set must be a folder here, not a zip: ") + set);

	const pf_program *program = nullptr;
	for (unsigned i = 0; i < count; i++)
		if (!strcmp(files[i].path, "/home/ubuntu/pin/pin")) program = pf_program_for(pf_crc32(files[i].data, size_t(files[i].size)));
	if (!program) return fail("the game program is not a Pulp Fiction release this knows");

	const int fd = memfd_create("cgc-block", MFD_CLOEXEC);
	void *const at = fd >= 0 && ftruncate(fd, sizeof(cgc_native_block)) == 0
		? mmap(nullptr, sizeof(cgc_native_block), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
	if (at == MAP_FAILED) { if (fd >= 0) close(fd); return fail("no memory to share with cgc-run"); }
	cgc_native_block *const b = static_cast<cgc_native_block *>(at); // all zero: STARTING
	b->magic = b->MAGIC;
	b->size = sizeof(*b);
	b->audio_rate = 48000;
	b->briefcase = -1;
	if (fram && fram_size == b->FRAM) { memcpy(b->fram, fram, b->FRAM); b->fram_valid = 1; }

	// Everything the child touches is made before the fork: between fork and exec of a program with threads only
	// async-signal-safe calls are allowed. The block is its descriptor 3
	const string log = log_path(set), log_arg = "log=" + log;
	const char *const argv[] = { helper.c_str(), "pulpf", set, "block=/proc/self/fd/3", log_arg.c_str(), nullptr };
	const char *const envp[] = { "PATH=/usr/bin:/bin", "HOME=/tmp", getenv("CGC_LOG_DISPLAYS") ? "CGC_LOG_DISPLAYS=1" : nullptr, nullptr };
	const pid_t pid = fork();
	if (pid == 0) {
		setsid();
		prctl(PR_SET_PDEATHSIG, SIGTERM); // the helper goes with the emulation thread
		if (fd == 3) fcntl(3, F_SETFD, 0); else dup2(fd, 3);
		syscall(SYS_close_range, 4u, ~0u, 0u);
		execve(helper.c_str(), const_cast<char *const *>(argv), const_cast<char *const *>(envp));
		_exit(127);
	}
	close(fd);
	if (pid < 0) { munmap(at, sizeof(*b)); return fail(string("cgc-run does not start: ") + strerror(errno)); }
	{
		const std::lock_guard<std::mutex> lock(g_lock);
		g.block = b;
		g.helper = pid;
		g.program = program;
		g.ended.clear();
		for (string &name : g.names) name.clear();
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

void cgc_pinmame_stop(void)
{
	const std::lock_guard<std::mutex> lock(g_lock);
	end_helper();
	if (g.block) munmap(g.block, sizeof(*g.block));
	g.block = nullptr;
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

int cgc_native_loading(void) { return g_starting ? 2 : 0; }

void pf_pinmame_lock(void) { g_switches.lock(); }
void pf_pinmame_unlock(void) { g_switches.unlock(); }

unsigned cgc_pinmame_read_memory(unsigned address, unsigned char *buffer, unsigned size)
{
	const std::lock_guard<std::mutex> lock(g_lock);
	return buffer && size && read_game(address, buffer, size) ? size : 0;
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

unsigned pf_pinmame_fram(unsigned char *dst, unsigned capacity)
{
	const cgc_native_block *const b = g.block;
	if (!b || !b->fram_valid) return 0;
	if (!dst || capacity < b->FRAM) return b->FRAM;
	const timespec nap = { 0, 100000 };
	for (int tries = 0; tries < 1000; tries++, nanosleep(&nap, nullptr)) {
		const uint32_t seq = b->fram_seq.load(std::memory_order_acquire);
		if (seq & 1) continue;
		memcpy(dst, b->fram, b->FRAM);
		std::atomic_thread_fence(std::memory_order_acquire);
		if (b->fram_seq.load(std::memory_order_relaxed) == seq) break;
	}
	return b->FRAM;
}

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
