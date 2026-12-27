// license:BSD-3-Clause

/* cgc-run - the helper process of PinMAME's Chicago Gaming sets on AArch64: it runs Pulp Fiction's own
   program as the native 32-bit process it is, with VPMU's board model answering its devices.

       cgc-run pulpf <set folder> [block=<file>] [log=<file>] [fram=<file>] [seconds=<n>] [level=<n>]
               [models=all] [press=<s>:<switch index>:<ms>[:<gap ms>:<times>]]...

   The set folder holds root/..., the files at their paths on the machine (VPMU's make_pf_romset.py); it is
   only read. The program runs in user, mount and network namespaces of its own, on a tmpfs that is gone
   with it: the small files are copied there, the sound banks are bound from the set. Its copy of `pin` gets
   two changes, because two things it does cannot be seen from outside:
   - it hands the PRU a transfer by setting a bit in shared memory and spins until the PRU clears it. The
     spin becomes one system call (a number ARM Linux does not use), which this process answers when the
     board model has done the transfer.
   - it reads the cabinet's 2x8 switch matrix by driving GPIO pins and reading others. The function becomes
     a read of the sixteen switches as this process keeps them in the GPIO page.
   Everything else goes through the devices it opens: their descriptors are placed at 1000 and up, and a
   seccomp filter hands the calls on those to this process (as spike2-run does for SPIKE 2).

   block= is the memory shared with libpinmame (cgc_native.h). Without it the helper runs by itself. */

#include "cgc_devices.h"
#include "cgc_native.h"
#include "cgc_align_so.h"

#include <algorithm>
#include <condition_variable>
#include <cerrno>
#include <cstdarg>
#include <csignal>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <linux/audit.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <poll.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

using std::string;
namespace fs = std::filesystem;

namespace {

constexpr int DEV_FD = 1000, DEV_FDS = 16;         // under FD_SETSIZE
constexpr uint32_t NR_TRANSFER = 223;              // no ARM system call
constexpr uint32_t PRUSS_SIZE = 0x80000, MAILBOX = 0x2000;
constexpr uint32_t GPIO0 = 0x44e07000, CABINET = 0xf00;
constexpr uint64_t PHYS_SIZE = 1ull << 32;         // /dev/mem: every register the program maps is plain memory
constexpr uint64_t DUMB_SIZE = 64ull << 24;        // the DRM buffers, each at its handle << 24
constexpr size_t COPY_LIMIT = 2u << 20;            // larger files of the set are bound, not copied

volatile sig_atomic_t g_stop = 0;
uint64_t g_t0;

uint64_t mono()
{
	timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec);
}

// The log is written by a thread of its own: the file is on the table's USB drive, where a write can take
// seconds, and the thread that answers the board must not wait for it
class log_writer
{
public:
	void open(const string &path) { m_file = path.empty() ? stderr : std::fopen(path.c_str(), "w"); if (m_file) m_thread = std::thread([this] { run(); }); }
	void line(const string &text)
	{
		char stamp[32];
		std::snprintf(stamp, sizeof(stamp), "%9.3f ", double(mono() - g_t0) / 1e9);
		{ const std::lock_guard<std::mutex> l(m_lock); if (m_lines.size() < 20000) m_lines.push_back(stamp + text + "\n"); }
		m_cv.notify_one();
	}
	void close()
	{
		if (!m_thread.joinable()) return;
		{ const std::lock_guard<std::mutex> l(m_lock); m_end = true; }
		m_cv.notify_one();
		m_thread.join();
		if (m_file != stderr) std::fclose(m_file);
	}
private:
	void run()
	{
		std::unique_lock<std::mutex> l(m_lock);
		while (true) {
			m_cv.wait(l, [this] { return m_end || !m_lines.empty(); });
			std::deque<string> lines;
			lines.swap(m_lines);
			const bool end = m_end;
			l.unlock();
			for (const string &s : lines) std::fputs(s.c_str(), m_file);
			std::fflush(m_file);
			l.lock();
			if (end && m_lines.empty()) return;
		}
	}
	FILE *m_file = nullptr;
	std::thread m_thread;
	std::mutex m_lock;
	std::condition_variable m_cv;
	std::deque<string> m_lines;
	bool m_end = false;
} g_log;

/* What the program prints and its two logs are memory here: each is emptied when it is over 4 MB. Their
   sizes, for the log */
string keep_small(int out_fd, pid_t game)
{
	constexpr off_t LIMIT = 4 << 20;
	struct stat st;
	string sizes;
	const string tmp = "/proc/" + std::to_string(game) + "/root/tmp/";
	for (const char *const name : { "", "z4.log", "score.log" }) {
		const string path = tmp + name;
		const int fd = *name ? open(path.c_str(), O_WRONLY | O_CLOEXEC) : out_fd;
		const bool there = fd >= 0 && fstat(fd, &st) == 0;
		sizes += (*name ? string(", ") + name + " " : string()) + (there ? std::to_string(st.st_size) : string("-"));
		if (there && st.st_blocks * 512 > LIMIT && ftruncate(fd, 0) == 0) sizes += " (emptied)";
		if (*name && fd >= 0) close(fd);
	}
	return sizes;
}

void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
void say(const char *format, ...)
{
	char b[1024];
	va_list a;
	va_start(a, format);
	std::vsnprintf(b, sizeof(b), format, a);
	va_end(a);
	g_log.line(b);
}

// ---------------------------------------------------------------- the program and its two changes

bool read_file(const string &path, std::vector<uint8_t> &out)
{
	FILE *f = std::fopen(path.c_str(), "rb");
	if (!f) return false;
	std::fseek(f, 0, SEEK_END);
	const long n = std::ftell(f);
	std::rewind(f);
	out.resize(n > 0 ? size_t(n) : 0);
	const bool ok = n >= 0 && std::fread(out.data(), 1, out.size(), f) == out.size();
	std::fclose(f);
	return ok;
}

// The one place a pattern is at, or npos
size_t find_once(const std::vector<uint8_t> &data, const std::vector<uint8_t> &what)
{
	const auto a = std::search(data.begin(), data.end(), what.begin(), what.end());
	if (a == data.end() || std::search(a + 1, data.end(), what.begin(), what.end()) != data.end()) return string::npos;
	return size_t(a - data.begin());
}

bool patch(std::vector<uint8_t> &pin, const pf_program &p, string &error)
{
	// str r2,[r4]; b; subs r3,#1; beq; ldr r1,[r4]; lsls r1,r1,#1; bpl: go, then wait for bit 30
	const size_t wait = find_once(pin, { 0x22,0x60, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x21,0x68, 0x49,0x00, 0xfa,0xd5 });
	// movw/movt r3,#100000; mov r1,r0; b; subs; beq; ldr r4,[r1]; lsls; bpl: a packet's answer is collected (two routines
	// have it), which another routine has sent off
	const std::vector<uint8_t> collect = { 0x48,0xf2,0xa0,0x63, 0xc0,0xf2,0x01,0x03, 0x01,0x46, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x0c,0x68, 0x62,0x00, 0xfa,0xd5 };
	size_t collects = 0;
	// mov r1,r0; mov ip,r7; movs r7,#223; svc 0; mov r7,ip; six nops
	const uint8_t take[] = { 0x01,0x46, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf };
	static_assert(sizeof(take) == 22);
	for (auto i = pin.begin(); (i = std::search(i, pin.end(), collect.begin(), collect.end())) != pin.end(); collects++) i = std::copy(std::begin(take), std::end(take), i);
	// the matrix read's first instructions after its literal load
	const size_t matrix = find_once(pin, { 0x2d,0xe9,0xf0,0x0f, 0xa2,0xb0, 0x19,0x7c });
	// str r6,[r0]; movw/movt r3,#100000; b; subs; beq; ldr; lsls; bpl: the firmware version, asked once at power-up
	const size_t version = find_once(pin, { 0x06,0x60, 0x48,0xf2,0xa0,0x63, 0xc0,0xf2,0x01,0x03, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x02,0x68, 0x52,0x00, 0xfa,0xd5 });
	if (wait == string::npos || version == string::npos || collects != 2 || matrix == string::npos || matrix < 2) { error = "the program's board transfer or cabinet switch code is not where it is looked for"; return false; }
	// str r2,[r4]; mov ip,r7; movs r7,#223; svc 0; mov r7,ip; nop; nop
	const uint8_t call[] = { 0x22,0x60, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x00,0xbf, 0x00,0xbf };
	std::copy(std::begin(call), std::end(call), pin.begin() + long(wait));
	// the same, with r0 kept: str r6,[r0]; push {r0}; ...; pop {r0}
	const uint8_t ask[] = { 0x06,0x60, 0x01,0xb4, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x01,0xbc, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf };
	std::copy(std::begin(ask), std::end(ask), pin.begin() + long(version));
	// movw/movt ip,#gpio_banks; ldr.w ip,[ip]; ldrh.w ip,[ip,#CABINET]; strh.w ip,[r0]; bx lr
	const auto mov = [](bool top, uint32_t v) {
		const uint16_t a = uint16_t((top ? 0xf2c0 : 0xf240) | ((v >> 11 & 1) << 10) | (v >> 12 & 15)), b = uint16_t(((v >> 8 & 7) << 12) | (12 << 8) | (v & 255));
		return std::pair<uint16_t, uint16_t>(a, b);
	};
	const auto lo = mov(false, p.gpio_banks & 0xffff), hi = mov(true, p.gpio_banks >> 16);
	const uint16_t stub[] = { lo.first, lo.second, hi.first, hi.second, 0xf8dc, 0xc000, 0xf8bc, uint16_t(0xc000 | CABINET), 0xf8a0, 0xc000, 0x4770 };
	std::memcpy(pin.data() + matrix - 2, stub, sizeof(stub));
	return true;
}

// ---------------------------------------------------------------- the child: the stage, then the program

struct plan
{
	string set, stage, level;
	std::vector<uint8_t> pin;     // the changed program
	int sock = -1, in = -1, out = -1;
};

[[noreturn]] void child(const plan &p)
{
	const auto fail = [](const string &what) { dprintf(2, "cgc-run: %s: %s\n", what.c_str(), std::strerror(errno)); _exit(111); };
	const auto put = [&](const string &path, const void *data, size_t size, mode_t mode) {
		const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, mode);
		if (fd < 0 || write(fd, data, size) != ssize_t(size)) fail(path);
		close(fd);
	};
	const auto text = [&](const string &path, const string &s) { put(path, s.data(), s.size(), 0644); };
	dup2(p.out, 2);
	prctl(PR_SET_PDEATHSIG, SIGKILL);
	prctl(PR_SET_TIMERSLACK, 30000);           // its loop sleeps 930 us for a millisecond
	setsid();
	const uid_t uid = getuid();
	const gid_t gid = getgid();
	if (unshare(CLONE_NEWUSER | CLONE_NEWNS | CLONE_NEWNET) != 0) fail("unshare");
	text("/proc/self/setgroups", "deny");
	text("/proc/self/uid_map", "0 " + std::to_string(uid) + " 1\n");
	text("/proc/self/gid_map", "0 " + std::to_string(gid) + " 1\n");
	if (mount("none", "/", nullptr, MS_REC | MS_PRIVATE, nullptr) != 0) fail("make / private");
	if (mount("cgc", p.stage.c_str(), "tmpfs", MS_NOSUID, "size=64m,mode=0755") != 0) fail("tmpfs");
	std::error_code ec;
	const string root = p.set + "/root";
	for (fs::recursive_directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
		const string from = it->path().string(), to = p.stage + from.substr(root.size());
		if (it->is_directory()) { fs::create_directories(to, ec); continue; }
		fs::create_directories(fs::path(to).parent_path(), ec);
		if (from.substr(root.size()) == "/home/ubuntu/pin/pin") { put(to, p.pin.data(), p.pin.size(), 0755); continue; }
		if (it->file_size() <= COPY_LIMIT) {
			std::vector<uint8_t> data;
			if (!read_file(from, data)) fail(from);
			put(to, data.data(), data.size(), 0755);
		} else {
			text(to, "");
			if (mount(from.c_str(), to.c_str(), nullptr, MS_BIND, nullptr) != 0) fail("bind " + from);
		}
	}
	if (ec) { errno = ec.value(); fail(root); }
	put(p.stage + "/libcgcalign.so", cgc_align_so, sizeof(cgc_align_so), 0755);
	for (const char *d : { "/dev", "/proc", "/tmp", "/var", "/sys/class/uio/uio0/maps/map0", "/sys/class/uio/uio0/maps/map1" })
		fs::create_directories(p.stage + d, ec);
	const string maps = p.stage + "/sys/class/uio/uio0/maps/";
	text(maps + "map0/addr", "0x4a300000\n");
	text(maps + "map0/size", "0x80000\n");
	text(maps + "map1/addr", "0x9c940000\n");
	text(maps + "map1/size", "0x40000\n");
	text(p.stage + "/sys/class/uio/uio0/name", "pruss_evt0\n");
	for (const char *d : { "/dev/null", "/dev/zero", "/dev/urandom" }) {
		text(p.stage + d, "");
		if (mount(d, (p.stage + d).c_str(), nullptr, MS_BIND, nullptr) != 0) fail(d);
	}
	if (mount("/proc", (p.stage + "/proc").c_str(), nullptr, MS_BIND | MS_REC, nullptr) != 0) fail("bind /proc");
	if (chroot(p.stage.c_str()) != 0 || chdir("/home/ubuntu/pin") != 0) fail("chroot");
	const rlimit files = { 4096, 4096 };
	setrlimit(RLIMIT_NOFILE, &files);

	// what goes to this helper. From here every 32-bit call is judged by it; this code is 64-bit and passes
	std::vector<sock_filter> f;
	const auto stmt = [&](uint16_t code, uint32_t k) { f.push_back(BPF_STMT(code, k)); };
	const auto jump = [&](uint16_t test, uint32_t k, uint8_t jt, uint8_t jf) { f.push_back(BPF_JUMP(uint16_t(BPF_JMP | test | BPF_K), k, jt, jf)); };
	const auto on = [&](uint32_t nr, uint32_t action) { jump(BPF_JEQ, nr, 0, 1); stmt(BPF_RET | BPF_K, action); };
	stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, arch));
	jump(BPF_JEQ, AUDIT_ARCH_ARM, 1, 0);
	stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
	stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, nr));
	on(NR_TRANSFER, SECCOMP_RET_USER_NOTIF);
	on(5, SECCOMP_RET_USER_NOTIF);            // open
	on(322, SECCOMP_RET_USER_NOTIF);          // openat
	// a user may set neither a real-time policy nor the clock; the machine's program is root and may
	for (const uint32_t nr : { 154u, 156u, 79u, 262u }) on(nr, SECCOMP_RET_ERRNO | 0); // sched_setparam, sched_setscheduler, settimeofday, clock_settime
	jump(BPF_JEQ, 3, 3, 0);                   // read, write, ioctl: the devices' descriptors
	jump(BPF_JEQ, 4, 2, 0);
	jump(BPF_JEQ, 54, 1, 0);
	stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
	stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, args));
	jump(BPF_JGE, DEV_FD, 0, 2);
	jump(BPF_JGE, DEV_FD + DEV_FDS, 1, 0);
	stmt(BPF_RET | BPF_K, SECCOMP_RET_USER_NOTIF);
	stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
	sock_fprog prog = { static_cast<unsigned short>(f.size()), f.data() };
	if (prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0) fail("no_new_privs");
	const int listener = int(syscall(SYS_seccomp, SECCOMP_SET_MODE_FILTER, SECCOMP_FILTER_FLAG_NEW_LISTENER, &prog));
	if (listener < 0) fail("seccomp");
	char byte = 0;
	iovec iov = { &byte, 1 };
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
	msghdr msg = {};
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	msg.msg_control = control;
	msg.msg_controllen = sizeof(control);
	cmsghdr *c = CMSG_FIRSTHDR(&msg);
	c->cmsg_level = SOL_SOCKET;
	c->cmsg_type = SCM_RIGHTS;
	c->cmsg_len = CMSG_LEN(sizeof(int));
	std::memcpy(CMSG_DATA(c), &listener, sizeof(int));
	if (sendmsg(p.sock, &msg, 0) < 0) fail("send the listener");
	dup2(p.in, 0);
	dup2(p.out, 1);
	for (int fd = 3; fd < 64; fd++) close(fd);
	char *const env[] = { const_cast<char *>("HOME=/home/ubuntu"), const_cast<char *>("PATH=/usr/local/bin:/usr/bin:/bin:/usr/local/sbin:/usr/sbin:/sbin"),
		const_cast<char *>("TERM=linux"), const_cast<char *>("SHELL=/bin/sh"), const_cast<char *>("USER=root"), const_cast<char *>("SDL_AUDIODRIVER=dsp"),
		const_cast<char *>("LD_PRELOAD=/libcgcalign.so"), nullptr };
	char *const argv[] = { const_cast<char *>("/home/ubuntu/pin/pin"), p.level.empty() ? nullptr : const_cast<char *>(p.level.c_str()), nullptr };
	execve(argv[0], argv, env);
	fail("exec pin");
	_exit(111);
}

int memory_file(const char *name, uint64_t size)
{
	const int fd = int(syscall(SYS_memfd_create, name, MFD_CLOEXEC));
	if (fd < 0 || ftruncate(fd, off_t(size)) != 0) { std::perror(name); std::exit(1); }
	return fd;
}

// Where the program has the PRU's memory: the mapping of ours that `inside` is in
uint32_t mapping_of(pid_t pid, uint32_t inside)
{
	FILE *f = std::fopen(("/proc/" + std::to_string(pid) + "/maps").c_str(), "r");
	char line[512];
	uint32_t found = 0;
	while (f && !found && std::fgets(line, sizeof(line), f)) {
		unsigned long from = 0, to = 0, offset = 0;
		if (std::sscanf(line, "%lx-%lx %*s %lx", &from, &to, &offset) == 3 && inside >= from && inside < to && std::strstr(line, "memfd:pruss")) found = uint32_t(from - offset);
	}
	if (f) std::fclose(f);
	return found;
}

struct press { uint64_t at; int index; bool closed; };

} // anonymous namespace

int main(int argc, char **argv)
{
	g_t0 = mono();
	if (argc < 3 || string(argv[1]) != "pulpf") { std::fprintf(stderr, "usage: cgc-run pulpf <set folder> [block=] [log=] [fram=] [seconds=] [level=] [models=all] [press=s:index:ms[:gap:times]]\n"); return 2; }
	plan p;
	p.set = argv[2];
	string block_path, log_path, fram_path, dump_path;
	double seconds = 0;
	bool all_models = false;
	std::vector<press> presses;
	for (int i = 3; i < argc; i++) {
		const string a = argv[i];
		const size_t eq = a.find('=');
		const string key = a.substr(0, eq), value = eq == string::npos ? "" : a.substr(eq + 1);
		if (key == "block") block_path = value;
		else if (key == "log") log_path = value;
		else if (key == "fram") fram_path = value;
		else if (key == "seconds") seconds = std::atof(value.c_str());
		else if (key == "dump") dump_path = value;
		else if (key == "level") p.level = value;
		else if (key == "models") all_models = value == "all";
		else if (key == "press") {
			double at = 0, ms = 100, gap = 0; int index = -1, times = 1;
			if (std::sscanf(value.c_str(), "%lf:%d:%lf:%lf:%d", &at, &index, &ms, &gap, &times) < 2) continue;
			for (int n = 0; n < times; n++, at += (ms + gap) / 1000) {
				presses.push_back({ uint64_t(at * 1e9), index, true });
				presses.push_back({ uint64_t((at + ms / 1000) * 1e9), index, false });
			}
		}
	}
	std::stable_sort(presses.begin(), presses.end(), [](const press &a, const press &b) { return a.at < b.at; });

	// the shared block: the host's file, or memory of this process
	const int block_fd = block_path.empty() ? memory_file("block", sizeof(cgc_native_block)) : open(block_path.c_str(), O_RDWR | O_CLOEXEC);
	void *const at = block_fd < 0 ? MAP_FAILED : mmap(nullptr, sizeof(cgc_native_block), PROT_READ | PROT_WRITE, MAP_SHARED, block_fd, 0);
	if (at == MAP_FAILED) { std::fprintf(stderr, "cgc-run: %s: %s\n", block_path.c_str(), std::strerror(errno)); return 1; }
	cgc_native_block &b = *static_cast<cgc_native_block *>(at);
	if (block_path.empty()) { b.magic = b.MAGIC; b.size = sizeof(b); }
	if (b.magic != b.MAGIC || b.size != sizeof(b)) { std::fprintf(stderr, "cgc-run: the library's block is of another version\n"); return 1; }
	const auto stopped = [&](const string &why) {
		say("stop: %s", why.c_str());
		std::snprintf(b.reason, sizeof(b.reason), "%s", why.c_str());
		b.status.store(b.STOPPED, std::memory_order_release);
	};

	// the program, changed for this run
	string error;
	const pf_program *program = nullptr;
	if (!read_file(p.set + "/root/home/ubuntu/pin/pin", p.pin)) error = "the set has no root/home/ubuntu/pin/pin";
	else {
		b.program_crc = pf_crc32(p.pin.data(), p.pin.size());
		program = pf_program_for(b.program_crc);
		if (!program) error = "the game program is not a Pulp Fiction release this knows";
		else patch(p.pin, *program, error);
	}
	std::vector<uint8_t> fram;
	if (!fram_path.empty() && read_file(fram_path, fram) && fram.size() == b.FRAM) { std::memcpy(b.fram, fram.data(), b.FRAM); b.fram_valid = 1; }

	const int pruss_fd = memory_file("pruss", PRUSS_SIZE), gpio_fd = memory_file("mem", PHYS_SIZE), dumb_fd = memory_file("dumb", DUMB_SIZE), out_fd = memory_file("out", 0);
	fcntl(out_fd, F_SETFL, O_APPEND);         // so that it can be cut (keep_small)
	uint8_t *const pruss = static_cast<uint8_t *>(mmap(nullptr, PRUSS_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, pruss_fd, 0));
	uint8_t *const gpio = static_cast<uint8_t *>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, gpio_fd, GPIO0));
	const int null_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
	if (pruss == MAP_FAILED || gpio == MAP_FAILED) { std::perror("mmap"); return 1; }
	const uint32_t pruss_v2 = 0x4e82a900;     // the interrupt controller's revision: an AM335x's PRUSS
	std::memcpy(pruss + 0x20000, &pruss_v2, 4);

	int sock[2], in[2];
	char stage[] = "/tmp/cgc-run.XXXXXX";
	if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sock) != 0 || pipe2(in, O_CLOEXEC) != 0 || !mkdtemp(stage)) { std::perror("cgc-run"); return 1; }
	p.stage = stage;
	p.sock = sock[1];
	p.in = in[0];
	p.out = out_fd;
	const pid_t host = getppid();
	pid_t game = 0;
	if (error.empty()) {
		game = fork();                         // before this process has a second thread
		if (game == 0) child(p);
	}
	close(sock[1]);
	prctl(PR_SET_PDEATHSIG, SIGTERM);
	if (!block_path.empty() && getppid() != host) g_stop = 1;
	signal(SIGTERM, [](int) { g_stop = 1; });
	signal(SIGINT, [](int) { g_stop = 1; });
	g_log.open(log_path);
	say("cgc-run: Pulp Fiction %s from %s, process %d", program ? program->version : "?", p.set.c_str(), int(game));

	int listener = -1;
	if (error.empty() && game > 0) {
		pollfd pf = { sock[0], POLLIN, 0 };
		char byte;
		iovec iov = { &byte, 1 };
		alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
		msghdr msg = {};
		msg.msg_iov = &iov;
		msg.msg_iovlen = 1;
		msg.msg_control = control;
		msg.msg_controllen = sizeof(control);
		if (poll(&pf, 1, 60000) > 0 && recvmsg(sock[0], &msg, MSG_CMSG_CLOEXEC) == 1)
			for (cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c))
				if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) std::memcpy(&listener, CMSG_DATA(c), sizeof(int));
		if (listener < 0) error = "the program's surroundings could not be made";
	}

	cgc_memory memory;
	memory.attach(game);
	cgc_devices devices(memory);
	if (error.empty()) {
		say("start: the stage is made (%.0f ms)", double(mono() - g_t0) / 1e6);
		cgc_devices::config cfg;
		// what the displays show, several lines a second in a game, only when asked for
		static const bool displays = std::getenv("CGC_LOG_DISPLAYS") != nullptr;
		cfg.log = [](const string &line) { if (displays || line.rfind("pf displays ", 0) != 0) g_log.line(line); };
		timespec wall;
		clock_gettime(CLOCK_REALTIME, &wall);
		cfg.wall_base_ns = uint64_t(wall.tv_sec) * 1000000000ull + uint64_t(wall.tv_nsec);
		devices.start(cfg);
		devices.pf_set_program(*program);
		devices.pf_set_models(true, all_models, all_models);
		if (b.fram_valid) std::memcpy(devices.pf_fram().data(), b.fram, b.FRAM);
		for (const int i : { 0, 5, 6, 7, 8, 9, 10, 28, 32, 33, 34, 35, 67 }) devices.pf_set_switch_index(i, true); // empty, the door shut (VPMU's pf_rest)
		if (all_models) devices.pf_set_trough(4);
		b.game_pid = game;
	}
	const auto cabinet = [&] {                 // as the matrix function leaves them: 0 is closed
		uint16_t v = 0xffff;
		for (int i = 0; i < 16; i++) if (devices.pf_switch_index_closed(64 + i)) v = uint16_t(v & ~(1u << i));
		std::memcpy(gpio + CABINET, &v, 2);
	};
	uint64_t came_on[39 * 8] = {};
	uint8_t raw[39] = {};
	const auto publish = [&](uint64_t at) {
		uint8_t image[39];
		for (int n = 0; n < 39; n++) {
			const uint8_t is = devices.pf_outputs()[n];
			image[n] = is;
			for (int k = 0; k < 8; k++) {
				uint64_t &on = came_on[8 * n + k];
				if (is & ~raw[n] & (1 << k)) on = at + 1;
				else if (!(is & (1 << k)) && on && at < on + b.HOLD) image[n] |= uint8_t(1 << k);
			}
			raw[n] = is;
		}
		b.out_seq.fetch_add(1, std::memory_order_relaxed);
		std::atomic_thread_fence(std::memory_order_release);
		std::memcpy(b.image, image, 39);
		std::memcpy(b.bbox, devices.pf_bbox(), 3);
		for (int n = 0; n < 5; n++) std::memcpy(b.pwm + 16 * n, devices.pf_pwm(n), 16);
		for (uint32_t n = 0; n < b.LEVELS; n++) b.levels[n] = devices.pf_lamp_level(int(n));
		for (int d = 1; d <= 5; d++) std::memcpy(b.digits[d], devices.pf_digits(d), 28);
		for (int n = 0; n < 80; n++) b.closed[n] = devices.pf_switch_index_closed(n) ? 1 : 0;
		b.briefcase = devices.pf_briefcase_position();
		b.out_seq.fetch_add(1, std::memory_order_release);
	};
	const auto publish_fram = [&] {
		if (std::memcmp(b.fram, devices.pf_fram().data(), b.FRAM) == 0 && b.fram_valid) return;
		b.fram_seq.fetch_add(1);
		std::memcpy(b.fram, devices.pf_fram().data(), b.FRAM);
		b.fram_valid = 1;
		b.fram_seq.fetch_add(1);
	};
	const auto take_audio = [&] {
		int16_t s[2 * 1024];
		b.audio_rate.store(devices.pf_audio_rate(), std::memory_order_relaxed);
		while (const size_t n = devices.pf_audio_take(s, 1024)) {
			uint32_t head = b.audio_head.load(std::memory_order_relaxed);
			if (block_path.empty()) { b.audio_head.store(head + uint32_t(n)); continue; }
			const uint32_t room = b.AUDIO_FRAMES - (head - b.audio_tail.load(std::memory_order_acquire));
			for (size_t i = 0; i < std::min<size_t>(n, room); i++, head++) {
				b.audio[2 * (head % b.AUDIO_FRAMES)] = s[2 * i];
				b.audio[2 * (head % b.AUDIO_FRAMES) + 1] = s[2 * i + 1];
			}
			b.audio_head.store(head, std::memory_order_release);
		}
	};
	if (error.empty()) { cabinet(); publish(0); publish_fram(); }

	seccomp_notif_sizes sizes = {};
	syscall(SYS_seccomp, SECCOMP_GET_NOTIF_SIZES, 0, &sizes);
	std::vector<unsigned char> req_buf(std::max<size_t>(sizes.seccomp_notif, sizeof(seccomp_notif))), resp_buf(std::max<size_t>(sizes.seccomp_notif_resp, sizeof(seccomp_notif_resp)));
	cgc_devices::handle handles[DEV_FDS];
	int next_fd = 0;
	struct waiting { uint64_t due, id; bool again; int32_t result; uint32_t fd, buf, len; };
	std::vector<waiting> waits;
	size_t press_at = 0;
	const uint8_t *mailbox = pruss + MAILBOX;
	uint64_t next_slow = 0, next_stats = 0, busy = 0, worst = 0, last_transfer = 0, longest_gap = 0;
	uint64_t transfers = 0, calls = 0, slow_answers = 0;
	const auto answer = [&](uint64_t id, int64_t value) {
		std::fill(resp_buf.begin(), resp_buf.end(), 0);
		seccomp_notif_resp &r = *reinterpret_cast<seccomp_notif_resp *>(resp_buf.data());
		r.id = id;
		if (value < 0) r.error = int32_t(value); else r.val = value;
		ioctl(listener, SECCOMP_IOCTL_NOTIF_SEND, &r);
	};
	const auto pass = [&](uint64_t id) {
		std::fill(resp_buf.begin(), resp_buf.end(), 0);
		seccomp_notif_resp &r = *reinterpret_cast<seccomp_notif_resp *>(resp_buf.data());
		r.id = id;
		r.flags = SECCOMP_USER_NOTIF_FLAG_CONTINUE;
		ioctl(listener, SECCOMP_IOCTL_NOTIF_SEND, &r);
	};
	bool ended = false;
	int status = 0;
	string why;
	while (error.empty() && !g_stop && !b.stop.load(std::memory_order_relaxed)) {
		uint64_t now = mono() - g_t0, wake = now + 100000000ull;
		if (seconds > 0 && double(now) > seconds * 1e9) { why = "the time asked for is over"; break; }
		for (size_t i = 0; i < waits.size();) {
			waiting w = waits[i];
			if (w.due > now) { wake = std::min(wake, w.due); i++; continue; }
			waits.erase(waits.begin() + long(i));
			if (w.again) {                       // a write to /dev/dsp whose buffer was full
				uint64_t due = 0;
				string note;
				const int32_t r = devices.write(handles[w.fd - DEV_FD], w.buf, w.len, now, due, note);
				memory.flush();
				if (!note.empty()) g_log.line(note);
				if (r == cgc_devices::WAIT) { w.due = due; waits.push_back(w); wake = std::min(wake, due); continue; }
				take_audio();
				w.result = r;
			}
			answer(w.id, w.result);
		}
		if (now >= next_slow) {
			next_slow = now + 100000000ull;
			publish_fram();
			if (waitpid(game, &status, WNOHANG) == game) { ended = true; why = WIFSIGNALED(status) ? "the program ended with signal " + std::to_string(WTERMSIG(status)) : "the program ended with status " + std::to_string(WEXITSTATUS(status)); break; }
		}
		if (now >= next_stats) {
			const string kept = keep_small(out_fd, game);
			if (next_stats) say("stats: %llu transfers, %llu other calls in 10 s; busy %.1f %%, longest answer %.2f ms, %llu over 1 ms; longest gap between transfers %.1f ms; sound %.1f s so far; the program printed %s",
				(unsigned long long)transfers, (unsigned long long)calls, double(busy) / 1e8, double(worst) / 1e6, (unsigned long long)slow_answers, double(longest_gap) / 1e6, double(b.audio_head.load()) / 48000, kept.c_str());
			transfers = calls = busy = worst = longest_gap = slow_answers = 0;
			next_stats = now + 10000000000ull;
		}
		now = mono() - g_t0;
		const uint64_t left = wake > now ? wake - now : 0;
		const timespec timeout = { time_t(left / 1000000000ull), long(left % 1000000000ull) };
		pollfd pf = { listener, POLLIN, 0 };
		if (ppoll(&pf, 1, &timeout, nullptr) <= 0) continue;
		if (pf.revents & (POLLHUP | POLLERR)) { waitpid(game, &status, 0); ended = true; why = "the program ended"; break; }
		std::fill(req_buf.begin(), req_buf.end(), 0);
		if (ioctl(listener, SECCOMP_IOCTL_NOTIF_RECV, req_buf.data()) < 0) continue;
		const seccomp_notif &n = *reinterpret_cast<const seccomp_notif *>(req_buf.data());
		const uint32_t nr = uint32_t(n.data.nr), a0 = uint32_t(n.data.args[0]), a1 = uint32_t(n.data.args[1]), a2 = uint32_t(n.data.args[2]);
		now = mono() - g_t0;
		if (nr == NR_TRANSFER) {
			uint32_t base = 0, word = 0;
			if (!memory.shared() && memory.read32(program->pru_base, base) && base) {
				const uint32_t map = mapping_of(game, base);
				say("start: the program's first transfer; the PRU's memory is at 0x%08x, the mailbox 0x%x into it", map, base + MAILBOX - map);
				if (!map) { why = "the PRU's memory is not where the program has it"; break; }
				memory.share(map, pruss, PRUSS_SIZE);
				mailbox = pruss + (base + MAILBOX - map);
				b.status.store(b.RUNNING, std::memory_order_release);
			}
			std::memcpy(&word, mailbox, 4);
			const bool packet = (word & 0xffff) == 41;
			if (packet) {
				// the host's switch changes, at most one a switch for a packet: the program sees both edges of a tap
				bool changed[80] = {}, cab = false;
				const auto set = [&](int index, bool closed) {
					if (index < 0 || index >= 80) return true;
					if (changed[index]) return false;
					changed[index] = devices.pf_switch_index_closed(index) != closed;
					devices.pf_set_switch_index(index, closed);
					cab |= index >= 64;
					return true;
				};
				uint32_t tail = b.sw_tail.load(std::memory_order_relaxed);
				while (tail != b.sw_head.load(std::memory_order_acquire) && set(b.sw_ring[tail % b.SWITCH_RING] & 0xff, (b.sw_ring[tail % b.SWITCH_RING] >> 8) != 0)) tail++;
				b.sw_tail.store(tail, std::memory_order_release);
				for (; press_at < presses.size() && presses[press_at].at <= now && set(presses[press_at].index, presses[press_at].closed); press_at++)
					say("press: switch %d (%s) %s", presses[press_at].index, devices.pf_switch_name(presses[press_at].index).c_str(), presses[press_at].closed ? "closed" : "open");
				if (cab) cabinet();
			}
			devices.pf_poll(now);
			memory.flush();
			answer(n.id, 0);
			if (packet) { publish(now); b.packets.fetch_add(1, std::memory_order_relaxed); }
			transfers++;
			if (last_transfer) longest_gap = std::max(longest_gap, now - last_transfer);
			last_transfer = now;
		} else if (nr == 5 || nr == 322) {
			string path;
			if (!memory.read_string(nr == 5 ? a0 : a1, path) || path.rfind("/dev/", 0) != 0 || path == "/dev/null" || path == "/dev/zero" || path == "/dev/urandom") { pass(n.id); continue; }
			const cgc_devices::kind k = devices.kind_for_path(path);
			int fd = -1;
			if (path == "/dev/mem") fd = gpio_fd;
			else if (k == cgc_devices::kind::uio) fd = pruss_fd;
			else if (k == cgc_devices::kind::drm) fd = dumb_fd;
			else if (k == cgc_devices::kind::oss_dsp || k == cgc_devices::kind::pf_spi || k == cgc_devices::kind::rtc) fd = null_fd;
			if (fd < 0) { say("open %s: no such device", path.c_str()); answer(n.id, -ENOENT); continue; }
			const int slot = next_fd++ % DEV_FDS;
			seccomp_notif_addfd add = {};
			add.id = n.id;
			add.srcfd = uint32_t(fd);
			add.flags = SECCOMP_ADDFD_FLAG_SETFD;
			add.newfd = uint32_t(DEV_FD + slot);
			const int got = ioctl(listener, SECCOMP_IOCTL_NOTIF_ADDFD, &add);
			say("open %s: descriptor %d", path.c_str(), got);
			handles[slot] = {};
			handles[slot].type = k;
			handles[slot].path = path;
			answer(n.id, got < 0 ? -EIO : got);
			calls++;
		} else {
			cgc_devices::handle &h = handles[(a0 - DEV_FD) % DEV_FDS];
			uint64_t due = 0;
			string note;
			int32_t r = -EINVAL;
			if (nr == 54) r = devices.ioctl(h, a1, a2, now, due, note);
			else if (nr == 4) r = devices.write(h, a1, a2, now, due, note);
			else if (nr == 3) r = devices.read(h, a1, a2, now, due, note);
			memory.flush();
			if (!note.empty()) g_log.line(note);
			calls++;
			if (r == cgc_devices::WAIT) waits.push_back({ due, n.id, true, 0, a0, a1, a2 });
			else if (nr == 3 && h.type == cgc_devices::kind::uio) {} // a wait for the PRU's interrupt: none comes
			else if (due > now) waits.push_back({ due, n.id, false, r, 0, 0, 0 });
			else answer(n.id, r);
			if (h.type == cgc_devices::kind::oss_dsp) take_audio();
		}
		const uint64_t took = mono() - g_t0 - now;
		busy += took;
		worst = std::max(worst, took);
		slow_answers += took > 1000000;
	}

	if (error.empty()) {
		publish_fram();
		if (!dump_path.empty()) {              // dump=<folder>: the program's own logs and its three pictures
			std::error_code ec;
			for (const char *n : { "z4.log", "score.log" }) fs::copy_file("/proc/" + std::to_string(game) + "/root/tmp/" + n, dump_path + "/" + n, fs::copy_options::overwrite_existing, ec);
			std::vector<uint8_t> picture(1280 * 768 * 2);
			for (int n = 1; n <= 3; n++)
				if (pread(dumb_fd, picture.data(), picture.size(), off_t(n) << 24) == ssize_t(picture.size()))
					if (FILE *f = std::fopen((dump_path + "/picture" + std::to_string(n) + ".rgb565").c_str(), "wb")) { std::fwrite(picture.data(), 1, picture.size(), f); std::fclose(f); }
		}
		if (!ended) g_log.line(devices.pf_summary());
		if (!ended) { rusage u; kill(game, SIGKILL); wait4(game, &status, 0, &u); say("the program used %.1f s of processor time in %.1f s", double(u.ru_utime.tv_sec + u.ru_stime.tv_sec) + double(u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6, double(mono() - g_t0) / 1e9); }
		if (!fram_path.empty()) if (FILE *f = std::fopen(fram_path.c_str(), "wb")) { std::fwrite(b.fram, 1, b.FRAM, f); std::fclose(f); }
	} else if (game > 0) { kill(game, SIGKILL); waitpid(game, &status, 0); }
	b.game_pid = 0;
	struct stat st;
	if (fstat(out_fd, &st) == 0 && st.st_size) { // what the program printed: its last 16 KB
		std::vector<char> text(size_t(std::min<off_t>(st.st_size, 16384)));
		const ssize_t got = pread(out_fd, text.data(), text.size(), st.st_size - off_t(text.size()));
		g_log.line("the program's own output:\n" + string(text.data(), size_t(std::max<ssize_t>(got, 0))));
	}
	stopped(!error.empty() ? error : !why.empty() ? why : "asked to");
	rmdir(stage);
	g_log.close();
	return error.empty() && !ended ? 0 : 1;
}
