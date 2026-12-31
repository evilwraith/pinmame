// license:BSD-3-Clause

/* cgc-run - the helper process of PinMAME's Chicago Gaming sets on AArch64: it runs a machine's own program as
   the native process it is, a 32-bit one but for the last, with VPMU's board models answering its devices.

       cgc-run pulpf|wpc|cc|totan <set folder> [block=<file>] [dumb=<file>] [log=<file>] [fram=<file>] [seconds=<n>]
               [level=<n>] [press=<s>:<switch>:<ms>[:<gap ms>:<times>]]... [dump=<folder>] [the game's own options]

   The set folder holds root/..., the files at their paths on the machine (VPMU's ROM builder); it is only
   read. The program runs in user, mount and network namespaces of its own, on a tmpfs that is gone with it:
   the small files are copied there, the large ones and the folders of sounds are bound from the set.
   The program is changed where it does what cannot be seen from outside: it then makes a system call that ARM
   Linux does not have, which this process answers (cgc_run_pf.cpp Pulp Fiction, cgc_run_wpc.cpp the WPC
   remakes, cgc_run_cc.cpp Cactus Canyon). Everything else goes through the devices it opens: their descriptors are placed at 1000 and up, and
   a seccomp filter hands the calls on those to this process (as spike2-run does for SPIKE 2).
   Arabian Nights' program is a 64-bit one, and its devices are a library in its own process (cgc_run_totan.cpp).

   block= is the memory shared with libpinmame (cgc_native.h), dumb= the program's pictures. Without them the
   helper runs by itself. */

#include "cgc_run.h"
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
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/statvfs.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

using std::string;
namespace fs = std::filesystem;

namespace {

constexpr int DEV_FD = 1000, DEV_FDS = 16;         // under FD_SETSIZE
constexpr uint64_t PHYS_SIZE = 1ull << 32;         // /dev/mem: every register the program maps is plain memory
constexpr size_t COPY_LIMIT = 2u << 20;            // larger files of the set are bound, not copied, but for programs and libraries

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
	for (const char *const name : { "", "z4.log", "z5.log", "score.log" }) {
		const string path = tmp + name;
		const int fd = *name ? open(path.c_str(), O_WRONLY | O_CLOEXEC) : out_fd;
		const bool there = fd >= 0 && fstat(fd, &st) == 0;
		if (*name && !there) { if (fd >= 0) close(fd); continue; }
		sizes += (*name ? string(", ") + name + " " : string()) + (there ? std::to_string(st.st_size) : string("-"));
		if (there && st.st_blocks * 512 > LIMIT && ftruncate(fd, 0) == 0) sizes += " (emptied)";
		if (*name && fd >= 0) close(fd);
	}
	return sizes;
}

} // anonymous namespace

void say(const char *format, ...)
{
	char b[1024];
	va_list a;
	va_start(a, format);
	std::vsnprintf(b, sizeof(b), format, a);
	va_end(a);
	g_log.line(b);
}

int memory_file(const char *name, uint64_t size)
{
	const int fd = int(syscall(SYS_memfd_create, name, MFD_CLOEXEC));
	if (fd < 0 || ftruncate(fd, off_t(size)) != 0) { std::perror(name); std::exit(1); }
	return fd;
}

static int g_physical = -1;
uint8_t *physical(uint32_t page)
{
	void *const at = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, g_physical, off_t(page));
	if (at == MAP_FAILED) { std::perror("mmap"); std::exit(1); }
	return static_cast<uint8_t *>(at);
}

namespace {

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

// ---------------------------------------------------------------- the child: the stage, then the program

struct plan
{
	string set, stage, level;
	const cgc_game *game = nullptr;
	std::vector<uint8_t> program; // changed for this run
	std::vector<uint32_t> calls;
	int sock = -1, in = -1, out = -1, block = -1, dumb = -1;
};

/* An RK3588 has four cores that are two and a half times as fast as the other four, on which a program with
   drawing, sound and a packet to its boards each millisecond in one loop does not keep up: this process and
   what it becomes stay on the fast ones, where there are three or more */
void keep_to_fast_cores()
{
	cpu_set_t allowed, fast;
	int capacity[CPU_SETSIZE] = {}, top = 0, fast_ones = 0;
	if (sched_getaffinity(0, sizeof(allowed), &allowed) != 0) return;
	for (int n = 0; n < CPU_SETSIZE; n++) {
		if (!CPU_ISSET(n, &allowed)) continue;
		FILE *const f = std::fopen(("/sys/devices/system/cpu/cpu" + std::to_string(n) + "/cpu_capacity").c_str(), "r");
		if (!f) return;                        // the cores are alike
		if (std::fscanf(f, "%d", &capacity[n]) != 1) capacity[n] = 0;
		std::fclose(f);
		top = std::max(top, capacity[n]);
	}
	CPU_ZERO(&fast);
	for (int n = 0; n < CPU_SETSIZE; n++)
		if (capacity[n] && capacity[n] * 10 >= top * 9) { CPU_SET(n, &fast); fast_ones++; }
	if (fast_ones >= 3) sched_setaffinity(0, sizeof(fast), &fast);
}

// A descriptor from the child to this process
bool send_descriptor(int sock, int fd)
{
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
	std::memcpy(CMSG_DATA(c), &fd, sizeof(int));
	return sendmsg(sock, &msg, 0) >= 0;
}

int receive_descriptor(int sock)
{
	int fd = -1;
	pollfd pf = { sock, POLLIN, 0 };
	char byte;
	iovec iov = { &byte, 1 };
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
	msghdr msg = {};
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	msg.msg_control = control;
	msg.msg_controllen = sizeof(control);
	if (poll(&pf, 1, 60000) > 0 && recvmsg(sock, &msg, MSG_CMSG_CLOEXEC) == 1)
		for (cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c))
			if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) std::memcpy(&fd, CMSG_DATA(c), sizeof(int));
	return fd;
}

// The child's network has the loopback alone, which is down at first: up, with something that listens at a port
int listen_on(int port)
{
	const int s = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0), one = 1;
	ifreq up = {};
	std::strcpy(up.ifr_name, "lo");
	up.ifr_flags = IFF_UP | IFF_RUNNING;
	sockaddr_in at = {};
	at.sin_family = AF_INET;
	at.sin_port = htons(uint16_t(port));
	at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	const bool ok = s >= 0 && ioctl(s, SIOCSIFFLAGS, &up) == 0 && setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) == 0
		&& bind(s, reinterpret_cast<const sockaddr *>(&at), sizeof(at)) == 0 && listen(s, 4) == 0;
	return ok ? s : -1;
}

bool is_elf(const string &path)
{
	char magic[4] = {};
	const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
	const bool elf = fd >= 0 && read(fd, magic, sizeof(magic)) == 4 && std::memcmp(magic, "\177ELF", 4) == 0;
	if (fd >= 0) close(fd);
	return elf;
}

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
	if (const int port = p.game->listen_port(); port && !send_descriptor(p.sock, listen_on(port))) fail("listen");
	if (mount("none", "/", nullptr, MS_REC | MS_PRIVATE, nullptr) != 0) fail("make / private");
	if (mount("cgc", p.stage.c_str(), "tmpfs", MS_NOSUID, "size=64m,mode=0755") != 0) fail("tmpfs");
	std::error_code ec;
	const string root = p.set + "/root", program = p.game->program(), home = program.substr(0, program.rfind('/'));
	const auto bind = [&](const string &from, const string &to) { if (mount(from.c_str(), to.c_str(), nullptr, MS_BIND, nullptr) != 0) fail("bind " + from); };
	for (fs::recursive_directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
		const string from = it->path().string(), to = p.stage + from.substr(root.size());
		if (it->is_directory()) {
			if (from.substr(root.size()) == p.game->kept_out()) { it.disable_recursion_pending(); continue; }
			fs::create_directories(to, ec);
			if (p.game->data_folders() && it->path().parent_path() == root + home) { // a folder of data: as it is, and read only
				bind(from, to);
				struct statvfs v;
				unsigned long keep = 0;
				if (statvfs(to.c_str(), &v) == 0)
					keep = (v.f_flag & ST_NOSUID ? (unsigned long)MS_NOSUID : 0ul) | (v.f_flag & ST_NODEV ? (unsigned long)MS_NODEV : 0ul) | (v.f_flag & ST_NOEXEC ? (unsigned long)MS_NOEXEC : 0ul)
						| (v.f_flag & ST_NOATIME ? (unsigned long)MS_NOATIME : 0ul) | (v.f_flag & ST_NODIRATIME ? (unsigned long)MS_NODIRATIME : 0ul) | (v.f_flag & ST_RELATIME ? (unsigned long)MS_RELATIME : 0ul);
				if (mount(nullptr, to.c_str(), nullptr, MS_REMOUNT | MS_BIND | MS_RDONLY | keep, nullptr) != 0) fail("make read only " + from);
				it.disable_recursion_pending();
			}
			continue;
		}
		fs::create_directories(fs::path(to).parent_path(), ec);
		if (from.substr(root.size()) == program) { put(to, p.program.data(), p.program.size(), 0755); continue; }
		if (it->file_size() <= COPY_LIMIT || is_elf(from)) { // an ordinary cabinet's drive is noexec: a library maps from memory only
			std::vector<uint8_t> data;
			if (!read_file(from, data)) fail(from);
			put(to, data.data(), data.size(), 0755);
		} else {
			text(to, "");
			bind(from, to);
		}
	}
	if (ec) { errno = ec.value(); fail(root); }
	const bool own = p.game->own_devices();
	if (own) keep_to_fast_cores();
	put(p.stage + "/libcgcalign.so", cgc_align_so, sizeof(cgc_align_so), 0755);
	for (const char *d : { "/dev", "/proc", "/tmp", "/var" }) fs::create_directories(p.stage + d, ec);
	p.game->stage([&](const string &path, const string &what) {
		fs::create_directories(fs::path(p.stage + path).parent_path(), ec);
		if (path.back() == '/') return;
		if (what.rfind("=", 0) == 0) { text(p.stage + path, ""); bind(what.substr(1), p.stage + path); return; }
		if (what.rfind("->", 0) != 0) { text(p.stage + path, what); return; }
		if (symlink(what.c_str() + 2, (p.stage + path).c_str()) != 0) fail("link " + path);
	});
	for (const char *d : { "/dev/null", "/dev/zero", "/dev/urandom" }) {
		text(p.stage + d, "");
		bind(d, p.stage + d);
	}
	if (mount("/proc", (p.stage + "/proc").c_str(), nullptr, MS_BIND | MS_REC, nullptr) != 0) fail("bind /proc");
	if (chroot(p.stage.c_str()) != 0 || chdir(home.c_str()) != 0) fail("chroot");
	const rlimit files = { 4096, 4096 };
	setrlimit(RLIMIT_NOFILE, &files);

	std::vector<string> env = p.game->environment();
	for (const char *e : { "PATH=/usr/local/bin:/usr/bin:/bin:/usr/local/sbin:/usr/sbin:/sbin", "TERM=linux", "SHELL=/bin/sh", "USER=root" }) env.push_back(e);
	const auto run = [&] {
		std::vector<char *> envp;
		for (string &e : env) envp.push_back(e.data());
		envp.push_back(nullptr);
		dup2(p.in, 0);
		dup2(p.out, 1);
		for (int fd = 3; fd < 64; fd++) close(fd);
		char *const argv[] = { const_cast<char *>(program.c_str()), p.level.empty() ? nullptr : const_cast<char *>(p.level.c_str()), nullptr };
		execve(argv[0], argv, envp.data());
		fail("exec " + program);
	};
	if (own) {                                 // it finds the host's memory by these
		constexpr int BLOCK = 100, DUMB = 101;
		if (dup2(p.block, BLOCK) < 0 || dup2(p.dumb, DUMB) < 0) fail("dup2");
		env.push_back("CGC_BLOCK=" + std::to_string(BLOCK));
		env.push_back("CGC_DUMB=" + std::to_string(DUMB));
		if (prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0) fail("no_new_privs");
		run();
	}
	env.push_back("LD_PRELOAD=/libcgcalign.so");

	// what goes to this helper. From here every 32-bit call is judged by it; this code is 64-bit and passes
	std::vector<sock_filter> f;
	const auto stmt = [&](uint16_t code, uint32_t k) { f.push_back(BPF_STMT(code, k)); };
	const auto jump = [&](uint16_t test, uint32_t k, uint8_t jt, uint8_t jf) { f.push_back(BPF_JUMP(uint16_t(BPF_JMP | test | BPF_K), k, jt, jf)); };
	const auto on = [&](uint32_t nr, uint32_t action) { jump(BPF_JEQ, nr, 0, 1); stmt(BPF_RET | BPF_K, action); };
	stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, arch));
	jump(BPF_JEQ, AUDIT_ARCH_ARM, 1, 0);
	stmt(BPF_RET | BPF_K, SECCOMP_RET_ALLOW);
	stmt(BPF_LD | BPF_W | BPF_ABS, offsetof(seccomp_data, nr));
	for (const uint32_t nr : p.calls) on(nr, SECCOMP_RET_USER_NOTIF);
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
	if (!send_descriptor(p.sock, listener)) fail("send the listener");
	run();
	_exit(111);
}

struct press { uint64_t at; int index; bool closed; };

} // anonymous namespace

int main(int argc, char **argv)
{
	g_t0 = mono();
	const string kind = argc >= 3 ? argv[1] : "";
	std::vector<string> options;
	for (int i = 3; i < argc; i++) options.push_back(argv[i]);
	const std::unique_ptr<cgc_game> machine = kind == "pulpf" ? make_pulp_fiction(options) : kind == "wpc" ? make_wpc_remake(options) : kind == "cc" ? make_cactus_canyon(options)
		: kind == "totan" ? make_arabian_nights(options) : kind == "fh2" ? make_funhouse(options) : kind == "ww" ? make_whirlwind(options) : nullptr;
	if (!machine) { std::fprintf(stderr, "usage: cgc-run pulpf|wpc|cc|totan|fh2|ww <set folder> [block=] [dumb=] [log=] [fram=] [seconds=] [level=] [dump=] [press=s:switch:ms[:gap:times]]\n"); return 2; }
	plan p;
	p.set = argv[2];
	p.game = machine.get();
	p.calls = machine->calls();
	string block_path, dumb_path, log_path, fram_path, dump_path;
	double seconds = 0;
	std::vector<press> presses;
	for (int i = 3; i < argc; i++) {
		const string a = argv[i];
		const size_t eq = a.find('=');
		const string key = a.substr(0, eq), value = eq == string::npos ? "" : a.substr(eq + 1);
		if (key == "block") block_path = value;
		else if (key == "dumb") dumb_path = value;
		else if (key == "log") log_path = value;
		else if (key == "fram") fram_path = value;
		else if (key == "seconds") seconds = std::atof(value.c_str());
		else if (key == "dump") dump_path = value;
		else if (key == "level") p.level = value;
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
	const string program = machine->program();
	if (!read_file(p.set + "/root" + program, p.program)) error = "the set has no root" + program;
	else machine->change(p.program, error);
	const uint32_t fram_size = machine->fram_size();
	std::vector<uint8_t> fram;
	if (!fram_path.empty() && read_file(fram_path, fram) && fram.size() == fram_size) { std::memcpy(b.fram, fram.data(), fram_size); b.fram_valid = 1; }

	machine->in_set(p.set);
	machine->prepare(b);

	const int mem_fd = g_physical = memory_file("mem", PHYS_SIZE), out_fd = memory_file("out", 0);
	const int dumb_fd = dumb_path.empty() ? memory_file("dumb", b.DUMB_SIZE) : open(dumb_path.c_str(), O_RDWR | O_CLOEXEC);
	if (dumb_fd < 0) { std::perror(dumb_path.c_str()); return 1; }
	fcntl(out_fd, F_SETFL, O_APPEND);         // so that it can be cut (keep_small)
	const int null_fd = open("/dev/null", O_RDWR | O_CLOEXEC);

	int sock[2], in[2];
	char stage[] = "/tmp/cgc-run.XXXXXX";
	if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sock) != 0 || pipe2(in, O_CLOEXEC) != 0 || !mkdtemp(stage)) { std::perror("cgc-run"); return 1; }
	p.stage = stage;
	p.sock = sock[1];
	p.in = in[0];
	p.out = out_fd;
	p.block = block_fd;
	p.dumb = dumb_fd;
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
	say("cgc-run: %s from %s, process %d", machine->title(), p.set.c_str(), int(game));

	int listener = -1;
	const bool own = machine->own_devices();
	if (error.empty() && game > 0 && machine->listen_port()) {
		const int at = receive_descriptor(sock[0]);
		if (at < 0) error = "the program's surroundings could not be made";
		else machine->listener(at);
	}
	if (error.empty() && game > 0 && !own) {
		listener = receive_descriptor(sock[0]);
		if (listener < 0) error = "the program's surroundings could not be made";
	}

	cgc_memory memory;
	memory.attach(game);
	cgc_devices devices(memory);
	size_t press_at = 0;
	cgc_run run = { b, memory, devices, game, [&](uint64_t now) {
		for (; press_at < presses.size() && presses[press_at].at <= now && machine->press(presses[press_at].index, presses[press_at].closed); press_at++)
			say("press: switch %d (%s) %s", presses[press_at].index, machine->switch_name(presses[press_at].index).c_str(), presses[press_at].closed ? "closed" : "open");
	}, dumb_fd };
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
		b.game_pid = game;
		machine->start(run);
	}
	const auto publish_fram = [&] {
		const uint8_t *const now = machine->fram();
		if (!machine->fram_ready() || (b.fram_valid && std::memcmp(b.fram, now, fram_size) == 0)) return;
		b.fram_seq.fetch_add(1);
		std::memcpy(b.fram, now, fram_size);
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
	if (error.empty()) publish_fram();

	seccomp_notif_sizes sizes = {};
	syscall(SYS_seccomp, SECCOMP_GET_NOTIF_SIZES, 0, &sizes);
	std::vector<unsigned char> req_buf(std::max<size_t>(sizes.seccomp_notif, sizeof(seccomp_notif))), resp_buf(std::max<size_t>(sizes.seccomp_notif_resp, sizeof(seccomp_notif_resp)));
	cgc_devices::handle handles[DEV_FDS];
	int next_fd = 0;
	struct waiting { uint64_t due, id; bool again; int32_t result; uint32_t fd, buf, len; bool reads; };
	std::vector<waiting> waits;
	uint64_t next_slow = 0, next_stats = 0, busy = 0, worst = 0, last_packet = 0, longest_gap = 0;
	uint64_t packets = 0, calls = 0, slow_answers = 0;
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
			if (w.again) {                       // a write to /dev/dsp whose buffer was full, or a read of a picture's going up
				uint64_t due = 0;
				string note;
				const int32_t r = w.reads ? devices.read(handles[w.fd - DEV_FD], w.buf, w.len, now, due, note) : devices.write(handles[w.fd - DEV_FD], w.buf, w.len, now, due, note);
				memory.flush();
				if (!note.empty()) g_log.line(note);
				if (r == cgc_devices::WAIT) { w.due = due; waits.push_back(w); wake = std::min(wake, due); continue; }
				take_audio();
				w.result = r;
			}
			answer(w.id, w.result);
		}
		if (own && press_at < presses.size()) {
			run.presses(now);
			if (press_at < presses.size()) wake = std::min(wake, std::max(now, presses[press_at].at));
		}
		if (now >= next_slow) {
			next_slow = now + 100000000ull;
			publish_fram();
			if (waitpid(game, &status, WNOHANG) == game) { ended = true; why = WIFSIGNALED(status) ? "the program ended with signal " + std::to_string(WTERMSIG(status)) : "the program ended with status " + std::to_string(WEXITSTATUS(status)); break; }
		}
		if (now >= next_stats) {
			const string kept = keep_small(out_fd, game);
			if (own) {
				const uint64_t all = b.packets.load(std::memory_order_relaxed);
				packets = all - last_packet;
				last_packet = all;
				longest_gap = b.longest_gap.exchange(0, std::memory_order_relaxed);
			}
			if (next_stats) say("stats: %llu packets, %llu other calls in 10 s; busy %.1f %%, longest answer %.2f ms, %llu over 1 ms; longest gap between packets %.1f ms; sound %.1f s so far; the program printed %s",
				(unsigned long long)packets, (unsigned long long)calls, double(busy) / 1e8, double(worst) / 1e6, (unsigned long long)slow_answers, double(longest_gap) / 1e6, double(b.audio_head.load()) / std::max(1u, unsigned(b.audio_rate.load())), kept.c_str());
			packets = calls = busy = worst = longest_gap = slow_answers = 0;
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
		if (std::find(p.calls.begin(), p.calls.end(), nr) != p.calls.end()) {
			int64_t result = 0;
			bool packet = false;
			if (!machine->call(nr, a0, a1, a2, now, result, packet, why)) break;
			memory.flush();
			answer(n.id, result);
			machine->after_call();
			if (packet) {
				b.packets.fetch_add(1, std::memory_order_relaxed);
				packets++;
				if (last_packet) longest_gap = std::max(longest_gap, now - last_packet);
				last_packet = now;
			} else calls++;
		} else if (nr == 5 || nr == 322) {
			string path;
			if (!memory.read_string(nr == 5 ? a0 : a1, path) || path.rfind("/dev/", 0) != 0 || path == "/dev/null" || path == "/dev/zero" || path == "/dev/urandom") { pass(n.id); continue; }
			const cgc_devices::kind k = devices.kind_for_path(path);
			int fd = machine->device(path, k);
			if (fd >= 0) {}
			else if (path == "/dev/mem") fd = mem_fd;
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
			if (nr == 54 && h.type == cgc_devices::kind::drm && r == 0) machine->after_ioctl(a1, a2);
			if (!note.empty()) g_log.line(note);
			calls++;
			if (r == cgc_devices::WAIT) waits.push_back({ due, n.id, true, 0, a0, a1, a2, nr == 3 });
			else if (nr == 3 && h.type == cgc_devices::kind::uio) {} // a wait for the PRU's interrupt: none comes
			else if (due > now) waits.push_back({ due, n.id, false, r, 0, 0, 0, false });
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
		machine->finish();
		if (!dump_path.empty()) {              // dump=<folder>: the program's own logs and its three pictures
			std::error_code ec;
			for (const char *n : { "z4.log", "z5.log", "score.log" }) fs::copy_file("/proc/" + std::to_string(game) + "/root/tmp/" + n, dump_path + "/" + n, fs::copy_options::overwrite_existing, ec);
			std::vector<uint8_t> picture(1280 * 768 * (b.picture.bpp == 32 ? 4 : 2));
			for (int n = 1; n <= 3; n++)
				if (pread(dumb_fd, picture.data(), picture.size(), off_t(n) << 24) == ssize_t(picture.size()))
					if (FILE *f = std::fopen((dump_path + "/picture" + std::to_string(n) + ".raw").c_str(), "wb")) { std::fwrite(picture.data(), 1, picture.size(), f); std::fclose(f); }
		}
		if (!ended) g_log.line(machine->summary());
		if (!ended) { rusage u; kill(game, SIGKILL); wait4(game, &status, 0, &u); say("the program used %.1f s of processor time in %.1f s", double(u.ru_utime.tv_sec + u.ru_stime.tv_sec) + double(u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6, double(mono() - g_t0) / 1e9); }
		if (!fram_path.empty()) if (FILE *f = std::fopen(fram_path.c_str(), "wb")) { std::fwrite(b.fram, 1, fram_size, f); std::fclose(f); }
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
