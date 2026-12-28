// license:BSD-3-Clause

/* cgc-run's FunHouse 2.0: Pedretti's kit for the 1990 machine, `pinterface` on a Raspberry Pi 4.

   The program is a 32-bit one and no system call of it is stopped: its three serial boards are pseudo-terminals at
   /dev/ttyACM0 to 2, its sound board's daemon listens on 127.0.0.1:2222 of the network the program is alone in, and
   a small library in its process hands its two pictures over (cgc_fh2_lib.c). What answers is VPMU's, unchanged: the
   FAST board (cgc_fh2), the PinSound board (cgc_fh2_sound), and the board on which the kit plays the 1990 game
   (cgc_wpc89) once the player picks Original. The boards run on a thread of their own by the wall clock, a look
   each millisecond; the sound on another, since a cue is read from a slow drive the first time it plays.

   Its NVRAM is the files it writes in /tmp/pinsound, one an adjustment, and the 1990 game's battery RAM, in VPMU's
   format, with the length in front (cgc_native.h's fram). */

#include "cgc_run.h"
#include "cgc_fh2.h"
#include "cgc_fh2_shared.h"
#include "cgc_fh2_sound.h"
#include "cgc_pinsound.h"
#include "cgc_wpc89.h"
#include "cgc_fh2_lib_so.h"

#include <zlib.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

using std::string;
namespace fs = std::filesystem;

namespace {

const char *const SAVES = "/tmp/pinsound", *const CLASSIC_RAM = "/tmp/pinsound/fh_l9.ram", *const SOUND = "tcp:127.0.0.1:2222";
constexpr int LINES = 3, SWITCHES = 96, START = 13;   // the roster's numbers begin at 1; START is the 1990 game's
constexpr uint64_t MS = 1000000, HOLD = 12 * MS;      // the program looks at its switches about every 10 ms
constexpr uint32_t RATE = 44100, SOUND_AHEAD = 1536;  // frames kept ready for the host: two of its pictures' worth and a little

uint64_t clock_ns()
{
	timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec);
}

// A file of the set, as it is on the drive
struct mapped
{
	const uint8_t *data = nullptr;
	size_t size = 0;
	explicit mapped(const string &path)
	{
		const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
		struct stat st;
		if (fd >= 0 && fstat(fd, &st) == 0 && st.st_size > 0) {
			void *const at = mmap(nullptr, size_t(st.st_size), PROT_READ, MAP_PRIVATE, fd, 0);
			if (at != MAP_FAILED) { data = static_cast<const uint8_t *>(at); size = size_t(st.st_size); }
		}
		if (fd >= 0) close(fd);
	}
};

/* The 1990 game's ROM: the emulation board's firmware, an Intel HEX text, holds it, 256 KB that are PinMAME's
   funh_l9.rom. Only that will do */
std::vector<uint8_t> classic_rom(const string &path)
{
	constexpr size_t SIZE = 0x40000, AT = 0x2f2c8;
	constexpr uint32_t CRC = 0xc8f90ff8;
	const mapped text(path);
	std::vector<uint8_t> image;
	uint32_t upper = 0, base = 0;
	bool based = false;
	const auto hex = [&](size_t at, unsigned digits) {
		uint32_t v = 0;
		for (unsigned k = 0; k < digits; k++) {
			const int c = at + k < text.size ? text.data[at + k] : 0;
			v = v << 4 | uint32_t(c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : 0);
		}
		return v;
	};
	for (size_t i = 0; i + 11 <= text.size;) {
		if (text.data[i] != ':') { i++; continue; }
		const uint32_t length = hex(i + 1, 2), type = hex(i + 7, 2), at = upper + hex(i + 3, 4);
		if (type == 1) break;
		if (type == 4) upper = hex(i + 9, 4) << 16;
		if (type == 0) {
			if (!based) { base = at; based = true; }
			if (at >= base && at - base + length <= 8u << 20) {
				if (image.size() < at - base + length) image.resize(at - base + length, 0xff);
				for (uint32_t k = 0; k < length; k++) image[at - base + k] = uint8_t(hex(i + 9 + 2 * k, 2));
			}
		}
		i += 11 + 2 * length;
	}
	if (image.size() < AT + SIZE || crc32(0, image.data() + AT, SIZE) != CRC) return {};
	return { image.begin() + AT, image.begin() + AT + SIZE };
}

// ---------------------------------------------------------------- the sound board, on a thread of its own

class sound_board
{
public:
	~sound_board() { stop(); }
	void start(cgc_native_block &block, bool alone, const string &set)
	{
		m_sound.log = [](const string &line) { say("%s", line.c_str()); };
		// PinSound's keys are no part of this program: a file of the user's beside the set's folder has them
		const string keys = (fs::path(set).parent_path() / "pinsound.key").string(), folder = set + "/root/mnt";
		{
			const mapped file(keys);
			if (!cgc_pinsound_keys(file.data, file.size)) say("NO SOUND: %s is missing or not PinSound's keys (%zu bytes), so the sound packs stay shut", keys.c_str(), PINSOUND_KEYS);
		}
		std::error_code ec;
		for (const auto &f : fs::directory_iterator(folder, ec)) {
			if (f.path().extension() != ".pspack") continue;
			const mapped pack(f.path().string());
			string why = "it cannot be read";
			if (!pack.data || !m_sound.open_pack(pack.data, pack.size, why)) say("sound pack %s: %s", f.path().c_str(), why.c_str());
			else madvise(const_cast<uint8_t *>(pack.data), pack.size, MADV_WILLNEED);
		}
		block.audio_rate.store(RATE);
		m_thread = std::thread([this, &block, alone] { run(block, alone); });
	}
	void stop() { m_end = true; if (m_thread.joinable()) m_thread.join(); }
	void command(const string &line) { const std::lock_guard<std::mutex> l(m_lock); m_waiting.push_back({ line, -1 }); }
	void bus(uint8_t byte) { const std::lock_guard<std::mutex> l(m_lock); m_waiting.push_back({ string(), byte }); }
	string summary() const { return m_sound.summary(); }
private:
	struct order { string line; int byte; };
	void run(cgc_native_block &b, bool alone)
	{
		const uint64_t from = clock_ns();
		std::deque<order> orders;
		while (!m_end) {
			orders.clear();
			{ const std::lock_guard<std::mutex> l(m_lock); orders.swap(m_waiting); }
			for (const order &o : orders) if (o.byte < 0) m_sound.command(o.line); else m_sound.wpc(uint8_t(o.byte));
			uint32_t head = b.audio_head.load(std::memory_order_relaxed);
			if (alone) b.audio_tail.store(std::min(head, uint32_t((clock_ns() - from) / 1000 * RATE / 1000000))); // nobody listens
			const uint32_t ready = head - b.audio_tail.load(std::memory_order_acquire);
			if (ready < SOUND_AHEAD) {
				int16_t s[2 * SOUND_AHEAD];
				const uint32_t n = SOUND_AHEAD - ready;
				m_sound.mix(s, n);
				for (uint32_t i = 0; i < n; i++, head++) {
					b.audio[2 * (head % b.AUDIO_FRAMES)] = s[2 * i];
					b.audio[2 * (head % b.AUDIO_FRAMES) + 1] = s[2 * i + 1];
				}
				b.audio_head.store(head, std::memory_order_release);
			}
			const timespec nap = { 0, 3 * long(MS) };
			nanosleep(&nap, nullptr);
		}
	}
	cgc_fh2_sound m_sound{ RATE };
	std::thread m_thread;
	std::atomic<bool> m_end{ false };
	std::mutex m_lock;
	std::deque<order> m_waiting;
};

// ---------------------------------------------------------------- the kit

class funhouse : public cgc_game
{
public:
	explicit funhouse(const std::vector<string> &options)
	{
		for (const string &o : options) if (o.rfind("block=", 0) == 0) m_alone = false;
	}
	~funhouse() override { finish(); }

	const char *program() const override { return "/opt/pinterface"; }
	const char *title() const override { return "FunHouse 2.0"; }
	std::vector<string> environment() const override
	{
		return { "HOME=/root", "LANG=C", "SDL_VIDEODRIVER=dummy", "SDL_AUDIODRIVER=dummy", "LD_PRELOAD=/libcgcalign.so /libcgcfh2.so" };
	}
	/* The clips: the program asks FFmpeg by name for the Pi's hardware decoder, which is not here, and its own way
	   round that shows nothing. So it asks for the software one (as VPMU has it) */
	bool change(std::vector<uint8_t> &program, string &error) override
	{
		static const char PI[] = "h264_v4l2m2m", OWN[sizeof(PI)] = "h264";
		m_identity = cgc_fh2::identity_in(program.data(), program.size());
		const auto at = std::search(program.begin(), program.end(), PI, PI + sizeof(PI));
		if (program.size() < 20 || std::memcmp(program.data(), "\177ELF\1", 5) != 0 || program[18] != 40) error = "the game program is not a 32-bit ARM one";
		else if (m_identity.empty()) error = "the game program names no FAST board";
		else if (at == program.end()) error = "the game program is another one than this knows";
		else std::copy(OWN, OWN + sizeof(OWN), at);
		return error.empty();
	}
	uint32_t fram_size() const override { return cgc_native_block::FRAM; }
	std::vector<uint32_t> calls() const override { return {}; }
	bool data_folders() const override { return true; }
	bool own_devices() const override { return true; }
	int listen_port() const override { return 2222; }

	void prepare(const cgc_native_block &block) override
	{
		if (block.fram_valid) m_saved.assign(block.fram, block.fram + sizeof(block.fram));
		for (int n = 0; n < LINES; n++) {
			line &l = m_line[n];
			l.name = "/dev/ttyACM" + std::to_string(n);
			l.master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
			char slave[64];
			if (l.master < 0 || grantpt(l.master) != 0 || unlockpt(l.master) != 0 || ptsname_r(l.master, slave, sizeof(slave)) != 0 ||
				(l.slave = open(slave, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK)) < 0) { std::perror("cgc-run: a pseudo-terminal"); std::exit(1); }
			l.path = slave;
			termios t;
			tcgetattr(l.slave, &t);
			cfmakeraw(&t);
			tcsetattr(l.slave, TCSANOW, &t);
		}
	}
	void stage(const stage_file &put) const override
	{
		put("/libcgcfh2.so", string(reinterpret_cast<const char *>(cgc_fh2_lib_so), sizeof(cgc_fh2_lib_so)));
		for (const line &l : m_line) put(l.name, "=" + l.path);
		put("/dev/sda1", ""); // the sound pack's stick: the program looks whether it is there, else says USB MISSING
		put(string(SAVES) + "/eeprom/", "");
		put("/root/", "");
		for (const auto &f : saved_files()) put(f.first, f.second);
	}
	void listener(int fd) override { m_listener = fd; }

	void start(cgc_run &run) override
	{
		m = &run;
		m_shared = static_cast<cgc_fh2_shared *>(mmap(nullptr, sizeof(cgc_fh2_shared), PROT_READ | PROT_WRITE, MAP_SHARED, run.dumb, 0));
		if (m_shared == MAP_FAILED) { std::perror("cgc-run: mmap"); std::exit(1); }
		for (const auto &f : saved_files()) if (f.first == CLASSIC_RAM) m_ram.assign(f.second.begin(), f.second.end());
		const std::vector<uint8_t> rom = classic_rom(m_set + "/root/update/fast/fh_e112_f201.hex");
		if (rom.empty() || !m_classic.load(rom.data(), rom.size())) say("the set has no FunHouse L-9: Original on the select screen will say so");
		m_fh2.set_identity(m_identity);
		m_fh2.set_log([](const string &s) { say("%s", s.c_str()); });
		m_fh2.on_sound = [this](const string &line) { m_sound.command(line); };
		m_classic.on_sound = [this](uint8_t byte) { m_sound.bus(byte); };
		if (m_alone) for (const int roster : { 12, 24 + 9, 24 + 13, 14 }) run.block.fast_switch[roster - 1] = 1; // always closed, the two optos' beams, the coin door
		m_sound.start(run.block, m_alone, m_set);
		m_boards = std::thread([this] { boards(); });
	}
	void finish() override
	{
		m_end = true;
		if (m_boards.joinable()) m_boards.join();
		m_sound.stop();
	}

	/* The program's files, read a few times a second: a file changes when an adjustment, an audit or a score does */
	const uint8_t *fram() override
	{
		const uint64_t now = clock_ns();
		if (now < m_next_look) return m_nv.data();
		m_next_look = now + 500 * MS;
		std::vector<uint8_t> out = { 0, 0, 0, 0, 'S', '1', 'N', 'V', 1 };
		const auto record = [&](uint8_t kind, const string &path, const uint8_t *data, size_t size) {
			for (const size_t v : { size_t(kind), path.size() & 255, path.size() >> 8 }) out.push_back(uint8_t(v));
			out.insert(out.end(), path.begin(), path.end());
			for (int i = 0; i < 4; i++) out.push_back(uint8_t(size >> 8 * i));
			if (size) out.insert(out.end(), data, data + size);
		};
		const string root = "/proc/" + std::to_string(m->game) + "/root";
		std::vector<string> names;
		std::error_code ec;
		for (fs::recursive_directory_iterator it(root + SAVES, ec), end; !ec && it != end; it.increment(ec))
			if (it->is_regular_file(ec) && it->path() != root + CLASSIC_RAM) names.push_back(it->path().string());
		if (ec) return m_nv.data();
		std::sort(names.begin(), names.end());
		for (const char *const d : { SAVES, "/tmp/pinsound/eeprom" }) record(FOLDER, d, nullptr, 0);
		{
			const std::lock_guard<std::mutex> l(m_ram_lock);
			if (!m_ram.empty()) record(KEPT, CLASSIC_RAM, m_ram.data(), m_ram.size());
		}
		for (const string &name : names) {
			FILE *const f = std::fopen(name.c_str(), "rb");
			if (!f) return m_nv.data();
			std::vector<uint8_t> data(65536);
			data.resize(std::fread(data.data(), 1, data.size(), f));
			std::fclose(f);
			record(KEPT, name.substr(root.size()), data.data(), data.size());
		}
		const size_t size = out.size() - 4;
		if (out.size() > m_nv.size()) { if (!m_told) say("the program's files, %zu bytes, are more than are kept", size); m_told = true; return m_nv.data(); }
		for (int i = 0; i < 4; i++) out[size_t(i)] = uint8_t(size >> 8 * i);
		// one the program is writing at this moment is empty or short: kept when two looks find the same
		if (out == m_look) { std::fill(std::copy(out.begin(), out.end(), m_nv.begin()), m_nv.end(), uint8_t(0)); m_ready = true; }
		m_look = std::move(out);
		return m_nv.data();
	}
	bool fram_ready() const override { return m_ready; }
	bool call(uint32_t, uint32_t, uint32_t, uint32_t, uint64_t, int64_t &, bool &, string &) override { return true; }
	bool press(int roster, bool closed) override
	{
		if (roster < 1 || roster > SWITCHES) return true;
		std::atomic<uint32_t> &s = m->block.fast_switch[roster - 1];
		const uint32_t was = s.load();
		if ((was & 1) != (closed ? 1u : 0u)) s.store((was + 2) ^ 1);
		return true;
	}
	string summary() const override
	{
		return m_fh2.summary() + "\n" + m_sound.summary() + "\n" + std::to_string(m_shared->lcd[0].frames) + " and " + std::to_string(m_shared->lcd[1].frames) + " pictures; " +
			std::to_string(m_shared->late) + " answers were waited for, " + std::to_string(m_shared->given_up) + " did not come; the longest look at the boards " + std::to_string(m_longest / 1000) + " us";
	}
	void in_set(const string &folder) override { m_set = folder; }

private:
	enum : uint8_t { FOLDER = 2, KEPT = 1 };
	struct line { string name, path; int master = -1, slave = -1; };

	// The files kept from the last time, by their paths
	std::vector<std::pair<string, string>> saved_files() const
	{
		std::vector<std::pair<string, string>> out;
		const std::vector<uint8_t> &d = m_saved;
		if (d.size() < 9 || std::memcmp(d.data() + 4, "S1NV\1", 5) != 0) return out;
		const size_t end = std::min<size_t>(d.size(), 4 + (d[0] | d[1] << 8 | d[2] << 16));
		for (size_t p = 9; p + 3 <= end;) {
			const uint8_t kind = d[p];
			const size_t length = d[p + 1] | d[p + 2] << 8;
			p += 3;
			if (end - p < length + 4) break;
			const string path(d.begin() + long(p), d.begin() + long(p + length));
			p += length;
			const size_t size = d[p] | d[p + 1] << 8 | d[p + 2] << 16 | size_t(d[p + 3]) << 24;
			p += 4;
			if (end - p < size) break;
			if (kind == KEPT && path.rfind(string(SAVES) + "/", 0) == 0 && path.find("..") == string::npos) out.push_back({ path, string(d.begin() + long(p), d.begin() + long(p + size)) });
			p += size;
		}
		return out;
	}

	// ---- the boards' thread

	void boards()
	{
		const uint64_t t0 = clock_ns();
		uint64_t last = t0, next_save = 0;
		while (!m_end) {
			pollfd p[LINES + 1];
			for (int n = 0; n < LINES; n++) p[n] = { m_line[n].master, POLLIN, 0 };
			p[LINES] = { m_connection >= 0 ? m_connection : m_listener, POLLIN, 0 };
			const timespec wait = { 0, long(MS) };
			ppoll(p, LINES + 1, &wait, nullptr);
			const uint64_t at = clock_ns(), now = at - t0;
			if (const uint32_t restarts = __atomic_load_n(&m_shared->restarts, __ATOMIC_ACQUIRE); restarts != m_restarts) { m_restarts = restarts; again(); continue; }
			switches(now);
			for (int n = 0; n < LINES; n++) if (p[n].revents & POLLIN) from_program(m_line[n], now);
			if (p[LINES].revents) sound_line(now);
			if (m_fh2.emulation_on() != m_classic_up) classic_power(!m_classic_up);
			if (m_classic_up && m_classic.loaded()) {
				classic(std::min<uint64_t>(at - last, 100 * MS));
				if (now >= next_save) { next_save = now + 500 * MS; keep_ram(); }
			}
			last = at;
			to_program(m_line[1], now);
			publish(now);
			m_longest = std::max(m_longest, clock_ns() - at);
		}
	}

	// The program has started itself again: the boards as they are when it is switched on
	void again()
	{
		say("the program starts again");
		for (const line &l : m_line) tcflush(l.slave, TCIOFLUSH);
		if (m_connection >= 0) close(m_connection);
		m_connection = -1;
		m_sound.command("#STOPALL");
		if (m_classic_up) classic_power(false);
		m_fh2.reset();
		for (bool &l : m_given) l = false;     // reset() has them all open
	}

	void from_program(const line &l, uint64_t now)
	{
		uint8_t b[4096];
		const ssize_t n = ::read(l.master, b, sizeof(b));
		if (n <= 0) return;
		const uint64_t polls = m_fh2.switch_polls();
		m_fh2.write(l.name, b, uint32_t(n), now);
		if (m_fh2.switch_polls() != polls) {
			if (m_polled) m->block.longest_gap.store(std::max(m->block.longest_gap.load(std::memory_order_relaxed), uint32_t(std::min<uint64_t>(now - m_polled, UINT32_MAX))), std::memory_order_relaxed);
			m_polled = now;
			m->block.packets.fetch_add(1, std::memory_order_relaxed);
			if (m->block.status.load(std::memory_order_relaxed) == cgc_native_block::STARTING) {
				say("the program looks at its switches");
				m->block.status.store(cgc_native_block::RUNNING, std::memory_order_release);
			}
		}
		if (&l != &m_line[1]) to_program(l, now);
	}
	// The answers. The emulation board's packets one at a time: a picture not yet read gives way to a newer one
	void to_program(const line &l, uint64_t now)
	{
		int waiting = 0;
		if (!m_fh2.readable(l.name) || (&l == &m_line[1] && ioctl(l.slave, FIONREAD, &waiting) == 0 && waiting)) return;
		uint8_t b[1024];
		const int32_t n = m_fh2.read(l.name, b, sizeof(b), now);
		if (n > 0 && ::write(l.master, b, size_t(n)) != n) say("%s: an answer did not fit", l.name.c_str());
	}
	void sound_line(uint64_t now)
	{
		if (m_connection < 0) {
			m_connection = accept4(m_listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
			if (m_connection >= 0) m_fh2.opened(SOUND);
		} else {
			uint8_t b[4096];
			const ssize_t n = recv(m_connection, b, sizeof(b), 0);
			if (n == 0 || (n < 0 && errno != EAGAIN)) { close(m_connection); m_connection = -1; return; }
			if (n > 0) m_fh2.write(SOUND, b, uint32_t(n), now);
		}
		uint8_t b[1024];
		while (m_connection >= 0 && m_fh2.readable(SOUND)) {
			const int32_t n = m_fh2.read(SOUND, b, sizeof(b), now);
			if (n <= 0 || send(m_connection, b, size_t(n), MSG_NOSIGNAL) != n) break;
		}
	}

	// ---- switches: the host's changes, each held long enough for the board's next look

	void switches(uint64_t now)
	{
		for (int i = 0; i < SWITCHES; i++) {
			const uint32_t v = m->block.fast_switch[i].load(std::memory_order_acquire);
			held &h = m_held[i];
			if (now < h.until || (v == h.seen && h.level == ((v & 1) != 0))) continue;
			h.level = (v & 1) == h.level ? !h.level : (v & 1) != 0; // changed and changed back since: first the one, then the other
			h.seen = v;
			h.until = now + HOLD;
		}
		for (int i = 0; i < SWITCHES; i++) if (m_held[i].level != m_given[i]) { m_given[i] = m_held[i].level; give(i + 1, m_held[i].level, now); }
	}
	void give(int roster, bool level, uint64_t now)
	{
		m_fh2.set_switch(roster, level, now);
		if (!m_classic_up) return;
		if (roster >= 81 && roster <= 88) m_classic.set_cabinet(cabinet());
		else if (roster <= 64) m_classic.set_switch(williams(roster), level);
	}
	static int williams(int roster) { return roster == 1 ? 12 : roster == 2 ? 11 : ((roster - 1) / 8 + 1) * 10 + (roster - 1) % 8 + 1; }
	uint8_t cabinet() const
	{
		uint8_t bits = 0;
		for (int n = 0; n < 8; n++) bits |= uint8_t(m_given[80 + n] << n);
		return bits;
	}

	// ---- the 1990 game's board

	void keep_ram()
	{
		const std::lock_guard<std::mutex> l(m_ram_lock);
		m_ram.assign(m_classic.ram(), m_classic.ram() + cgc_wpc89::RAM_SIZE);
	}
	void classic_power(bool on)
	{
		m_classic_up = on;
		__atomic_store_n(&m_shared->pace, on ? 1u : 0u, __ATOMIC_RELAXED);
		if (!on) {
			if (m_classic.on()) { keep_ram(); m_classic.power_off(); }
			return;
		}
		if (!m_classic.loaded()) {
			uint16_t masks[32];
			cgc_fh2::emu_text("CLASSIC ROM IS", "NOT IN THIS SET", masks);
			m_fh2.emu_display(masks);
			return;
		}
		m_classic.power_on(m_ram.data(), m_ram.size());
		m_frames = 0;
		m_mirror = -1;
		m_start_ns = 0;
		m_asked_out = false;
		for (int r = 1; r <= 64; r++) m_classic.set_switch(williams(r), m_given[r - 1]);
		m_classic.set_cabinet(cabinet());
		say("the 1990 game's board is on, %s", m_ram.empty() ? "a new machine" : "with its battery RAM");
	}
	void classic(uint64_t ns)
	{
		m_classic.run(ns);
		if (m_classic.frames() != m_frames) { m_frames = m_classic.frames(); m_fh2.emu_display(m_classic.display()); }
		const int mirror = m_classic.lamp_column(6);         // the Mystery Mirror, on the mini panel
		if (mirror != m_mirror) { m_mirror = mirror; m_fh2.emu_event(0x29, 0x00, 0x06, uint8_t(mirror)); }
		// START held five seconds with no game on: back to the select screen (the kit's manual)
		if (!m_classic.switch_active(START) || m_classic.flipper_relay()) m_start_ns = 0;
		else if (!m_start_ns) m_start_ns = m_classic.now_ns() + 1;
		else if (!m_asked_out && m_classic.now_ns() + 1 - m_start_ns >= 5000 * MS) { m_asked_out = true; m_fh2.emu_event(0x30, 0x00, 0x00, 0x00); }
	}

	// ---- what a table sees (cgc_native.h)

	void publish(uint64_t now)
	{
		cgc_native_block &b = m->block;
		const bool classic = m_classic_up && m_classic.on();
		for (int n = 0; n < cgc_fh2::DRIVERS; n++) {
			if (!classic) m_pulses[n] += m_fh2.take_pulses(n);
			const bool on = classic ? n < cgc_wpc89::SOLENOIDS && m_classic.solenoid(n + 1) : m_fh2.driver_on(n, now);
			b.driver[n].store(m_pulses[n] << 2 | (!classic && m_fh2.driver_held(n) ? 2u : 0u) | (on ? 1u : 0u), std::memory_order_relaxed);
		}
		for (int c = 0; c < 8; c++) {
			uint8_t bits = classic ? m_classic.lamp_column(c) : uint8_t(0);
			if (!classic) for (int r = 0; r < 8; r++) bits |= uint8_t(m_fh2.lamp_on(8 * c + r) << r);
			b.kit_lamps[c].store(bits, std::memory_order_relaxed);
			b.kit_gi[c].store(!classic ? m_fh2.gi_level(c) : c < cgc_wpc89::GIS ? uint8_t(m_classic.gi(c)) : uint8_t(0), std::memory_order_relaxed);
		}
		b.flippers.store(classic ? m_classic.flipper_relay() : m_fh2.gi_level(7) != 0, std::memory_order_relaxed);
		b.kit_classic.store(classic, std::memory_order_release);
	}

	struct held { uint32_t seen = 0; bool level = false; uint64_t until = 0; };

	cgc_run *m = nullptr;
	cgc_fh2_shared *m_shared = nullptr;
	bool m_alone = true, m_ready = false, m_told = false;
	string m_set, m_identity;
	line m_line[LINES];
	int m_listener = -1, m_connection = -1;
	cgc_memory m_memory;               // the board's ioctl() reads it, which nobody calls here
	cgc_fh2 m_fh2{ m_memory };
	cgc_wpc89 m_classic;
	sound_board m_sound;
	std::thread m_boards;
	std::atomic<bool> m_end{ false };
	held m_held[SWITCHES];
	bool m_given[SWITCHES] = {};
	uint32_t m_pulses[cgc_fh2::DRIVERS] = {}, m_restarts = 0, m_frames = 0;
	bool m_classic_up = false, m_asked_out = false;
	int m_mirror = -1;
	uint64_t m_start_ns = 0, m_polled = 0, m_longest = 0, m_next_look = 0;
	std::mutex m_ram_lock;
	std::vector<uint8_t> m_ram, m_saved, m_look, m_nv = std::vector<uint8_t>(cgc_native_block::FRAM);
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_funhouse(const std::vector<string> &options) { return std::make_unique<funhouse>(options); }
