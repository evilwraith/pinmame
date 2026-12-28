// license:BSD-3-Clause

/* cgc-run's FunHouse 2.0 and Whirlwind: Total Chaos: Pedretti's kits for the 1990 machines, `pinterface` on a
   Raspberry Pi 4.

   The program is a 32-bit one and no system call of it is stopped: its three serial boards are pseudo-terminals at
   /dev/ttyACM0 to 2, its sound board's daemon listens on 127.0.0.1:2222 of the network the program is alone in, and
   a small library in its process hands its two pictures over (cgc_fh2_lib.c). What answers is VPMU's, unchanged: the
   FAST board (cgc_fh2), the PinSound board (cgc_fh2_sound), and the board on which the kit plays the 1990 game
   (cgc_wpc89, Whirlwind's cgc_s11b) once the player picks Original. The boards run on a thread of their own by the wall clock, a look
   each millisecond; the sound on another, since a cue is read from a slow drive the first time it plays.

   Its NVRAM is the files it writes in /tmp/pinsound, one an adjustment, and the 1990 game's battery RAM, in VPMU's
   format, with the length in front (cgc_native.h's fram). */

#include "cgc_run.h"
#include "cgc_fh2.h"
#include "cgc_fh2_shared.h"
#include "cgc_fh2_sound.h"
#include "cgc_pinsound.h"
#include "cgc_s11b.h"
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
#include <map>
#include <memory>
#include <mutex>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

using std::string;
namespace fs = std::filesystem;

namespace {

const char *const SAVES = "/tmp/pinsound", *const SOUND = "tcp:127.0.0.1:2222";
constexpr int LINES = 3, ROSTER = cgc_native_block::KIT_DOOR, DOOR = 4, SWITCHES = ROSTER + DOOR; // the roster's numbers begin at 1; after it the coin door's four buttons (Whirlwind's 1990 game)
constexpr uint64_t MS = 1000000, HOLD = 12 * MS;      // the program looks at its switches about every 10 ms
constexpr uint32_t SOUND_AHEAD = 1536;  // frames kept ready for the host: two of its pictures' worth and a little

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

/* The emulation board's firmware, an Intel HEX text, from its first byte on. It holds the 1990 game's ROMs */
std::vector<uint8_t> firmware(const string &path)
{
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
	return image;
}
// Only the ROM itself will do
const uint8_t *rom_in(const std::vector<uint8_t> &image, size_t at, size_t size, uint32_t crc)
{
	return image.size() >= at + size && crc32(0, image.data() + at, uInt(size)) == crc ? image.data() + at : nullptr;
}

class sound_board;

/* The board that plays the 1990 game, on the playfield's switches and coils while the program only shows its display. What
   it plays goes to the sound board, its display and what else the program shows of it to the program's line */
class board_1990
{
public:
	explicit board_1990(cgc_fh2 &line) : m_line(line) {}
	virtual ~board_1990() = default;
	virtual const char *name() const = 0;
	virtual string ram_file() const = 0;                         // of the program's own, where the NVRAM has it
	virtual bool load(const string &update) = 0;                 // the set's folder of the kit's firmware
	virtual bool on() const = 0;
	virtual bool power_on(std::vector<uint8_t> &ram, const bool *given) = 0; // given: the switches, by roster number - 1
	virtual void power_off() = 0;
	virtual void run(uint64_t ns) = 0;
	virtual void give(int roster, bool level, const bool *given) = 0;
	virtual const uint8_t *ram() const = 0;
	virtual size_t ram_size() const = 0;
	virtual bool solenoid(int no) const = 0;
	virtual uint8_t lamps(int column) const = 0;
	virtual uint8_t gi(int n) const { (void)n; return 0; }
	virtual bool flippers() const = 0;
protected:
	void text(const char *top, const char *bottom)
	{
		uint16_t masks[32];
		cgc_fh2::emu_text(top, bottom, masks);
		m_line.emu_display(masks);
	}
	void leave() { m_line.emu_event(0x30, 0x00, 0x00, 0x00); }   // back to the select screen
	cgc_fh2 &m_line;
	uint32_t m_frames = 0;
	int m_mirror = -1;
};

class funhouse_1990 final : public board_1990
{
public:
	funhouse_1990(cgc_fh2 &line, sound_board &sound);
	const char *name() const override { return "FunHouse L-9"; }
	string ram_file() const override { return string(SAVES) + "/fh_l9.ram"; }
	// 256 KB that are PinMAME's funh_l9.rom
	bool load(const string &update) override
	{
		const std::vector<uint8_t> image = firmware(update + "/fast/fh_e112_f201.hex");
		const uint8_t *const rom = rom_in(image, 0x2f2c8, 0x40000, 0xc8f90ff8);
		return rom && m_board.load(rom, 0x40000);
	}
	bool on() const override { return m_board.on(); }
	bool power_on(std::vector<uint8_t> &ram, const bool *given) override
	{
		if (!m_board.loaded()) { text("CLASSIC ROM IS", "NOT IN THIS SET"); return false; }
		m_board.power_on(ram.data(), ram.size());
		m_frames = 0;
		m_mirror = -1;
		m_start_ns = 0;
		m_asked_out = false;
		for (int r = 1; r <= 64; r++) m_board.set_switch(williams(r), given[r - 1]);
		m_board.set_cabinet(cabinet(given));
		return true;
	}
	void power_off() override { m_board.power_off(); }
	void run(uint64_t ns) override
	{
		if (!m_board.on()) return;
		m_board.run(ns);
		if (m_board.frames() != m_frames) { m_frames = m_board.frames(); m_line.emu_display(m_board.display()); }
		const int mirror = m_board.lamp_column(6);           // the Mystery Mirror, on the mini panel
		if (mirror != m_mirror) { m_mirror = mirror; m_line.emu_event(0x29, 0x00, 0x06, uint8_t(mirror)); }
		// START held five seconds with no game on: back to the select screen (the kit's manual)
		if (!m_board.switch_active(START) || m_board.flipper_relay()) m_start_ns = 0;
		else if (!m_start_ns) m_start_ns = m_board.now_ns() + 1;
		else if (!m_asked_out && m_board.now_ns() + 1 - m_start_ns >= 5000 * MS) { m_asked_out = true; leave(); }
	}
	void give(int roster, bool level, const bool *given) override
	{
		if (roster >= 81 && roster <= 88) m_board.set_cabinet(cabinet(given));
		else if (roster <= 64) m_board.set_switch(williams(roster), level);
	}
	const uint8_t *ram() const override { return m_board.ram(); }
	size_t ram_size() const override { return cgc_wpc89::RAM_SIZE; }
	bool solenoid(int no) const override { return no <= cgc_wpc89::SOLENOIDS && m_board.solenoid(no); }
	uint8_t lamps(int column) const override { return m_board.lamp_column(column); }
	uint8_t gi(int n) const override { return n < cgc_wpc89::GIS ? uint8_t(m_board.gi(n)) : uint8_t(0); }
	bool flippers() const override { return m_board.flipper_relay(); }
private:
	static constexpr int START = 13;
	static int williams(int roster) { return roster == 1 ? 12 : roster == 2 ? 11 : ((roster - 1) / 8 + 1) * 10 + (roster - 1) % 8 + 1; }
	static uint8_t cabinet(const bool *given)
	{
		uint8_t bits = 0;
		for (int n = 0; n < 8; n++) bits |= uint8_t(given[80 + n] << n);
		return bits;
	}
	cgc_wpc89 m_board;
	bool m_asked_out = false;
	uint64_t m_start_ns = 0;
};

/* Whirlwind's, a System 11B one. What it does about START and the coin door's buttons is VPMU's (cgc_pinmame.cpp's
   classic11_*). The roster's first 64 numbers are the matrix's own */
class whirlwind_1990 final : public board_1990
{
public:
	whirlwind_1990(cgc_fh2 &line, sound_board &sound);
	const char *name() const override { return "Whirlwind L-3"; }
	string ram_file() const override { return string(SAVES) + "/ww_l3.ram"; }
	// The two game ROMs, PinMAME's whir_u26.l3 and whir_u27.l3, and the music board's whir_u4.l1 and whir_u19.l1
	bool load(const string &update) override
	{
		constexpr int MUX = 12, MUX_SWITCH = 2;              // the A/C select relay's solenoid, and the switch on its contacts
		const std::vector<uint8_t> image = firmware(update + "/_fast/ww_e125_f215_test.hex");
		const uint8_t *const u26 = rom_in(image, 0x5910c, cgc_s11b::U26_SIZE, 0x066b8fec), *const u27 = rom_in(image, 0x6110c, cgc_s11b::U27_SIZE, 0x47fc033d);
		const uint8_t *const u4 = rom_in(image, 0x4910c, cgc_s11cs::ROM_SIZE, 0x29952d84), *const u19 = rom_in(image, 0x5110c, cgc_s11cs::ROM_SIZE, 0xc63f6fe9);
		if (u4 && u19) m_board.load_music(u4, u19, nullptr);
		return u26 && u27 && m_board.load(u26, cgc_s11b::U26_SIZE, u27, cgc_s11b::U27_SIZE, MUX, MUX_SWITCH);
	}
	bool on() const override { return m_board.on(); }
	bool power_on(std::vector<uint8_t> &ram, const bool *given) override
	{
		m_key = given[START - 1];
		m_door_held = 0;
		m_asked_out = m_key;                                   // without the ROMs START goes back, once it was let go
		if (!m_board.loaded()) { text("ORIGINAL ROM IS", "NOT IN THIS SET"); return false; }
		const bool kept = ram.size() == cgc_s11b::RAM_SIZE;
		if (!kept) {
			// a new machine writes its factory settings, says FACTORY SETTING and waits to be switched off and on
			const auto sound = std::move(m_board.on_sound);
			m_board.on_sound = nullptr;
			m_board.power_on();
			m_board.run(4000 * MS);
			m_board.on_sound = sound;
			ram.clear();
			restart({ m_board.ram(), m_board.ram() + cgc_s11b::RAM_SIZE });
		} else restart(ram);
		for (int r = 1; r <= 64; r++) if (r != START) m_board.set_switch(r, given[r - 1]);
		return true;
	}
	void power_off() override { m_board.power_off(); }
	void run(uint64_t ns) override
	{
		if (!m_board.on()) {
			if (!m_key) m_asked_out = false;
			else if (!m_asked_out) { m_asked_out = true; leave(); }
			return;
		}
		m_board.run(ns);
		if (m_board.frames() != m_frames) { m_frames = m_board.frames(); m_line.emu_display(m_board.display()); }
		const int panel = m_board.lamp_column(0);            // 2-8: the backbox's lit panels, which the LCD shows
		if (panel != m_mirror) { m_mirror = panel; m_line.emu_event(0x2b, 0x00, 0x00, uint8_t(panel)); }
		start_button();
		door();
	}
	void give(int roster, bool level, const bool *given) override
	{
		(void)given;
		if (roster == START) m_key = level;                    // the board passes it on
		else if (roster <= 64) m_board.set_switch(roster, level);
		else if (roster > ROSTER) {
			const uint8_t bit = uint8_t(1 << (roster - ROSTER - 1));
			if (level) { m_door_held |= bit; m_door_asked |= bit; }
			else m_door_held &= uint8_t(~bit);
		}
	}
	const uint8_t *ram() const override { return m_board.ram(); }
	size_t ram_size() const override { return cgc_s11b::RAM_SIZE; }
	bool solenoid(int no) const override { return no <= cgc_s11b::SOLENOIDS && m_board.solenoid(no); }
	uint8_t lamps(int column) const override { return m_board.lamp_column(column); }
	bool flippers() const override { return m_board.game_on(); }
private:
	static constexpr int START = 3;
	enum button : uint8_t { BACK = 1, DOWN = 2, UP = 4, ENTER = 8 };

	void restart(const std::vector<uint8_t> &ram)
	{
		m_board.set_cabinet(0);
		m_board.power_on(ram.data(), ram.size());
		m_board.set_switch(START, false);
		m_frames = 0;
		m_mirror = -1;
		m_start = start::IDLE;
		m_step = step::IDLE;
		m_door_asked = 0;
	}
	// The program is up, which takes it 1.2 seconds from its power, and in its service menus
	bool menu() const { return m_board.now_ns() > 2000 * MS && m_board.ram()[0x00a5] != 0; }

	/* The board keeps START to itself while it is held: let go within 3.84 seconds (4001 of its 960 us ticks) the game
	   gets a press; held longer it gets none, and the program goes back to the select screen */
	void start_button()
	{
		const uint64_t now = m_board.now_ns(), since = now - m_start_ns;
		const auto to = [&](start s) { m_start = s; m_start_ns = now; };
		switch (m_start) {
		case start::IDLE:
			if (!m_key) break;
			if (menu()) m_board.set_cabinet(0);                // the setting's value before
			to(start::HELD);
			break;
		case start::HELD:
			if (!m_key) { m_board.set_switch(START, true); to(start::PRESS); }
			else if (since >= 4001 * 960000ull) { to(start::LEFT); leave(); }
			break;
		case start::PRESS:
			if (since >= 50 * MS) { m_board.set_switch(START, false); to(start::IDLE); }
			break;
		case start::LEFT:
			if (!m_key) to(start::IDLE);
			break;
		}
	}

	/* The coin door's four buttons, as on later machines. This one's own door has two, Advance and an Up/Down switch that
	   stays as set: from the attract mode Advance opens the tests with it up, and the audits with it down; in a menu it
	   steps on with it down and back, or by hand, with it up. START changes a setting. The menus have no way out but past
	   their end, where the program starts over: BACK switches the machine off and on, its battery RAM kept */
	void door()
	{
		const uint64_t now = m_board.now_ns(), since = now - m_step_ns;
		const auto to = [&](step s) { m_step = s; m_step_ns = now; };
		switch (m_step) {
		case step::IDLE: {
			if (!m_door_asked || now <= 2000 * MS) break;     // a press before the program is up waits for it
			const uint8_t pressed = uint8_t(m_door_asked & (~m_door_asked + 1u));
			m_door_asked &= uint8_t(~pressed);
			const bool in_menu = menu();
			if (pressed == BACK && in_menu) {
				const std::vector<uint8_t> ram(m_board.ram(), m_board.ram() + cgc_s11b::RAM_SIZE);
				if (m_board.on_sound) { m_board.on_sound(0, 0x00); m_board.on_sound(1, 0x00); } // a test's tune
				restart(ram);
				break;
			}
			if (!in_menu && pressed != ENTER && pressed != DOWN) break;
			m_pressed = pressed;
			m_by_start = in_menu && pressed == ENTER;
			m_hold = in_menu;
			m_board.set_cabinet(pressed == DOWN ? 0 : cgc_s11b::UP_DOWN);
			to(step::SET);
			break;
		}
		case step::SET:
			if (since < 30 * MS) break;
			if (m_by_start) m_board.set_switch(START, true);
			else m_board.set_cabinet(uint8_t((m_pressed == DOWN ? 0 : cgc_s11b::UP_DOWN) | cgc_s11b::ADVANCE));
			to(step::PRESS);
			break;
		case step::PRESS:
			if (since < 80 * MS || (m_hold && (m_door_held & m_pressed))) break;
			if (m_by_start) m_board.set_switch(START, false);
			else m_board.set_cabinet(m_pressed == DOWN ? 0 : cgc_s11b::UP_DOWN);
			to(step::GAP);
			break;
		case step::GAP:
			if (since >= 40 * MS) to(step::IDLE);
			break;
		}
	}

	enum class start { IDLE, HELD, PRESS, LEFT } m_start = start::IDLE;
	enum class step { IDLE, SET, PRESS, GAP } m_step = step::IDLE;
	cgc_s11b m_board;
	bool m_key = false, m_asked_out = false, m_by_start = false, m_hold = false;
	uint8_t m_door_held = 0, m_door_asked = 0, m_pressed = 0;
	uint64_t m_start_ns = 0, m_step_ns = 0;
};

// ---------------------------------------------------------------- the sound board, on a thread of its own

class sound_board
{
public:
	sound_board(unsigned rate, int unity) : m_rate(rate), m_sound(rate, unity) {}
	~sound_board() { stop(); }
	// `sounds` is a folder of WAVs in the set's /mnt/audio, for a kit that has its own as files
	void start(cgc_native_block &block, bool alone, const string &set, const string &sounds)
	{
		m_sound.log = [](const string &line) { say("%s", line.c_str()); };
		// PinSound's keys are no part of this program: a file of the user's beside the set's folder has them
		const string keys = (fs::path(set).parent_path() / "pinsound.key").string(), folder = set + "/root/mnt";
		{
			const mapped file(keys);
			if (!cgc_pinsound_keys(file.data, file.size)) say("%s: %s is missing or not PinSound's keys (%zu bytes), so the sound packs stay shut", sounds.empty() ? "NO SOUND" : "NO SOUND in the Original game", keys.c_str(), PINSOUND_KEYS);
		}
		std::error_code ec;
		for (const auto &f : fs::directory_iterator(folder, ec)) {
			if (f.path().extension() != ".pspack") continue;
			const mapped pack(f.path().string());
			string why = "it cannot be read";
			if (!pack.data || !m_sound.open_pack(pack.data, pack.size, why)) say("sound pack %s: %s", f.path().c_str(), why.c_str());
			else madvise(const_cast<uint8_t *>(pack.data), pack.size, MADV_WILLNEED);
		}
		if (!sounds.empty()) open_folder(folder + "/audio/" + sounds, sounds);
		block.audio_rate.store(m_rate);
		m_thread = std::thread([this, &block, alone] { run(block, alone); });
	}
	void stop()
	{
		{ const std::lock_guard<std::mutex> l(m_files_lock); m_end = true; }
		m_files_cv.notify_one();
		if (m_thread.joinable()) m_thread.join();
		if (m_reader.joinable()) m_reader.join();
		if (s_reading == this) s_reading = nullptr;
	}
	void command(const string &line) { add({ line, -1, 0 }); }
	void bus(uint8_t byte) { add({ string(), 0, byte }); }               // a WPC machine's
	void bus(int board, uint8_t byte) { add({ string(), 1 + board, byte }); } // a System 11 machine's, which has two boards
	string summary() const { return m_sound.summary(); }
private:
	struct order { string line; int bus; uint8_t byte; };
	struct file { const uint8_t *data; size_t size; };

	void add(order o) { const std::lock_guard<std::mutex> l(m_lock); m_waiting.push_back(std::move(o)); }

	/* The WAVs are played as they lie on the drive, which can take longer to give a file's beginning than the host's sound
	   lasts. So a thread reads the short ones (156 MB) and the music's beginnings once, and a music when it is asked for */
	void open_folder(const string &folder, const string &name)
	{
		constexpr size_t BEGINNING = 1u << 20;
		std::vector<cgc_fh2_sound::folder_file> files;
		std::error_code ec;
		for (fs::recursive_directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) {
			if (!it->is_regular_file(ec)) continue;
			const mapped f(it->path().string());
			if (!f.data) continue;
			const string path = it->path().string().substr(folder.size());
			files.push_back({ path, f.data, f.size, &sound_board::asked_for });
			m_sizes[f.data] = f.size;
			m_files.push_back({ f.data, path.rfind("/music/", 0) == 0 ? std::min(f.size, BEGINNING) : f.size });
		}
		string why;
		s_reading = this;
		if (!m_sound.open_folder(name, files, why)) say("NO SOUND: %s: %s", folder.c_str(), why.c_str());
		else m_reader = std::thread([this] { read_files(); });
	}
	static const uint8_t *asked_for(const uint8_t *data)
	{
		sound_board *const s = s_reading;
		const auto it = s ? s->m_sizes.find(data) : std::map<const uint8_t *, size_t>::iterator();
		if (s && it != s->m_sizes.end()) {
			{ const std::lock_guard<std::mutex> l(s->m_files_lock); s->m_files.push_front({ data, it->second }); }
			s->m_files_cv.notify_one();
		}
		return data;
	}
	void read_files()
	{
		constexpr size_t PART = 1u << 20;
		std::unique_lock<std::mutex> l(m_files_lock);
		while (true) {
			m_files_cv.wait(l, [this] { return m_end || !m_files.empty(); });
			if (m_end) return;
			file &f = m_files.front();
			const file part = { f.data, std::min(f.size, PART) };
			if (f.size > PART) { f.data += PART; f.size -= PART; }
			else m_files.pop_front();
			l.unlock();
			madvise(const_cast<uint8_t *>(part.data), part.size, MADV_WILLNEED); // the parts begin on pages
			for (size_t at = 0; at < part.size; at += 4096) static_cast<void>(*static_cast<const volatile uint8_t *>(part.data + at));
			l.lock();
		}
	}

	void run(cgc_native_block &b, bool alone)
	{
		const uint64_t from = clock_ns();
		std::deque<order> orders;
		while (!m_end) {
			orders.clear();
			{ const std::lock_guard<std::mutex> l(m_lock); orders.swap(m_waiting); }
			for (const order &o : orders)
				if (o.bus < 0) m_sound.command(o.line);
				else if (o.bus == 0) m_sound.wpc(o.byte);
				else m_sound.s11(o.bus - 1, o.byte);
			uint32_t head = b.audio_head.load(std::memory_order_relaxed);
			if (alone) b.audio_tail.store(std::min(head, uint32_t((clock_ns() - from) / 1000 * m_rate / 1000000))); // nobody listens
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
	const uint32_t m_rate;
	cgc_fh2_sound m_sound;
	std::thread m_thread, m_reader;
	std::atomic<bool> m_end{ false };
	std::mutex m_lock, m_files_lock;
	std::condition_variable m_files_cv;
	std::deque<order> m_waiting;
	std::deque<file> m_files;                                     // to be read, in this order
	std::map<const uint8_t *, size_t> m_sizes;
	static inline sound_board *s_reading = nullptr;                // cgc_fh2_sound asks for a file through a plain function
};

funhouse_1990::funhouse_1990(cgc_fh2 &line, sound_board &sound) : board_1990(line)
{
	m_board.on_sound = [&sound](uint8_t byte) { sound.bus(byte); };
}
whirlwind_1990::whirlwind_1990(cgc_fh2 &line, sound_board &sound) : board_1990(line)
{
	m_board.on_sound = [&sound](int board, uint8_t byte) { sound.bus(board, byte); };
}

// ---------------------------------------------------------------- the kit

class pedretti_kit : public cgc_game
{
public:
	pedretti_kit(bool whirlwind, const std::vector<string> &options) : m_whirlwind(whirlwind), m_fh2(m_memory, whirlwind ? cgc_fh2::kit::WHIRLWIND : cgc_fh2::kit::FUNHOUSE),
		m_sound(whirlwind ? 48000 : 44100, whirlwind ? 10 : 20)
	{
		if (whirlwind) m_classic = std::make_unique<whirlwind_1990>(m_fh2, m_sound);
		else m_classic = std::make_unique<funhouse_1990>(m_fh2, m_sound);
		for (const string &o : options) if (o.rfind("block=", 0) == 0) m_alone = false;
	}
	~pedretti_kit() override { finish(); }

	const char *program() const override { return "/opt/pinterface"; }
	const char *title() const override { return m_whirlwind ? "Whirlwind: Total Chaos" : "FunHouse 2.0"; }
	string kept_out() const override { return m_whirlwind ? "/mnt" : ""; }       // its sounds, which are the sound board's: the program never opens them
	std::vector<string> environment() const override
	{
		return { "HOME=/root", "LANG=C", "SDL_VIDEODRIVER=dummy", "SDL_AUDIODRIVER=dummy", "LD_PRELOAD=/libcgcalign.so /libcgcfh2.so" };
	}
	/* The clips: the program asks FFmpeg by name for the Pi's hardware decoder, which is not here, and its own way
	   round that shows nothing. So it asks for the software one (as VPMU has it) */
	bool change(std::vector<uint8_t> &program, string &error) override
	{
		static const char PI[] = "h264_v4l2m2m", OWN[sizeof(PI)] = "h264";
		m_identity = m_whirlwind ? cgc_fh2::plain_identity() : cgc_fh2::identity_in(program.data(), program.size()); // Whirlwind's names none and takes any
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
		if (m_whirlwind) put("/sys/class/thermal/thermal_zone0/temp", "45000\n");  // the processor's, read on every pass
		else put("/dev/sda1", ""); // the sound pack's stick: the program looks whether it is there, else says USB MISSING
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
		for (const auto &f : saved_files()) if (f.first == m_classic->ram_file()) m_ram.assign(f.second.begin(), f.second.end());
		if (!m_classic->load(m_set + "/root/update")) say("the set has no %s: Original on the select screen will say so", m_classic->name());
		m_fh2.set_identity(m_identity);
		m_fh2.set_log([](const string &s) { say("%s", s.c_str()); });
		m_fh2.on_sound = [this](const string &line) { m_sound.command(line); };
		if (m_alone && !m_whirlwind) for (const int roster : { 12, 24 + 9, 24 + 13, 14 }) run.block.fast_switch[roster - 1] = 1; // always closed, the two optos' beams, the coin door
		m_sound.start(run.block, m_alone, m_set, m_whirlwind ? "Whirlwind_20" : "");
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
			if (it->is_regular_file(ec) && it->path() != root + m_classic->ram_file()) names.push_back(it->path().string());
		if (ec) return m_nv.data();
		std::sort(names.begin(), names.end());
		for (const char *const d : { SAVES, "/tmp/pinsound/eeprom" }) record(FOLDER, d, nullptr, 0);
		const size_t ram_at = out.size();
		{
			const std::lock_guard<std::mutex> l(m_ram_lock);
			if (!m_ram.empty()) record(KEPT, m_classic->ram_file(), m_ram.data(), m_ram.size());
		}
		const size_t ram_end = out.size();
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
		// one the program is writing at this moment is empty or short: kept when two looks find the same. Not so the 1990
		// board's RAM, which is whole at every look and another at each while that game runs
		std::vector<uint8_t> files(out.begin() + 4, out.begin() + long(ram_at));
		files.insert(files.end(), out.begin() + long(ram_end), out.end());
		if (files == m_look) { std::fill(std::copy(out.begin(), out.end(), m_nv.begin()), m_nv.end(), uint8_t(0)); m_ready = true; }
		m_look = std::move(files);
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
	static constexpr int FUSE = 64;        // "Empty8" in its list, by the roster's count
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
			if (m_whirlwind) fuse(now);
			for (int n = 0; n < LINES; n++) if (p[n].revents & POLLIN) from_program(m_line[n], now);
			if (p[LINES].revents) sound_line(now);
			if (m_fh2.emulation_on() != m_classic_up) classic_power(!m_classic_up);
			if (m_classic_up) {
				m_classic->run(std::min<uint64_t>(at - last, 100 * MS));
				if (now >= next_save) { next_save = now + 500 * MS; keep_ram(); }
			}
			last = at;
			to_program(m_line[1], now);
			if (m_whirlwind) look_for_menu(now);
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
		m_sound.command(m_whirlwind ? "#LOADPACK 153153153153" : "#LOADPACK 142142142142"); // its daemon starts again too, with the kit's own sounds
		if (m_classic_up) classic_power(false);
		m_fh2.reset();
		m_program_at = m_looked = 0;
		m_fuse = false;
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
			if (!m_looked) m_looked = now;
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
	/* pinterface 0.70 takes "no switch is closed" for a blown 12 V fuse and says so on its screen: it looks ten times when
	   it starts, which may be before the table has put its balls into the trough. An empty place of the matrix, which the
	   game has no use for, is closed for that long: the board's fuse is whole */
	void fuse(uint64_t now)
	{
		const bool closed = !m_looked || now - m_looked < 3000 * MS;
		if (closed != m_fuse) { m_fuse = closed; m_fh2.set_switch(FUSE, closed, now); }
	}
	void give(int roster, bool level, uint64_t now)
	{
		if (roster <= ROSTER) m_fh2.set_switch(roster, level, now);
		if (m_classic_up) m_classic->give(roster, level, m_given);
	}

	/* Whirlwind's service menu is a state of the program, an int at this place of it (pinterface 0.70): the coin door's
	   buttons are other switches there (cgcww.c) */
	void look_for_menu(uint64_t now)
	{
		constexpr uint64_t STATE = 0x3079c4;
		constexpr uint32_t SERVICE = 1;
		if (now < m_next_menu) return;
		m_next_menu = now + 50 * MS;
		if (!m_program_at) {
			FILE *const f = std::fopen(("/proc/" + std::to_string(m->game) + "/maps").c_str(), "r");
			if (!f) return;
			char text[512];
			while (!m_program_at && std::fgets(text, sizeof(text), f)) {
				unsigned long long from = 0, offset = 1;
				if (std::strstr(text, program()) && std::sscanf(text, "%llx-%*x %*s %llx", &from, &offset) == 2 && !offset) m_program_at = from;
			}
			std::fclose(f);
			if (!m_program_at) return;
		}
		uint32_t state = 0;
		const iovec to = { &state, sizeof(state) }, from = { reinterpret_cast<void *>(uintptr_t(m_program_at + STATE)), sizeof(state) };
		if (process_vm_readv(m->game, &to, 1, &from, 1, 0) != ssize_t(sizeof(state))) m_program_at = 0; // it has started again, elsewhere
		m->block.kit_menu.store(m_program_at && state == SERVICE, std::memory_order_relaxed);
	}

	// ---- the 1990 game's board

	void keep_ram()
	{
		if (!m_classic->on()) return;
		const std::lock_guard<std::mutex> l(m_ram_lock);
		m_ram.assign(m_classic->ram(), m_classic->ram() + m_classic->ram_size());
	}
	void classic_power(bool on)
	{
		m_classic_up = on;
		__atomic_store_n(&m_shared->pace, on ? 1u : 0u, __ATOMIC_RELAXED);
		if (!on) { keep_ram(); m_classic->power_off(); return; }
		if (m_classic->power_on(m_ram, m_given)) say("the 1990 game's board is on, %s", m_ram.empty() ? "a new machine" : "with its battery RAM");
	}

	// ---- what a table sees (cgc_native.h)

	void publish(uint64_t now)
	{
		cgc_native_block &b = m->block;
		const bool classic = m_classic_up && m_classic->on();
		for (int n = 0; n < cgc_fh2::DRIVERS; n++) {
			if (!classic) m_pulses[n] += m_fh2.take_pulses(n);
			const bool on = classic ? m_classic->solenoid(n + 1) : m_fh2.driver_on(n, now);
			b.driver[n].store(m_pulses[n] << 2 | (!classic && m_fh2.driver_held(n) ? 2u : 0u) | (on ? 1u : 0u), std::memory_order_relaxed);
		}
		for (int c = 0; c < 8; c++) {
			uint8_t bits = classic ? m_classic->lamps(c) : uint8_t(0);
			if (!classic) for (int r = 0; r < 8; r++) bits |= uint8_t(m_fh2.lamp_on(8 * c + r) << r);
			b.kit_lamps[c].store(bits, std::memory_order_relaxed);
			b.kit_gi[c].store(classic ? m_classic->gi(c) : m_fh2.gi_level(c), std::memory_order_relaxed);
		}
		b.flippers.store(classic ? m_classic->flippers() : m_whirlwind ? m_fh2.driver_held(0x1e) : m_fh2.gi_level(7) != 0, std::memory_order_relaxed);
		b.kit_aux.store(m_fh2.aux(), std::memory_order_relaxed);
		b.kit_classic.store(classic, std::memory_order_release);
	}

	struct held { uint32_t seen = 0; bool level = false; uint64_t until = 0; };

	const bool m_whirlwind;
	cgc_run *m = nullptr;
	cgc_fh2_shared *m_shared = nullptr;
	bool m_alone = true, m_ready = false, m_told = false;
	string m_set, m_identity;
	line m_line[LINES];
	int m_listener = -1, m_connection = -1;
	cgc_memory m_memory;               // the board's ioctl() reads it, which nobody calls here
	cgc_fh2 m_fh2;
	sound_board m_sound;
	std::unique_ptr<board_1990> m_classic;
	std::thread m_boards;
	std::atomic<bool> m_end{ false };
	held m_held[SWITCHES];
	bool m_given[SWITCHES] = {};
	uint32_t m_pulses[cgc_fh2::DRIVERS] = {}, m_restarts = 0;
	bool m_classic_up = false, m_fuse = false;
	uint64_t m_looked = 0;             // the program's first look at the switches
	uint64_t m_program_at = 0, m_next_menu = 0, m_polled = 0, m_longest = 0, m_next_look = 0;
	std::mutex m_ram_lock;
	std::vector<uint8_t> m_ram, m_saved, m_look, m_nv = std::vector<uint8_t>(cgc_native_block::FRAM);
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_funhouse(const std::vector<string> &options) { return std::make_unique<pedretti_kit>(false, options); }
std::unique_ptr<cgc_game> make_whirlwind(const std::vector<string> &options) { return std::make_unique<pedretti_kit>(true, options); }
