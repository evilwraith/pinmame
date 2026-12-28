// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the devices of Pedretti's 2.0 kits. See cgc_fh2.h

#include "cgc_fh2.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
constexpr int32_t E_FAULT = 14, E_NOTTY = 25;
const char *const IDENTITY_PREFIX = "IS:NET FP-CPU-2000  02.21 "; // two spaces after the board's name

bool hex_number(const std::string &s, uint32_t &v)
{
	if (s.empty() || s.size() > 8) return false;
	char *end = nullptr;
	v = uint32_t(std::strtoul(s.c_str(), &end, 16));
	return end && *end == '\0';
}

constexpr int WW_AC_RELAY = 0x13;          // Whirlwind's A/C select relay
constexpr uint64_t ANSWER_NS = 1000000;    // sooner than this the board has not answered

// "a,b,c" -> fields
std::vector<std::string> fields(const std::string &s)
{
	std::vector<std::string> out;
	size_t i = 0;
	while (i <= s.size()) {
		const size_t j = s.find(',', i);
		out.push_back(s.substr(i, j == std::string::npos ? std::string::npos : j - i));
		if (j == std::string::npos) break;
		i = j + 1;
	}
	return out;
}
} // anonymous namespace

// A driver's pulse when the game taps it without a rule of its own: the kit firmware's, which the
// game's own Coil table (pinterface's .init_array) records - 100 ms for the mouth motor and its
// up/down driver, 5 for Rudy's eyes, 30 for the rest.
// The Steps Gate (0x0d, the left outlane's gate to the Steps plunger) is the exception: the table
// says 30, yet the game treats one tap as the gate standing open for two seconds - its task
// (task_mini_diverter_open) taps once and sleeps 2 s, "Keep Gate Open on Left Shooter" starts that
// task again the moment it ends, and the ball search waits a second after this coil where it
// waits 200 ms after any other. The game sends no rule for it; the time is the kit board's.
// Whirlwind's table says 30 for every coil and flasher, and 3000 for the relays, the diverter and the
// motors, which the game holds or keeps on tapping instead.
unsigned cgc_fh2::coil_ms(int n) const
{
	if (m_kit == kit::WHIRLWIND) return 30;
	switch (n) {
	case 0x0d: return 2000;
	case 0x14: case 0x15: return 100;
	case 0x18: case 0x1a: case 0x1b: return 5;
	default: return 30;
	}
}

std::string cgc_fh2::plain_identity()
{
	return IDENTITY_PREFIX + std::string(32, '0');
}

std::string cgc_fh2::identity_in(const uint8_t *program, size_t size)
{
	const size_t n = std::strlen(IDENTITY_PREFIX);
	const uint8_t *end = program + size;
	for (const uint8_t *p = program; p + n + 32 <= end; ) {
		p = std::search(p, end, IDENTITY_PREFIX, IDENTITY_PREFIX + n);
		if (p + n + 32 > end) break;
		bool hex = true;
		for (size_t i = 0; i < 32 && hex; i++) hex = std::isxdigit(p[n + i]) != 0;
		if (hex) return std::string(reinterpret_cast<const char *>(p), n + 32);
		p++;
	}
	return std::string();
}

void cgc_fh2::reset()
{
	for (auto &l : m_line) l.clear();
	for (auto &r : m_reply) r.clear();
	std::memset(m_switches, 0, sizeof(m_switches));
	for (auto &d : m_drv) d = driver();
	std::memset(m_lamp, 0, sizeof(m_lamp));
	std::memset(m_gi, 0, sizeof(m_gi));
	std::memset(m_rgb, 0, sizeof(m_rgb));
	m_aux = 0;
	m_write_ns = 0;
	m_wd = m_wd_ns = m_sa = m_unknown = 0;
	m_emu_on = false;
	m_emu_out.clear();
	m_emu_pos = 0;
	m_verbs.clear();
}

void cgc_fh2::emu_display(const uint16_t masks[32])
{
	std::vector<uint8_t> p = { 'S', 'E', 'G', ':' };
	for (int i = 0; i < 32; i++) { p.push_back(uint8_t(masks[i])); p.push_back(uint8_t(masks[i] >> 8)); }
	// the panel shows the latest: a frame the program has not begun to read gives way to this one
	for (size_t i = m_emu_out.size(); i-- > (m_emu_pos ? 1u : 0u); )
		if (m_emu_out[i].size() == p.size()) m_emu_out.erase(m_emu_out.begin() + std::ptrdiff_t(i));
	m_emu_out.push_back(std::move(p));
}

void cgc_fh2::emu_event(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
	m_emu_out.push_back({ 'E', 'V', 'T', ':', b0, b1, b2, b3 });
}

void cgc_fh2::emu_text(const char *top, const char *bottom, uint16_t masks[32])
{
	// segments by name: a top, b upper right, c lower right, d bottom, e lower left, f upper left,
	// g middle left, G middle right, h upper-left diagonal, j upper vertical, k upper-right diagonal,
	// m lower-right diagonal, l lower vertical, n lower-left diagonal
	static const struct { char c; const char *segs; } glyph[] = {
		{ 'A', "abcefgG" }, { 'B', "abcdjlG" }, { 'C', "adef" },    { 'D', "abcdjl" },  { 'E', "adefg" },
		{ 'F', "aefg" },    { 'G', "acdefG" },  { 'H', "bcefgG" },  { 'I', "adjl" },    { 'J', "bcde" },
		{ 'K', "efgkm" },   { 'L', "def" },     { 'M', "bcefhk" },  { 'N', "bcefhm" },  { 'O', "abcdef" },
		{ 'P', "abefgG" },  { 'Q', "abcdefm" }, { 'R', "abefgGm" }, { 'S', "acdfgG" },  { 'T', "ajl" },
		{ 'U', "bcdef" },   { 'V', "efkn" },    { 'W', "bcefmn" },  { 'X', "hkmn" },    { 'Y', "hkl" },
		{ 'Z', "adkn" },    { '0', "abcdefkn" }, { '1', "bc" },     { '2', "abdegG" },  { '3', "abcdG" },
		{ '4', "bcfgG" },   { '5', "acdfgG" },  { '6', "acdefgG" }, { '7', "abc" },     { '8', "abcdefgG" },
		{ '9', "abcdfgG" }, { '-', "gG" },
	};
	static const char names[] = "abcdefg.hjkGmln,"; // bit n is names[n]
	for (int i = 0; i < 32; i++) {
		const char *row = i < 16 ? top : bottom;
		const size_t len = std::strlen(row);
		const char c = char(size_t(i % 16) < len ? std::toupper((unsigned char)row[i % 16]) : ' ');
		uint16_t m = 0;
		for (const auto &g : glyph)
			if (g.c == c)
				for (const char *s = g.segs; *s; s++) m |= uint16_t(1u << (std::strchr(names, *s) - names));
		masks[i] = m;
	}
}

int cgc_fh2::port_of(const std::string &path)
{
	if (path == "/dev/ttyACM0") return FAST;
	if (path == "/dev/ttyACM1") return EMU;
	if (path == "/dev/ttyACM2") return EXP;
	if (path == "tcp:127.0.0.1:2222") return SOUND;
	return -1;
}

bool cgc_fh2::claims(const std::string &path) const { return port_of(path) >= 0; }

void cgc_fh2::opened(const std::string &path)
{
	// the PinSound client reads first: it wants the daemon's greeting, then takes its version from
	// character 5 on
	if (port_of(path) == SOUND) { m_reply[SOUND].clear(); m_line[SOUND].clear(); queue(SOUND, "PSXL 1.0.0"); }
}

void cgc_fh2::queue(int port, const std::string &text)
{
	auto &q = m_reply[port];
	q.insert(q.end(), text.begin(), text.end());
	q.push_back(port == SOUND ? '\n' : '\r');
}

bool cgc_fh2::readable(const std::string &path) const
{
	const int p = port_of(path);
	return p >= 0 && (p == EMU ? !m_emu_out.empty() : !m_reply[p].empty());
}

int32_t cgc_fh2::read(const std::string &path, uint8_t *dst, uint32_t len, uint64_t now_ns)
{
	(void)now_ns;
	const int p = port_of(path);
	if (p < 0) return -E_FAULT;
	if (p == EMU) { // the board's packets: the program reads a head of four bytes, then the rest
		if (m_emu_out.empty()) return cgc_devices::EMPTY;
		std::vector<uint8_t> &front = m_emu_out.front();
		const uint32_t n = uint32_t(std::min<size_t>(len, front.size() - m_emu_pos));
		std::copy_n(front.begin() + std::ptrdiff_t(m_emu_pos), n, dst);
		m_emu_pos += n;
		if (m_emu_pos >= front.size()) { m_emu_out.pop_front(); m_emu_pos = 0; }
		return int32_t(n);
	}
	auto &q = m_reply[p];
	if (q.empty()) // a socket waits for data; the ttys run raw with VMIN 0 and return nothing
		return p == SOUND ? 0 : cgc_devices::EMPTY;
	const uint32_t n = uint32_t(std::min<size_t>(len, q.size()));
	std::copy_n(q.begin(), n, dst);
	q.erase(q.begin(), q.begin() + n);
	return int32_t(n);
}

int32_t cgc_fh2::write(const std::string &path, const uint8_t *src, uint32_t len, uint64_t now_ns)
{
	const int p = port_of(path);
	if (p < 0) return -E_FAULT;
	if (p == FAST) m_write_ns = now_ns;
	std::string &line = m_line[p];
	for (uint32_t i = 0; i < len; i++) {
		const char c = char(src[i]);
		if (c == '\r' || c == '\n') {
			if (!line.empty()) {
				if (p == FAST || p == EXP) fast_line(line, now_ns);
				else if (p == SOUND) sound_line(line);
				else {
					m_verbs["emu " + line.substr(0, line.find(':') + 1)]++;
					if (line == "EMU:1" && !m_emu_on) { m_emu_on = true; log("the game turned the emulation board on: the Original game"); }
					else if (line == "EMU:0" && m_emu_on) { m_emu_on = false; log("the game turned the emulation board off"); }
				}
			}
			line.clear();
		} else if (line.size() < 512) line.push_back(c);
	}
	return int32_t(len);
}

int32_t cgc_fh2::ioctl(const std::string &path, uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note)
{
	const int p = port_of(path);
	switch (req) {
	case 0x5401: { // TCGETS: the kernel's struct termios, 36 bytes (a 60-byte answer overruns the caller's)
		const uint8_t t[36] = {};
		return m_mem.write(arg, t, sizeof(t)) ? 0 : -E_FAULT;
	}
	case 0x5402: case 0x5403: case 0x5404: return 0; // TCSETS, TCSETSW, TCSETSF: 921600 8N1 raw
	case 0x540b: // TCFLSH
		if (m_kit == kit::WHIRLWIND && p == FAST && now_ns - m_write_ns < ANSWER_NS) return 0;
		if (p >= 0) { m_line[p].clear(); m_reply[p].clear(); }
		if (p == EMU) { m_emu_out.clear(); m_emu_pos = 0; }
		return 0;
	case 0x541b: { // FIONREAD
		uint32_t n = p >= 0 ? uint32_t(m_reply[p].size()) : 0;
		if (p == EMU) { for (const auto &k : m_emu_out) n += uint32_t(k.size()); n -= uint32_t(m_emu_pos); }
		return m_mem.write32(arg, n) ? 0 : -E_FAULT;
	}
	case 0x5415: return m_mem.write32(arg, 0x002 | 0x004 | 0x100) ? 0 : -E_FAULT; // TIOCMGET: DTR, RTS, DSR
	case 0x5416: case 0x5417: case 0x5418: case 0x5409: case 0x540c: case 0x540d: return 0; // TIOCM*, TCSBRK, TIOC[N]EXCL
	default:
		note = "ioctl " + std::to_string(req) + " on " + path + " refused";
		return -E_NOTTY;
	}
}

void cgc_fh2::set_switch(int roster, bool closed, uint64_t now_ns)
{
	if (roster < 1 || roster > SWITCHES) return;
	const int id = roster - 1;
	if (wire(id) == closed) return;
	if (closed) m_switches[id / 8] |= uint8_t(1u << (id % 8)); else m_switches[id / 8] &= uint8_t(~(1u << (id % 8)));
	// what the board does on its own: the rules this switch fires, holds, releases or cancels
	for (int n = 0; n < DRIVERS; n++) {
		driver &d = m_drv[n];
		if (!d.ruled || d.control == 2 || !(d.trigger & 0x01) || (d.trigger & 0x80) || d.mode == 0xf0 || d.mode == 0xff) continue;
		if (d.sw == id) {
			const bool active = closed != ((d.trigger & 0x10) != 0);
			if (active) fire(n, now_ns, true);
			else if (d.held) { d.held = false; d.until_ns = std::min(d.until_ns, now_ns); }
		}
		if (d.off_sw == id && closed) { d.held = false; d.until_ns = std::min(d.until_ns, now_ns); }
	}
}

bool cgc_fh2::switch_closed(int roster) const
{
	if (roster < 1 || roster > SWITCHES) return false;
	const int i = roster - 1;
	return (m_switches[i / 8] >> (i % 8)) & 1;
}

bool cgc_fh2::driver_on(int n, uint64_t now_ns) const
{
	if (n < 0 || n >= DRIVERS) return false;
	const driver &d = m_drv[n];
	if (d.ruled && d.mode == 0xff) { // the mouth's direction relay: on while it runs open
		const driver &m = m_drv[n > 0 ? n - 1 : 0];
		return n > 0 && m.mode == 0xf0 && m.open && now_ns >= m.from_ns && now_ns < m.until_ns;
	}
	return d.control == 3 || d.held || (now_ns >= d.from_ns && now_ns < d.until_ns);
}

void cgc_fh2::fire(int n, uint64_t now_ns, bool by_switch)
{
	driver &d = m_drv[n];
	uint64_t ms = coil_ms(n), delay_ms = 0;
	bool hold = false;
	if (d.ruled)
		switch (d.mode) {
		case 0x10: ms = d.p[0] + d.p[2]; break;                    // pulse: two PWM times
		case 0x12: ms = d.p[0] + d.p[2] + d.p[4]; break;           // pulse + kick
		case 0x18: ms = d.p[0]; hold = by_switch; break;           // pulse + hold, while the switch
		case 0x20: ms = d.p[1]; hold = by_switch; break;           // pulse + hold, until the off switch
		case 0x30: delay_ms = uint64_t(d.p[0]) * 10; ms = d.p[1] + d.p[2]; break; // delayed pulse
		case 0x70: ms = d.p[0] + uint64_t(d.p[2]) * 100; break;    // long pulse
		case 0x75: ms = d.p[1] + uint64_t(d.p[2]) * 100; break;    // pulse with cancel
		case 0xf0: ms = d.p[0]; d.open = (d.trigger & 0x10) != 0; break; // the kit's mouth: a run
		case 0xff: return;                                         // the relay follows the mouth
		default: ms = d.p[0] ? d.p[0] : coil_ms(n); break;
		}
	d.from_ns = now_ns + delay_ms * 1000000ull;
	d.until_ns = d.from_ns + ms * 1000000ull;
	d.held = hold;
	d.pulses++;
	d.fired++;
	// a run that opens the mouth moves its direction relay too: one even shorter than a look shows
	if (d.ruled && d.mode == 0xf0 && d.open && n + 1 < DRIVERS && m_drv[n + 1].ruled && m_drv[n + 1].mode == 0xff) m_drv[n + 1].pulses++;
}

void cgc_fh2::fast_line(const std::string &line, uint64_t now_ns)
{
	const size_t colon = line.find(':');
	std::string verb = colon == std::string::npos ? line : line.substr(0, colon);
	const std::string args = colon == std::string::npos ? std::string() : line.substr(colon + 1);
	std::string address;
	if (verb.size() > 3 && verb[2] == '@') { address = verb.substr(3); verb = verb.substr(0, 2); } // RS@AC, RA@AC
	m_verbs[verb]++;
	// CGC_FH2_FAST=1: every line but the polls, with the emulated time (bring-up)
	static const bool trace = std::getenv("CGC_FH2_FAST") != nullptr;
	if (trace && verb != "SA" && verb != "WD" && verb != "RS" && verb != "L1" && verb != "GI" && verb != "DR" && verb != "A1") {
		char t[32];
		std::snprintf(t, sizeof(t), "[%10.6f] ", double(now_ns) / 1e9);
		log(std::string(t) + "fast <- " + line);
	}
	const std::vector<std::string> f = fields(args);
	uint32_t a = 0, b = 0;
	if (verb == "ID" || verb == "VER") { queue(FAST, m_identity); return; }
	if (verb == "WD") { m_wd++; m_wd_ns = now_ns; return; }
	if (m_kit == kit::WHIRLWIND) {
		if (verb == "DR") { queue(FAST, driver_on(WW_AC_RELAY, now_ns) ? "DR:01" : "DR:00"); return; }
		if (verb == "A1" && hex_number(args, a)) { m_aux = uint8_t(~a & 0x1f); return; }
	}
	if (verb == "SA") { // SA:<count>,<bytes>: the program reads the bytes from a fixed offset, 6
		m_sa++;
		std::string r = "SA:0E,";
		char h[4];
		for (int i = 0; i < SWITCHES / 8; i++) { std::snprintf(h, sizeof(h), "%02X", m_switches[i]); r += h; }
		queue(FAST, r);
		return;
	}
	if (verb == "TL" && f.size() >= 2 && hex_number(f[0], a) && hex_number(f[1], b) && a < DRIVERS) {
		// control: 0 automatic (its switch fires it), 1 tap, 2 off (and its switch ignored), 3 held on
		driver &d = m_drv[a];
		switch (b) {
		case 0: d.control = 0; break;
		case 1: fire(int(a), now_ns, false); break;
		case 2: d.control = 2; d.held = false; d.from_ns = d.until_ns = 0; break;
		case 3: d.control = 3; d.pulses++; d.fired++; break;
		}
		return;
	}
	if (verb == "DL" && f.size() >= 4 && hex_number(f[0], a) && hex_number(f[1], b) && a < DRIVERS) {
		// a new rule replaces the driver: whatever it was doing stops
		driver &d = m_drv[a];
		uint32_t sw = 0, mode = 0;
		hex_number(f[2], sw);
		hex_number(f[3], mode);
		d = driver{ true, uint8_t(b), int(sw), -1, mode, {}, 0, 0, 0, false, false, d.pulses, d.fired };
		for (size_t k = 0; k < 5 && 4 + k < f.size(); k++) hex_number(f[4 + k], d.p[k]);
		if (mode == 0x20 || mode == 0x75) d.off_sw = int(d.p[0]);
		if ((b & 0x41) == 0x41) { d.control = 3; d.pulses++; d.fired++; return; } // on by hand
		if (!(b & 0x01) || (b & 0x80)) return; // disabled, or deaf to its switch
		if (b & 0x08) fire(int(a), now_ns, false); // one shot: now
		else if (mode != 0xf0 && mode != 0xff && wire(d.sw) != ((b & 0x10) != 0)) fire(int(a), now_ns, true); // its switch is already active
		return;
	}
	if (verb == "L1" && f.size() >= 2 && hex_number(f[0], a) && hex_number(f[1], b) && a < LAMPS) { m_lamp[a] = b != 0; return; }
	if (verb == "GI" && f.size() >= 2 && hex_number(f[0], a) && hex_number(f[1], b) && a < GIS) { m_gi[a] = uint8_t(b); return; }
	if (verb == "EA") return; // the expansion board's address
	if (verb == "RS" && args.size() == 8 && hex_number(args.substr(0, 2), a) && hex_number(args.substr(2), b) && a < RGBS) { m_rgb[a] = b; return; }
	if (verb == "RA" && args.size() == 6 && hex_number(args, b)) { for (auto &c : m_rgb) c = b; return; }
	if (m_unknown++ < 20) log("fh2: FAST line not understood: \"" + line + "\"");
}

void cgc_fh2::sound_line(const std::string &line)
{
	const size_t sp = line.find(' ');
	m_verbs["sound " + (sp == std::string::npos ? line : line.substr(0, sp))]++;
	if (line.rfind("#GETVERSION", 0) == 0) queue(SOUND, "VERSION 1.0.0");
	if (on_sound) on_sound(line);
}

std::string cgc_fh2::summary() const
{
	std::string s;
	for (const auto &v : m_verbs) s += " " + v.first + "=" + std::to_string(v.second);
	return "fh2:" + s + (m_unknown ? " unknown=" + std::to_string(m_unknown) : "");
}
