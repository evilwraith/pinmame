// license:BSD-3-Clause

// PinMAME Spike 2 subsystem - the CPU board's devices. See spike2_devices.h
//
// The coil, LED, motor, stepper, switch and EEPROM models are Spike 1's (src/spike1/spike1_devices.cpp),
// unchanged where the protocol is.

#include "spike2_devices.h"
#include "spike2_crypto.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iterator>

namespace {

enum : int32_t { E_FAULT = 14, E_NXIO = 6, E_INVAL = 22 };

// Linux i2c-dev (include/uapi/linux/i2c-dev.h, i2c.h)
constexpr uint32_t I2C_SLAVE = 0x0703, I2C_SLAVE_FORCE = 0x0706, I2C_RDWR = 0x0707, I2C_SMBUS = 0x0720;
constexpr uint16_t I2C_M_RD = 0x0001;

// A board counts time in ticks at the rate its GetVersion reports; the game converts the times it
// sends (coil pulses, motor timeouts) from ms with it
constexpr uint32_t NODE_TICK_HZ = 1000;

constexpr uint8_t REFLEX_USED = 0x40, REFLEX_INVERT = 0x80, REFLEX_POSITION = 0x3f;
// A motor channel's turning flag (Black Knight: Sword of Rage's flail). The node firmware is
// encrypted and the game does not say how the flag is cut, so this is assumed, and chosen to fit
// what the game asks of it: two tabs half a turn apart, each closing an opto over 12 degrees, the
// optos 90 degrees apart (opto 1 at 0, the flail at rest; opto 2 at 90), and a turn in 31250 / power
// ms (490 rpm at full power). The game's default stall countdown is that same 31250 / power ms
// (FLAIL MOTOR STALL TIMEOUT 250 x 125 / power; 200 and 350 the other settings), restarted by each
// closing of its watch opto: a closing every half turn leaves it 2x to spare (1.6x at 200), and a
// seek (0x55, the same countdown) reaches either opto within half a turn
constexpr int FLAG_TABS = 2;
constexpr double FLAG_WINDOW_DEG = 12.0, FLAG_OPTO_SPACING_DEG = 90.0, FLAG_TURN_MS_AT_POWER_1 = 31250.0;

// Device types in the title's device table (its device type table names them)
enum : uint16_t { DEV_COIL = 2, DEV_LED = 4, DEV_STEPPER = 6, DEV_SWITCH = 7 };

// The node chips the title's firmware files are built for, by the chip token in their names: the
// NXP part ID a board reports (the IAP ReadPartID value), and the game's chip family number, the
// second key of its firmware image records (its chip table, +8). Preferred first
struct chip { const char *token; uint32_t part; uint32_t family; };
const chip CHIPS[] = {
	{ "LPC1313", 0x2c40102b, 5 }, { "LPC1112_201", 0x0425502b, 2 }, { "LPC1112_101", 0x042d502b, 1 },
	{ "LPC1124_303", 0x00140040, 4 }, { "LPC1113_302", 0x2532102b, 3 }, { "LPC812", 0x00008120, 6 },
};

std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof(b), "0x%x", v); return b; }

std::string bytes_hex(const uint8_t *p, uint32_t n, uint32_t limit = 16)
{
	std::string s;
	char b[4];
	for (uint32_t i = 0; i < n && i < limit; i++) { std::snprintf(b, sizeof(b), "%02x", p[i]); s += b; }
	if (n > limit) s += "...";
	return s;
}

std::string upper(std::string n) { for (auto &c : n) c = char(std::toupper(uint8_t(c))); return n; }

// The game keys its firmware image records by the CRC-32 of the firmware family's name
uint32_t crc32(const std::string &s)
{
	uint32_t c = 0xffffffffu;
	for (unsigned char b : s) {
		c ^= b;
		for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
	}
	return ~c;
}

} // anonymous namespace

// ---------------------------------------------------------------- set-up

spike2_devices::kind spike2_devices::kind_for_path(const std::string &path)
{
	if (path == "/dev/ttymxc1") return kind::node_bus;
	if (path.rfind("/dev/spidev", 0) == 0) return kind::cpu_spi;
	if (path.rfind("/dev/i2c-", 0) == 0) return kind::i2c;
	if (path == "/dev/rtc" || path == "/dev/rtc0") return kind::rtc;
	if (path.rfind("/dev/ttyUSB", 0) == 0) return kind::usb_serial;
	if (path.rfind("/dev/sd", 0) == 0 || path.rfind("/dev/mmcblk", 0) == 0) return kind::block;
	return path.rfind("/dev/", 0) == 0 ? kind::other : kind::none;
}

void spike2_devices::start(const config &cfg)
{
	m_cfg = cfg;
	m_unmodelled.clear();
	m_node_written = 0;
	m_nb_reply.clear();
	m_nb_counts.clear();
	m_nb_logged.clear();
	m_node_power = true;
	for (uint8_t n = 0; n < 128; n++) service_reset(n);
	m_interlock_found = false;
	std::fill(std::begin(m_nb_received), std::end(m_nb_received), 0u);
	m_identity.clear();
	m_config.clear();
	m_motors.clear();
	m_steppers.clear();
	for (auto &node : m_coil) for (auto &c : node) c = coil();
	std::memset(m_coil_mask, 0, sizeof(m_coil_mask));
	for (auto &a : m_angle) a = angle_sensor();
	for (auto &g : m_magnet) g = magnet();
	std::fill(m_led.begin(), m_led.end(), led_channel());
	std::memset(m_led_mask, 0, sizeof(m_led_mask));

	m_eeproms.clear();
	m_factory_checked = false;
	m_cabinet_checked = false;
	// 64 KiB, the most a two-byte word address reaches, blank as on a new board
	for (uint16_t slave : { uint16_t(0x50), uint16_t(0x51) }) {
		eeprom e;
		e.slave = slave;
		e.data.assign(0x10000, 0xff);
		m_eeproms.push_back(std::move(e));
	}
	m_smbus.clear();
	// The CPU board's AT24MAC EEPROM, at 0x58 | its address pins: an EUI-48 at 0x9a-0x9f (the board's
	// MAC address, Atmel's OUI) and a 128-bit serial number at 0x80
	{
		smbus_chip &mac = m_smbus[0x5b];
		const uint8_t eui[6] = { 0xfc, 0xc2, 0x3d, 0x2a, 0x07, 0x5e };
		for (int i = 0; i < 6; i++) mac.reg[uint8_t(0x9a + i)] = eui[i];
		for (int i = 0; i < 16; i++) mac.reg[uint8_t(0x80 + i)] = uint8_t(0x5e ^ (i * 37));
	}
	m_regfiles.clear();
	for (uint16_t slave : { uint16_t(0x0a), uint16_t(0x2a) }) {
		regfile r;
		r.slave = slave;
		m_regfiles.push_back(r);
	}

	m_read_mem = m_cfg.tables_memory;
	if (!find_tables()) log("devices: the title's node tables were not found; no boards answer");
	load_device_table();
	m_read_mem = nullptr;
	// the boards that answer the poll: the title's, but the CPU board (the bridge itself), and the
	// optional ones unless asked for
	m_nb_nodes.clear();
	std::string list;
	m_tv = tv_board();
	for (const board &b : m_boards) {
		const bool fitted = b.node < 32 && ((m_cfg.fitted_boards >> b.node) & 1);
		if (!b.node || b.name == "INVALID" || (b.optional && !m_cfg.optional_boards && !fitted)) continue;
		if (b.firmware == "lcdnode" && !m_tv.node) m_tv.node = b.node;
		if (std::find(m_nb_nodes.begin(), m_nb_nodes.end(), b.node) != m_nb_nodes.end()) continue;
		m_nb_nodes.push_back(b.node);
		char part[16];
		std::snprintf(part, sizeof(part), "%03u-%04u-%02u", b.kind_id / 1000000, b.kind_id / 100 % 10000, b.kind_id % 100);
		list += " " + std::to_string(b.node) + " (" + b.name + ", " + b.firmware + ", " + part + ")";
	}
	log("node bus: boards" + (list.empty() ? std::string(" none") : list));
}

// [slave, u16][size, u32][bytes] per EEPROM, little endian
std::vector<uint8_t> spike2_devices::nvram() const
{
	std::vector<uint8_t> out;
	for (const auto &e : m_eeproms) {
		const uint32_t size = uint32_t(e.data.size());
		out.push_back(uint8_t(e.slave));
		out.push_back(uint8_t(e.slave >> 8));
		for (int i = 0; i < 4; i++) out.push_back(uint8_t(size >> (8 * i)));
		out.insert(out.end(), e.data.begin(), e.data.end());
	}
	return out;
}

void spike2_devices::set_nvram(const uint8_t *data, size_t size)
{
	for (size_t p = 0; size - p >= 6; ) {
		const uint16_t slave = uint16_t(data[p] | (data[p + 1] << 8));
		const size_t n = data[p + 2] | (data[p + 3] << 8) | (data[p + 4] << 16) | (size_t(data[p + 5]) << 24);
		p += 6;
		if (size - p < n) return;
		eeprom *e = find_eeprom(slave);
		if (e && n == e->data.size()) std::memcpy(e->data.data(), data + p, n);
		p += n;
	}
}

spike2_devices::eeprom *spike2_devices::find_eeprom(uint16_t slave)
{
	for (auto &e : m_eeproms) if (e.slave == slave) return &e;
	return nullptr;
}

std::string spike2_devices::guest_name(uint32_t list)
{
	std::string s;
	const uint32_t p = list ? guest_u32(list) : 0;
	if (!p || !read_mem().read_string(p, s, 64)) return std::string();
	for (char c : s) if (uint8_t(c) < 0x20 || uint8_t(c) > 0x7e) return std::string();
	while (!s.empty() && s.back() == ' ') s.pop_back();
	return s;
}

// ---------------------------------------------------------------- the title's tables
//
// The game describes each of its tables with a {entries, count, entry size} descriptor in its data,
// as on Spike 1, but its program has no symbols to find them by. The tables are found by what their
// entries hold instead (all names are name lists: a pointer per language to the string):
//   devices       24 bytes: +8 the game's number, +12 names, +16 position << 16 | board index,
//                 +20 flags << 16 | type (2 coil, 4 LED channel, 6 stepper, 7 switch)
//   boards        16 bytes: +0 flags (bit 2: optional), +8 names, +12 bus address << 16 | kind;
//                 entry 0 is INVALID. Bits above the address's byte may be set (Star Wars' Lower
//                 Playfield: 0x408), so only that byte is the address
//   board kinds   20 bytes: +0 part number text, +4 the part number as a number (520-5319-XX:
//                 520531900), +8 firmware family name ("pinnode"), +12 names
//   coils         56 bytes: +32 device index, +48 bits 16-23 the Driver Reference number
//   LEDs          24 bytes: +12 device index << 16 | Light Reference number, +16 class bits
//   switches      20 bytes before an entry's end: device index << 16 | Switch Reference number;
//                 12 before the end flags (bit 2: active high)
// Each is told apart from the others by how many of its entries fit
bool spike2_devices::find_tables()
{
	m_boards.clear();
	m_devices.clear();
	std::memset(m_coil_table, 0, sizeof(m_coil_table));
	std::memset(m_led_table, 0, sizeof(m_led_table));
	std::memset(m_sw_table, 0, sizeof(m_sw_table));
	const uint32_t lo = m_cfg.data_lo, hi = m_cfg.data_hi;
	if (!lo || hi <= lo) return false;
	struct desc { uint32_t p, n, s; };
	std::vector<desc> all;
	for (uint32_t a = lo; a + 12 <= hi; a += 4) {
		uint32_t w[3];
		if (!guest_read(a, w, 12)) continue;
		if (w[0] >= lo && w[0] < hi && w[1] >= 1 && w[1] <= 4096 && w[2] >= 8 && w[2] <= 256 && !(w[2] & 3) &&
		    uint64_t(w[0]) + uint64_t(w[1]) * w[2] <= hi)
			all.push_back({ w[0], w[1], w[2] });
	}
	auto entry = [&](const desc &d, uint32_t i, uint32_t *w, uint32_t words) { return guest_read(d.p + i * d.s, w, words * 4); };

	// devices: the biggest table that fits one of the SDKs' layouts. Each entry has the device's
	// number, its name list, its board | position << 16 and its type | flags << 16 (word indexes
	// below); Deadpool's SDK (2018) adds its name as a string, a description list and more, and
	// numbers the types its own way
	struct layout { uint32_t size, name, where, kind; uint16_t types[8]; };
	static const layout layouts[] = {
		{ 24, 3, 4, 5, { 0, 0, DEV_COIL, 0, DEV_LED, 0, DEV_STEPPER, DEV_SWITCH } },  // Aerosmith
		{ 48, 4, 7, 8, { 0, DEV_SWITCH, DEV_COIL, DEV_LED, 0, 0, 0, 0 } },             // Deadpool
	};
	const desc *dev = nullptr;
	const layout *lay = nullptr;
	for (const layout &l : layouts)
		for (const desc &d : all) {
			if (d.s != l.size || d.n < 16 || (dev && d.n <= dev->n)) continue;
			uint32_t fit = 0;
			for (uint32_t i = 1; i < d.n; i++) {
				uint32_t w[12];
				if (entry(d, i, w, l.size / 4) && (w[l.kind] & 0xffff) >= 1 && (w[l.kind] & 0xffff) < 16 && (w[l.where] & 0xffff) < 64 &&
				    !guest_name(w[l.name]).empty()) fit++;
			}
			if (fit * 10 >= (d.n - 1) * 9) { dev = &d; lay = &l; }
		}
	if (!dev) return false;
	uint16_t max_board = 0;
	for (uint32_t i = 0; i < dev->n; i++) {
		uint32_t w[12] = {};
		entry(*dev, i, w, lay->size / 4);
		device dv;
		dv.number = w[2];
		dv.name = guest_name(w[lay->name]);
		dv.board = uint16_t(w[lay->where]);
		dv.position = uint16_t(w[lay->where] >> 16);
		const uint16_t kind = uint16_t(w[lay->kind]);
		dv.type = kind < 8 && lay->types[kind] ? lay->types[kind] : uint16_t(0x100 | kind); // a kind the model does not use stays apart
		dv.flags = uint16_t(w[lay->kind] >> 16);
		max_board = std::max(max_board, dv.board);
		m_devices.push_back(dv);
	}

	// boards: entry 0 INVALID, every board the devices name present
	const desc *brd = nullptr;
	for (const desc &d : all) {
		if (d.s != 16 || d.n < 2 || d.n > 32 || d.n <= max_board) continue;
		uint32_t w[4];
		if (!entry(d, 0, w, 4) || guest_name(w[2]) != "INVALID") continue;
		bool ok = true;
		for (uint32_t i = 1; i < d.n && ok; i++)
			ok = entry(d, i, w, 4) && !guest_name(w[2]).empty() && ((w[3] >> 16) & 0xff) < 64 && (w[3] & 0xffff) < 256;
		if (ok) { brd = &d; break; }
	}
	if (!brd) return false;
	// board kinds: 20-byte entries whose part numbers read as numbers in the 520-xxxx range
	uint16_t max_kind = 0;
	for (uint32_t i = 0; i < brd->n; i++) { uint32_t w[4] = {}; entry(*brd, i, w, 4); max_kind = std::max<uint16_t>(max_kind, uint16_t(w[3])); }
	const desc *kinds = nullptr;
	for (const desc &d : all) {
		if (d.s != 20 || d.n <= max_kind || d.n <= 2) continue;
		uint32_t fit = 0;
		for (uint32_t i = 2; i < d.n; i++) {
			uint32_t w[5];
			if (entry(d, i, w, 5) && w[1] >= 500000000 && w[1] < 600000000 && !guest_name(w[3]).empty()) fit++;
		}
		if (fit * 10 >= (d.n - 2) * 9) { kinds = &d; break; }
	}
	for (uint32_t i = 0; i < brd->n; i++) {
		uint32_t w[4] = {};
		entry(*brd, i, w, 4);
		board b;
		b.node = uint8_t(w[3] >> 16);
		b.kind = uint16_t(w[3]);
		b.optional = (w[0] & 4) != 0;
		b.name = guest_name(w[2]);
		if (kinds && b.kind < kinds->n) {
			uint32_t k[5] = {};
			entry(*kinds, b.kind, k, 5);
			b.kind_id = k[1];
			if (k[2]) read_mem().read_string(k[2], b.firmware, 32);
		}
		m_boards.push_back(b);
	}

	// the manual's numbers: the table whose entries name the most different devices of the right type.
	// Not the most entries: a table of code pointers (0x004bxxxx) reads as device 75 in every entry, and
	// on a title with few devices that one was an LED (Star Wars Home's 114 pointers beat its 86 LEDs)
	auto best = [&](uint32_t size_min, uint32_t size_max, auto index_of, uint16_t type, uint32_t out[3]) {
		uint32_t best_fit = 0;
		std::vector<uint8_t> named(m_devices.size());
		for (const desc &d : all) {
			if (d.s < size_min || d.s > size_max || d.n < 2 || d.p == dev->p) continue;
			uint32_t fit = 0, different = 0;
			std::fill(named.begin(), named.end(), uint8_t(0));
			for (uint32_t i = 1; i < d.n; i++) {
				const uint32_t index = index_of(d, i);
				if (index < m_devices.size() && m_devices[index].type == type) { fit++; if (!named[index]) { named[index] = 1; different++; } }
			}
			if (different > best_fit && fit * 10 >= (d.n - 1) * 8) { best_fit = different; out[0] = d.p; out[1] = d.n; out[2] = d.s; }
		}
	};
	// coils: the device index at +32 and the number at +48 (Aerosmith), or both in the word at +28,
	// index << 16 | number (Deadpool) - whichever names more coils
	uint32_t coil_a[3] = {}, coil_b[3] = {};
	best(52, 64, [&](const desc &d, uint32_t i) { return guest_u32(d.p + i * d.s + 32); }, DEV_COIL, coil_a);
	best(52, 64, [&](const desc &d, uint32_t i) { return guest_u32(d.p + i * d.s + 28) >> 16; }, DEV_COIL, coil_b);
	auto coils_named = [&](const uint32_t t[3], bool packed) {
		uint32_t fit = 0;
		for (uint32_t i = 1; i < t[1]; i++) {
			const uint32_t e = t[0] + i * t[2], index = packed ? guest_u32(e + 28) >> 16 : guest_u32(e + 32);
			if (index < m_devices.size() && m_devices[index].type == DEV_COIL) fit++;
		}
		return fit;
	};
	m_coil_packed = coil_b[0] && coils_named(coil_b, true) > coils_named(coil_a, false);
	std::memcpy(m_coil_table, m_coil_packed ? coil_b : coil_a, sizeof(m_coil_table));
	best(24, 24, [&](const desc &d, uint32_t i) { return guest_u32(d.p + i * d.s + 12) >> 16; }, DEV_LED, m_led_table);
	best(36, 256, [&](const desc &d, uint32_t i) { return guest_u32(d.p + i * d.s + d.s - 20) >> 16; }, DEV_SWITCH, m_sw_table);
	log("devices: tables found - " + std::to_string(m_devices.size()) + " devices, " + std::to_string(m_boards.size()) + " boards" +
		(kinds ? "" : " (no board kinds)") + "; the manual's numbers for coils " + (m_coil_table[0] ? "yes" : "no") +
		", LEDs " + (m_led_table[0] ? "yes" : "no") + ", switches " + (m_sw_table[0] ? "yes" : "no"));
	return true;
}

const spike2_devices::board *spike2_devices::board_at(uint8_t node) const
{
	for (const board &b : m_boards) if (b.node == node && b.name != "INVALID") return &b;
	return nullptr;
}

// Switches, coils and LED channels from the device table, with the manual's numbers. The CPU
// board's switches are numbered apart (101 and up), a topper's from 121, as on Spike 1
void spike2_devices::load_device_table()
{
	m_switches.clear();
	m_coils.clear();
	m_leds.clear();
	std::memset(m_sw_closed, 0, sizeof(m_sw_closed));
	std::memset(m_sw_active_high, 0, sizeof(m_sw_active_high));
	std::memset(m_sw_read, 0, sizeof(m_sw_read));
	std::memset(m_sw_pending, 0, sizeof(m_sw_pending));
	std::memset(m_sw_shown_closures, 0, sizeof(m_sw_shown_closures));
	std::memset(m_sw_shown_ns, 0, sizeof(m_sw_shown_ns));
	std::memset(m_sw_raw_ns, 0, sizeof(m_sw_raw_ns));
	std::vector<std::pair<int, size_t>> where(m_devices.size(), { 0, 0 }); // device index -> (type, index in its list)
	auto node_of = [&](uint16_t b) { return b < m_boards.size() ? m_boards[b].node : uint8_t(0); };
	for (size_t i = 0; i < m_devices.size(); i++) {
		const device &d = m_devices[i];
		if (d.type == DEV_COIL || d.type == DEV_LED) {
			auto &list = d.type == DEV_COIL ? m_coils : m_leds;
			where[i] = { d.type, list.size() };
			list.push_back({ uint16_t(d.number), node_of(d.board), uint16_t(d.position), d.name, 0 });
		} else if (d.type == DEV_SWITCH) {
			where[i] = { d.type, m_switches.size() };
			switch_info s;
			s.number = uint16_t(d.number);
			s.node = node_of(d.board);
			s.position = uint8_t(d.position);
			s.name = d.name;
			m_switches.push_back(s);
		}
	}
	unsigned coils = 0, leds = 0, switches = 0;
	for (uint32_t i = 1; i < m_coil_table[1]; i++) {
		const uint32_t e = m_coil_table[0] + i * m_coil_table[2];
		const uint32_t index = m_coil_packed ? guest_u32(e + 28) >> 16 : guest_u32(e + 32);
		const uint16_t number = uint16_t(m_coil_packed ? guest_u32(e + 28) & 0xff : (guest_u32(e + 48) >> 16) & 0xff);
		if (index < where.size() && where[index].first == DEV_COIL) { m_coils[where[index].second].number = number; coils++; }
	}
	// An older version's program may have no table of the manual's coil numbers: Stranger Things
	// 1.12.0's device table has numbers of its own, not 1.13's, and Batman 66 1.13.0's are all 0. The
	// host then gives the numbers of the set's parent (config::coil_numbers: in PinMAME, the version
	// the set is a clone of), and each coil takes the one of its name (in any case; a name given
	// twice, in order), so a table made for the parent runs it. A coil the parent lacks keeps its own
	// number if that is not 0 and no other coil has it; any other is left at 0, and the log lists it
	if (!m_coil_table[0] && !m_cfg.coil_numbers.empty()) {
		std::vector<bool> named(m_coils.size(), false), taken(m_cfg.coil_numbers.size(), false);
		for (size_t i = 0; i < m_coils.size(); i++)
			for (size_t k = 0; k < m_cfg.coil_numbers.size(); k++)
				if (!taken[k] && upper(m_cfg.coil_numbers[k].first) == upper(m_coils[i].name)) {
					m_coils[i].number = m_cfg.coil_numbers[k].second;
					named[i] = taken[k] = true;
					break;
				}
		std::vector<uint16_t> was;
		for (const output_info &c : m_coils) was.push_back(c.number);
		unsigned by_name = 0;
		std::string own, none;
		for (size_t i = 0; i < m_coils.size(); i++) {
			if (named[i]) { by_name++; continue; }
			bool shared = !was[i];
			for (size_t j = 0; j < m_coils.size() && !shared; j++) shared = j != i && was[j] == was[i];
			if (shared) m_coils[i].number = 0;
			(shared ? none : own) += " " + m_coils[i].name + (shared ? "" : " " + std::to_string(was[i])) + ",";
		}
		log("devices: the program has no table of the manual's coil numbers: " + std::to_string(by_name) + " of " +
			std::to_string(m_coils.size()) + " coils take the parent set's by name; their own:" +
			(own.empty() ? " none" : own.substr(0, own.size() - 1)) + "; none (0):" + (none.empty() ? " none" : none.substr(0, none.size() - 1)));
	}
	for (uint32_t i = 1; i < m_led_table[1]; i++) {
		const uint32_t e = m_led_table[0] + i * m_led_table[2], w = guest_u32(e + 12), index = w >> 16;
		if (index < where.size() && where[index].first == DEV_LED) {
			output_info &led = m_leds[where[index].second];
			led.number = uint16_t(w);
			led.kind = uint16_t(guest_u32(e + 16));
			leds++;
		}
	}
	for (uint32_t i = 1; i < m_sw_table[1]; i++) {
		const uint32_t e = m_sw_table[0] + i * m_sw_table[2], w = guest_u32(e + m_sw_table[2] - 20), index = w >> 16;
		if (index >= where.size() || where[index].first != DEV_SWITCH) continue;
		switch_info &sw = m_switches[where[index].second];
		const board *b = board_at(sw.node);
		// the CPU board's: Deadpool's SDK numbers them from 1001 (Service Select 1009), Aerosmith's from 1
		sw.number = uint16_t((sw.node == 0 ? (w & 0xffff) % 1000 + CPU_SWITCH_BASE :
			(w & 0xffff) + (b && upper(b->name).compare(0, 6, "TOPPER") == 0 ? TOPPER_SWITCH_BASE : 0)));
		sw.active_high = (guest_u32(e + m_sw_table[2] - 12) & 4) != 0;
		if (sw.active_high) m_sw_active_high[sw.node & 127][(sw.position >> 3) & 7] |= uint8_t(1 << (sw.position & 7));
		switches++;
	}
	bool high = false;
	for (const auto &s : m_switches) {
		const board *b = board_at(s.node);
		if (s.node != 0 && s.number > CPU_SWITCH_BASE && !(b && upper(b->name).compare(0, 6, "TOPPER") == 0)) high = true;
	}
	if (high)
		for (auto &s : m_switches)
			if (s.node == 0 && s.number > CPU_SWITCH_BASE) s.number = uint16_t(s.number - CPU_SWITCH_BASE + CPU_SWITCH_BASE_HIGH);
	// a board's own virtual switches (Bond's reels: "Reel 1 at Destination Virtual") may share a
	// number with a real one (its Left Coin, 101): they have none here, so the number reaches the
	// switch the manual means
	unsigned shared = 0;
	for (auto &v : m_switches) {
		if (!v.number || upper(v.name).find("VIRTUAL") == std::string::npos) continue;
		for (const auto &s : m_switches)
			if (&s != &v && s.number == v.number && upper(s.name).find("VIRTUAL") == std::string::npos) { v.number = 0; shared++; break; }
	}
	if (shared) log("devices: " + std::to_string(shared) + " virtual switches share a number with a real one; they have none here");

	// What is closed while the machine stands idle with its coin door shut: a trough opto for every
	// installed ball, the coin door interlock, and a topper's shut lid (Dungeons & Dragons' chest
	// from 1.10: Topper Closed - open, the game seeks the lid at power-on)
	std::vector<const switch_info *> troughs;
	auto trough_number = [](const std::string &name) {
		const std::string n = upper(name);
		const size_t at = n.find("TROUGH ");
		return at == 0 && std::isdigit(uint8_t(n[7])) ? std::atoi(n.c_str() + 7) : 0; // the ball trough's: another (Guardians' GROOT TROUGH 1-4, its locked balls) starts empty
	};
	for (const auto &s : m_switches) if (trough_number(s.name)) troughs.push_back(&s);
	std::stable_sort(troughs.begin(), troughs.end(), [&](const switch_info *a, const switch_info *b) { return trough_number(a->name) < trough_number(b->name); });
	// a full trough by default: the title counts its balls against its "balls installed" setting and
	// will not start a game short of it (Aerosmith: 6)
	const uint32_t balls = m_cfg.balls ? m_cfg.balls : uint32_t(troughs.size());
	for (size_t i = 0; i < troughs.size() && i < balls; i++) set_switch(troughs[i]->node, troughs[i]->position, true, 0);
	for (const auto &s : m_switches)
		if (upper(s.name).find("INTERLOCK") != std::string::npos) {
			set_switch(s.node, s.position, true, 0);
			m_interlock_found = true;
			m_interlock_node = s.node;
			m_interlock_position = s.position;
		}
	for (const auto &s : m_switches) if (upper(s.name) == "TOPPER CLOSED") set_switch(s.node, s.position, true, 0);
	toys_find();
	std::string closed;
	for (const auto &s : m_switches) if (switch_closed(s.node, s.position)) closed += " " + s.name + ",";
	log("devices: " + std::to_string(m_coils.size()) + " coils, " + std::to_string(m_leds.size()) + " LED channels, " +
		std::to_string(m_switches.size()) + " switches; the manual's numbers for " + std::to_string(switches) + " switches, " +
		std::to_string(coils) + " coils, " + std::to_string(leds) + " LED channels; " + std::to_string(balls) +
		" balls; closed at rest:" + (closed.empty() ? " none" : closed.substr(0, closed.size() - 1)));
}

// ---------------------------------------------------------------- board identity
//
// A board answers GetVersion with the version of the firmware it runs. The game holds an image of
// that firmware for every board kind and chip - parsed from the title's encrypted .hex files - and
// a board whose version is not the image's gets flashed with it. So the board reports the image's
// version, from the file's own header (hex_header_version), or else the game's record of it: a
// 60-byte block keyed by the CRC-32 of the firmware family's name and the chip family, then the
// file name, then the parsed image:
//   +0x0c  the image's header (16 bytes, unscrambled): +4 major, +6 minor, +8 patch, +14 a fourth byte
//   +0x1c  the image bytes, +0x20 the header (null once the image itself is decrypted - or, D&D
//          1.11.0's pinnode, not yet decrypted), +0x28 1 when the image starts at the application's
//          address, +0x2c its offset
// Or in the decrypted image, at offset + 9 (major, minor, patch) and + 8
const spike2_devices::identity &spike2_devices::node_identity(uint8_t node)
{
	identity &id = m_identity[node];
	if (id.known) return id;
	id.known = true;
	const board *b = board_at(node);
	if (!b || b->firmware.empty()) return id;
	const std::vector<std::string> files = m_cfg.game_files ? m_cfg.game_files() : std::vector<std::string>();
	for (const chip &c : CHIPS) {
		const std::string prefix = b->firmware + "-" + c.token + "-";
		for (const std::string &f : files) {
			if (f.compare(0, prefix.size(), prefix) != 0 || f.size() < 4 || f.compare(f.size() - 4, 4, ".hex") != 0) continue;
			unsigned major = 0, minor = 0, patch = 0;
			if (std::sscanf(f.c_str() + prefix.size(), "%u_%u_%u", &major, &minor, &patch) != 3) continue;
			id.file = f;
			id.part = c.part;
			id.version[0] = uint8_t(major); id.version[1] = uint8_t(minor); id.version[2] = uint8_t(patch); id.version[3] = 0;
			id.from_header = hex_header_version(f, id.version);
			if (!id.from_header) id.from_record = image_record_version(b->firmware, c.family, id.version);
			log("node bus: node " + std::to_string(node) + " (" + b->name + ") runs " + f + ", version " + std::to_string(id.version[0]) + "." +
				std::to_string(id.version[1]) + "." + std::to_string(id.version[2]) + "." + std::to_string(id.version[3]) +
				(id.from_header ? " (the file's header)" : id.from_record ? " (the game's image record)" : " (the file name: no header or image record found)"));
			return id;
		}
	}
	log("node bus: node " + std::to_string(node) + " (" + b->name + "): no firmware file for " + b->firmware);
	return id;
}

// The file's own: its type-06 record is the image's 16-byte header, six of its bytes scrambled -
// unscrambled, +4 major, +6 minor, +8 patch; +14, which passes as it is, the board family id that
// GetVersion ends with. Only a version that is the file name's (version holds it) is taken
bool spike2_devices::hex_header_version(const std::string &file, uint8_t version[4])
{
	std::vector<uint8_t> text;
	if (!m_cfg.read_game_file || !m_cfg.read_game_file(file, text)) return false;
	const auto nibble = [](uint8_t c) { return c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10; };
	for (size_t i = 0; i + 9 + 32 <= text.size(); i++) {
		if (text[i] != ':' || text[i + 1] != '1' || text[i + 2] != '0' || text[i + 7] != '0' || text[i + 8] != '6') continue;
		uint8_t o[16];
		for (int k = 0; k < 16; k++) o[k] = uint8_t(nibble(text[i + 9 + 2 * k]) << 4 | nibble(text[i + 10 + 2 * k]));
		const uint8_t major = o[4] ^ o[0] ^ o[1], minor = o[6] ^ o[2] ^ o[3], patch = o[8] ^ o[5] ^ o[7];
		if (major != version[0] || minor != version[1]) return false;
		version[2] = patch; version[3] = o[14];
		return true;
	}
	return false;
}

bool spike2_devices::image_record_version(const std::string &family, uint32_t chip_family, uint8_t version[4])
{
	const uint32_t key[2] = { crc32(family), chip_family };
	bool found = false;
	m_mem.for_each_range(spike2_memory::PROT_WRITE, [&](uint32_t addr, uint32_t len, const uint8_t *p) {
		for (uint32_t off = 0; !found && off + 0x3c <= len; off += 4) {
			if (std::memcmp(p + off, key, 8) != 0) continue;
			const uint32_t rec = addr + off;
			std::string name;
			if (!m_mem.read_string(guest_u32(rec + 8), name, 128) || name.find(family + "-") == std::string::npos) continue;
			uint8_t hdr[16];
			if (!guest_read(rec + 0x0c, hdr, 16) || guest_u32(rec + 0x28) != 1) continue;
			// the header's version, or the image's - whichever is the file name's (version holds it):
			// D&D 1.11.0's pinnode has its header decrypted with the pointer null and the image not
			uint8_t v[4];
			if (hdr[4] == version[0] && hdr[6] == version[1]) {
				version[2] = hdr[8]; version[3] = hdr[14];
			} else if (guest_read(guest_u32(rec + 0x1c) + guest_u32(rec + 0x2c) + 8, v, 4) && v[1] == version[0] && v[2] == version[1]) {
				version[2] = v[3]; version[3] = v[0];
			} else continue;
			found = true;
		}
	});
	return found;
}

// A board's config block, as it leaves the factory. A Kong SPI Board (520-6976-00, a pinnode: King
// Kong's Kong figures) holds its figure's calibration: [0] a version, [1..3] "SKK", six servo
// setpoints, and at [10] a u16: their sum XOR 0x93d3. The playfield Kong's (the LE's "Kong SPI Board"):
// version 1, the body's CW and CCW limits, the right arm's lower and upper, the left arm's lower and
// upper. The optional topper's ("Topper Kong SPI Board"): version 2, the body's center point, the
// right arm's lower and upper, the left arm's lower and upper, 0. Each setpoint is the game's own
// default for it (0.97.0-1.03.0, LE and Pro). Without a valid one the game shows "Kong Mech -
// Playfield (Topper) Device - Calibration needed" and keeps that figure still. A save is a firmware
// update through the boot loader with the new block inside the image, which is not modelled: the
// block stays the factory's
const std::array<uint8_t, 64> &spike2_devices::config_block(uint8_t node)
{
	auto it = m_config.find(node);
	if (it != m_config.end()) return it->second;
	std::array<uint8_t, 64> c{};
	const board *b = board_at(node);
	if (b && b->kind_id == 520697600 && b->firmware == "pinnode") {
		static const uint8_t playfield[6] = { 124, 225, 155, 181, 180, 111 }, topper[6] = { 96, 75, 134, 95, 58, 0 };
		const bool top = upper(b->name).find("TOPPER") != std::string::npos;
		const uint8_t *v = top ? topper : playfield;
		c[0] = top ? 2 : 1; c[1] = 'S'; c[2] = 'K'; c[3] = 'K';
		uint16_t sum = 0;
		for (int i = 0; i < 6; i++) { c[4 + i] = v[i]; sum = uint16_t(sum + v[i]); }
		sum ^= 0x93d3;
		c[10] = uint8_t(sum); c[11] = uint8_t(sum >> 8);
	}
	return m_config.emplace(node, c).first->second;
}

// ---------------------------------------------------------------- files

void spike2_devices::mapped(const handle &h, uint32_t addr, uint32_t len)
{
	log("devices: " + h.path + " mapped at " + hex(addr) + " (" + std::to_string(len) + " bytes)");
}

int32_t spike2_devices::read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	if (h.type == kind::i2c) { // a plain read from the selected slave
		uint8_t *p = m_mem.host(buf, len);
		if (len && !p) return -E_FAULT;
		std::string trace;
		const int32_t r = i2c_transfer(h.i2c_slave, true, p, len, now_ns, trace);
		if (m_cfg.trace || r < 0) note = "i2c " + hex(h.i2c_slave) + ":" + trace;
		return r;
	}
	if (h.type == kind::node_bus) {
		const int32_t r = node_bus_read(buf, len);
		if (r != 0) { h.read_deadline_ns = 0; return r; }
		// nothing yet: with VMIN 0 the read gives up after VTIME, as the UART driver does - which is
		// how the game finds a board that is not fitted
		if (h.vmin == 0 && h.vtime) {
			if (!h.read_deadline_ns) h.read_deadline_ns = now_ns + uint64_t(h.vtime) * 100000000ull;
			if (now_ns >= h.read_deadline_ns) { h.read_deadline_ns = 0; if (m_cfg.trace) note = "node bus: read timed out"; return EMPTY; }
			wait_ns = std::min(h.read_deadline_ns, now_ns + 1000000);
			return WAIT;
		}
		if (m_cfg.trace) note = "node bus: no reply waiting";
		return 0;
	}
	if (first_time("read " + h.path)) note = "read " + std::to_string(len) + " from " + h.path + ": not modelled";
	return 0;
}

bool spike2_devices::readable(const handle &h, uint64_t now_ns) const
{
	(void)now_ns;
	return h.type == kind::node_bus && !m_nb_reply.empty();
}

int32_t spike2_devices::write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	(void)wait_ns;
	if (h.type == kind::node_bus) {
		m_node_written += len;
		return node_bus_write(buf, len, now_ns, note);
	}
	uint8_t *p = m_mem.host(buf, len, false);
	if (len && !p) return -E_FAULT;
	if (h.type == kind::i2c) { // a plain write to the selected slave
		std::string trace;
		const int32_t r = i2c_transfer(h.i2c_slave, false, p, len, now_ns, trace);
		if (m_cfg.trace || r < 0) note = "i2c " + hex(h.i2c_slave) + ":" + trace;
		return r;
	}
	if (first_time("write " + h.path + " " + std::to_string(len))) note = "write " + std::to_string(len) + " to " + h.path + ": " + bytes_hex(p, len) + " (not modelled)";
	return int32_t(len);
}

int32_t spike2_devices::ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	switch (h.type) {
	case kind::node_bus: case kind::usb_serial:
		switch (req) {
		case 0x540b: // TCFLSH: the game drops stale input before every transfer
			if (h.type == kind::node_bus && (arg == 0 || arg == 2)) m_nb_reply.clear();
			return 0;
		case 0x5401: { // TCGETS: a struct termios, all zero
			const uint8_t t[36] = {};
			return m_mem.write(arg, t, sizeof(t)) ? 0 : -E_FAULT;
		}
		case 0x5402: case 0x5403: case 0x5404: { // TCSETS[W|F]: the read timing, c_cc[VTIME] and c_cc[VMIN] at +17+5 and +17+6
			uint8_t cc[2];
			if (m_mem.read(arg + 22, cc, 2)) { h.vtime = cc[0]; h.vmin = cc[1]; }
			if (m_cfg.trace) note = h.path + ": VMIN " + std::to_string(h.vmin) + ", VTIME " + std::to_string(h.vtime);
			return 0;
		}
		case 0x5409: case 0x540a: case 0x540e: case 0x5415: case 0x5418: case 0x541e: case 0x541f:
			return 0; // TCSBRK, TCXONC, TIOCEXCL, TIOCMGET/SET, TIOCGSERIAL/TIOCSSERIAL
		}
		break;
	case kind::i2c:
		switch (req) {
		case I2C_SLAVE: case I2C_SLAVE_FORCE:
			h.i2c_slave = uint16_t(arg);
			if (m_cfg.trace) note = "i2c slave " + hex(arg);
			return 0;
		case I2C_RDWR:
			return i2c_rdwr(arg, now_ns, note);
		case I2C_SMBUS:
			return i2c_smbus(h.i2c_slave, arg, now_ns, note);
		}
		break;
	case kind::cpu_spi:
		if ((req & 0xc000ffff) == 0x40006b00) { // SPI_IOC_MESSAGE(n): done when the bits are through
			uint64_t duration_ns = 0;
			const int32_t r = cpu_spi_message(h, req, arg, now_ns, duration_ns, note);
			if (r >= 0) wait_ns = now_ns + duration_ns;
			return r;
		}
		if (req == 0x40046b04 && !guest_read(arg, &h.spi_speed_hz, 4)) return -E_FAULT; // SPI_IOC_WR_MAX_SPEED_HZ
		if ((req & 0xff00) == 0x6b00) return 0;                                         // mode, bits per word, speed
		break;
	case kind::rtc:
		if (req == 0x80247009) { // RTC_RD_TIME: struct rtc_time from the host's clock
			const std::time_t t = std::time_t((m_cfg.wall_base_ns + now_ns) / 1000000000ull);
			std::tm tm{};
#if defined(_WIN32)
			gmtime_s(&tm, &t);
#else
			gmtime_r(&t, &tm);
#endif
			const int32_t v[9] = { tm.tm_sec, tm.tm_min, tm.tm_hour, tm.tm_mday, tm.tm_mon, tm.tm_year, tm.tm_wday, tm.tm_yday, 0 };
			return m_mem.write(arg, v, 36) ? 0 : -E_FAULT;
		}
		break;
	default:
		if (h.path.rfind("/dev/fb", 0) == 0 && (req == 0x4600 || req == 0x4601)) {
			// FBIOGET_VSCREENINFO: struct fb_var_screeninfo (160 bytes) - the size, 32-bit BGRA; the
			// game reads it for the LCD (fb0) and the playfield LCD (fb2). FBIOPUT_VSCREENINFO: taken
			const bool second = h.path == "/dev/fb2";
			if (req == 0x4601) {
				uint32_t v[2] = {};
				if (!guest_read(arg, v, 8)) return -E_FAULT;
				if (first_time("fbput " + h.path)) note = h.path + ": the game sets " + std::to_string(v[0]) + "x" + std::to_string(v[1]);
				return 0;
			}
			uint32_t v[40] = {};
			v[0] = v[2] = second ? m_cfg.fb2_width : m_cfg.fb0_width;    // xres, xres_virtual
			v[1] = v[3] = second ? m_cfg.fb2_height : m_cfg.fb0_height;  // yres, yres_virtual
			v[6] = 32;                                                    // bits_per_pixel
			v[8] = 16; v[9] = 8; v[11] = 8; v[12] = 8; v[14] = 0; v[15] = 8; v[17] = 24; v[18] = 8; // red, green, blue, transp
			return m_mem.write(arg, v, sizeof(v)) ? 0 : -E_FAULT;
		}
		break;
	}
	if (first_time("ioctl " + h.path + " " + hex(req))) note = "ioctl " + h.path + " request " + hex(req) + " arg " + hex(arg) + ": not modelled";
	return 0;
}

// ---------------------------------------------------------------- I2C

// struct i2c_rdwr_ioctl_data { struct i2c_msg *msgs; u32 nmsgs; } and, 32-bit,
// struct i2c_msg { u16 addr; u16 flags; u16 len; u8 *buf; } = 12 bytes
int32_t spike2_devices::i2c_rdwr(uint32_t arg, uint64_t now_ns, std::string &note)
{
	uint32_t hdr[2];
	if (!guest_read(arg, hdr, 8)) return -E_FAULT;
	if (hdr[1] > 42) return -E_INVAL; // I2C_RDWR_IOCTL_MAX_MSGS
	std::string trace;
	for (uint32_t i = 0; i < hdr[1]; i++) {
		uint8_t m[12];
		if (!guest_read(hdr[0] + 12 * i, m, 12)) return -E_FAULT;
		uint16_t addr, flags, len;
		uint32_t buf;
		std::memcpy(&addr, m, 2); std::memcpy(&flags, m + 2, 2); std::memcpy(&len, m + 4, 2); std::memcpy(&buf, m + 8, 4);
		const bool rd = (flags & I2C_M_RD) != 0;
		uint8_t *p = m_mem.host(buf, len, rd);
		if (len && !p) return -E_FAULT;
		if (i == 0) trace = " " + hex(addr) + ":";
		const int32_t r = i2c_transfer(addr, rd, p, len, now_ns, trace);
		if (r < 0) { if (first_time("i2c " + hex(addr))) note = "i2c" + trace; return r; }
	}
	if (m_cfg.trace) note = "i2c" + trace;
	return int32_t(hdr[1]);
}

// SMBus transfers (i2c-dev's I2C_SMBUS): struct i2c_smbus_ioctl_data { u8 read_write; u8 command;
// u32 size; union i2c_smbus_data *data; }, on 8-bit registers the chip keeps by command. Sizes:
// 1 a byte at the chip's pointer (a write of one sets the pointer), 2 a byte at the command, 3 a
// word, 5 and 8 a block (its length first)
int32_t spike2_devices::i2c_smbus(uint16_t slave, uint32_t arg, uint64_t now_ns, std::string &note)
{
	uint8_t hdr[12];
	if (!guest_read(arg, hdr, 12)) return -E_FAULT;
	const bool read = hdr[0] == 1;
	const uint8_t command = hdr[1];
	uint32_t size, data;
	std::memcpy(&size, hdr + 4, 4);
	std::memcpy(&data, hdr + 8, 4);
	smbus_chip &chip = m_smbus[slave];
	if (slave == 0x68) rtc_registers(chip, now_ns);
	auto get = [&](uint8_t r) { const auto it = chip.reg.find(r); return it == chip.reg.end() ? uint8_t(0) : it->second; };
	uint8_t buf[34] = {};
	uint32_t n = 0, at = 0;
	uint8_t first = command;
	switch (size) {
	case 1: // byte: at the pointer, which moves on; a write sets it
		if (!read) { chip.pointer = command; break; }
		first = chip.pointer++;
		n = 1;
		break;
	case 2: n = 1; break;
	case 3: n = 2; break;
	case 5: case 8:
		if (!guest_read(data, buf, 1)) return -E_FAULT;
		n = std::min<uint32_t>(read && size == 5 ? 32 : buf[0], 32);
		at = 1;
		buf[0] = uint8_t(n);
		break;
	default: break;
	}
	if (read) {
		for (uint32_t i = 0; i < n; i++) buf[at + i] = get(uint8_t(first + i));
		if (n && !m_mem.write(data, buf, at + n)) return -E_FAULT;
	} else if (n) {
		if (!guest_read(data, buf, at + n)) return -E_FAULT;
		for (uint32_t i = 0; i < n; i++) chip.reg[uint8_t(first + i)] = buf[at + i];
	}
	if (m_cfg.trace || first_time("smbus " + hex(slave)))
		note = "i2c smbus " + hex(slave) + (read ? " read " : " write ") + "reg " + hex(first) + " size " + std::to_string(size) + (n ? " " + bytes_hex(buf + at, n) : "");
	return 0;
}

// The CPU board's real-time clock at 0x68, read as a DS1307/DS3231: BCD seconds, minutes, hours
// (24 h), weekday (1-7), date, month, year (00-99), from the host's clock and the emulated time
void spike2_devices::rtc_registers(smbus_chip &chip, uint64_t now_ns)
{
	const std::time_t t = std::time_t((m_cfg.wall_base_ns + now_ns) / 1000000000ull);
	std::tm tm{};
#if defined(_WIN32)
	gmtime_s(&tm, &t);
#else
	gmtime_r(&t, &tm);
#endif
	auto bcd = [](int v) { return uint8_t(((v / 10) << 4) | (v % 10)); };
	chip.reg[0] = bcd(tm.tm_sec); chip.reg[1] = bcd(tm.tm_min); chip.reg[2] = bcd(tm.tm_hour);
	chip.reg[3] = uint8_t(tm.tm_wday + 1); chip.reg[4] = bcd(tm.tm_mday); chip.reg[5] = bcd(tm.tm_mon + 1);
	chip.reg[6] = bcd(tm.tm_year % 100);
}

// One message to one slave. Returns the bytes moved, or -ENXIO when no device answers
int32_t spike2_devices::i2c_transfer(uint16_t slave, bool read, uint8_t *p, uint32_t len, uint64_t now_ns, std::string &trace)
{
	// SPIKE2_I2C=1 logs the EEPROMs' and the codecs' traffic
	static const bool log_i2c = std::getenv("SPIKE2_I2C") != nullptr;
	if (eeprom *e = find_eeprom(slave)) {
		const uint32_t size = uint32_t(e->data.size());
		if (read && slave == 0x50 && !m_factory_checked && e->pointer < FACTORY_END && e->pointer + len > FACTORY_AT) {
			m_factory_checked = true;
			provision_factory_config(*e);
		}
		if (read && slave == 0x50 && !m_cabinet_checked && e->pointer < CABINET_END) {
			m_cabinet_checked = true;
			provision_cabinet_record(*e);
		}
		if (read && slave == 0x50 && !m_edition_checked && e->pointer < EDITION_AT + EDITION_SIZE && e->pointer + len > EDITION_AT) {
			m_edition_checked = true;
			provision_edition_record(*e);
		}
		const uint32_t at = read || len < 2 ? e->pointer : ((uint32_t(p[0]) << 8) | p[1]) % size;
		if (read) {
			for (uint32_t k = 0; k < len; k++) p[k] = e->data[(e->pointer + k) % size];
			trace += " rd@" + hex(e->pointer) + "[" + std::to_string(len) + "]=" + bytes_hex(p, len, 8);
			e->pointer = (e->pointer + len) % size;
		} else if (len >= 2) {
			e->pointer = ((uint32_t(p[0]) << 8) | p[1]) % size;
			if (len > 2) {
				trace += " wr@" + hex(e->pointer) + "[" + std::to_string(len - 2) + "]=" + bytes_hex(p + 2, len - 2, 8);
				for (uint32_t k = 2; k < len; k++) { e->data[e->pointer] = p[k]; e->pointer = (e->pointer + 1) % size; }
			}
		}
		if (log_i2c && (read || len > 2))
			log("i2c: " + std::to_string(now_ns / 1000000) + " ms: eeprom " + hex(slave) + (read ? " rd " : " wr ") + hex(at) + " [" + std::to_string(read ? len : len - 2) + "] " + (read ? bytes_hex(p, len, 16) : bytes_hex(p + 2, len - 2, 16)));
		return int32_t(len);
	}
	for (regfile &r : m_regfiles) {
		if (r.slave != slave) continue;
		if (read) { // big-endian 16-bit registers from the pointer on
			for (uint32_t k = 0; k < len; k++) {
				const uint16_t at = uint16_t(r.pointer + k / 2 * 2);
				const auto it = r.reg.find(at);
				const uint16_t v = it == r.reg.end() ? 0 : it->second;
				p[k] = (k & 1) ? uint8_t(v) : uint8_t(v >> 8);
			}
			trace += " reg rd@" + hex(r.pointer) + "[" + std::to_string(len) + "]=" + bytes_hex(p, len, 8);
		} else if (len >= 2) {
			r.pointer = uint16_t((p[0] << 8) | p[1]);
			for (uint32_t k = 2; k + 1 < len; k += 2) r.reg[uint16_t(r.pointer + k - 2)] = uint16_t((p[k] << 8) | p[k + 1]);
			trace += " reg wr@" + hex(r.pointer) + (len > 2 ? "=" + bytes_hex(p + 2, len - 2, 8) : "");
		}
		if (log_i2c && (read || len > 2))
			log("i2c: " + std::to_string(now_ns / 1000000) + " ms: codec " + hex(slave) + (read ? " rd " : " wr ") + hex(r.pointer) + " " + (read ? bytes_hex(p, len, 8) : bytes_hex(p + 2, len - 2, 8)));
		return int32_t(len);
	}
	trace += " no device answers";
	return -E_NXIO;
}

// ---------------------------------------------------------------- node bus
//
// The same framing as Spike 1's (see spike1_devices.cpp), the game's ExchangeData:
//   poll:    the single byte 00; the reply is one byte, the next board in the poll sequence, 0 = end
//   frame:   [0x80|node][n][cmd][data, n-2 bytes][checksum][reply length], addr + n + cmd + data +
//            checksum = 0 mod 256; with bit 6 of the address set, cmd..checksum are scrambled with the
//            board's key (boards at protocol level 2 and up only - not modelled: none of these is)
//   reply:   [data, reply length - 2 bytes][checksum][status], status bits 2 and 3 clear when the
//            board took the frame
//   bridge:  [cmd][n][n bytes], answered with raw bytes

void spike2_devices::node_bus_reply(const uint8_t *data, uint32_t len, uint8_t status)
{
	uint8_t sum = 0;
	for (uint32_t i = 0; i < len; i++) { m_nb_reply.push_back(data[i]); sum += data[i]; }
	m_nb_reply.push_back(uint8_t(0 - sum));
	m_nb_reply.push_back(status);
}

int32_t spike2_devices::node_bus_read(uint32_t buf, uint32_t len)
{
	const uint32_t n = std::min<uint32_t>(len, uint32_t(m_nb_reply.size()));
	if (!n) return 0;
	uint8_t *p = m_mem.host(buf, n);
	if (!p) return -E_FAULT;
	for (uint32_t i = 0; i < n; i++) { p[i] = m_nb_reply.front(); m_nb_reply.pop_front(); }
	return int32_t(n);
}

int32_t spike2_devices::node_bus_write(uint32_t buf, uint32_t len, uint64_t now_ns, std::string &note)
{
	const uint8_t *p = m_mem.host(buf, len, false);
	if (len && !p) return -E_FAULT;
	if (len == 1 && p[0] == 0) { // poll: the lowest address with a service request that may answer
		uint8_t next = 0;        // polls, else 0 - boards without power have nothing to say
		stepper_switches(now_ns);
		motor_flags(now_ns);
		encoders_run(now_ns);
		for (uint8_t node : m_nb_nodes) {
			magnet_watch(node, now_ns);
			rule_inputs(node, now_ns);
			inputs_update(node, now_ns);
			const service &s = m_service[node];
			if (m_node_power && s.request && s.may_answer && (!next || node < next)) next = node;
		}
		m_nb_reply.push_back(next);
		if (m_cfg.trace) note = "node bus: poll -> " + std::to_string(next);
		return 1;
	}
	if (len >= 5 && (p[0] & 0x80) && uint32_t(p[1]) + 3 == len)
		node_bus_frame(p, len, now_ns, note);
	else if (len >= 2 && !(p[0] & 0x80) && uint32_t(p[1]) + 2 == len)
		node_bus_bridge(p, len, now_ns, note);
	else
		note = "node bus: unframed write " + bytes_hex(p, len);
	return int32_t(len);
}

void spike2_devices::node_bus_frame(const uint8_t *frame, uint32_t len, uint64_t now_ns, std::string &note)
{
	uint8_t sum = 0;
	for (uint32_t i = 0; i < len - 1; i++) sum += frame[i];
	const uint8_t node = frame[0] & 0x3f, cmd = frame[2], reply_len = frame[len - 1];
	if (sum) { note = "node bus: bad checksum " + bytes_hex(frame, len); return; }
	if (frame[0] & 0x40) {
		if (first_time("scrambled")) note = "node bus: a scrambled frame (protocol level 2) to node " + std::to_string(node) + " - not modelled";
		return;
	}
	const uint32_t data_len = reply_len >= 2 ? reply_len - 2u : 0u;
	if (!m_motors_busy && !m_toys.empty()) { // a coil's or LED lines' toy up to now before this frame changes its drive
		m_motors_busy = true;
		toys_tick(now_ns);
		m_motors_busy = false;
	}
	m_nb_received[node]++;
	m_nb_counts[(uint32_t(cmd) << 8) | node]++;
	const uint8_t *data = frame + 3;     // the command's own bytes, between cmd and checksum
	const uint32_t n = len - 5;
	// a board that is not there: the bridge answers for it at once, with status bit 2 (the game's
	// ExchangeData takes that as "no answer from the board", error 1, rather than waiting out a
	// timeout per frame - its start-up probes every address 1-31 this way)
	if (node && std::find(m_nb_nodes.begin(), m_nb_nodes.end(), node) == m_nb_nodes.end()) {
		if (data_len) { std::vector<uint8_t> zeros(data_len, 0); node_bus_reply(zeros.data(), data_len, 0x04); }
		if (first_time("absent " + std::to_string(node))) note = "node bus: frame to node " + std::to_string(node) + ", which is not fitted";
		return;
	}
	// with the node bus's power off no board answers either
	if (node && !m_node_power) {
		if (data_len) { std::vector<uint8_t> zeros(data_len, 0); node_bus_reply(zeros.data(), data_len, 0x04); }
		return;
	}
	// SPIKE2_NODECMDS=31,34 (hex): every frame of those commands in the log, with the reply (bring-up)
	static const std::string node_cmds = [] { const char *v = std::getenv("SPIKE2_NODECMDS"); return v ? "," + std::string(v) + "," : std::string(); }();
	struct reply_log {
		spike2_devices *d = nullptr;
		size_t at = 0;
		~reply_log() {
			if (!d || d->m_nb_reply.size() <= at) return;
			std::vector<uint8_t> r(d->m_nb_reply.begin() + ptrdiff_t(at), d->m_nb_reply.end());
			d->log("node bus:   reply " + bytes_hex(r.data(), uint32_t(r.size()), 48));
		}
	} traced;
	if (!node_cmds.empty()) {
		char c[8];
		std::snprintf(c, sizeof(c), ",%02x,", cmd);
		if (node_cmds.find(c) != std::string::npos) {
			log("node bus: " + std::to_string(now_ns / 1000000) + " ms: " + bytes_hex(frame, len, 64)); // a whole rule (0x41, 52 bytes)
			traced.d = this;
			traced.at = m_nb_reply.size();
		}
	}
	if (cmd >= 0x80 && cmd <= 0xbf) { // LED update
		if (led_update(node, cmd, data, n, now_ns)) return;
		const uint32_t key = (uint32_t(node) << 8) | cmd;
		if (m_nb_logged.insert(key).second) note = "node bus: node " + std::to_string(node) + " LED update not understood: " + bytes_hex(frame, len, 32);
		return;
	}
	switch (cmd) {
	case 0x40: coil_fire(node, data, n, now_ns, note); return;
	case 0x41: coil_reflex(node, data, n, now_ns, note); return;
	case 0x4d: // driver off: [driver] - its pulse and its hold end now. Jurassic Park raises its up posts
		       // with 64 ticks full and an 8 s hold (40 06 ff 4000 40 401f) and drops them early with
		       // this, whenever its rules say - ignored, every post stood its full 8 s (the Control Room
		       // post over the centre shot, the left return lane's over the outlane)
		if (n >= 1 && data[0] < COILS_PER_NODE) {
			coil &c = m_coil[node][data[0]];
			c.phase1_end_ns = std::min(c.phase1_end_ns, now_ns);
			c.phase2_end_ns = std::min(c.phase2_end_ns, now_ns);
			c.holding = false;
		}
		return;
	case 0x46: // coil driver mask: [u16], a set bit switches the driver off
		if (n >= 2) m_coil_mask[node] = uint16_t(data[0] | (data[1] << 8));
		return;
	case 0x72: // LED channel mask: a set bit switches the channel off
		std::memcpy(m_led_mask[node], data, std::min<uint32_t>(n, sizeof(m_led_mask[node])));
		return;
	case 0x50: // two forms. Three bytes: a motor on two LED channels (an H-bridge): [channel A][channel B]
		       // [power]. The Beatles' record (Motor A0 / A1, 8-LP-4 / 8-LP-5): 04 05 ff to start it, 04 05 00
		       // to stop it - one way only seen. Channel A takes the power, B stays 0. The game masks both
		       // channels as LEDs (0x72) and its LED updates set them to 0, so a motor's level is kept apart.
		       // Six bytes to a magnet sensor board (magsensornode): the magnet's mode, [mode][grab ms, u16]
		       // [detect retry][detect ignore][holding ignore] - Metallica Remastered's coffin magnet, node 10:
		       // 00 idle (at power-on, and at every game start even with the magnet off), 03 grab (when the
		       // lock lights); see magnet_command. Taken for a motor, idle made that board's channel 0 - the
		       // Coffin Flash, lamp 192 - a motor at 0 for good
		if (magnet_fitted(node)) {
			if (n >= 6) magnet_command(node, data, now_ns);
			if (n < 6 || m_nb_logged.insert((uint32_t(node) << 16) | (uint32_t(cmd) << 8) | data[0]).second) // each mode once
				note = "node bus: node " + std::to_string(node) + " magnet mode " + bytes_hex(data, n) + (n < 6 ? " not understood" : "");
			return;
		}
		if (n == 3 && data[0] < LED_CHANNELS && data[1] < LED_CHANNELS) {
			led_channel &a = m_led[(size_t(node & 127) * LED_BANKS) * LED_CHANNELS + data[0]], &b = m_led[(size_t(node & 127) * LED_BANKS) * LED_CHANNELS + data[1]];
			a.motor = b.motor = true;
			a.motor_level = data[2];
			b.motor_level = 0;
			return;
		}
		if (m_nb_logged.insert((uint32_t(node) << 8) | cmd).second) note = "node bus: node " + std::to_string(node) + " 0x50 not understood: " + bytes_hex(frame, len, 32);
		return;
	case 0xc0: // LED run: [first channel, u16][fade time][level per channel] (the game's 0x47ab4c)
		if (led_update_run(node, data, n, now_ns)) return;
		if (m_nb_logged.insert((uint32_t(node) << 8) | cmd).second) note = "node bus: node " + std::to_string(node) + " LED run not understood: " + bytes_hex(frame, len, 32);
		return;
	case 0x14: case 0x44: case 0x48: // board set-up with nothing to show
	case 0x42: // the board's PWM timer: its clock / (frequency * 256) - 1, a u32
		return;
	case 0x70: // debounce: [input][on][off], board ticks; 0 is taken as 1
		if (n >= 3 && data[0] < 64) { m_debounce[node][data[0]][0] = std::max<uint8_t>(data[1], 1); m_debounce[node][data[0]][1] = std::max<uint8_t>(data[2], 1); }
		return;
	case 0x71: // service mask: four u16 words, a bit an input (a ws2812node takes one)
		for (uint32_t w = 0; w < 4 && 2 * w + 1 < n; w++) m_service[node].mask[w] = uint16_t(data[2 * w] | (data[2 * w + 1] << 8));
		return;
	case 0x12: { // the service mask
		uint8_t r[8];
		for (int w = 0; w < 4; w++) { r[2 * w] = uint8_t(m_service[node].mask[w]); r[2 * w + 1] = uint8_t(m_service[node].mask[w] >> 8); }
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0xf0: // traffic flags: [mask of the flags to write << 4 | their values]; bit 0 the service
	           // request, bit 1 "may answer polls" - to node 0, every board's
		for (uint8_t b : m_nb_nodes) {
			if (n < 1 || (node && b != node)) continue;
			service &s = m_service[b];
			if (data[0] & 0x10) s.request = (data[0] & 0x01) != 0;
			if (data[0] & 0x20) s.may_answer = (data[0] & 0x02) != 0;
		}
		return;
	case 0xf1: // reset: a board starts over - its frame count, traffic flags, mask and debounce
		for (uint8_t b : m_nb_nodes) {
			if (node && b != node) continue;
			m_nb_received[b] = 0;
			service_reset(b);
		}
		return;
	// Spike 2's stepper board (tmc5041node; see spike2_devices.h, stepper). Motors 0-5; little-endian
	// numbers; speeds in steps a second, ramps in steps a second squared (the board scales them for
	// the chip). Moves are relative
	case 0x32: { // set-up: [motor][keep position][home distance, u16][limit input A][limit input B][run
	             // current][hold current][home speed, u32][stall threshold][u16][u16][replace moves]
		if (n >= 6 && n < 18 && data[0] <= 4) {
			// A pinnode's own stepper, stepped in software (up to five), in Spike 1's shorter form:
			// [motor][steps a turn][u16][driver][home input: 0x40 | input][...]. Jurassic Park's T-Rex
			// sweep (00 c8 00 00 05 c7 00 3d 0a): 200 steps a turn through a crank, its home opto
			// (Stepper Home, input 7) at the middle - an axis that turns, the opto once a turn
			stepper &s = m_steppers[(uint32_t(node) << 8) | data[0]];
			s.pinnode = s.turning = s.replace = true;
			s.length = 0;
			s.home_distance = 0x7fff;
			s.home_speed = PINNODE_STEPS_PER_S;
			s.limit[0] = s.limit[1] = (data[5] & 0x40) ? int8_t(data[5] & 0x3f) : int8_t(-1);
			s.set_up = true;
			if (!s.logged)
				log("devices: node " + std::to_string(node) + " stepper " + std::to_string(data[0]) + " (pinnode): " +
					std::to_string(data[1]) + " steps a turn, home input " + std::to_string(s.limit[0]) + " (set up with " + bytes_hex(data, n, 32) + ")");
			s.logged = true;
			stepper_switches(now_ns);
			return;
		}
		if (n < 18 || data[0] > 5) break;
		const uint8_t motor = data[0];
		stepper &s = m_steppers[(uint32_t(node) << 8) | motor];
		s.home_distance = uint16_t(data[2] | (data[3] << 8));
		s.home_speed = uint32_t(data[8] | (data[9] << 8) | (data[10] << 16) | (uint32_t(data[11]) << 24));
		s.replace = data[17] != 0;
		// a limit input is 0x40 | (motor << 1 | side), one of the chip's two reference inputs; one that
		// names another motor is ignored. A stops a home going negative, B one going positive (D&D's
		// dragon homes negative to Dragon LR Home in A; Bond's reels positive to their opto in B)
		for (int side = 0; side < 2; side++) {
			const uint8_t b = data[4 + side];
			s.limit[side] = (b & 0x40) && ((b & 0x3f) >> 1) == motor ? int8_t(b & 0x3f) : int8_t(-1);
		}
		// the axis: a home that may run 0x7fff steps is a turning one's (Bond's reels, an opto once a
		// turn), a shorter one a linear axis that long (the dragon: 225 steps)
		s.turning = s.home_distance == 0x7fff;
		s.length = s.turning ? 0 : s.home_distance;
		// the board's own inputs for the motor: named as its limit switch is, without the last word
		// ("Reel 1 Opto" -> "Reel 1 at Destination Virtual")
		const int8_t named = s.limit[0] >= 0 ? s.limit[0] : s.limit[1];
		std::string limit_name = "none";
		for (const auto &sw : m_switches) {
			if (sw.node != node || named < 0 || sw.position != uint8_t(named)) continue;
			limit_name = sw.name;
			const std::string base = upper(sw.name).substr(0, upper(sw.name).rfind(' ') + 1);
			for (const auto &v : m_switches) {
				if (v.node != node || upper(v.name).compare(0, base.size(), base) != 0) continue;
				const std::string u = upper(v.name);
				if (u.find("AT DESTINATION") != std::string::npos) s.at_destination_input = int8_t(v.position);
				if (u.find("STOPPED") != std::string::npos) s.stopped_input = int8_t(v.position);
				if (u.find("RESET DETECTED") != std::string::npos) s.reset_input = int8_t(v.position);
			}
		}
		// after a set-up the game takes the motor to be at home without moving it: nothing moves here
		s.set_up = true;
		if (!s.logged)
			log("devices: node " + std::to_string(node) + " stepper " + std::to_string(motor) + ": " +
				(s.turning ? "turns" : "a linear axis, " + std::to_string(s.length) + " steps long") + ", limit " + limit_name +
				", home at " + std::to_string(s.home_speed) + " steps/s (set up with " + bytes_hex(data, n, 32) + ")");
		s.logged = true;
		stepper_switches(now_ns);
		return;
	}
	case 0x31: { // move: [motor][distance, s16][top speed, u32][acceleration, u32][deceleration, u32][u16, not used]
		if (n < 3 || data[0] > 5) break;
		const auto pin = m_steppers.find((uint32_t(node) << 8) | data[0]);
		const bool pinnode = pin != m_steppers.end() && pin->second.pinnode;
		if (n < 15 && !pinnode) break;
		stepper &s = m_steppers[(uint32_t(node) << 8) | data[0]];
		if (stepper_moving(s, now_ns) && !s.replace) { s.refused = true; return; }
		const int32_t distance = int16_t(data[1] | (data[2] << 8));
		auto u32 = [&](uint32_t at) { return uint32_t(data[at] | (data[at + 1] << 8) | (data[at + 2] << 16) | (uint32_t(data[at + 3]) << 24)); };
		auto u16 = [&](uint32_t at) { return uint32_t(data[at] | (data[at + 1] << 8)); };
		// a trapezoid: up to the top speed and down again, or a triangle when the move is too short.
		// A pinnode's move has 16-bit figures per millisecond in 1/65536: the speed steps a ms
		// (0x3333 = 200 steps a second), the ramps steps a ms a ms in 1/256 more (0x13a9 = 300 a second)
		double v, a, d;
		if (pinnode) {
			v = n >= 5 ? u16(3) * 1000.0 / 65536.0 : PINNODE_STEPS_PER_S;
			a = n >= 7 ? u16(5) * 1e6 / (65536.0 * 256.0) : 0;
			d = n >= 9 ? u16(7) * 1e6 / (65536.0 * 256.0) : a;
			v = std::max(v, 1.0);
		} else {
			v = std::max<uint32_t>(u32(3), 1);
			a = u32(7);
			d = u32(11);
		}
		const double steps = std::abs(distance);
		double t;
		if (!a || !d) t = steps / v;
		else if (v * v / (2 * a) + v * v / (2 * d) <= steps) t = v / a + v / d + (steps - v * v / (2 * a) - v * v / (2 * d)) / v;
		else { v = std::sqrt(2 * steps * a * d / (a + d)); t = v / a + v / d; }
		stepper_move(s, stepper_position(s, now_ns) + distance, uint64_t(t * 1e9), now_ns);
		return;
	}
	case 0x34: { // home: [motor][direction: 0 positive, 1 negative] - a move of the home distance at the
	             // home speed that stops at the limit input of that side; at it already, none
		if (n < 1 || data[0] > 5) break;
		stepper &s = m_steppers[(uint32_t(node) << 8) | data[0]];
		if (stepper_moving(s, now_ns) && !s.replace) { s.refused = true; return; }
		stepper_home(s, n >= 2 ? data[1] : 0, now_ns);
		return;
	}
	case 0x33: { // stop: [motor]
		if (n < 1 || data[0] > 5) break;
		stepper &s = m_steppers[(uint32_t(node) << 8) | data[0]];
		if (stepper_moving(s, now_ns)) {
			s.from = s.to = stepper_position(s, now_ns);
			s.end_ns = now_ns;
			s.homing = false;
			s.stopped = true;
			s.settled_ns = now_ns + STATUS_SETTLE_NS;
		}
		return;
	}
	case 0x60: { // a quadrature counter: [input A][input B][counter 0-7] -> [steps since the last read, s8]
		// As pinnode 1.33.0 (0x3324 -> 0x44e8; the count at 0x4294): each pass of its loop the board
		// reads the two inputs and steps the counter by its table of (A, B) then and now: +1 for
		// 00 -> 01 -> 11 -> 10 (B then A, wire levels), -1 the other way, +2 if both changed at once.
		// The read gives the count and clears it; inputs other than the counter's last ones set it
		// up anew, at 0, from the levels now. Batman 66 sends 60 05 06 00 (its Batmobile spinner's
		// optos 1 and 2, switches 73 and 74) each time it sees one of them change, adds up the size
		// of each count - each unit a spin scored (0x2d52c), a burst of them one Batmobile spinner
		// hit (0x2db20) - and keeps the sign apart; answered with 0 it never saw a spin (2026-12-17).
		// Here the size is the number of changes since the last read and only the sign the board's
		// (or the last one, when that adds up to 0). A table's changes reach this board in order for
		// each switch, but two switches changed in the same millisecond of the core's look come in
		// switch order (VPX runs a frame's physics in a burst): taken as the board takes them, a
		// spin of 16 steps counted 12 in our harness. The machine reads the count at each change,
		// so it gets 1 a change on the machine too; it differs only for an encoder that rocks back
		// and forth faster than the game reads it. The board counts its debounced inputs (2 ms
		// here); this counts each change as it comes, before the levels the game is shown stand
		// their 40 / 17 ms
		const uint8_t counter = n >= 3 ? data[2] : 0;
		if (n >= 2 && counter < QUADRATURE_COUNTERS && data[0] < 64 && data[1] < 64) {
			quadrature &q = m_quadrature[node][counter];
			if (q.a != data[0] || q.b != data[1]) {
				q = quadrature();
				q.a = data[0];
				q.b = data[1];
				quadrature_step(node, q.a);
				quadrature_step(node, q.a); // the levels now, then and now: no step
				q.count = 0;
				q.steps = 0;
			}
			if (q.count) q.way = q.count > 0 ? 1 : -1;
			const uint8_t r = uint8_t(q.steps * q.way);
			q.count = 0;
			q.steps = 0;
			if (data_len == 1) { node_bus_reply(&r, 1); return; }
		}
		break;
	}
	case 0x61: { // an external sensor on a pinnode: [input base][threshold, u16] -> [u16][s16]
		// Bond's wheel angle sensor (0x3ab498): the first value is a 10-bit absolute angle with
		// fault flags in bits 10-11 (0x400 counted as "weak"; the game drops a sample with either),
		// the second a signed figure whose largest magnitude since the last report the game scales
		// to the wheel's speed. Inputs base + 0-9 are the angle's bits, base + 10 "Weak"; the board
		// keeps the threshold and drives base + 11 ("Angle Sensor Threshold") to 1 when the wheel
		// turns past it from the angle last reported, and the game asks again on that edge (Bond
		// sends 61 20 0f 00: inputs 32-43, 15 of 1024 a turn). A table turns the wheel by setting
		// the angle's bits (Bond: switches 71-80, a closed switch a 1). The figure here is the
		// signed angle moved since the last report. (The re-ask on the edge was found by PAD,
		// Pinball Asset Decryptor, MIT, (c) 2026 David Vanderburgh; seen in our harness.)
		if (n >= 3 && data[0] + 11 < 64) {
			angle_sensor &a = m_angle[node];
			a.on = true;
			a.base = data[0];
			a.threshold = uint16_t(data[1] | (data[2] << 8));
		}
		const angle_sensor &a = m_angle[node];
		const uint16_t sample = a.on ? angle_sample(node) : 0;
		const uint16_t angle = sample & 0x3ff;
		const int16_t moved = int16_t(((angle - a.reported + 512) & 0x3ff) - 512);
		const uint8_t r[4] = { uint8_t(sample), uint8_t(sample >> 8), uint8_t(moved), uint8_t(uint16_t(moved) >> 8) };
		if (a.on) {
			m_angle[node].reported = angle;
			set_input_level(node, uint8_t(a.base + 11), false, now_ns);
		}
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0x35: case 0x36: // 0x35 has no effect on this board; 0x36 switches the motor drivers (00 on,
		return;           // else off - Bond sends 0x0c before its set-ups and moves anyway: not gated)
	case 0x30: { // the motors that are moving, a bit each
		uint8_t r = 0;
		for (const auto &it : m_steppers)
			if ((it.first >> 8) == node && stepper_moving(it.second, now_ns)) r |= uint8_t(1 << (it.first & 7));
		if (data_len == 1) { node_bus_reply(&r, 1); return; }
		break;
	}
	case 0x38: case 0x39: case 0x3a: case 0x3b: case 0x3c: case 0x3d: { // status: [position, s16][progress, u16][flags]
		// The position is what Dungeons & Dragons takes it for: it sends each move as its target less
		// this (0x76e5c). Progress is the upper half of a 32-bit figure the board zeroes when a move
		// starts - taken here as the microsteps moved. Flags: 0 set up, 1 moving, 5 a move was refused
		// (cleared by the read), 6 homing; and two D&D's code needs (0x7361c): 7, which ends a move it
		// sent - at its destination here - and 2, which ends the first after a set-up and without
		// which events (3, 4: none here) count as faults - at a limit here
		const auto it = m_steppers.find((uint32_t(node) << 8) | (cmd - 0x38));
		uint8_t r[5] = {};
		if (it != m_steppers.end()) {
			stepper &s = it->second;
			const int32_t at = stepper_position(s, now_ns);
			const uint32_t progress = uint32_t(std::abs(at - s.from)) * 256u;
			r[0] = uint8_t(at); r[1] = uint8_t(at >> 8);
			r[2] = uint8_t(progress >> 16); r[3] = uint8_t(progress >> 24);
			const bool moving = stepper_moving(s, now_ns);
			bool at_limit = false;
			for (int side = 0; side < 2; side++) at_limit |= s.limit[side] >= 0 && stepper_at_limit(s, side, at);
			r[4] = uint8_t((s.set_up ? 0x01 : 0) | (moving ? 0x02 : 0) | (at_limit ? 0x04 : 0) | (s.refused ? 0x20 : 0) |
				(moving && s.homing ? 0x40 : 0) | (!moving && !s.stopped ? 0x80 : 0));
			s.refused = false;
		}
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0x51: case 0x57: { // motor channel set-up: [channel][position input A][B][watch input][...], each 0x40 | input,
		// else 0 (0x57: without stopping it). Jurassic Park's T-Rex head: 44 46 - T-Rex Up, T-Rex Down; Black
		// Knight's flail: 00 00 00 ... 04 03 (its drive lines, FLAIL MOTOR A1 / A0, at bytes 8 and 9), and 4b
		// (Flail Motor Opto 1) as the watch input while it spins. 0x51 stops the channel and clears its status,
		// as the 0.52 firmware's set-up does (src/spike1/spike1_devices.cpp)
		if (len <= 4) break;
		if (n < 3) return;
		if (n >= 13 && (data[4] & 0x40) && (data[5] & 0x40)) { // an encoder motor (Bond 007's jetpack): the board runs it
			encoder_command(node, (uint32_t(node) << 8) | frame[3], cmd, data, n, now_ns);
			return;
		}
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		m.encoder = false;
		motor_watch(node, now_ns);
		m.id_a = (data[1] & 0x40) ? data[1] : 0;
		m.id_b = (data[2] & 0x40) ? data[2] : 0;
		m.id_watch = n >= 4 && (data[3] & 0x40) ? data[3] : 0;
		m.input_a = m.id_a ? int8_t(m.id_a & 0x3f) : int8_t(-1);
		m.input_b = m.id_b ? int8_t(m.id_b & 0x3f) : int8_t(-1);
		m.watch = m.id_watch ? int8_t(m.id_watch & 0x3f) : int8_t(-1);
		m.watch_was = motor_input_active(node, m.id_watch);
		m.settle1 = n >= 17 ? uint16_t(data[15] | (data[16] << 8)) : 0;
		m.settle2 = n >= 19 ? uint16_t(data[17] | (data[18] << 8)) : 0;
		m.accel = n >= 11 ? data[10] : 0;
		m.decel = n >= 12 ? data[11] : 0;
		if (cmd == 0x51) {
			m.drive = 0;
			m.settling = false;
			m.result = 0;
			m.moving_owed = false;
		}
		// bytes 7-9 name the channel's drive lines on this board: 7 the enable as 0x80 | line (none without
		// 0x80), 8 and 9 the lines of its two directions. Batman 66's crane: b3 35 34 - Motor B Enable (9-LP-51),
		// Control 2A (53), Control 1A (52); its turntable b0 31 32. The board drives them; they are not lights,
		// whatever Light Reference numbers the game's table gives them (led_drives_motor)
		if (n >= 10) {
			led_channel *lines = &m_led[(size_t(node & 127) * LED_BANKS) * LED_CHANNELS];
			if ((data[7] & 0x80) && (data[7] & 0x7f) < LED_CHANNELS) lines[data[7] & 0x7f].drive_line = true;
			if (data[8] != data[9])
				for (int k = 8; k <= 9; k++) if (data[k] < LED_CHANNELS) lines[data[k]].drive_line = true;
		}
		if (!m.logged) {
			if (m.input_a < 0 && m.input_b < 0 && n >= 10) motor_find_optos(node, m, data + 8, 2, now_ns);
			std::string optos;
			for (const auto &o : m.optos) optos += " " + std::to_string(o.input) + "@" + std::to_string(int(o.at));
			log("devices: node " + std::to_string(node) + " motor channel " + std::to_string(data[0]) + ": position inputs A " +
				std::to_string(m.input_a) + ", B " + std::to_string(m.input_b) + (optos.empty() ? "" : ", a turning flag's optos" + optos) +
				" (set up with " + bytes_hex(data, n, 32) + ")");
		}
		m.logged = true;
		toy_attach((uint32_t(node) << 8) | frame[3], m, now_ns);
		return;
	}
	case 0x53: case 0x54: { // run until position input A (0x53, toward A) or B: [channel][power][byte][time, u16]. The time is
		// a countdown in board ticks (the game converts ms with the board's rate); 0 for none. Black Knight's flail:
		// 53 00 5a 00 5b01 - power 90 ("Flail Power at Flippers"), 347 ms = 31250 / 90, restarted by its watch input
		if (len <= 4) break;
		if (const auto e = m_motors.find((uint32_t(node) << 8) | frame[3]); e != m_motors.end() && e->second.encoder) {
			encoder_command(node, e->first, cmd, data, n, now_ns);
			return;
		}
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		motor_run(node, m, motor::run_kind::end, 0, cmd == 0x53 ? -1 : 1, data[1], n >= 5 ? uint32_t(data[3] | (data[4] << 8)) : 0, false, now_ns);
		return;
	}
	case 0x55: { // go: [channel][input: 0x40 | input (0x80: active when open), a u16][power][time, u16][flags: bit 2
		// toward A] - run until that input is active; an end does not stop it. With no input (bit 6 clear) and
		// flags bit 1 it stops at the end it runs toward (status 0x80). Jurassic Park's head to Mid: 00 45 00 80
		// 204e 02 from Up (toward B, down), ...06 from Down; Black Knight's flail to Flail Motor Opto 1: 00 4b 00 28
		// 0d03 00 (power 40, 781 ms = 31250 / 40)
		if (len <= 6) break;
		if (n < 7) return;
		if (const auto e = m_motors.find((uint32_t(node) << 8) | frame[3]); e != m_motors.end() && e->second.encoder) {
			encoder_command(node, e->first, cmd, data, n, now_ns);
			return;
		}
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		// a channel set up with no ends (Star Wars' fork ramp: its lines alone) finds its toy by the
		// input a run goes to
		if (m.toy < 0 && m.input_a < 0 && m.input_b < 0 && (data[1] & 0x40)) toy_attach((uint32_t(node) << 8) | frame[3], m, now_ns, int8_t(data[1] & 0x3f));
		motor_run(node, m, motor::run_kind::go, (data[1] & 0x40) ? data[1] : 0, (data[6] & 0x04) ? -1 : 1, data[3], uint32_t(data[4] | (data[5] << 8)),
			(data[6] & 0x02) != 0, now_ns);
		return;
	}
	case 0x5b: { // a channel's run to a pattern of its ends (pinnode 1.33.0: 0x53d4, and the loop's state 4 at
		       // 0x5b62): [channel][A wanted][B wanted][power][time, u16][flags: bit 2 toward A]. A wanted / B
		       // wanted are the ends' inputs as the board masks them, 1 << (input & 15) cut to a byte (0x40e0,
		       // then uxtb): only inputs 0-7 of a word show at all. With both ends inputs and that pattern there
		       // already it runs nothing and says 0x08 / 0x10 as A / B are active; else it runs until A is
		       // inactive and B shows the second byte's bit 0 (all it keeps, at +0x26; A's wanted bit, bit 1 of
		       // that, is always 0), then arrives and settles as any run, or runs out of time (0x40). Dungeons &
		       // Dragons 1.01's chest: 02 00 00 80 8813 04 runs toward Topper Mouth (A), ...00 toward Topper Gold,
		       // until neither is made - the lid shut between them - 5 s at most. 1.10 on run it with 0x58
		if (len <= 4) break;
		if (n < 7) return;
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		motor_watch(node, now_ns);
		m.pattern_ok = (m.id_a & 0x40) && (m.id_b & 0x40);
		m.pattern = data[2] & 1;
		const int a = pattern_bits(node, m.id_a), b = pattern_bits(node, m.id_b);
		if (m.pattern_ok && a == data[1] && b == data[2]) { // there already (0x550c)
			m.kind = motor::run_kind::pattern;
			m.drive = 0;
			m.settling = false;
			m.moving_owed = false;
			m.result = uint16_t((a ? 0x08 : 0) | (b ? 0x10 : 0));
			if (!m.id_watch) m.figure = uint16_t(b & 1);
			return;
		}
		motor_run(node, m, motor::run_kind::pattern, 0, (data[6] & 0x04) ? -1 : 1, data[3], uint32_t(data[4] | (data[5] << 8)), false, now_ns);
		return;
	}
	case 0x58: { // a channel's timed run: [channel][time, u16][power][flags: bit 2 toward A] - for its time, through the ends,
		// then it settles (status 0x800)
		if (len <= 4) break;
		if (n < 5) return;
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		motor_run(node, m, motor::run_kind::timed, 0, (data[4] & 0x04) ? -1 : 1, data[3], uint32_t(data[1] | (data[2] << 8)), false, now_ns);
		return;
	}
	case 0x56: { // stop: [channel]. As the 0.52 firmware's (status &= 0xfe3f): a time-out (0x40) and bits 7 and 8 go,
		// where the last run ended (0x08, 0x10, 0x20) stays; a settle ends (Batman 66 stops its turntable's on 63)
		if (len <= 4) break;
		if (const auto e = m_motors.find((uint32_t(node) << 8) | frame[3]); e != m_motors.end() && e->second.encoder) {
			encoder_command(node, e->first, cmd, data, n, now_ns);
			return;
		}
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		motor_watch(node, now_ns);
		m.drive = 0;
		m.settling = false;
		m.result &= uint16_t(~0x01c0);
		m.moving_owed = false;
		return;
	}
	case 0x52: { // status: [channel] -> [figure, u16][status, u16]. The figure: the input the channel last stopped at
		// (Elvira's motors take their place from it); bit 0 running (settling too), bit 1 toward A, 0x400 settle 1 done,
		// and how the last run ended. Black Knight's flail reads only the status (FlailMotorBeta, 0x3b4c4).
		// An encoder motor's figure is its count, its status the board's (encoder_command)
		if (len <= 4 || data_len != 4) break;
		if (const auto e = m_motors.find((uint32_t(node) << 8) | frame[3]); e != m_motors.end() && e->second.encoder) {
			encoders_run(now_ns);
			const uint16_t pos = uint16_t(e->second.enc.position), status = e->second.enc.status;
			const uint8_t r[4] = { uint8_t(pos), uint8_t(pos >> 8), uint8_t(status), uint8_t(status >> 8) };
			node_bus_reply(r, sizeof(r));
			return;
		}
		motor &m = m_motors[(uint32_t(node) << 8) | frame[3]];
		motor_watch(node, now_ns);
		const bool running = m.drive != 0 && (m.settling || now_ns < m.run_end_ns);
		uint16_t status = m.result;
		if (running || m.moving_owed) status |= 0x01;
		if (running && m.drive < 0) status |= 0x02;
		if (running && m.settling && now_ns >= m.settle1_end_ns) status |= 0x400;
		const uint16_t pos = m.figure;
		m.moving_owed = false;
		const uint8_t r[4] = { uint8_t(pos), uint8_t(pos >> 8), uint8_t(status), uint8_t(status >> 8) };
		node_bus_reply(r, sizeof(r));
		return;
	}
	case 0xff: { // GetStatus: [frames taken since the last GetStatus, u32][status bits, u32]
		uint8_t r[8] = {};
		for (int i = 0; i < 4; i++) r[i] = uint8_t(m_nb_received[node] >> (8 * i));
		m_nb_received[node] = 0;
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0xf8: { // GetBootStatus: a board running its application has nothing to report
		const uint8_t r[4] = {};
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0xf9: { // GetFullBoardID, in two halves of 16 bytes; the first holds the board's part number at +8
		uint8_t r[16];
		const uint8_t half = n >= 1 ? data[0] & 1 : 0;
		for (uint32_t i = 0; i < sizeof(r); i++) r[i] = uint8_t(0x40 + node * 4 + half * 0x10 + i);
		const board *b = board_at(node);
		if (!half && b) for (int i = 0; i < 4; i++) r[8 + i] = uint8_t(b->kind_id >> (8 * i));
		if (data_len == sizeof(r)) { node_bus_reply(r, sizeof(r)); return; }
		break;
	}
	case 0xf2:
		if (node == m_tv.node && n >= 1) {
			std::vector<uint8_t> r(data_len, 0);
			if (tv_command(data, n, now_ns, note, r.data(), data_len)) {
				if (data_len) node_bus_reply(r.data(), data_len);
				return;
			}
		}
		if (n == 1 && data_len == 8) { // the config block, eight bytes from an offset
			const std::array<uint8_t, 64> &c = config_block(node);
			node_bus_reply(c.data() + (data[0] > 0x38 ? 0 : data[0]), 8);
			return;
		}
		break;
	case 0x10: case 0x11: { // the inputs (input p: byte p/8, bit p%8; a 1 is open), raw (0x10) or
		// debounced - the same here; then a u16: ticks since they last changed, up to 0x7fff, bit 15
		// set when no service request was pending. Clears the request. With [x], byte i XORed with
		// x rotated left by i
		uint8_t r[16] = {};
		stepper_switches(now_ns);
		motor_flags(now_ns);
		encoders_run(now_ns);
		rule_inputs(node, now_ns);
		inputs_update(node, now_ns);
		wire_bytes(node, r, 8);
		service &s = m_service[node];
		const uint64_t ticks = (now_ns - std::min(now_ns, s.changed_ns)) * NODE_TICK_HZ / 1000000000ull;
		const uint16_t age = uint16_t(std::min<uint64_t>(ticks, 0x7fff) | (s.request ? 0 : 0x8000));
		r[8] = uint8_t(age); r[9] = uint8_t(age >> 8);
		if (cmd == 0x11 && n >= 1)
			for (int i = 0; i < 8; i++) r[i] ^= uint8_t((data[0] << (i & 7)) | (data[0] >> ((8 - i) & 7)));
		s.request = false;
		if (data_len <= sizeof(r)) { node_bus_reply(r, data_len); return; }
		break;
	}
	case 0xfe: { // GetVersion: [address | boot << 7][major][minor][patch][part ID, 4][tick rate, u16][fourth byte]
		const identity &id = node_identity(node);
		uint8_t r[11] = { node, id.version[0], id.version[1], id.version[2] };
		for (int i = 0; i < 4; i++) r[4 + i] = uint8_t(id.part >> (8 * i));
		r[8] = uint8_t(NODE_TICK_HZ & 0xff); r[9] = uint8_t(NODE_TICK_HZ >> 8);
		r[10] = id.version[3];
		if (data_len == 11 || data_len == 10) {
			node_bus_reply(r, data_len);
			if (m_cfg.trace) note = "node bus: node " + std::to_string(node) + " GetVersion -> " + bytes_hex(r, data_len);
			return;
		}
		break;
	}
	}
	// Not modelled yet. A query still gets an answer the transfer code accepts - zeros - so the game
	// carries on; the log names each one once, which is the work list
	if (data_len) {
		std::vector<uint8_t> zeros(data_len, 0);
		node_bus_reply(zeros.data(), data_len);
	}
	const uint32_t key = (uint32_t(node) << 8) | cmd;
	if (m_nb_logged.insert(key).second)
		note = "node bus: node " + std::to_string(node) + " command " + hex(cmd) +
			(data_len ? " (a query, answered with " + std::to_string(data_len) + " zeros)" : "") + " not modelled: " + bytes_hex(frame, len, 32);
}

// A command to the bridge itself: [cmd][n][n bytes], answered with as many raw bytes as the game
// asks for - no checksum, no status
void spike2_devices::node_bus_bridge(const uint8_t *msg, uint32_t len, uint64_t now_ns, std::string &note)
{
	const uint8_t cmd = msg[0];
	switch (cmd) {
	case 0x03: // version: major, minor, patch (the game wants 0.3.0 or later)
		m_nb_reply.push_back(1); m_nb_reply.push_back(19); m_nb_reply.push_back(0);
		break;
	case 0x05: // status word: nothing to report
		m_nb_reply.insert(m_nb_reply.end(), 4, 0);
		break;
	case 0x0a: // state: bit 0 the node bus's power, bit 1 the bridge holds its settings (clear, the
	           // game sends them all again: 0x07, 0x08, 0x0b, 0x09 - its 0x3146f0); bit 2 unused
		m_nb_reply.push_back(uint8_t((m_node_power ? 0x01 : 0x00) | 0x02));
		m_nb_reply.push_back(0x00);
		break;
	case 0x07: // the node bus's power: [1][on]
		if (len >= 3) set_node_power(msg[2] != 0, now_ns);
		break;
	case 0x06: case 0x08: case 0x09: case 0x0b: // settings the game sends without waiting for an answer
		break;
	default:
		if (m_nb_logged.insert(0xff00 | cmd).second)
			note = "node bus: bridge command " + hex(cmd) + " not modelled: " + bytes_hex(msg, len);
		return;
	}
	if (m_cfg.trace) note = "node bus: bridge command " + hex(cmd) + " " + bytes_hex(msg, len);
}

// The node bus's power goes off: the boards' outputs with it. It comes back: the boards start over,
// as from power-up (no reflexes, masks or LED levels; the game sets them up again)
void spike2_devices::set_node_power(bool on, uint64_t now_ns)
{
	(void)now_ns;
	if (on == m_node_power) return;
	m_node_power = on;
	for (auto &node : m_coil) for (auto &c : node) c = coil();
	std::memset(m_coil_mask, 0, sizeof(m_coil_mask));
	for (auto &a : m_angle) a = angle_sensor();
	for (auto &g : m_magnet) g = magnet();
	std::fill(m_led.begin(), m_led.end(), led_channel());
	std::memset(m_led_mask, 0, sizeof(m_led_mask));
	std::fill(std::begin(m_nb_received), std::end(m_nb_received), 0u);
	for (uint8_t n = 1; n < 128; n++) service_reset(n);
	log(std::string("node bus: power ") + (on ? "on" : "off"));
}

// ---------------------------------------------------------------- factory provisioning
//
// Stern provisions every CPU board at the factory: 192 bytes of "factory config" at 0x40 in the
// EEPROM at 0x50, AES-192-OFB encrypted with a key that is the board's own - bytes 4-27 of
// SHA-256(its MAC address (the AT24MAC's EUI-48), a 16-byte constant in the program, its unique-ID
// fuses CFG0 and CFG1 and 8 zero bytes) - and a fixed IV in the program. The game takes the
// plaintext as valid when CRC-32(SHA-1(plaintext)) is 0xf2dda920; without it, it shows "This
// machine has an invalid Factory Config. Contact your distributor." and stops (Aerosmith 1.15.0:
// key 0x3e414c, decrypt 0x3e4270, check 0x3e4214, the factory's own provisioning 0x3e4338, which
// nothing on the board calls). A blank board is provisioned here as the factory would, the first
// time the game reads it: the plaintext is zeros with a nonce that satisfies the check (found by
// the Spike-Pi project), and everything after that is the game's own code.

namespace {
constexpr uint8_t FACTORY_PLAINTEXT_NONCE[8] = { 0xa6, 0xbb, 0x11, 0x3f, 0x01, 0x00, 0x00, 0x00 }; // at 184
}

void spike2_devices::provision_factory_config(eeprom &e)
{
	for (uint32_t i = FACTORY_AT; i < FACTORY_END; i++)
		if (e.data[i] != 0xff) return; // provisioned already (or the game's own data)
	uint8_t key_constant[16], iv[16];
	if (!find_factory_constants(key_constant, iv)) {
		log("devices: the factory config's key and IV were not found in the program; the board stays unprovisioned");
		return;
	}
	uint8_t material[6 + 16 + 16] = {};
	const smbus_chip &mac = m_smbus[0x5b];
	for (int i = 0; i < 6; i++) { auto it = mac.reg.find(uint8_t(0x9a + i)); material[i] = it == mac.reg.end() ? 0xff : it->second; }
	std::memcpy(material + 6, key_constant, 16);
	for (int i = 0; i < 4; i++) { material[22 + i] = uint8_t(OTP_CFG0 >> (8 * i)); material[26 + i] = uint8_t(OTP_CFG1 >> (8 * i)); }
	uint8_t hash[32];
	spike2_crypto::sha256(material, sizeof(material), hash);
	uint8_t plain[FACTORY_END - FACTORY_AT] = {};
	std::memcpy(plain + 184, FACTORY_PLAINTEXT_NONCE, sizeof(FACTORY_PLAINTEXT_NONCE));
	spike2_crypto::aes192_ofb(hash + 4, iv, plain, e.data.data() + FACTORY_AT, sizeof(plain));
	log("devices: the board's factory config provisioned (EEPROM 0x50 at " + hex(FACTORY_AT) + ", " + bytes_hex(e.data.data() + FACTORY_AT, 8) + "...)");
}

// The cabinet's identity record, EEPROM 0x50 bytes 0-51, as Batman 66 1.14.0 reads it (0x2b4f58,
// our analysis of its program, 2026-11-16): a seed word, then twelve words, each one byte times the
// next number of an LCG on the seed (state * 0x19660d + 1, its top 24 bits, 1 for 0); the twelve
// bytes are a serial (u32), the model code (4 bytes: "I0" an LE, "I2" a Premium - the program's
// own -, "I3" an SLE, "05" a Pro; "999" the program's own), the mains frequency (u16, Hz) and a
// check, the complement of the sum of the first ten (u16). Its classifier (0x2b53c0) names the
// model from the code (LE class 3: "I0", "06", "0A"); a blank record names none. A machine's record
// holds its own serial; this one holds 1. The record's form was found by PAD (Pinball Asset Decryptor,
// https://github.com/davidvanderburgh/pinball-asset-decryptor, MIT, Copyright (c) 2026 David
// Vanderburgh), tools/spike2_emu/hwshim.c:4277-4345 and plugins/stern/cabinet_model.py:18-21 at
// e161080e; confirmed in our own analysis of the program, our own code
void spike2_devices::provision_cabinet_record(eeprom &e)
{
	if (m_cfg.cabinet_model.empty()) return;
	for (uint32_t i = 0; i < CABINET_END; i++)
		if (e.data[i] != 0xff) return; // the machine has one
	uint8_t b[12] = {};
	b[0] = 1; // the serial, 1
	for (size_t i = 0; i < 4 && i < m_cfg.cabinet_model.size(); i++) b[4 + i] = uint8_t(m_cfg.cabinet_model[i]);
	b[8] = 60; // Hz
	uint16_t sum = 0;
	for (int i = 0; i < 10; i++) sum = uint16_t(sum + b[i]);
	b[10] = uint8_t(~sum);
	b[11] = uint8_t(uint16_t(~sum) >> 8);
	uint32_t state = 0x53504b32; // the seed: any word
	auto put = [&](uint32_t at, uint32_t w) { for (int k = 0; k < 4; k++) e.data[at + k] = uint8_t(w >> (8 * k)); };
	put(0, state);
	for (int i = 0; i < 12; i++) {
		state = state * 0x19660du + 1u;
		uint32_t r = uint32_t((uint64_t(state) * 0x1000000u) >> 32);
		if (!r) r = 1;
		put(4 + 4 * i, uint32_t(b[i]) * r);
	}
	log("devices: the cabinet's identity record written (EEPROM 0x50 at 0): model " + m_cfg.cabinet_model + ", 60 Hz, serial 1");
}

// Batman 66's edition record, EEPROM 0x50 at 0x1e4, 16 bytes, as 1.14.0 reads it (0x2b52ac) and
// writes it (0x2b5a7c; our analysis of its program, 2026-12-28): the SLE's type (u32: 30 or 50),
// year (u32), unique id (u32), edition number (u16) and a check, the complement of the sum of the
// first 14 bytes (u16). An SLE's personality file names its unit (sle_type, sle_year, sle_unique_id)
// and the program keeps that here; with no such file it reads this record (0xa7eec). The unit picks
// the SLE's first-name callout (0x1c7994: type 30 for 1986-2016, 50 for 1966-2016; many units have
// none), which the adjustment SLE Custom Speech replaces with one of 58 names; with no unit, type
// and year stay -1 and the program says no name at all. A blank record on an SLE (its model code:
// Batman 66's I3, I4 or 0B) gets a unit of type 50, year 1966 and id 31, one without a name of its
// own, and number 0 (the program then calls itself BATMAN SLE, with no "#nnn"): SLE Custom Speech
// then picks the name. Any other model's record stays as it is
void spike2_devices::provision_edition_record(eeprom &e)
{
	const std::string &m = m_cfg.cabinet_model;
	if (m != "I3" && m != "I4" && m != "0B") return;
	if (e.data.size() < EDITION_AT + EDITION_SIZE) return;
	for (uint32_t i = EDITION_AT; i < EDITION_AT + EDITION_SIZE; i++)
		if (e.data[i] != 0xff) return; // the machine has one
	uint8_t b[EDITION_SIZE] = {};
	auto put = [&](uint32_t at, uint32_t w) { for (int k = 0; k < 4; k++) b[at + k] = uint8_t(w >> (8 * k)); };
	put(0, 50);   // type
	put(4, 1966); // year
	put(8, 31);   // unique id: year - 1935 for type 50
	uint16_t sum = 0; // the edition number (bytes 12-13) stays 0
	for (int i = 0; i < 14; i++) sum = uint16_t(sum + b[i]);
	b[14] = uint8_t(~sum);
	b[15] = uint8_t(uint16_t(~sum) >> 8);
	std::memcpy(e.data.data() + EDITION_AT, b, sizeof(b));
	log("devices: the SLE's edition record written (EEPROM 0x50 at " + hex(EDITION_AT) + "): type 50, year 1966, unit 31, number 0");
}

// The program's own key derivation and decrypt, by what they do: a SHA256_Update of 16 bytes at a
// constant address right after one of 6 (the MAC), and an EVP_aes_192_ofb whose EVP_DecryptInit
// takes its IV from a literal, then decrypts 0xc0 bytes
bool spike2_devices::find_factory_constants(uint8_t key_constant[16], uint8_t iv[16])
{
	if (!m_cfg.plt || m_cfg.text_hi <= m_cfg.text_lo) return false;
	const uint32_t sha_update = m_cfg.plt("SHA256_Update"), aes = m_cfg.plt("EVP_aes_192_ofb"), init = m_cfg.plt("EVP_DecryptInit");
	if (!sha_update || !aes || !init) return false;
	auto bl_target = [](uint32_t pc, uint32_t w) -> uint32_t {
		if ((w & 0x0f000000u) != 0x0b000000u || (w >> 28) == 0xf) return 0;
		return pc + 8 + uint32_t(int32_t(w << 8) >> 6);
	};
	// what a few instructions put in the registers: mov #imm, movw/movt, ldr from a literal
	struct regs { uint32_t v[16] = {}; uint16_t known = 0; };
	auto step = [this](regs &r, uint32_t pc, uint32_t w) {
		if ((w >> 28) != 0xe) return;
		const uint32_t rd = (w >> 12) & 15;
		if ((w & 0x0fef0000u) == 0x03a00000u) { // mov rd, #imm (rotated)
			const uint32_t imm = w & 0xff, rot = ((w >> 8) & 15) * 2;
			r.v[rd] = rot ? (imm >> rot) | (imm << (32 - rot)) : imm; r.known |= uint16_t(1 << rd);
		} else if ((w & 0x0ff00000u) == 0x03000000u) { // movw
			r.v[rd] = ((w >> 4) & 0xf000) | (w & 0xfff); r.known |= uint16_t(1 << rd);
		} else if ((w & 0x0ff00000u) == 0x03400000u) { // movt
			r.v[rd] = (r.v[rd] & 0xffff) | ((((w >> 4) & 0xf000) | (w & 0xfff)) << 16);
		} else if ((w & 0x0f7f0000u) == 0x051f0000u) { // ldr rd, [pc, #+-imm]
			const uint32_t at = pc + 8 + ((w & 0x00800000u) ? (w & 0xfff) : uint32_t(-int32_t(w & 0xfff)));
			r.v[rd] = guest_u32(at); r.known |= uint16_t(1 << rd);
		} else if ((w & 0x0c000000u) == 0 || (w & 0x0e000000u) == 0x02000000u) {
			if (rd < 15) r.known &= uint16_t(~(1 << rd)); // some other data processing: rd no longer known
		}
	};
	bool have_key = false, have_iv = false;
	for (uint32_t pc = m_cfg.text_lo + 64; pc + 64 < m_cfg.text_hi && !(have_key && have_iv); pc += 4) {
		const uint32_t target = bl_target(pc, guest_u32(pc));
		if (!target) continue;
		if (target == sha_update && !have_key) {
			// this call: r2 = 16, r1 a constant; one of the 6 instructions before it ... an update of 6
			regs r;
			bool six = false;
			for (uint32_t q = pc - 48; q < pc; q += 4) {
				const uint32_t w = guest_u32(q);
				if (bl_target(q, w) == sha_update) { six |= (r.known & 4) && r.v[2] == 6; r = regs(); continue; }
				step(r, q, w);
			}
			if (six && (r.known & 4) && r.v[2] == 16 && (r.known & 2) && guest_read(r.v[1], key_constant, 16)) have_key = true;
		} else if (target == aes && !have_iv) {
			regs r;
			uint32_t q = pc + 4, iv_at = 0;
			for (; q < pc + 40; q += 4) {
				const uint32_t w = guest_u32(q);
				if (bl_target(q, w) == init) { if (r.known & 8) iv_at = r.v[3]; break; }
				step(r, q, w);
			}
			bool length = false;
			for (uint32_t k = q + 4; iv_at && k < q + 40; k += 4) {
				const uint32_t w = guest_u32(k);
				if ((w & 0x0fef0fffu) == 0x03a000c0u) length = true; // mov rX, #0xc0
			}
			if (iv_at && length && guest_read(iv_at, iv, 16)) have_iv = true;
		}
	}
	return have_key && have_iv;
}

// ---------------------------------------------------------------- switches

const spike2_devices::switch_info *spike2_devices::find_switch(const std::string &name) const
{
	const std::string want = upper(name);
	for (const auto &s : m_switches) if (upper(s.name) == want) return &s;
	return nullptr;
}

void spike2_devices::set_switch(uint8_t node, uint8_t position, bool closed, uint64_t now_ns)
{
	const uint8_t n = node & 127, p = position & 63;
	inputs_update(n, now_ns); // what the board shows up to now, before the change
	uint8_t &b = m_sw_closed[n][p >> 3];
	const uint8_t bit = uint8_t(1 << (p & 7)), was = b;
	b = closed ? uint8_t(b | bit) : uint8_t(b & ~bit);
	if (was != b) {
		uint16_t &pending = m_sw_pending[n][p];
		if (!pending) m_sw_raw_ns[n][p] = now_ns;
		pending = pending < MAX_PENDING ? uint16_t(pending + 1) : uint16_t(pending - 1); // full: a pair goes
		quadrature_step(n, p);
	}
	inputs_update(n, now_ns); // and the change, when no level stands in its way
	run_reflexes(n, now_ns);
	angle_watch(n, now_ns);
	magnet_watch(n, now_ns);
}

// What a board shows the game of its inputs. A VPX trigger closes for a few ms, sometimes for less
// than one (VPX runs a frame's physics in a burst). The game counts every change it reads, but
// takes some closures (KK's Start Button) only when two of its 60 Hz switch passes see them: 25 ms
// starts a game at some phases of those passes, 34 ms at all. So each change of a switch shows, in
// order, and the level it shows stands for its debounce time (command 0x70: the board's own
// debounce makes a closure last its "off" time and an opening its "on" time) - a closure for at
// least MIN_CLOSED_NS, an opening for at least MIN_OPEN_NS; changes that came meanwhile wait,
// counted, and show in order after it - a spinner turning faster than that is counted in full, a
// little late. (It kept one change, and an opening stood 1 ms: the game reads a board ~1-8 ms after
// its request, so it saw Deadpool's Wolverine spinner at 33 turns a second as one closure,
// 2026-10-13.)
// When the shown level changes, the board raises a service request (if the input is in its
// mask) and the game, polling, reads it. The board's reflexes (flippers, slingshots) follow the
// switch itself, at once
void spike2_devices::inputs_update(uint8_t node, uint64_t now_ns)
{
	const uint8_t n = node & 127;
	constexpr uint64_t TICK_NS = 1000000000ull / NODE_TICK_HZ;
	for (uint32_t p = 0; p < 64; p++) {
		const uint32_t i = p >> 3;
		const uint8_t bit = uint8_t(1 << (p & 7));
		uint16_t &pending = m_sw_pending[n][p];
		while (pending || ((m_sw_closed[n][i] ^ m_sw_read[n][i]) & bit)) {
			const bool shown = (m_sw_read[n][i] & bit) != 0;
			const uint64_t ticks = std::max<uint8_t>(m_debounce[n][p][shown ? 1 : 0], 1);
			const uint64_t stand = std::max(shown ? MIN_CLOSED_NS : MIN_OPEN_NS, ticks * TICK_NS);
			const uint64_t at = std::max(m_sw_shown_ns[n][p] + stand, m_sw_raw_ns[n][p]);
			if (at > now_ns) break;
			m_sw_read[n][i] ^= bit;
			if (m_sw_read[n][i] & bit) m_sw_shown_closures[n][p]++;
			if (pending) pending--;
			m_sw_shown_ns[n][p] = at;
			service &s = m_service[n];
			if ((s.mask[p >> 4] >> (p & 15)) & 1) s.request = true;
			s.changed_ns = std::max(s.changed_ns, at);
		}
	}
}

// Batman 66's Villain Vision (node 24, an lcdnode): the game talks to it through 0xf2, the first byte
// the screen's own command (harness, 1.14.0, 2026-11-16; the program's own senders, 2026-11-16):
//   98 [verb]                                   1 loop / 2 once (before every still and run), 3, 4 hold,
//                                               5 carry on (spike2_tv.h)
//   98 [flags][still, u32]                      show that still
//   98 [flags][first, u32][last, u32][code, u16] show first..last, a still each code/1280 s (820-830
//                                               and the "IN COLOR" card 919-928 at a game's start: 106,
//                                               83 ms; the Bat Phone 0x1e4-0x1f0: 80, 62.5 ms)
//   80 [level][time][2 bytes]                   brightness: 255 to show, 0 to blank (the fades between
//                                               stills, ~5.2 s apart in attract), reached in time x 16 ms,
//                                               0 at once; Batman sends 0f, 240 ms. From the board's own
//                                               program (lcdnode 1.33.0, read 2026-12-13): each 1280 Hz
//                                               tick adds (to - from) * (51200 / time) >> 20
//   90 [sub]                                    the status poll, ~55 a second: 12 bytes, the first four
//                                               the still shown (the game waits on it for a run to end)
// A still comes twice, 250 ms apart (the same run again does not start over). The stills are the
// board's own; it never draws them for the game
static const uint64_t TV_FADE_UNIT_NS = 16000000ull;

uint8_t spike2_devices::tv_level(uint64_t now_ns) const
{
	if (now_ns >= m_tv.fade_ns + m_tv.fade_for_ns) return m_tv.level_to;
	const double f = now_ns <= m_tv.fade_ns ? 0.0 : double(now_ns - m_tv.fade_ns) / double(m_tv.fade_for_ns);
	return uint8_t(m_tv.level_from + (int(m_tv.level_to) - int(m_tv.level_from)) * f + 0.5);
}

bool spike2_devices::tv_command(const uint8_t *data, uint32_t n, uint64_t now_ns, std::string &note, uint8_t *reply, uint32_t reply_len)
{
	auto rd32 = [](const uint8_t *p) { return uint32_t(p[0] | (p[1] << 8) | (p[2] << 16) | (uint32_t(p[3]) << 24)); };
	switch (data[0]) {
	case 0x98:
		if (n == 2) { // a verb
			m_tv.play.verb(data[1], now_ns);
			return true;
		}
		if (n >= 6) { // a still, or a run (data[1]: flags, 0 from Batman 1.14)
			const uint32_t first = rd32(data + 2);
			const bool run = n >= 12;
			m_tv.play.run(first, run ? rd32(data + 6) : first, run ? uint16_t(data[10] | (data[11] << 8)) : 0, now_ns);
			return true;
		}
		break;
	case 0x80:
		if (n >= 2) {
			if (data[1] != m_tv.level_to) {
				m_tv.level_from = tv_level(now_ns);
				m_tv.level_to = data[1];
				m_tv.fade_ns = now_ns;
				m_tv.fade_for_ns = n >= 3 ? data[2] * TV_FADE_UNIT_NS : 0;
			}
			return true;
		}
		break;
	case 0x90: // the status poll: the still shown, a u32 first (0 before any)
		if (m_tv.play.shown && reply_len >= 4) {
			const uint32_t s = m_tv.play.still(now_ns);
			for (int i = 0; i < 4; i++) reply[i] = uint8_t(s >> (8 * i));
		}
		return true;
	default:
		break;
	}
	if (first_time("tv " + hex(data[0]) + " " + std::to_string(n)))
		note = "node bus: node " + std::to_string(m_tv.node) + " (lcdnode) command " + bytes_hex(data, n, 32) + " not modelled";
	return true;
}

bool spike2_devices::tv_at(uint64_t now_ns, uint32_t &still, uint8_t &level, uint32_t *last) const
{
	if (!m_tv.node || !m_tv.play.shown) return false;
	still = m_tv.play.still(now_ns);
	level = tv_level(now_ns);
	if (last) *last = m_tv.play.held ? still : m_tv.play.last;
	return true;
}

std::string spike2_devices::switch_tally()
{
	std::string s;
	for (const auto &sw : m_switches) {
		uint32_t &n = m_sw_shown_closures[sw.node & 127][sw.position & 63];
		if (!n || !sw.number) continue;
		s += (s.empty() ? "" : " ") + std::to_string(sw.number) + "x" + std::to_string(n);
		n = 0;
	}
	return s.empty() ? "none" : s;
}

// A board as it starts: may answer polls, no request, every input in its mask, no debounce
void spike2_devices::service_reset(uint8_t node)
{
	m_service[node & 127] = service();
	std::memset(m_debounce[node & 127], 1, sizeof(m_debounce[node & 127]));
	for (quadrature &q : m_quadrature[node & 127]) q = quadrature();
}

// A change of an input steps the quadrature counters on it (see 0x60). The state is the counter's
// (B, A) wire levels before and now, two bits each; a counter whose two inputs are the same is off
void spike2_devices::quadrature_step(uint8_t node, uint8_t input)
{
	static constexpr int8_t STEP[16] = { 0, 1, -1, 2, -1, 0, 2, 1, 1, 2, 0, -1, 2, -1, 1, 0 }; // pinnode 1.33.0 0x6fac
	const uint8_t n = node & 127;
	for (quadrature &q : m_quadrature[n]) {
		if (q.a == q.b || (input != q.a && input != q.b)) continue;
		const auto level = [&](uint8_t p) { return uint8_t(switch_closed(n, p) == switch_active_high(n, p)); };
		q.state = uint8_t(((q.state << 2) | (level(q.b) << 1) | level(q.a)) & 15);
		q.count = int8_t(std::clamp(q.count + STEP[q.state], -127, 127));
		if (q.steps < 127) q.steps++;
	}
}

// Switches are active low on the wire unless the title marks them active high
void spike2_devices::wire_bytes(uint8_t node, uint8_t *out, uint32_t len)
{
	const uint8_t n = node & 127;
	for (uint32_t i = 0; i < len; i++)
		out[i] = i < 8 ? uint8_t(~(m_sw_read[n][i] ^ m_sw_active_high[n][i])) : 0xff;
}

// The CPU board's own inputs (DIP switches, service buttons, the coin door interlock - board 0)
// come back in the receive buffer of every SPI transfer on /dev/spidev1.0. struct spi_ioc_transfer,
// 32 bytes: u64 tx_buf, u64 rx_buf, u32 len, u32 speed_hz, u16 delay_usecs, ... A message takes the
// time its bits need at the clock, its delays and the driver's own: Deadpool polls these inputs in
// a loop that only that time paces
int32_t spike2_devices::cpu_spi_message(const handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &duration_ns, std::string &note)
{
	constexpr uint64_t SPI_MESSAGE_NS = 20000, SPI_DEFAULT_HZ = 1000000; // the driver's time per message; a clock when none is set
	const uint32_t count = ((req >> 16) & 0x3fff) / 32;
	uint32_t total = 0;
	duration_ns = SPI_MESSAGE_NS;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t t[7];
		if (!guest_read(arg + 32 * i, t, 28)) return -E_FAULT;
		const uint32_t rx = t[2], len = t[4];
		const uint64_t hz = t[5] ? t[5] : h.spi_speed_hz ? h.spi_speed_hz : SPI_DEFAULT_HZ;
		duration_ns += uint64_t(len) * 8 * 1000000000ull / hz + uint64_t(t[6] & 0xffff) * 1000;
		total += len;
		if (!rx || !len) continue;
		uint8_t *p = m_mem.host(rx, len);
		if (!p) return -E_FAULT;
		inputs_update(0, now_ns);
		wire_bytes(0, p, len);
	}
	if (m_cfg.trace) note = "cpu spi: " + std::to_string(count) + " transfer(s), " + std::to_string(total) + " bytes";
	return int32_t(total);
}

// ---------------------------------------------------------------- motors and steppers

// A channel with no ends turns a flag past optos when its drive lines' name (Black Knight's FLAIL
// MOTOR A0 / A1, the set-up's bytes 8 and 9) has them: the switches on its board named "<that name>
// OPTO k" (FLAIL MOTOR OPTO 1 / 2), opto k at (k - 1) * 90 degrees. The board closes them as the flag
// passes; the flail starts at rest, opto 1 closed
void spike2_devices::motor_find_optos(uint8_t node, motor &m, const uint8_t *lines, uint32_t count, uint64_t now_ns)
{
	std::string stem;
	for (uint32_t i = 0; i < count && stem.empty(); i++)
		for (const auto &l : m_leds)
			if (l.node == node && l.position == lines[i] && l.name.find(' ') != std::string::npos) {
				stem = l.name.substr(0, l.name.rfind(' ')) + " OPTO ";
				break;
			}
	if (stem.empty()) return;
	for (const auto &sw : m_switches) {
		if (sw.node != node || sw.name.compare(0, stem.size(), stem) != 0) continue;
		const int k = std::atoi(sw.name.c_str() + stem.size());
		if (k >= 1) m.optos.push_back({ int8_t(sw.position), double(k - 1) * FLAG_OPTO_SPACING_DEG });
	}
	m.angle = 0.0;
	m.angle_ns = now_ns;
	for (const auto &o : m.optos) set_input_asserted(node, uint8_t(o.input), motor_opto_made(m, m.angle, o), now_ns);
}

// An opto is closed while one of the flag's tabs is within half its window of it
bool spike2_devices::motor_opto_made(const motor &, double angle, const motor::opto &o) const
{
	constexpr double period = 360.0 / FLAG_TABS;
	double d = std::fmod(angle - o.at, period);
	if (d < 0) d += period;
	if (d > period / 2) d -= period;
	return std::fabs(d) <= FLAG_WINDOW_DEG / 2 + 1e-6;
}

// A channel runs toward A (-1) or B (+1) with a countdown of `ticks` (0: none) until `until` - or
// the end it runs toward - is active. Where the motor is, is the table's: it moves the T-Rex's head
// while the channel drives (PinMAME's mech) and closes T-Rex Up / Mid / Down as the head reaches
// them. A turning flag's place is the board's (motor_turn)
void spike2_devices::motor_run(uint8_t node, motor &m, motor::run_kind kind, uint8_t until, int8_t drive, uint8_t power, uint32_t ticks, bool stop_at_end,
	uint64_t now_ns)
{
	motor_watch(node, now_ns); // a turning flag gets to now with the run it had
	// the drive fades up from nothing unless the line was already driving this way (the board fades from
	// the line's level, 0x5024)
	if (!(m.drive == drive && drive && !m.settling)) m.run_start_ns = now_ns;
	m.kind = kind;
	m.id_until = (until & 0x40) ? until : 0;
	m.until = m.id_until ? int8_t(m.id_until & 0x3f) : int8_t(-1);
	m.stop_at_end = stop_at_end && !m.id_until;
	m.drive = drive;
	m.power = power;
	m.settling = false;
	m.arrive = kind == motor::run_kind::timed ? 0x800 : m.id_until ? 0x20 : drive < 0 ? 0x08 : 0x10;
	m.result = 0;
	m.moving_owed = true;
	m.countdown_ns = uint64_t(ticks) * 1000000000ull / NODE_TICK_HZ;
	m.run_end_ns = m.countdown_ns ? now_ns + m.countdown_ns : UINT64_MAX;
	m.watch_was = motor_input_active(node, m.id_watch);
	if (!m.optos.empty()) {
		if (m.until >= 0) // a flag already in its target's opto: there at once
			for (const auto &o : m.optos)
				if (o.input == m.until && motor_opto_made(m, m.angle, o)) { m.result = m.arrive; m.drive = 0; }
		motor_watch(node, now_ns);
		return;
	}
	// already where it is sent: the board says so at once and runs nothing (bench go5, end2)
	const uint8_t end = drive < 0 ? m.id_a : m.id_b;
	const uint8_t there = kind == motor::run_kind::end ? end : kind == motor::run_kind::go ? m.id_until : 0;
	if (there && motor_input_active(node, there)) {
		m.drive = 0;
		m.moving_owed = false;
		m.result = m.arrive;
		m.figure = there & 0x3f;
		return;
	}
	motor_watch(node, now_ns);
}

// A run stops: its status bit, the input it stopped at as the figure, and - after an arrival - the
// set-up's settle: driving on for settle 1, then settle 2 with the drive off, "running" throughout,
// and the board's own few ticks at the end (bench settle1-3)
void spike2_devices::motor_arrive(motor &m, uint16_t result, int8_t input, bool settle, uint64_t now_ns)
{
	constexpr uint64_t MS = 1000000000ull / NODE_TICK_HZ;
	m.result = result;
	if (input >= 0) m.figure = uint16_t(input);
	if (!settle) {
		m.drive = 0;
		return;
	}
	m.settling = true;
	m.settle1_end_ns = now_ns + (uint64_t(m.settle1) + 1) * MS;
	m.settle_end_ns = m.settle1_end_ns + (uint64_t(m.settle2) + (m.settle2 ? 3 : 2)) * MS;
}

// A run ends at its target (0x20), at the end it heads for (0x53 / 0x54: 0x08 A, 0x10 B; a 0x55
// with no target and flags bit 1: 0x80), when a timed run's time is up (0x800) or when its
// countdown runs out (0x40 - Jurassic Park's head to Mid: 20 s, then CHECK SW. 65). A 0x55 with a
// target runs past both ends. Each closing of the watch input starts the countdown over. The inputs
// as the board takes them: 0x80 in an id is active when the switch is open
void spike2_devices::motor_watch(uint8_t node, uint64_t now_ns)
{
	if (m_motors_busy) return;
	m_motors_busy = true;
	for (auto &it : m_motors) {
		motor &m = it.second;
		if ((it.first >> 8) != node) continue;
		if (!m.optos.empty()) motor_turn(node, m, now_ns);
		else if (m.toy >= 0) toy_run(node, m, m_toys[size_t(m.toy)], now_ns);
		else motor_step(node, m, now_ns);
	}
	m_motors_busy = false;
}

// One channel's run at now_ns, as the board's loop takes it
// 0x5b's view of an input: its bit (1 << (input & 15)) while it is active, as a byte - so inputs 8-15 of a
// word never show (pinnode 1.33.0 0x40e0 and the uxtb after it)
int spike2_devices::pattern_bits(uint8_t node, uint8_t id) const
{
	if (!(id & 0x40)) return 0;
	const int bit = id & 15;
	return bit < 8 && motor_input_active(node, id) ? 1 << bit : 0;
}

void spike2_devices::motor_step(uint8_t node, motor &m, uint64_t now_ns)
{
	if (!m.drive) return;
	if (m.settling) {
		if (now_ns >= m.settle_end_ns) { m.drive = 0; m.settling = false; }
		return;
	}
	if (m.id_watch) {
		const bool active = motor_input_active(node, m.id_watch);
		if (active && !m.watch_was && m.countdown_ns) m.run_end_ns = now_ns + m.countdown_ns;
		m.watch_was = active;
	}
	const uint8_t end = m.drive < 0 ? m.id_a : m.id_b;
	switch (m.kind) {
	case motor::run_kind::timed:
		if (now_ns >= m.run_end_ns) motor_arrive(m, 0x800, -1, true, now_ns);
		return;
	case motor::run_kind::end:
		if (end && motor_input_active(node, end)) { motor_arrive(m, m.arrive, int8_t(end & 0x3f), true, now_ns); return; }
		break;
	case motor::run_kind::go:
		if (m.id_until && motor_input_active(node, m.id_until)) { motor_arrive(m, 0x20, m.until, true, now_ns); return; }
		if (m.stop_at_end && end && motor_input_active(node, end)) { motor_arrive(m, 0x80, int8_t(end & 0x3f), false, now_ns); return; }
		break;
	case motor::run_kind::pattern: // 0x5b: A inactive and B as the pattern's bit 0 (state 4, 0x5c2e-0x5c66)
		if (m.pattern_ok) {
			const int a = pattern_bits(node, m.id_a), b = pattern_bits(node, m.id_b);
			if (a == ((m.pattern >> 1) & 1) && b == (m.pattern & 1)) {
				if (!m.id_watch) m.figure = m.pattern;
				motor_arrive(m, uint16_t((a ? 0x08 : 0) | (b ? 0x10 : 0)), -1, true, now_ns);
				return;
			}
		}
		break;
	}
	if (now_ns >= m.run_end_ns) motor_arrive(m, 0x40, -1, false, now_ns);
}

// ---------------------------------------------------------------- motor toys
//
// The toys the library moves (2026-12-09; SPIKE2_TOYS=0: none, the table's again; SPIKE2_TOYS_AT=<0-1>:
// every toy starts there, for tests). Each from the
// game's own tables (REA): the switches in the order its moves take their direction from, which
// way round a one-way toy turns, and which place reads "open". Times are chosen, not measured
// (no machine to hand): well inside each game's limit for a move - Iron Maiden 20 s, Batman 66's
// crane 2 s and turntable 8.5 s, Elvira's 5 s, JAWS' 20 s. Windows are wide enough to pass a
// place at speed in several board ticks (the debounce is 2 ms, Batman's turntable 8 ms)
namespace {
constexpr uint8_t BY_CHANNEL = 0, BY_COIL = 1, BY_LINES = 2; // what drives a toy (spike2_devices::toy_drive)
struct toy_rule
{
	const char *name;
	const char *places[8];       // upper case; the first at the channel's A (place 0), the last at B
	bool loop, open_at_place;
	uint32_t travel_ms;
	double half, start;
	const char *lock;
	uint32_t lock_ms;
	uint8_t drive;               // BY_CHANNEL: the motor channel whose set-up names its switches
	const char *out[3];          // BY_COIL: the coil; BY_LINES: the LED lines enable (or none), toward B, toward A
	// BY_CHANNEL, for a toy the game runs at more than one power: travel_ms is end to end at this power, not
	// counting the soft start (0: travel_ms at any power, no soft start). The board drives the line at
	// power + 1 of 256 (a pulse-density output, linear; nothing under 7), so a run's speed is taken as
	// (power + 1) / (ref_power + 1) of the reference's, after the set-up's soft start (toy_run)
	uint8_t ref_power;
};
const toy_rule toy_rules[] = {
	// node 9 channel 0, A CPU Unload, B Load; the game's position table 0x545a88 puts Flat before Unload
	{ "Iron Maiden's lock ramp", { "RAMP MOTOR CPU UNLOAD", "RAMP MOTOR FLAT", "RAMP MOTOR UNLOAD", "RAMP MOTOR LOAD" }, false, false, 2400, 0.04, 0.0, nullptr, 0 },
	{ "Iron Maiden's diverter", { "DIVERTER MOTOR DOWN", "DIVERTER MOTOR UP" }, false, false, 600, 0.06, 0.0, nullptr, 0 },
	{ "Batman 66's crane", { "CRANE POS. #1 (HOME)", "CRANE POS. #2", "CRANE POS. #3", "CRANE POS. #4", "CRANE POS. #5", "CRANE POS. #6 (AWAY)" },
		false, false, 1500, 0.03, 0.0, nullptr, 0 },
	// 63 is its Geneva lock: made at rest at a place, and a closing while the board settles makes the game stop it
	{ "Batman 66's turntable", { "TURNTABLE POS. #1 HOME", "TURNTABLE POS. #2", "TURNTABLE POS. #3 AWAY" }, false, false, 2000, 0.05, 0.0,
		"TURNTABLE MOTOR LOCATION", 250 },
	// Elvira's: the crypt runs both ways; the other three only toward B, the game naming the switch it stops on
	{ "Elvira's crypt", { "CRYPT MOTOR SW 1", "CRYPT MOTOR SW 2", "CRYPT MOTOR SW 3" }, false, false, 2000, 0.04, 0.5, nullptr, 0 },
	{ "Elvira's house diverter", { "HOUSE DIVERTER MOTOR DOWN", "HOUSE DIVERTER MOTOR UP" }, true, false, 1200, 0.04, 0.5, nullptr, 0 },
	// the game asks for Up / Down open at the place (state 2 in its table 0x5e36d8)
	{ "Elvira's house ramp", { "HOUSE RAMP MOTOR DOWN", "HOUSE RAMP MOTOR UP" }, true, true, 2000, 0.04, 0.0, nullptr, 0 },
	{ "Elvira's turret", { "TURRET OPTO 4", "TURRET OPTO 3", "TURRET OPTO 2", "TURRET OPTO 1" }, true, false, 4000, 0.03, 0.0, nullptr, 0 },
	// JAWS' fin (node 9 channel 0, A Position 1, B Position 7; set-up 00 66 60 ... 23 0a 32: soft start 35, stop
	// 10). The game runs it at its Fin Motor Speed adjustments (0x4c790 sends the fin's speed as the power):
	// Slow 20 - the harpoon, to Position 7, the one move a player watches - Normal 83, Fast 105, Encounter
	// Jackpot 13 / 24, Self Test 15; it allows 3000 + 12000 * (1 - power / 118) ms a move (13.0 s at 20, 6.6 s
	// at 83) and 20 s for the self-test. The harpoon's sweep takes about 7.5 s on the machine (videos: the fin
	// near Position 3 as the inlane post drops, which the game does 4 s into its Harpoon Ready show, 0x1cc844),
	// so 7.22 s end to end at 20 plus half the 0.56 s soft start: Normal 2.1 s, Fast 1.7 s, Self Test 9.8 s,
	// Encounter Jackpot 11.1 s / 6.4 s - each inside the game's time for it
	{ "JAWS' shark fin", { "SHARK POSITION 1", "SHARK POSITION 2", "SHARK POSITION 3", "SHARK POSITION 4", "SHARK POSITION 5", "SHARK POSITION 6",
		"SHARK POSITION 7" }, false, false, 7220, 0.03, 0.5, nullptr, 0, BY_CHANNEL, {}, 20 },
	// node 9 channel 0, A T-Rex Up, B T-Rex Down (set-up 00 44 46, settle 1 175 ms); the game sends the head to
	// Mid (0x55 00 45 ... 204e: 20 s at most) and reads how each run ended (0x1d1f08)
	{ "Jurassic Park's T-Rex head", { "T-REX UP", "T-REX MID", "T-REX DOWN" }, false, false, 1500, 0.04, 0.0, nullptr, 0 },
	// Dungeons & Dragons' topper chest (node 12 channel 2, A Topper Teeth / Mouth, B Topper Gold, set-up 02 45 44):
	// the lid open on the teeth one way, on the gold the other, shut between. 400 ms end to end: the game's own
	// "Chest Gold/Teeth-to-Closed Travel Time" adjustments, 200 ms each by default. 1.10 on: Topper Closed (233)
	// is made while it stands shut
	{ "Dungeons & Dragons' chest", { "TOPPER TEETH", "TOPPER CLOSED", "TOPPER GOLD" }, false, false, 400, 0.08, 0.5, nullptr, 0 },
	// 1.01: no Topper Closed; a 0x5b run for every move (its chest device, 0x478c0: speed and timeout from its
	// Chest Motor Speed / Seek Timeout adjustments). Its switch table calls Mouth and Gold active-high where its
	// set-up reads them active-low (no 0x80): a switch the board reads made is open to the game. Shut is both
	// closed to the game; it shuts the lid with 02 00 00 ("neither end made"), flags 0 from the Mouth side,
	// 04 from the Gold side. So each switch is made over its whole side but for a narrow band at shut - chosen
	// as 0.08 of the travel either side of it, as 1.10's Closed. Its opens (01 01 flags 0 to the teeth, 00 01
	// flags 04 to the gold) wait for status 0x08 / 0x10, which 1.33.0's 0x5b never gives for them (coil4node
	// 1.33.0 has pinnode's 0x5b code; bench dnd-teeth, dnd-gold): such a run ends on the game's 5 s, 0x40
	{ "Dungeons & Dragons' chest (1.01)", { "TOPPER MOUTH", "TOPPER GOLD" }, false, true, 400, 0.42, 0.5, nullptr, 0 },
	// John Wick's car (node 9 channel 0, A Car Motor Home, B Car Motor Away; set-up 00 44 43): homed with 0x53
	// toward A at power 250, 2 s at most (`53 00 fa 14 d007`)
	{ "John Wick's car", { "CAR MOTOR HOME", "CAR MOTOR AWAY" }, false, false, 1200, 0.04, 0.0, nullptr, 0 },
	// The Mandalorian's mini playfield (node 9 channel 0, A MINI PF UP, B MINI PF DOWN; set-up 00 40 41): to Up
	// with 0x53 at power 128, 10 s at most (`53 00 80 00 1027`), then Down at 48 if Up never comes
	{ "The Mandalorian's mini playfield", { "MINI PF UP", "MINI PF DOWN" }, false, false, 2500, 0.04, 0.0, nullptr, 0 },
	// Toys a coil turns one way while it is on (a crank): two places half a turn apart (inferred - no game
	// states where on the turn they are), each switch closed at its place (none active-high). The game
	// sends one 0x41 rule a move with the place's input as its stop (or, X-Men and Avengers, fires and
	// stops the coil itself); the time a turn takes is chosen inside its limit (agent spec groupA.md)
	// JAWS: Shark Motor Up/Down (13), power 90, 10 s a move (0x5146c); power-on with neither made: to Up
	{ "JAWS' shark", { "SHARK UP-MAG SW", "SHARK DOWN-MAG SW" }, true, false, 3000, 0.03, 0.0, nullptr, 0, BY_COIL, { "SHARK MOTOR UP/DOWN" } },
	// Godzilla: Shield Motor (12), power 100, 10 s a move (0x1db58c); power-on: to Open
	{ "Godzilla's shield", { "SHIELD MOTOR OPEN", "SHIELD MOTOR CLOSED" }, true, false, 3000, 0.03, 0.0, nullptr, 0, BY_COIL, { "SHIELD MOTOR" } },
	// Led Zeppelin: Electric Magic Motor (24), power 180, 10 s a move; power-on: to Down (list 0x4e675c)
	{ "Led Zeppelin's Electric Magic", { "ELECTRIC MAGIC MOTOR DOWN", "ELECTRIC MAGIC MOTOR UP" }, true, false, 3000, 0.03, 0.0, nullptr, 0,
		BY_COIL, { "ELECTRIC MAGIC MOTOR" } },
	// Avengers: Motor-Disc Up/Down (14) held on by long fires every 250 ms; an arrival is its switch seen
	// open, then closed 10 polls; 468 polls at most, each at least the 1 ms it sleeps (1.36 s idle in the
	// harness), so 0.4 s a move, and a switch made long enough for 10 slow polls
	{ "Avengers' disc scoop", { "DISC SCOOP DOWN", "DISC SCOOP UP" }, true, false, 800, 0.08, 0.0, nullptr, 0, BY_COIL, { "MOTOR-DISC UP/DOWN" } },
	// X-Men: Sentinel Motor (13) fired with no stop input, stopped by the game on Head Up / Down (Up 15 ms
	// later, its Travel Bias); a move fails after 625 ms (timer 0xa, 0x33444), so 0.5 s a move. It rests
	// on Head Down; no move was seen in the harness (the game homes it neither at power-on nor at a start)
	{ "X-Men's Sentinel head", { "SENTINEL HEAD DOWN", "SENTINEL HEAD UP" }, true, false, 1000, 0.04, 0.0, nullptr, 0, BY_COIL, { "SENTINEL MOTOR" } },
	// Jurassic Park: Motor-Raptor Pit (17) turns the raptor bank: a 0x41 rule a move, power 51, 10 s, its
	// stop the place's switch closed; Motor 1 (44) is Down, the rest place and the power-on target, Motor 2
	// (45) Up (the motor test page, 0x1cc4a0); with Motor 1 made at power-on it sends no run (spec groupB.md)
	{ "Jurassic Park's raptor bank", { "MOTOR 1", "MOTOR 2" }, true, false, 3000, 0.03, 0.0, nullptr, 0, BY_COIL, { "MOTOR-RAPTOR PIT" } },
	// Metallica Remastered: Grave Marker Motor (30, node 11) cranks the marker: a 0x41 rule a move, power 51,
	// 10 s, its stop the place's switch closed (input 63, Grave Motor Stopped Virtual, the board's while the
	// coil runs); Up (75) is the rest and attract place, Dn (74) the other half of the turn
	{ "Metallica's grave marker", { "GRAVE MARKER UP", "GRAVE MARKER DN" }, true, false, 3000, 0.03, 0.0, nullptr, 0, BY_COIL, { "GRAVE MARKER MOTOR" } },
	// Venom: 180 Scoop Motor (22) turns the scoop to three places; each switch is OPEN at its place and
	// closed elsewhere (its stop byte carries 0x80; only the opening counts as an arrival). The game fires
	// the coil for 20 s, then ~100 ms later arms the stop - so the scoop leaves its place's zone well within
	// that (72 ms across it); 20.8 s a move at most. Scoop Motor 1 (84) is home; the order round is not known
	{ "Venom's 180 scoop", { "SCOOP MOTOR 1", "SCOOP MOTOR 2", "SCOOP MOTOR 3" }, true, true, 3000, 0.012, 0.0, nullptr, 0,
		BY_COIL, { "180 SCOOP MOTOR" } },
	// Star Wars: the fork ramp, node 9's motor channel 0, set up with no ends (its lines, LEDs 191-193,
	// the board's): each move is one 0x55 to the place's input, 10 s at most, forward Home -> Mid -> Up ->
	// Home and backward the other way, a step at a time (0x1089f4); spacing chosen (spec groupC.md)
	{ "Star Wars' fork ramp", { "FORK RAMP HOME", "FORK RAMP MID", "FORK RAMP UP" }, true, false, 3000, 0.03, 0.0, nullptr, 0 },
	// Toys on LED lines as an H-bridge (spec groupC.md): [enable (none: nullptr), the line toward the
	// last place, the line toward the first]; the stop is a brake (both lines 0). Guardians: the Orb, Home
	// 51 / Away 52, Enable 127 with one Control at 255, a move failing after 124 game ticks (2.07 s, less
	// at power-on: 0.8 s a move); Groot's jaw, Home 47 (shut) / Away 46, a Control at 128, 434 ticks (2 s).
	// The Orb's arrival is its switch closing during the move, and the game's first move (Guided Setup's
	// Select or a game's start) is to Home: an Orb resting there never arrives (2.07 s, a failed move),
	// so it starts at Away (harness 2026-12-09: from Away it arrives home in 0.8 s and stays)
	{ "Guardians' orb", { "ORB MOTOR HOME", "ORB MOTOR AWAY" }, false, false, 800, 0.04, 1.0, nullptr, 0,
		BY_LINES, { "MOTOR A ENABLE-ORB", "MOTOR A CONTROL 1A-ORB", "MOTOR A CONTROL 2A-ORB" } },
	{ "Guardians' Groot jaw", { "GROOT MOTOR HOME", "GROOT MOTOR AWAY" }, false, false, 2000, 0.04, 0.0, nullptr, 0,
		BY_LINES, { "MOTOR B ENABLE-GROOT JAW", "MOTOR B CONTROL 1A-GROOT JAW", "MOTOR B CONTROL 2A-GROOT JAW" } },
	// Aerosmith: the toy box turns one way only (Control 2A both ways, 1A never driven): Motor Home 39 and
	// Away 40 half a turn apart (inferred); 434 ticks a move (7.2 s): 1.5 s a move
	{ "Aerosmith's toy box", { "MOTOR HOME", "MOTOR AWAY" }, true, false, 3000, 0.03, 0.0, nullptr, 0,
		BY_LINES, { "MOTOR A ENABLE", "MOTOR A CONTROL 2A", "MOTOR A CONTROL 1A" } },
	// Stranger Things: the screen ramp, no enable, Control 1A at 128 to Up (82), 2A to Down (83); 248 ticks
	// a move (4.1 s, about 2.1 s at power-on): 1.2 s a move
	{ "Stranger Things' screen ramp", { "SCREEN MOTOR DOWN", "SCREEN MOTOR UP" }, false, false, 1200, 0.04, 0.0, nullptr, 0,
		BY_LINES, { nullptr, "MOTOR A CONTROL 1A-SCREEN", "MOTOR A CONTROL 2A-SCREEN" } },
};
} // namespace

// The toys this game has: every switch of a rule on one board. Once the switch table is read;
// a toy found before keeps its place
void spike2_devices::toys_find()
{
	std::vector<toy> found;
	std::vector<uint32_t> claimed; // a switch is one toy's: the first rule that has it all (D&D 1.10's chest before 1.01's)
	if (const char *v = std::getenv("SPIKE2_TOYS"); v && *v == '0') { m_toys.clear(); return; }
	for (const toy_rule &r : toy_rules) {
		toy t;
		t.name = r.name;
		size_t count = 0;
		while (count < 8 && r.places[count]) count++;
		bool all = true;
		for (size_t i = 0; i < count && all; i++) {
			const switch_info *at = nullptr;
			for (const auto &s : m_switches)
				if (upper(s.name) == r.places[i] && (!i || s.node == t.node)) { at = &s; break; }
			if (!at) { all = false; break; }
			t.node = at->node;
			t.places.push_back({ at->position, r.loop ? double(i) / double(count) : count > 1 ? double(i) / double(count - 1) : 0.0 });
		}
		if (!all || !count) continue;
		bool taken = false;
		for (const auto &p : t.places) taken = taken || std::find(claimed.begin(), claimed.end(), (uint32_t(t.node) << 8) | p.first) != claimed.end();
		if (taken) continue;
		if (r.drive != BY_CHANNEL) { // its coil or LED lines, by name, on one board
			t.drive = r.drive == BY_COIL ? toy_drive::coil : toy_drive::lines;
			bool have = true, first = true;
			for (int k = 0; k < 3 && have; k++) {
				if (!r.out[k]) continue;
				const output_info *o = nullptr;
				for (const auto &c : r.drive == BY_COIL ? m_coils : m_leds)
					if (upper(c.name) == r.out[k] && (first || c.node == t.out_node)) { o = &c; break; }
				if (!o) { have = false; break; }
				t.out_node = o->node;
				t.out[k] = int16_t(o->position);
				first = false;
			}
			if (!have || (r.drive == BY_COIL && t.out[0] < 0) || (r.drive == BY_LINES && (t.out[1] < 0 || t.out[2] < 0))) continue;
		}
		for (const auto &p : t.places) claimed.push_back((uint32_t(t.node) << 8) | p.first);
		if (r.lock)
			for (const auto &s : m_switches)
				if (s.node == t.node && upper(s.name) == r.lock) { t.lock = int8_t(s.position); t.lock_ns = uint64_t(r.lock_ms) * 1000000; }
		t.loop = r.loop;
		t.open_at_place = r.open_at_place;
		t.travel_ns = uint64_t(r.travel_ms) * 1000000;
		t.ref_power = r.drive == BY_CHANNEL ? r.ref_power : 0;
		t.half = r.half;
		t.x = r.start;
		for (const toy &old : m_toys) if (old.name == t.name && old.node == t.node) t.x = old.x;
		if (const char *at = std::getenv("SPIKE2_TOYS_AT"); at && *at) t.x = std::clamp(std::atof(at), 0.0, 1.0); // tests: every toy starts there
		found.push_back(std::move(t));
	}
	m_toys = std::move(found);
	for (auto &it : m_motors) it.second.toy = -1;
	for (toy &t : m_toys) {
		log("devices: node " + std::to_string(t.node) + " has " + t.name + ", which the library moves" +
			(t.drive == toy_drive::coil ? " (its coil: node " + std::to_string(t.out_node) + " driver " + std::to_string(t.out[0]) + ")" :
			 t.drive == toy_drive::lines ? " (its LED lines: node " + std::to_string(t.out_node) + ")" : ""));
		if (t.drive != toy_drive::channel) { t.at_ns = 0; t.rest_ns = 0; toy_switches(t, 0); } // where it stands
	}
}

// A toy a coil or LED lines drive: -1 toward A, +1 toward B, 0 stopped. A coil turns it one way while it
// is on at all (a held coil's lower power too); LED lines as an H-bridge: the enable line (if it has one)
// on, and one of the two others
int spike2_devices::toy_drive_at(const toy &t, uint64_t now_ns) const
{
	if (t.drive == toy_drive::coil) return t.out[0] >= 0 && coil_level(t.out_node, uint8_t(t.out[0]), now_ns) ? 1 : 0;
	if (t.drive != toy_drive::lines) return 0;
	if (t.out[0] >= 0 && !led_level(t.out_node, uint16_t(t.out[0]), now_ns)) return 0;
	const bool b = led_level(t.out_node, uint16_t(t.out[1]), now_ns) != 0, a = led_level(t.out_node, uint16_t(t.out[2]), now_ns) != 0;
	return a == b ? 0 : b ? 1 : -1;
}

// The toys a coil or LED lines drive, from where they were to now, a board tick at a time while they
// move; their switches follow, so a coil's rule with a stop input (Jurassic Park's raptor gate) ends
// on the tick its switch changes. Before each frame the game sends and at each poll: a frame that
// changes a drive finds its toy up to date
void spike2_devices::toys_tick(uint64_t now_ns)
{
	constexpr uint64_t TICK_NS = 1000000000ull / NODE_TICK_HZ;
	for (toy &t : m_toys) {
		if (t.drive == toy_drive::channel) continue;
		if (!t.at_ns || now_ns < t.at_ns) t.at_ns = now_ns;
		while (t.at_ns < now_ns) {
			const int d = toy_drive_at(t, t.at_ns);
			if (!d) { // standing still until the next frame can change that
				if (t.rest_ns == UINT64_MAX) t.rest_ns = t.at_ns;
				t.at_ns = now_ns;
			} else {
				const uint64_t step = std::min<uint64_t>(TICK_NS, now_ns - t.at_ns);
				t.x += double(d) * double(step) / double(t.travel_ns);
				t.x = t.loop ? t.x - std::floor(t.x) : std::clamp(t.x, 0.0, 1.0);
				t.rest_ns = UINT64_MAX;
				t.at_ns += step;
			}
			toy_switches(t, t.at_ns);
		}
	}
}

// A set-up naming one of a toy's switches gives the toy that channel; its switches then show
// where it stands
void spike2_devices::toy_attach(uint32_t key, motor &m, uint64_t now_ns, int8_t target)
{
	if (m.toy >= 0 || m.encoder || !m.optos.empty()) return;
	const uint8_t node = uint8_t(key >> 8);
	for (size_t i = 0; i < m_toys.size(); i++) {
		toy &t = m_toys[i];
		if (t.drive != toy_drive::channel || t.node != node || (t.key != UINT32_MAX && t.key != key)) continue;
		bool named = false;
		for (const auto &p : t.places) named = named || p.first == m.input_a || p.first == m.input_b || p.first == target;
		if (!named) continue;
		t.key = key;
		t.at_ns = now_ns;
		t.rest_ns = 0;
		m.toy = int(i);
		toy_switches(t, now_ns);
		log("devices: node " + std::to_string(node) + " motor channel " + std::to_string(key & 0xff) + " drives " + t.name +
			" (the library moves it and sets its switches; mech: its place)");
		return;
	}
}

// The toy from where it was to now, a board tick at a time: it moves while its channel drives (not
// while it settles), its switches follow, and the board's loop looks at them each tick - so a
// run stops on the tick its switch is made, as on the machine
void spike2_devices::toy_run(uint8_t node, motor &m, toy &t, uint64_t now_ns)
{
	constexpr uint64_t TICK_NS = 1000000000ull / NODE_TICK_HZ;
	if (!t.at_ns || now_ns < t.at_ns) t.at_ns = now_ns;
	while (t.at_ns < now_ns) {
		if (!(m.drive && !m.settling && t.at_ns < m.run_end_ns)) {
			// standing still: on to now, or to where its settle ends
			if (t.rest_ns == UINT64_MAX) t.rest_ns = t.at_ns;
			t.at_ns = m.drive && m.settling && m.settle_end_ns > t.at_ns ? std::min(now_ns, m.settle_end_ns) : now_ns;
		} else {
			const uint64_t step = std::min<uint64_t>(TICK_NS, now_ns - t.at_ns);
			double travel = double(t.travel_ns), drive = double(m.drive);
			if (t.ref_power) {
				// the run's power is its drive line's level, power + 1 of 256, which the board fades up over
				// the set-up's soft start (16 ms a unit) and gives no output under 7 (pinnode 1.33.0: 0x5024,
				// 0x4934, 0x4a40, run in a bench)
				travel *= double(t.ref_power + 1) / double(m.power + 1);
				const uint64_t soft_ns = uint64_t(m.accel) * 16000000ull, into = t.at_ns + step / 2 - std::min(t.at_ns, m.run_start_ns);
				if (soft_ns && into < soft_ns) drive *= double(into) / double(soft_ns);
				if (m.power < 7) drive = 0.0;
			}
			t.x += drive * double(step) / travel;
			t.x = t.loop ? t.x - std::floor(t.x) : std::clamp(t.x, 0.0, 1.0);
			t.rest_ns = UINT64_MAX;
			t.at_ns += step;
		}
		toy_switches(t, t.at_ns);
		motor_step(node, m, t.at_ns);
	}
	if (!(m.drive && !m.settling) && t.rest_ns == UINT64_MAX) t.rest_ns = now_ns;
	toy_switches(t, now_ns);
	motor_step(node, m, now_ns);
}

void spike2_devices::toy_switches(toy &t, uint64_t now_ns)
{
	bool at_place = false;
	for (const auto &p : t.places) {
		double d = std::fabs(t.x - p.second);
		if (t.loop) d = std::min(d, 1.0 - d);
		const bool made = d <= t.half + 1e-9;
		at_place = at_place || made;
		const bool closed = made != t.open_at_place;
		if (switch_closed(t.node, p.first) != closed) set_switch(t.node, p.first, closed, now_ns);
	}
	if (t.lock >= 0) {
		const bool closed = at_place && t.rest_ns != UINT64_MAX && now_ns >= t.rest_ns + t.lock_ns;
		if (switch_closed(t.node, uint8_t(t.lock)) != closed) set_switch(t.node, uint8_t(t.lock), closed, now_ns);
	}
}

// A turning flag from where it was to now: at the run's power it turns a whole turn in 31250 /
// power ms; it stops as one of its tabs reaches its target's opto (and comes to rest in the middle
// of it - where in the window a real flail settles is not known), and each tab reaching the watch
// opto starts the countdown over. Its optos are set as it stands; a tab that passes an opto
// between two calls (a few ms apart) closes nothing on the way - the game keeps the spinning flail's
// optos to the board anyway (its 0x71 service mask)
void spike2_devices::motor_turn(uint8_t node, motor &m, uint64_t now_ns)
{
	constexpr double period = 360.0 / FLAG_TABS, half = FLAG_WINDOW_DEG / 2;
	if (!m.angle_ns || now_ns < m.angle_ns) m.angle_ns = now_ns;
	const double speed = double(m.power) * 360.0 / (FLAG_TURN_MS_AT_POWER_1 * 1e6); // degrees a ns
	auto wrap = [](double a) { a = std::fmod(a, 360.0); return a < 0 ? a + 360.0 : a; };
	// when a tab next reaches that input's opto, going the way it runs
	auto reaches = [&](int8_t input) -> uint64_t {
		if (input < 0 || speed <= 0.0) return UINT64_MAX;
		for (const auto &o : m.optos) {
			if (o.input != input) continue;
			double d = m.drive > 0 ? (o.at - half) - m.angle : m.angle - (o.at + half);
			d = std::fmod(d, period);
			if (d < 0) d += period;
			if (d < 1e-6) d += period;
			return m.angle_ns + uint64_t(std::ceil(d / speed));
		}
		return UINT64_MAX;
	};
	while (m.drive) {
		if (m.angle_ns >= m.run_end_ns) { m.result = m.kind == motor::run_kind::timed ? 0 : 0x40; m.drive = 0; break; }
		if (m.angle_ns >= now_ns) break;
		const uint64_t target = reaches(m.until), watch = m.countdown_ns ? reaches(m.watch) : UINT64_MAX;
		const uint64_t t = std::min({ now_ns, m.run_end_ns, target, watch });
		m.angle = wrap(m.angle + m.drive * speed * double(t - m.angle_ns));
		m.angle_ns = t;
		if (t == target) {
			m.angle = wrap(m.angle + m.drive * half);
			m.result = m.arrive;
			m.drive = 0;
		} else if (t == watch) {
			m.run_end_ns = t + m.countdown_ns;
		}
	}
	if (!m.drive) m.angle_ns = now_ns;
	for (const auto &o : m.optos) set_input_asserted(node, uint8_t(o.input), motor_opto_made(m, m.angle, o), now_ns);
}

// Every turning flag up to now (the bus's polls and input reads come every few ms)
void spike2_devices::motor_flags(uint64_t now_ns)
{
	if (m_motors_busy) return;
	m_motors_busy = true;
	for (auto &it : m_motors) {
		if (!it.second.optos.empty()) motor_turn(uint8_t(it.first >> 8), it.second, now_ns);
		else if (it.second.toy >= 0) toy_run(uint8_t(it.first >> 8), it.second, m_toys[size_t(it.second.toy)], now_ns); // and every toy
	}
	toys_tick(now_ns);
	m_motors_busy = false;
}

// ---------------------------------------------------------------- encoder motors
//
// A channel set up with an encoder (Bond 007's jetpack; the game's EncoderMotor) is run by the board
// on its own: it drives the motor through two of its outputs at a duty, counts the encoder's edges
// into a signed 16-bit position and stops on the count the game asks for. As the node firmware runs
// it (0.52.0, pinnode-LPC1313 - Spike 1's model, src/spike1/spike1_devices.cpp); the set-up of
// Spike 2's boards has two more bytes (its 7th, an enable output, and its 11th):
//   [channel][home][away][watch][encoder A][encoder B][0][enable][out down][out up][ramp][0][least]
//   [2 bytes][settle, u16][settle, u16]
// Inputs: bit 6 used, bit 7 active when the wire is high, bits 0-5 the input. Bond: 00 c1 00 .. 43 42
// 00 c0 41 42 20 00 28 01 00 ... - home on input 1, no watch input, the encoder on 3 and 2, out down 1,
// out up 2, a ramp of 0x20 and a least duty of 0x28.
// The status bits: 0 driving, 1 driving down, 2 holding, 3 homed (the count runs from here), 4 away
// switch found, 5 target switch found, 6 time-out, 7 limit switch, 8 a go without an encoder.
// Home (0x53) drives down until the home input is active. The game homes twice: first with the
// outputs swapped and the home input's polarity turned (so out of the home zone), then as it is set
// up (down, back into it): its zero is the zone's edge, reached from above. A go (0x55: [channel]
// [target, s16][speed][time-out, u16][flags: bit 0 hold there, bit 1 stop at a limit switch]) ramps
// the duty up by a step a tick to its speed, holds it, ramps it down from as far before the target
// as the ramp up took (or from half way) to the least duty, and stops on the exact count. The loop
// runs at the rate the boards report (NODE_TICK_HZ): the game's time-outs are in those ticks.
// The mechanism: the home switch is closed below 0 (its home zone); a set-up whose home input is
// active while that switch is closed drives toward it on out down, else on out up - so each output
// moves it the same way in both passes. It moves at its speed times the duty's share of 255

void spike2_devices::link_encoder_motor(uint8_t node, uint8_t channel, int16_t low_stop, int16_t high_stop, uint16_t counts_per_s)
{
	mechanism &k = m_mechanics[(uint32_t(node) << 8) | channel];
	k.low = std::min(low_stop, high_stop);
	k.high = std::max(low_stop, high_stop);
	k.counts_per_s = std::clamp<double>(counts_per_s, 1.0, double(NODE_TICK_HZ)); // under a count a tick
	k.x = std::clamp(-0.5, k.low, k.high);
}

// An input the board names by id: false when the id is unused (bit 6 clear). The board reads its own
// pin, not what the game was last shown
bool spike2_devices::encoder_input(uint8_t node, uint8_t id, bool &active) const
{
	if (!(id & 0x40)) return false;
	const uint8_t in = id & 0x3f;
	const bool high = switch_closed(node, in) == switch_active_high(node, in);
	active = (id & 0x80) ? high : !high;
	return true;
}

uint8_t spike2_devices::encoder_pins(uint8_t node, const motor::encoder_run &e) const
{
	const uint8_t ids[3] = { e.home_in, e.away_in, e.watch_in };
	uint8_t pins = 0;
	for (int i = 0; i < 3; i++) {
		bool active = false;
		if (encoder_input(node, ids[i], active) && active) pins |= uint8_t(1 << i);
	}
	return pins;
}

// The mechanism's own switches as it stands: the home switch closed below the zone's edge, the
// encoder's two phases a count apart
void spike2_devices::encoder_switches(uint8_t node, const motor::encoder_run &e, const mechanism &k, uint64_t now_ns)
{
	auto set = [&](uint8_t id, bool closed) {
		if (!(id & 0x40)) return;
		const uint8_t in = id & 0x3f;
		if (switch_closed(node, in) != closed) set_switch(node, in, closed, now_ns);
	};
	set(e.home_in, k.x < 0.0);
	const int32_t c = int32_t(std::floor(k.x));
	set(e.enc_a, (c >> 1) & 1);
	set(e.enc_b, ((c + 1) >> 1) & 1);
}

// The board's output routine: one output at the duty, the other off; status bit 0 while it drives,
// bit 1 for down. A time-out of 0 or more starts the motor's time-out over
void spike2_devices::encoder_drive(motor::encoder_run &e, uint8_t duty, bool down, int32_t timeout)
{
	e.duty = duty;
	e.down = down;
	e.status = down ? uint16_t(e.status | 0x02) : uint16_t(e.status & ~0x02);
	if (!duty) { e.status &= uint16_t(~0x01); return; }
	e.status = uint16_t((e.status & ~0x81) | 0x01);
	if (timeout >= 0) {
		e.timeout = e.timeout_left = uint16_t(timeout);
		if (timeout) e.status &= uint16_t(~0x40);
	}
}

void spike2_devices::encoder_command(uint8_t node, uint32_t key, uint8_t cmd, const uint8_t *data, uint32_t n, uint64_t now_ns)
{
	encoders_run(now_ns);
	motor &m = m_motors[key];
	motor::encoder_run &e = m.enc;
	mechanism &k = m_mechanics[key];
	if (cmd == 0x51 || cmd == 0x57) { // set-up, set-up without stopping
		if (!m.encoder) {
			m.encoder = true;
			e = motor::encoder_run();
			e.at_ns = now_ns;
		}
		e.home_in = data[1]; e.away_in = data[2]; e.watch_in = data[3];
		e.enc_a = data[4]; e.enc_b = data[5];
		e.out_down = data[8]; e.out_up = data[9];
		e.ramp = data[10]; e.least = data[12];
		e.settle[0] = n >= 17 ? uint16_t(data[15] | data[16] << 8) : 0;
		e.settle[1] = n >= 19 ? uint16_t(data[17] | data[18] << 8) : 0;
		if (cmd == 0x51) e.state = 0;
		e.counted = int32_t(std::floor(k.x));
		e.status = 0;
		const uint8_t home = e.home_in & 0x3f;
		const bool active_closed = (e.home_in & 0x40) && (((e.home_in & 0x80) != 0) == switch_active_high(node, home));
		e.sign_down = active_closed ? -1 : 1;
		encoder_switches(node, e, k, now_ns);
		e.last_raw = encoder_pins(node, e);
		if (!m.logged)
			log("devices: node " + std::to_string(node) + " motor channel " + std::to_string(data[0]) + ": an encoder motor, home input " +
				std::to_string(home) + ", encoder inputs " + std::to_string(e.enc_a & 0x3f) + " and " + std::to_string(e.enc_b & 0x3f) +
				" (set up with " + bytes_hex(data, n, 32) + ")");
		m.logged = true;
		return;
	}
	switch (cmd) {
	case 0x53: case 0x54: { // home, away: [channel][speed][fade][time-out, u16]
		if (n < 5) return;
		const bool home = cmd == 0x53;
		const uint8_t in = home ? e.home_in : e.away_in;
		e.speed = data[1];
		e.status &= 0xfe3f;
		bool active = false;
		if (encoder_input(node, in, active) && active) { // there already
			e.status |= home ? 0x08 : 0x10;
			if (home) { e.position = 0; e.counted = int32_t(std::floor(k.x)); }
			return;
		}
		e.flags = 0;
		e.state = home ? 2 : 3;
		encoder_drive(e, e.speed, home, data[3] | data[4] << 8);
		return;
	}
	case 0x55: { // go
		if (n < 7) return;
		const int16_t target = int16_t(data[1] | data[2] << 8);
		const uint16_t was = e.status;
		e.status &= 0xfe3f;
		if (!(was & 0x08)) return; // not homed: the board takes no target
		if (e.position == target) { e.state = 0; return; }
		e.acc = 0;
		e.start = e.position;
		e.phase = target <= e.position ? 4 : 0;
		e.mid = int16_t((target + e.position) / 2);
		e.target = target;
		e.speed = data[3];
		e.flags = data[6];
		if (e.ramp) e.step = uint32_t((int32_t(int16_t(51200 / e.ramp)) * int32_t(e.speed)) >> 12);
		else e.acc = uint32_t(e.speed) << 8;
		e.timeout = e.timeout_left = uint16_t(data[4] | data[5] << 8);
		e.state = 4;
		return;
	}
	case 0x56: // stop
		e.state = 0;
		e.status &= 0xfe3f;
		return;
	}
}

// One tick of the board's motor loop, then the mechanism moves on for the tick at the duty set
void spike2_devices::encoder_tick(uint8_t node, motor::encoder_run &e, mechanism &k, uint64_t now_ns)
{
	const uint8_t ids[3] = { e.home_in, e.away_in, e.watch_in };
	bool used[3], active[3] = {};
	for (int i = 0; i < 3; i++) used[i] = encoder_input(node, ids[i], active[i]);
	const uint8_t raw = encoder_pins(node, e), changed = raw ^ e.last_raw;
	e.last_raw = raw;
	auto found = [&](int i) { return used[i] && ((changed >> i) & 1) && active[i]; };
	// the time-out, which the watch input's edges start over
	if (found(2)) e.timeout_left = e.timeout;
	else if (e.timeout_left && --e.timeout_left == 0) { e.status |= 0x40; e.state = 0; }
	// the encoder counts once the motor is homed
	if (e.status & 0x08) {
		const int32_t c = int32_t(std::floor(k.x));
		e.position = int16_t(e.position + (c - e.counted));
		e.counted = c;
	}
	switch (e.state) {
	case 0: // stop, then idle
		encoder_drive(e, 0, false, -1);
		e.status &= uint16_t(~0x04);
		e.state = 1;
		e.timeout_left = 0;
		break;
	case 2: case 3: { // home, away: until the switch is found
		const int i = e.state - 2;
		e.status &= uint16_t(~0x04);
		if (!found(i)) break;
		e.status |= i ? 0x10 : 0x08;
		e.settle_left = e.settle[0];
		e.state = 7;
		if (!i) { e.counted = int32_t(std::floor(k.x)); e.position = 0; }
		break;
	}
	case 4: { // go
		e.status &= uint16_t(~0x04);
		bool limit = false;
		if (e.flags & 0x02) { bool a = false; limit = encoder_input(node, e.down ? e.home_in : e.away_in, a) && a; }
		if (limit || e.position == e.target) {
			if (limit) e.status |= 0x80;
			e.state = (!limit && (e.flags & 0x01)) ? 6 : 0;
			e.acc = 0;
			encoder_drive(e, 0, false, -1);
			break;
		}
		const bool down = e.phase >= 4;
		const bool ahead = down ? e.position > e.mid : e.position < e.mid;
		const uint32_t top = uint32_t(e.speed) << 8, least = uint32_t(e.least) << 8;
		switch (e.phase & 3) {
		case 0: // ramping up
			e.acc += e.step;
			if (e.acc > top) { e.acc = top; e.phase++; e.mid = int16_t(e.start + e.target - e.position); }
			else if (!ahead) e.phase += 2;
			break;
		case 1: // at speed
			if (!ahead) e.phase++;
			break;
		case 2: // ramping down to the least duty
			if (e.acc > e.step) e.acc -= e.step;
			if (e.acc < least) { e.acc = least; e.phase++; }
			break;
		}
		encoder_drive(e, uint8_t(e.acc >> 8), down, -1);
		break;
	}
	case 6: // holding at the target (nothing moves it away here)
		e.status |= 0x04;
		break;
	case 7: // settling after a switch was found
		if (e.settle_left) e.settle_left--;
		else { e.settle_left = e.settle[1]; e.state = 8; }
		break;
	case 8: case 9: // then the brake output, which no title sets up
		e.state = 0;
		break;
	}
	if (e.duty) {
		const int way = e.down ? e.sign_down : -e.sign_down;
		k.x = std::clamp(k.x + way * k.counts_per_s * e.duty / 255.0 / NODE_TICK_HZ, k.low, k.high);
		encoder_switches(node, e, k, now_ns);
	}
}

// Every encoder motor's loop up to now; an idle one skips ahead
void spike2_devices::encoders_run(uint64_t now_ns)
{
	constexpr uint64_t TICK_NS = 1000000000ull / NODE_TICK_HZ;
	for (auto &it : m_motors) {
		if (!it.second.encoder) continue;
		motor::encoder_run &e = it.second.enc;
		const uint8_t node = uint8_t(it.first >> 8);
		mechanism &k = m_mechanics[it.first];
		while (e.at_ns + TICK_NS <= now_ns) {
			if (e.state == 1 && !e.duty && !e.timeout_left) { // nothing moves until a command
				e.at_ns += (now_ns - e.at_ns) / TICK_NS * TICK_NS;
				e.last_raw = encoder_pins(node, e);
				break;
			}
			e.at_ns += TICK_NS;
			encoder_tick(node, e, k, e.at_ns);
		}
	}
}

// Where the motor is, in steps: along its move, as a straight line in time (the ramps are not
// followed); a linear axis stops at its ends
int32_t spike2_devices::stepper_position(const stepper &s, uint64_t now_ns) const
{
	int32_t at = s.to;
	if (now_ns < s.end_ns && s.end_ns > s.start_ns)
		at = s.from + int32_t(double(s.to - s.from) * double(now_ns - s.start_ns) / double(s.end_ns - s.start_ns));
	return s.turning ? at : std::clamp(at, 0, s.length);
}

// A limit input sees the axis: a turning one's (side 1, Bond's reel opto) the notch, once a turn; a
// linear one's its end on that side
bool spike2_devices::stepper_at_limit(const stepper &s, int side, int32_t position) const
{
	if (s.turning) return ((position % STEPS_PER_TURN) + STEPS_PER_TURN) % STEPS_PER_TURN < OPTO_STEPS;
	return side ? position >= s.length : position <= 0;
}

void spike2_devices::stepper_move(stepper &s, int32_t to, uint64_t duration_ns, uint64_t now_ns)
{
	s.from = stepper_position(s, now_ns);
	s.to = s.turning ? to : std::clamp(to, 0, s.length);
	s.start_ns = now_ns;
	s.end_ns = now_ns + (s.to != s.from ? std::max<uint64_t>(duration_ns, 1000000) : 0);
	s.homing = s.stopped = false;
	s.settled_ns = std::max(s.end_ns, now_ns) + STATUS_SETTLE_NS;
}

// A home: towards the side the direction names at the home speed, until that side's limit input -
// or the home distance, when it never comes. At the limit already, it does not move
void spike2_devices::stepper_home(stepper &s, uint8_t dir, uint64_t now_ns)
{
	const int side = dir ? 0 : 1, sign = dir ? -1 : 1;
	const int32_t at = stepper_position(s, now_ns);
	int32_t steps = s.home_distance;
	if (s.limit[side] >= 0) {
		if (s.turning) { // to the notch's near edge going positive, its far edge going negative
			const int32_t in_turn = ((at % STEPS_PER_TURN) + STEPS_PER_TURN) % STEPS_PER_TURN;
			steps = std::min<int32_t>(steps, stepper_at_limit(s, side, at) ? 0 :
				sign > 0 ? STEPS_PER_TURN - in_turn : in_turn - (OPTO_STEPS - 1));
		} else {
			steps = std::min<int32_t>(steps, sign > 0 ? s.length - at : at);
		}
	}
	steps = std::max<int32_t>(steps, 0);
	stepper_move(s, at + sign * steps, uint64_t(steps) * 1000000000ull / std::max<uint32_t>(s.home_speed, 1), now_ns);
	s.homing = steps > 0;
}

// The inputs the board drives for its motors: their limits as the axes stand, and its own status -
// "at Destination" once a move has ended where it was sent (a home at its limit), "Stopped" once
// the motor stands; both a moment after the motor stops. "Reset Detected" until the motor's set-up
void spike2_devices::stepper_switches(uint64_t now_ns)
{
	for (const auto &it : m_steppers) {
		const stepper &s = it.second;
		const uint8_t node = uint8_t(it.first >> 8);
		const int32_t at = stepper_position(s, now_ns);
		for (int side = 0; side < 2; side++)
			if (s.limit[side] >= 0) set_input_asserted(node, uint8_t(s.limit[side]), stepper_at_limit(s, side, at), now_ns);
		const bool settled = now_ns >= s.settled_ns;
		if (s.stopped_input >= 0) set_input_asserted(node, uint8_t(s.stopped_input), settled, now_ns);
		if (s.at_destination_input >= 0) set_input_asserted(node, uint8_t(s.at_destination_input), settled && !s.stopped, now_ns);
		if (s.reset_input >= 0) set_input_asserted(node, uint8_t(s.reset_input), !s.set_up, now_ns);
	}
}

void spike2_devices::set_input_asserted(uint8_t node, uint8_t input, bool asserted, uint64_t now_ns)
{
	const bool closed = asserted != switch_active_high(node, input);
	if (switch_closed(node, input) == closed) return;
	set_switch(node, input, closed, now_ns);
	// SPIKE2_NODECMDS with 38 (the stepper status) logs these too
	static const bool trace = [] { const char *v = std::getenv("SPIKE2_NODECMDS"); return v && std::strstr(v, "38"); }();
	if (trace)
		for (const auto &sw : m_switches)
			if (sw.node == node && sw.position == input)
				log("node bus: " + std::to_string(now_ns / 1000000) + " ms: " + sw.name + (asserted ? " asserted" : " clear"));
}

// Mech i: the boards' motors and steppers in node order, a node's motors before its steppers - so an
// optional board on a higher node (Dungeons & Dragons' topper, node 12: its chest motor) comes after
// the dragon's steppers on node 10, which keep mechs 0 and 1 (before 2026-11-15 every motor came
// before every stepper). Titles with motors and steppers on one node (Jurassic Park's node 9) or
// only one kind keep their numbers
bool spike2_devices::motor_at(size_t i, int16_t &position, bool &moving, uint64_t now_ns) const
{
	auto mi = m_motors.begin();
	auto si = m_steppers.begin();
	for (;;) {
		const bool motors = mi != m_motors.end(), steppers = si != m_steppers.end();
		if (!motors && !steppers) { // then each toy a coil or LED lines drive, in the library's order: its place
			for (const toy &t : m_toys) {
				if (t.drive == toy_drive::channel) continue;
				if (i--) continue;
				moving = toy_drive_at(t, now_ns) != 0;
				position = int16_t(t.loop ? int(std::lround(t.x * 360.0)) % 360 : int(std::lround(t.x * 1000.0)));
				return true;
			}
			for (const board &b : m_boards) { // and each magnet sensor board's magnet: 0 idle, 1 looking for a ball, 2 on
				if (b.name == "INVALID" || b.firmware != "magsensornode") continue;
				if (i--) continue;
				position = int16_t(magnet_level(b.node));
				moving = position == 2;
				return true;
			}
			return false;
		}
		const bool motor_next = motors && (!steppers || (mi->first >> 8) <= (si->first >> 8));
		if (i) {
			if (motor_next) ++mi; else ++si;
			i--;
			continue;
		}
		if (motor_next) {
			// a channel's figure is its drive: -1 toward A, +1 toward B, 0 stopped (the T-Rex head's tilt);
			// a turning flag's its angle, 0-359 degrees, 0 at rest in opto 1 (Black Knight's flail, horizontal),
			// as of the bus's last poll
			const motor &m = mi->second;
			if (m.encoder) { // an encoder motor: its mechanism's count from the edge of its home zone
				const auto k = m_mechanics.find(mi->first);
				position = k == m_mechanics.end() ? 0 : int16_t(std::clamp(std::floor(k->second.x), -32768.0, 32767.0));
				moving = m.enc.duty != 0;
				return true;
			}
			if (m.toy >= 0) { // a toy the library moves: its place, 0 at A - 1000 at B, or a loop's 0-359 degrees
				const toy &t = m_toys[size_t(m.toy)];
				moving = m.drive && !m.settling && now_ns < m.run_end_ns;
				position = int16_t(t.loop ? int(std::lround(t.x * 360.0)) % 360 : int(std::lround(t.x * 1000.0)));
				return true;
			}
			moving = motor_drive(m, now_ns) != 0;
			position = m.optos.empty() ? int16_t(motor_drive(m, now_ns)) : int16_t(int(std::lround(m.angle)) % 360);
			return true;
		}
		break;
	}
	auto it = si;
	const int32_t at = stepper_position(it->second, now_ns);
	// a pinnode's stepper as its running total, 0 at home (the T-Rex sweep turns a crank: whole turns
	// come and go); the stepper board's turning reels within the turn
	position = it->second.pinnode ? int16_t(std::clamp(at, -32768, 32767)) :
		int16_t(it->second.turning ? ((at % STEPS_PER_TURN) + STEPS_PER_TURN) % STEPS_PER_TURN : at);
	moving = stepper_moving(it->second, now_ns);
	return true;
}

std::string spike2_devices::motor_description(size_t i) const
{
	// a board's input by the name of the switch there, else its number
	const auto input = [this](uint32_t node, int input) -> std::string {
		if (input < 0) return "none";
		for (const auto &sw : m_switches)
			if (sw.node == node && sw.position == uint8_t(input)) return sw.name;
		return "input " + std::to_string(input);
	};
	// a toy the library moves: its places by their switches, in the figures motor_at() gives
	const auto toy_places = [this](const toy &t) {
		std::string at;
		for (const auto &p : t.places) {
			at += at.empty() ? "" : ", ";
			for (const auto &sw : m_switches)
				if (sw.node == t.node && sw.position == p.first) { at += (sw.number ? "switch " + std::to_string(sw.number) + " " : std::string()) + sw.name; break; }
			at += " at " + std::to_string(t.loop ? int(std::lround(p.second * 360.0)) % 360 : int(std::lround(p.second * 1000.0)));
		}
		return std::string(t.loop ? "; the library turns it: position its place, 0-359 degrees; " : "; the library moves it: position its place, 0-1000; ") + at +
			(t.open_at_place ? "; each switch is open at its place" : "; each switch is closed at its place");
	};
	auto mi = m_motors.begin();
	auto si = m_steppers.begin();
	for (;;) {
		const bool motors = mi != m_motors.end(), steppers = si != m_steppers.end();
		if (!motors && !steppers) { // the toys a coil or LED lines drive, as motor_at() has them
			for (const toy &t : m_toys) {
				if (t.drive == toy_drive::channel) continue;
				if (i--) continue;
				std::string by = t.drive == toy_drive::coil ? "a coil" : "LED lines";
				if (t.drive == toy_drive::coil)
					for (const auto &c : m_coils) if (c.node == t.out_node && c.position == uint16_t(t.out[0])) { by = "the coil " + c.name; break; }
				return t.name + "; driven by " + by + toy_places(t);
			}
			return std::string();
		}
		const bool motor_next = motors && (!steppers || (mi->first >> 8) <= (si->first >> 8));
		if (i) {
			if (motor_next) ++mi; else ++si;
			i--;
			continue;
		}
		if (motor_next) {
			const uint32_t node = mi->first >> 8;
			const motor &m = mi->second;
			const std::string d = "node " + std::to_string(node) + " motor channel " + std::to_string(mi->first & 0xff);
			if (m.encoder)
				return d + "; an encoder motor: position in counts from the edge of its home zone; home " + input(node, m.enc.home_in & 0x3f);
			if (!m.optos.empty()) {
				std::string optos;
				for (const auto &o : m.optos) optos += (optos.empty() ? "" : ", ") + input(node, o.input) + " at " + std::to_string(int(o.at));
				return d + "; a turning flag: position its angle, 0-359 degrees; optos " + optos;
			}
			if (m.toy >= 0) return m_toys[size_t(m.toy)].name + "; " + d + toy_places(m_toys[size_t(m.toy)]);
			return d + "; position its drive: -1 toward A, 0 stopped, +1 toward B; A " + input(node, m.input_a) + ", B " + input(node, m.input_b);
		}
		const uint32_t node = si->first >> 8;
		const stepper &s = si->second;
		const std::string d = "node " + std::to_string(node) + " stepper " + std::to_string(si->first & 0xff);
		if (s.pinnode)
			return d + " (the board steps it); position in steps from home, a running total; home " + input(node, s.limit[0]);
		std::string limits = input(node, s.limit[0]);
		if (s.limit[1] >= 0 && s.limit[1] != s.limit[0]) limits += ", " + input(node, s.limit[1]);
		return d + (s.turning ? "; turns: position in steps within the turn (" + std::to_string(STEPS_PER_TURN) + " a turn)"
		                      : "; a linear axis, " + std::to_string(s.length) + " steps long: position in steps from its negative end") +
		       "; limits " + limits;
	}
}

int spike2_devices::toy_driven_by(const output_info &o, bool coil) const
{
	int at = int(m_motors.size() + m_steppers.size());
	for (const toy &t : m_toys) {
		if (t.drive == toy_drive::channel) continue;
		if ((t.drive == toy_drive::coil) == coil && t.out_node == o.node)
			for (const int16_t out : t.out) if (out >= 0 && out == int(o.position)) return at;
		at++;
	}
	return -1;
}

bool spike2_devices::led_drives_motor(const output_info &led) const
{
	if (led.position >= LED_BANKS * LED_CHANNELS) return false;
	const led_channel &c = m_led[(size_t(led.node & 127) * LED_BANKS) * LED_CHANNELS + led.position];
	// the LED table's motor class (0x80, spike2.c's SPIKE2_LED_MOTOR) too: the Mandalorian's mini playfield and
	// Razor Crest lines share 173/174, and only the first is set up. Two drive lines on one number stay as they were
	return (led.kind & 0x80) || c.motor || c.drive_line || toy_driven_by(led, false) >= 0;
}

// ---------------------------------------------------------------- coils
//
// Spike 1's NODEBUS_Coil and NODEBUS_CoilConfig: times are board ticks (see NODE_TICK_HZ), powers a
// PWM duty out of 255.
//   fire     [coil][power 1][time 1, u16][power 2][time 2, u16][ramp, u16]...
//   reflex   the same seven, five u16 times, eight switch bytes, four bytes, three bytes. Spike 2's
//            boards take seven u16 times (47 bytes): the switch bytes start at 21, not 17. Switch
//            bytes 2, 3 and 4 fire the coil, any of them (Spike 1's rule of node firmware 0.28-0.52,
//            34 bytes: "two bytes, then three at 19, the EOS at 22" - two u16 times on, as here), byte
//            5 is the end-of-stroke switch; the third time is the holdoff (the lockout). Bond's left
//            pop rule (node 9 coil 2) names both pop switches, 5c 5d: 70, the right pop's, fired
//            nothing before 2026-11-27, with byte 2 alone read. Spike 2's bytes 33 and 34 (the
//            spike2docs notes' 34 and 35, counting the driver as 1) name inputs the board drives:
//            "fired" while the coil the rule fired runs, "locked out" while its lockout runs (King
//            Kong's Punchback Fired Virtual); see rule_inputs() for their levels. A switch byte is
//            0x40 | input, with 0x80 for a 1 on the wire when the input triggers the rule (for an
//            input the board drives, 0x80 changes nothing). [coil] alone takes the rule off.
//            The second power runs for the second time after the pulse - a post, a magnet, a
//            diverter the switch fires and lets go of at once (Metallica Remastered's Loop Up Post,
//            750 ms on either loop's rollover; Avengers' Tower Magnet, 5.5 s on Tower Opto 1; Rush's
//            RAMP DIVERTER, 5 s on LEFT RAMP ENTER or until RIGHT RAMP EXIT OPTO, its stop input) -
//            except a flipper's, which holds while the trigger stays active. The game marks a
//            flipper's rule: its flipper code (D&D 1.11's 0x4186e4) sets byte 44 to 5 with an EOS
//            switch and byte 46 to 5 without, where its other rules' code (0x5c9f40, the table rules'
//            0x2fdcc8) leaves 42-46 0; the rule builder is 0x5c9cfc. A second power with no second
//            time holds while active too (The Mandalorian's mini playfield flippers, byte 44 0).
//            Before 2026-11-27 every second power held while the trigger stayed active: a post's
//            rollover let it go after its pulse, and a stop input could never act.
//            The board's own code (Deadpool's pinnode 1.33.0, run in our bench 2026-12-07) reads
//            byte 45 as the mark of a rule that holds while its trigger is active - it stops the coil
//            the moment the trigger lets go, mid-pulse too - and as the end-of-stroke time, byte 44
//            as the end-of-stroke re-pulses a fire may give (byte 46, a count, 0 read as 255, is not
//            needed here); time 2 of such a rule is the least time before its end-of-stroke switch
//            may end the pulse. The lockout runs from the fire; see run_reflexes()

static uint32_t ticks_ms(const uint8_t *p) { return uint32_t(p[0] | (p[1] << 8)) * 1000u / NODE_TICK_HZ; }

void spike2_devices::coil_fire(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns, std::string &note)
{
	// the short form, [coil]: the coil runs as its rule (0x41) says - its first power for its first
	// time, then its second power for its second time - until the rule's stop input. Jurassic Park
	// runs its raptor motor so: 41 01 33 1027 ... with switch byte 6 = 56 (at 0x33 for 10 s at most,
	// until Motor 1 closes, no hold), then 40 01. Rush holds its side scoop's TROUGH LOCK gate so:
	// 41 00 ff 2000 50 b80b ... with switch byte 6 = d0 (0xff for 32 ms, then 0x50 for 3 s, until
	// SIDE SCOOP OPTO reads 1), then 40 00 about every second while it waits (our harness; PAD -
	// Pinball Asset Decryptor, MIT, (c) 2026 David Vanderburgh - found the hold, with a rule of
	// 3 ms and 300 ms re-sent every 258 ms). A stop input already active: no run
	if (len == 1 && data[0] < COILS_PER_NODE && m_coil[node][data[0]].reflex_pulse_ms) {
		coil &c = m_coil[node][data[0]];
		c.from_rule = false;
		c.check_pulse = false;
		c.holding = false;
		c.power1 = c.reflex_power1;
		c.power2 = c.reflex_power2;
		const bool stopped = reflex_switch_active(node, c.stop);
		c.phase1_end_ns = stopped ? now_ns : now_ns + uint64_t(c.reflex_pulse_ms) * 1000000;
		c.phase2_end_ns = stopped || !c.reflex_power2 ? c.phase1_end_ns : c.phase1_end_ns + uint64_t(c.reflex_hold_ms) * 1000000;
		if (m_cfg.trace) note = "node bus: node " + std::to_string(node) + " coil " + std::to_string(data[0]) + " runs its rule";
		return;
	}
	if (len < 9 || data[0] >= COILS_PER_NODE) {
		if (first_time("coil fire " + std::to_string(len))) note = "node bus: node " + std::to_string(node) + " coil fire not understood: " + bytes_hex(data, len);
		return;
	}
	coil &c = m_coil[node][data[0]];
	c.from_rule = false;
	c.power1 = data[1];
	c.power2 = data[4];
	c.phase1_end_ns = now_ns + uint64_t(ticks_ms(data + 2)) * 1000000;
	c.phase2_end_ns = c.phase1_end_ns + uint64_t(ticks_ms(data + 5)) * 1000000;
	c.holding = false;
	c.check_pulse = ticks_ms(data + 2) + ticks_ms(data + 5) <= MAX_CHECK_PULSE_MS;
	if (m_cfg.trace) note = "node bus: node " + std::to_string(node) + " coil " + std::to_string(data[0]) + " fire";
}

void spike2_devices::coil_reflex(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns, std::string &note)
{
	// the short form, [coil]: the rule off - its trigger no longer fires the coil, and what the rule
	// runs now (a held flipper) stops; its times stay for a short 0x40. The game takes every flipper,
	// sling and pop off so when a ball drains, at a tilt and when the game ends, and arms them again
	// with the whole rule when the next ball starts (King Kong 1.00: node 8's coils 0, 2, 3, 5, 6, 7
	// and node 9's 0 and 8 at each drain); a ball search takes a coil's rule off around its own pulse
	// of it, and King Kong its Kick Target's punchback while the game wants the ball. Not understood
	// before 2026-11-23: a game's flippers, slings and pops worked on after it ended
	if (len == 1 && data[0] < COILS_PER_NODE) {
		coil &c = m_coil[node][data[0]];
		if (c.from_rule) {
			c.phase1_end_ns = std::min(c.phase1_end_ns, now_ns);
			c.phase2_end_ns = std::min(c.phase2_end_ns, now_ns);
		}
		c.reflex = false;
		c.holding = false;
		c.trigger_was_active = false;
		c.from_rule = false;
		rule_inputs(node, now_ns);
		if (m_cfg.trace) note = "node bus: node " + std::to_string(node) + " coil " + std::to_string(data[0]) + " reflex off";
		return;
	}
	if (len < 27 || data[0] >= COILS_PER_NODE) {
		if (first_time("coil reflex " + std::to_string(len))) note = "node bus: node " + std::to_string(node) + " coil reflex not understood: " + bytes_hex(data, len, 40);
		return;
	}
	coil &c = m_coil[node][data[0]];
	const uint32_t switches = len >= 47 ? 21 : 17; // where the switch bytes start (see above)
	for (uint32_t k = 0; k < 3; k++) c.trigger[k] = data[switches + 2 + k];
	// Spike 2's switch bytes 8 and 9 fire the coil too (pinnode 1.33.0 and 1.41.0 in the bench,
	// 2026-12-18): D&D 1.11 arms its cube magnet so, at a game's start on the Right Loop (42 in byte
	// 8) - before, that rule never fired
	c.trigger[3] = switches == 21 ? data[switches + 8] : 0;
	c.trigger[4] = switches == 21 ? data[switches + 9] : 0;
	c.eos = data[switches + 5];
	c.stop = data[switches + 6];
	c.reflex = std::any_of(std::begin(c.trigger), std::end(c.trigger), [](uint8_t t) { return (t & REFLEX_USED) != 0; });
	c.reflex_power1 = data[1];
	c.reflex_power2 = data[4];
	c.reflex_pulse_ms = ticks_ms(data + 2);
	c.reflex_hold_ms = ticks_ms(data + 5);
	c.reflex_holdoff_ms = ticks_ms(data + 11);
	// a flipper's mark (byte 44 or 46, see above), or no second time: the hold lasts while the trigger
	// does. Spike 1's shorter rule keeps that reading for all
	c.hold_while_active = switches != 21 || !c.reflex_hold_ms || (len > 44 && data[44]) || (len > 46 && data[46]);
	// the end-of-stroke switch's part (the board's firmware, see above): byte 45's time, byte 44's re-pulses
	c.eos_tail_ms = switches == 21 && len > 45 ? uint32_t(data[45]) * 1000u / NODE_TICK_HZ : 0;
	c.repulses = switches == 21 && len > 44 ? data[44] : 0;
	c.eos_was_active = reflex_switch_active(node, c.eos);
	c.trigger_was_active = c.reflex && reflex_triggered(node, c);
	if (!c.reflex) c.holding = false;
	// the inputs the rule drives (released first, should the rule name others now)
	c.from_rule = false;
	rule_inputs(node, now_ns);
	c.fired_input = switches == 21 && len > 33 ? data[33] : 0;
	c.locked_input = switches == 21 && len > 34 ? data[34] : 0;
	if (m_cfg.trace) {
		std::string on;
		for (uint8_t t : c.trigger) if (t & REFLEX_USED) on += (on.empty() ? " reflex on switch " : " or ") + std::to_string(t & REFLEX_POSITION);
		note = "node bus: node " + std::to_string(node) + " coil " + std::to_string(data[0]) + (c.reflex ? on : " reflex off") + " " + bytes_hex(data, len, 64);
	}
}

// The board reads its inputs as they are on the wire: a closed switch 0, an active-high one 1
bool spike2_devices::reflex_switch_active(uint8_t node, uint8_t sw) const
{
	if (!(sw & REFLEX_USED)) return false;
	const uint8_t p = sw & REFLEX_POSITION;
	const bool wire = switch_closed(node, p) == switch_active_high(node, p);
	return wire == ((sw & REFLEX_INVERT) != 0);
}

bool spike2_devices::reflex_triggered(uint8_t node, const coil &c) const
{
	for (uint8_t t : c.trigger) if (reflex_switch_active(node, t)) return true;
	return false;
}

void spike2_devices::run_reflexes(uint8_t node, uint64_t now_ns)
{
	motor_watch(node, now_ns);
	for (coil &c : m_coil[node]) {
		// a run ends at its stop input, however it started
		if (now_ns < c.phase2_end_ns && reflex_switch_active(node, c.stop)) {
			c.phase1_end_ns = std::min(c.phase1_end_ns, now_ns);
			c.phase2_end_ns = now_ns;
			c.holding = false;
		}
		if (!c.reflex) continue;
		// As Deadpool's node board runs its rules (pinnode 1.33.0, its own code run in our bench,
		// 2026-12-07): a trigger closing fires the coil at once; the lockout runs from the fire, and a
		// trigger that moves in it (closes or opens) starts it again, with no fire - a lockout of 0,
		// every flipper's, locks nothing out. Before 2026-12-07 the lockout ran from the pulse's end
		// and a press in it was lost while held: a flipper tapped again within 40 ms of its last fire
		// stayed down until its button was let go and pressed once more
		const bool active = reflex_triggered(node, c);
		const uint64_t lockout_ns = uint64_t(c.reflex_holdoff_ms) * 1000000;
		if (active != c.trigger_was_active && now_ns < c.holdoff_end_ns) {
			c.holdoff_end_ns = now_ns + lockout_ns;
		} else if (active && !c.trigger_was_active) {
			c.from_rule = true;
			c.check_pulse = false;
			c.power1 = c.reflex_power1;
			c.power2 = c.reflex_power2;
			c.phase1_end_ns = now_ns + uint64_t(c.reflex_pulse_ms) * 1000000;
			c.holding = c.reflex_power2 && c.hold_while_active;
			c.phase2_end_ns = c.reflex_power2 && !c.hold_while_active ? c.phase1_end_ns + uint64_t(c.reflex_hold_ms) * 1000000 : 0;
			c.holdoff_end_ns = now_ns + lockout_ns;
			c.repulses_left = c.repulses;
			c.eos_min_end_ns = now_ns + uint64_t(c.reflex_hold_ms) * 1000000;
			c.eos_cut_ns = 0;
		}
		// a held rule's trigger let go: the coil stops at once, mid-pulse too (a rule that does not
		// hold runs its times out)
		if (!active && c.trigger_was_active && c.holding) {
			c.holding = false;
			c.phase1_end_ns = std::min(c.phase1_end_ns, now_ns);
			c.eos_cut_ns = 0;
		}
		// the end-of-stroke switch of a held rule (rests closed, opens at the top of the stroke): its
		// opening ends the pulse within the rule's byte 45 time, but no sooner than time 2 after the
		// fire (Deadpool's flippers: 40 ms, 32, 5 - the pulse ends 37-40 ms in); closing again before
		// that undoes it. Closing in the hold - the flipper knocked back - fires the pulse again, up to
		// byte 44 times a fire. Before 2026-12-07 its closing cut the pulse; tables leave it open
		const bool eos = reflex_switch_active(node, c.eos);
		if (eos != c.eos_was_active && c.holding && c.eos_tail_ms) {
			if (!eos) {
				if (now_ns < c.phase1_end_ns && !c.eos_cut_ns) {
					c.eos_cut_ns = std::max(now_ns, c.eos_min_end_ns);
					c.uncut_end_ns = c.phase1_end_ns;
					c.phase1_end_ns = std::min(c.phase1_end_ns, c.eos_cut_ns + uint64_t(c.eos_tail_ms) * 1000000);
				}
			} else {
				if (c.eos_cut_ns && now_ns < c.eos_cut_ns) c.phase1_end_ns = c.uncut_end_ns;
				c.eos_cut_ns = 0;
				if (now_ns >= c.phase1_end_ns && c.repulses_left) {
					c.repulses_left--;
					c.phase1_end_ns = now_ns + uint64_t(c.reflex_pulse_ms) * 1000000;
					c.eos_min_end_ns = now_ns;
				}
			}
		}
		c.eos_was_active = eos;
		c.trigger_was_active = active;
	}
}

// The inputs the rules drive, at the levels the board drives them on the wire. Its own code
// (pinnode-LPC1313 1.33.0, Deadpool's, and 1.41.0, D&D 1.11's: the 0x41 handler and the per-tick
// driver service run in our bench, the 0x11 report read back, 2026-12-18):
// - "fired" (byte 33) reads 1 from the rule's arming on, and 0 from a fire by the rule's trigger until
//   the coil's run ends: its pulse and its second power, timed or held while the trigger is. The CPU
//   firing the coil itself (0x40, short or whole) or taking the rule off ends it at once; a run the
//   CPU starts never drives it (from_rule)
// - "locked out" (byte 34) reads 1 from such a fire until the lockout has run, 0 after it
// Bit 0x80 of either byte changes nothing; 0x40 marks it used. The games' switch tables say which
// change they act on: D&D 1.11 on Magnet Virtual CB reading 0, the run's start - its cube magnet's
// own hold comes 60 ticks later, inside the rule's 1.6 s second power after its 0.9 s pulse - and
// King Kong, Godzilla, Jurassic Park, Avengers and JAWS on their Fired Virtual inputs reading 1, the
// run's end. Before 2026-12-18 the level went with bit 0x80, so D&D's hold came a second after the
// rule had let go, and King Kong's (e6, e7) and Avengers' (e0) acted on the fire
void spike2_devices::rule_inputs(uint8_t node, uint64_t now_ns)
{
	for (const coil &c : m_coil[node & 127]) {
		const bool runs = c.from_rule && (now_ns < c.phase1_end_ns || c.holding || now_ns < c.phase2_end_ns);
		const bool locked = c.from_rule && now_ns < c.holdoff_end_ns;
		if (c.fired_input & REFLEX_USED) set_input_level(node, c.fired_input & REFLEX_POSITION, !runs, now_ns);
		if (c.locked_input & REFLEX_USED) set_input_level(node, c.locked_input & REFLEX_POSITION, locked, now_ns);
	}
}

// The angle sensor's sample as its inputs show it on the wire: bits 0-9 the angle, bit 10 Weak
uint16_t spike2_devices::angle_sample(uint8_t node) const
{
	const angle_sensor &a = m_angle[node & 127];
	uint16_t v = 0;
	for (uint8_t i = 0; i <= 10; i++) {
		const uint8_t p = uint8_t(a.base + i);
		if (switch_closed(node, p) == switch_active_high(node, p)) v = uint16_t(v | (1u << i));
	}
	return v;
}

// The board's threshold input: up once the wheel has turned past the threshold (either way, the
// short way round) from the angle it last reported; the next 0x61 puts it down
void spike2_devices::angle_watch(uint8_t node, uint64_t now_ns)
{
	const angle_sensor &a = m_angle[node & 127];
	if (!a.on) return;
	const uint16_t d = uint16_t(((angle_sample(node) & 0x3ff) - a.reported) & 0x3ff);
	if (std::min<uint16_t>(d, uint16_t(0x400 - d)) > a.threshold) set_input_level(node, uint8_t(a.base + 11), true, now_ns);
}

// ---------------------------------------------------------------- magnet sensor boards
//
// Metallica Remastered's coffin (node 10, magsensornode 520-1072-00): the board senses a ball on its
// magnet, grabs and holds it without the game, and answers on inputs of its own. 0x50 is
// [mode][grab ms, u16][detect retry][detect ignore][holding ignore]; the game's service page (Coffin
// Test) names what it sends and reads (REA: the modes it sends 0xb67c0, the status 0x13b8f8, the lock 0xb6588):
//   mode 0 Idle, 1 Detect, 3 Grab (a ball found is grabbed); 2 is sent with its own time (Coffin Magnet
//   Activate w/Cap.B. Hit), unnamed there - taken as grab at once, for that long, and keep what is there
//   input 0 a ball is at the magnet (the table's), 1 the grab succeeded, 2 and 3 the status' low and
//   high bit: 00 idle, 01 ready to detect, 10 grabbing (11: invalid to the game)
// After the grab success the game waits 93 of its ticks for the status to stay at grabbing, else no ball is
// locked: so the status is grabbing while the board holds the ball. Then it takes the coffin down (coil 24),
// and sends idle once that switch closes. The counts' units are the board's: a held ball gone for
// MAGNET_GONE_MS is gone (chosen)
namespace {
constexpr uint8_t MAGNET_IDLE = 0, MAGNET_DETECT = 1, MAGNET_HOLD = 2, MAGNET_GRAB = 3;
constexpr uint8_t MAGNET_IN_BALL = 0, MAGNET_IN_SUCCESS = 1, MAGNET_IN_LOW = 2, MAGNET_IN_HIGH = 3;
constexpr uint64_t MAGNET_GONE_MS = 250;
}

bool spike2_devices::magnet_fitted(uint8_t node) const
{
	const board *b = board_at(node);
	return b && b->firmware == "magsensornode";
}

void spike2_devices::magnet_set(uint8_t node, magnet::state is, uint64_t now_ns)
{
	magnet &g = m_magnet[node];
	g.is = is; // before its inputs: set_switch comes back through magnet_watch
	g.gone_ns = 0;
	auto set = [&](uint8_t input, bool on) { if (switch_closed(node, input) != on) set_switch(node, input, on, now_ns); };
	// the status first: the game takes the grab's success with the status it has then
	set(MAGNET_IN_LOW, is == magnet::state::ready);
	set(MAGNET_IN_HIGH, is == magnet::state::grabbing || is == magnet::state::holding);
	set(MAGNET_IN_SUCCESS, is == magnet::state::holding);
}

void spike2_devices::magnet_command(uint8_t node, const uint8_t *data, uint64_t now_ns)
{
	magnet &g = m_magnet[node];
	g.mode = data[0];
	g.grab_ms = uint32_t(data[1] | (data[2] << 8));
	const bool has = g.is == magnet::state::grabbing || g.is == magnet::state::holding;
	if (g.mode == MAGNET_HOLD && !has) {
		g.grab_end_ns = now_ns + uint64_t(g.grab_ms) * 1000000;
		magnet_set(node, magnet::state::grabbing, now_ns);
	} else if (g.mode == MAGNET_DETECT || (g.mode == MAGNET_GRAB && !has)) {
		magnet_set(node, magnet::state::ready, now_ns);
	} else if (g.mode != MAGNET_HOLD && g.mode != MAGNET_GRAB) {
		magnet_set(node, magnet::state::idle, now_ns);
	}
	magnet_watch(node, now_ns); // a ball may lie there already
}

void spike2_devices::magnet_watch(uint8_t node, uint64_t now_ns)
{
	magnet &g = m_magnet[node & 127];
	if (g.is == magnet::state::idle) return;
	const bool ball = switch_closed(node, MAGNET_IN_BALL);
	switch (g.is) {
	case magnet::state::ready:
		if (!ball || g.mode == MAGNET_DETECT) return;
		g.grab_end_ns = now_ns + uint64_t(g.grab_ms) * 1000000;
		magnet_set(node, magnet::state::grabbing, now_ns);
		return;
	case magnet::state::grabbing:
		if (now_ns >= g.grab_end_ns) magnet_set(node, ball ? magnet::state::holding : magnet::state::ready, now_ns);
		return;
	case magnet::state::holding:
		if (ball) g.gone_ns = 0;
		else if (!g.gone_ns) g.gone_ns = now_ns;
		else if (now_ns >= g.gone_ns + MAGNET_GONE_MS * 1000000) magnet_set(node, magnet::state::ready, now_ns);
		return;
	default:
		return;
	}
}

int spike2_devices::magnet_level(uint8_t node) const
{
	const magnet &g = m_magnet[node & 127];
	if (g.is == magnet::state::idle || !m_node_power) return 0;
	return g.is == magnet::state::ready || !high_voltage() ? 1 : 2; // no 48 V with the coin door open
}

void spike2_devices::set_input_level(uint8_t node, uint8_t input, bool level, uint64_t now_ns)
{
	const bool closed = level == switch_active_high(node, input); // the wire reads 0 for a closed switch, 1 for an active-high one
	if (switch_closed(node, input) == closed) return;
	set_switch(node, input, closed, now_ns);
	// SPIKE2_NODECMDS with 41 (the rules) logs these too
	static const bool trace = [] { const char *v = std::getenv("SPIKE2_NODECMDS"); return v && std::strstr(v, "41"); }();
	if (trace)
		for (const auto &sw : m_switches)
			if (sw.node == node && sw.position == input)
				log("node bus: " + std::to_string(now_ns / 1000000) + " ms: " + sw.name + " " + (level ? "1" : "0"));
}

uint8_t spike2_devices::coil_level(uint8_t node, uint8_t position, uint64_t now_ns) const
{
	if (node > 127 || position >= COILS_PER_NODE || (m_coil_mask[node] >> position) & 1) return 0;
	if (!m_node_power || !high_voltage()) return 0; // no 48 V with the coin door open
	const coil &c = m_coil[node][position];
	if (c.check_pulse && !c.holding) return 0; // the driver check: no fire (Deadpool's boot check threw a ball out of the trough in VPX, 2026-10-13)
	if (now_ns < c.phase1_end_ns) return c.power1;
	if (c.holding || now_ns < c.phase2_end_ns) return c.power2;
	return 0;
}

// ---------------------------------------------------------------- LEDs
//
// Spike 1's NODEBUS_SetLEDMultiple2 packing (see spike1_devices.cpp, led_update()). Spike 2 adds a
// bank form for boards past 96 channels (the optional toppers and cabinet strips: Stranger Things'
// 216, Bond 60th's 315): with the B field (bits 2-4) 0x10, a byte [bank << 5 | the B field]
// comes first, and the update reaches channels bank x 96 on. No title here sends 0x10 otherwise
// (all twelve, optional boards fitted, 2026-11-13). (Found by PAD, Pinball Asset Decryptor, MIT,
// (c) 2026 David Vanderburgh; seen in our harness: the frames' lengths add up only so.)
bool spike2_devices::led_update(uint8_t node, uint8_t cmd, const uint8_t *data, uint32_t len, uint64_t now_ns)
{
	const uint8_t list = cmd & 0x20, levels = cmd & 0x03;
	uint8_t times = cmd & 0x1c;
	uint32_t p = 0;
	auto next = [&](uint8_t &v) { if (p >= len) return false; v = data[p++]; return true; };
	uint32_t base = 0;
	if (times == 0x10) {
		uint8_t bank = 0;
		if (!next(bank)) return false;
		base = uint32_t(bank >> 5) * LED_CHANNELS;
		times = bank & 0x1c;
	}
	uint8_t index[LED_CHANNELS];
	uint32_t count = 0;
	uint8_t b = 0;
	if (!next(b)) return false;
	const bool bitmap = (b & 0x80) != 0;
	if (bitmap) {
		const uint8_t fill = (b & 0x40) ? 0xff : 0x00, present = b & 0x3f;
		uint8_t range = 0, upper_bits = 0xff;
		if (!next(range) || (list && !next(upper_bits))) return false;
		const uint32_t first = range >> 4, last = range & 15;
		if (last < first || last >= LED_CHANNELS / 8) return false;
		const uint32_t span = last - first + 1;
		for (uint32_t k = 0; k < span; k++) {
			bool here;
			if (span <= 8) here = k == 0 || k == span - 1 || ((present >> (k - 1)) & 1);
			else here = k <= 3 ? ((present >> k) & 1) : ((upper_bits >> (k - 4)) & 1);
			uint8_t bits = fill;
			if (here && !next(bits)) return false;
			for (uint32_t i = 0; i < 8; i++)
				if ((bits >> i) & 1) index[count++] = uint8_t((first + k) * 8 + i);
		}
	} else if (list) {
		index[count++] = b;
		do {
			if (!next(b) || count >= LED_CHANNELS) return false;
			index[count++] = b & 0x7f;
		} while (!(b & 0x80));
	} else {
		index[count++] = b;
	}
	uint8_t select[LED_CHANNELS / 8] = {};
	if (bitmap && (times & 0x08))
		for (uint32_t i = 0; i < (count + 7) / 8; i++) if (!next(select[i])) return false;
	uint8_t level[LED_CHANNELS];
	for (uint32_t i = 0; i < count; i++) {
		if (levels == 2) { if (!next(level[i])) return false; }
		else if (levels == 3) { if (i == 0 && !next(level[0])) return false; level[i] = level[0]; }
		else level[i] = levels ? 0xff : 0x00;
	}
	uint8_t time[LED_CHANNELS];
	if (!times) { for (uint32_t i = 0; i < count; i++) if (!next(time[i])) return false; }
	else {
		uint8_t common = 0, second = 0;
		if ((times & 0x10) && !next(common)) return false;
		if ((times & 0x0c) == 0x08 && !next(second)) return false;
		for (uint32_t i = 0; i < count; i++) {
			time[i] = common;
			if (!((select[i >> 3] >> (i & 7)) & 1)) continue;
			if ((times & 0x0c) == 0x08) time[i] = second;
			else if ((times & 0x0c) == 0x0c && !next(time[i])) return false;
		}
	}
	if (p != len) return false;
	for (uint32_t i = 0; i < count; i++)
		if (index[i] < LED_CHANNELS) led_set(node, uint16_t(base + index[i]), level[i], time[i], now_ns);
	return true;
}

// Spike 1's older form (see spike1_devices.cpp, led_update_run()), which Spike 2 keeps for runs:
// [first channel, u16][fade time][a level per channel], or [0xff][fade time][level] per channel
bool spike2_devices::led_update_run(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns)
{
	if (len < 4) return false;
	const uint32_t first = data[0] | (uint32_t(data[1]) << 8);
	data += 2;
	len -= 2;
	const bool pairs = data[0] == 0xff;
	if (pairs && (len - 1) % 2) return false;
	const uint32_t count = pairs ? (len - 1) / 2 : len - 1;
	if (first + count > LED_CHANNELS) return false;
	for (uint32_t i = 0; i < count; i++)
		led_set(node, uint8_t(first + i), pairs ? data[2 + 2 * i] : data[1 + i], pairs ? data[1 + 2 * i] : data[0], now_ns);
	return true;
}

void spike2_devices::led_set(uint8_t node, uint16_t position, uint8_t level, uint8_t fade, uint64_t now_ns)
{
	if (position >= LED_BANKS * LED_CHANNELS) return;
	led_channel &c = m_led[(size_t(node & 127) * LED_BANKS) * LED_CHANNELS + position];
	c.from = c.at(now_ns);
	c.to = level;
	c.start_ns = now_ns;
	c.end_ns = fade > 1 ? now_ns + fade * LED_FADE_UNIT_NS : now_ns;
}

uint8_t spike2_devices::led_channel::at(uint64_t now_ns) const
{
	if (now_ns >= end_ns) return to;
	if (now_ns <= start_ns) return from;
	return uint8_t(from + (int64_t(to) - from) * int64_t(now_ns - start_ns) / int64_t(end_ns - start_ns));
}

bool spike2_devices::board_answers(uint8_t node) const
{
	return !node || std::find(m_nb_nodes.begin(), m_nb_nodes.end(), node) != m_nb_nodes.end();
}

uint8_t spike2_devices::led_level(uint8_t node, uint16_t position, uint64_t now_ns) const
{
	if (node > 127 || position >= LED_BANKS * LED_CHANNELS) return 0;
	const led_channel &c = m_led[(size_t(node) * LED_BANKS) * LED_CHANNELS + position];
	if (node && !m_node_power) return 0;
	if (c.motor) return c.motor_level;
	if (position < LED_CHANNELS && ((m_led_mask[node][position >> 3] >> (position & 7)) & 1)) return 0;
	return c.at(now_ns);
}
