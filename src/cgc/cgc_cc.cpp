// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - Cactus Canyon's Z5 board. See cgc_cc.h
//
// The pins and the protocol are those `pin` 1.15 (unstripped: the names below are its own) drives:
// z5_gpio_powerup and z5_gpio_xfer for the GPIO, z5_spi_setup, z5_spix, z5_spi_packet_xfer and
// z5_io_gameloop for the PIC, z5_fram_powerup and z5_fram_gameloop for the FRAM.

#include "cgc_cc.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {

std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof(b), "0x%x", v); return b; }

std::string bytes_hex(const uint8_t *p, int n)
{
	std::string s;
	char b[4];
	for (int i = 0; i < n; i++) { std::snprintf(b, sizeof(b), "%02x", p[i]); s += b; if (i + 1 < n) s += ' '; }
	return s;
}

constexpr uint32_t GPIO_PHYS[4] = { 0x44e07000, 0x4804c000, 0x481ac000, 0x481ae000 };
constexpr uint32_t MCSPI0_PHYS = 0x48030000;

// GPIO registers
constexpr uint32_t GPIO_OE = 0x134, GPIO_DATAIN = 0x138, GPIO_DATAOUT = 0x13c, GPIO_CLEARDATAOUT = 0x190, GPIO_SETDATAOUT = 0x194;
// McSPI registers (channel 0)
constexpr uint32_t MCSPI_SYSSTATUS = 0x114, MCSPI_CH0CONF = 0x12c, MCSPI_CH0STAT = 0x130, MCSPI_CH0CTRL = 0x134,
	MCSPI_TX0 = 0x138, MCSPI_RX0 = 0x13c;
constexpr uint32_t CH0CONF_FORCE = 1u << 20;

// The cape's pins (GPIO numbers, bank * 32 + bit), from the program's pin table (0x1d5ec0 in 1.15)
constexpr int BUS_LATCH[2] = { 66, 67 };  // a rising edge latches the bus into output byte 0 / 1
constexpr int BUS_READ[2] = { 69, 68 };   // low: input byte 0 / 1 on the bus
constexpr int BUS_OUT[8] = { 60, 50, 48, 51, 112, 115, 49, 20 }; // the program's byte, bit 0 first
constexpr int BUS_IN[8] = { 22, 23, 26, 27, 44, 45, 46, 47 };   // the cabinet's byte, bit 0 first
constexpr int SPI_SELECT = 7;             // the SPI bus's device: high the FRAM, low the PIC

// What the PIC answers the program's queries with (command 0x30, query 0xe1-0xe7): e1 its version
// (shown as V<hi>.<lo>), e2-e6 its build date and time (each shown as %02d), e7 a build code
uint8_t pic_query_answer(uint8_t query)
{
	switch (query) {
	case 0xe1: return 0x14;
	case 0xe2: return 15;
	case 0xe3: return 3;
	case 0xe4: return 17;
	case 0xe5: return 12;
	case 0xe6: return 0;
	case 0xe7: return 0;
	}
	return 0;
}

} // anonymous namespace

// ---------------------------------------------------------------- /dev/mem

bool cgc_cc::wants_mmio(uint64_t phys) const
{
	if (phys == MCSPI0_PHYS) return true;
	for (uint32_t p : GPIO_PHYS) if (phys == p) return true;
	return false;
}

void cgc_cc::mmio_mapped(uint64_t phys, uint32_t addr, uint32_t len)
{
	(void)len;
	if (phys == MCSPI0_PHYS) {
		m_spi_addr = addr;
		m_spi_regs[MCSPI_SYSSTATUS / 4] = 1; // RESETDONE
		log("cc: McSPI0 mapped at " + hex(addr));
		return;
	}
	for (int b = 0; b < 4; b++)
		if (phys == GPIO_PHYS[b]) {
			m_gpio[b].addr = addr;
			log("cc: GPIO bank " + std::to_string(b) + " (" + hex(GPIO_PHYS[b]) + ") mapped at " + hex(addr));
		}
}

bool cgc_cc::mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value)
{
	const uint32_t page = addr & ~0xfffu, reg = addr & 0xffc;
	if (m_spi_addr && page == m_spi_addr) {
		if (write) {
			if (reg == MCSPI_TX0) { m_spi_rx = spi_exchange(uint8_t(value)); return true; }
			if (reg == MCSPI_CH0CTRL) {
				const bool enabled = value & 1;
				if (enabled && !m_spi_enabled) { m_pic_index = 0; pic_prepare(); }
				if (!enabled && m_spi_enabled && m_pic_index) m_pic_index = 0; // a packet cut short
				m_spi_enabled = enabled;
			}
			if (reg == MCSPI_CH0CONF) {
				const bool forced = value & CH0CONF_FORCE;
				if (forced && !m_spi_forced && pin(SPI_SELECT)) { m_fram_index = 0; m_fram_cmd = 0; }
				// a write ends with its chip select, and takes the write enable with it, as on the chip
				if (!forced && m_spi_forced && pin(SPI_SELECT) && m_fram_cmd == 0x02) m_fram_wel = false;
				m_spi_forced = forced;
			}
			m_spi_regs[reg / 4] = value;
			return true;
		}
		if (reg == MCSPI_CH0STAT) value = 0x7;      // EOT, TXS, RXS: each byte is done at once
		else if (reg == MCSPI_RX0) value = m_spi_rx;
		else value = m_spi_regs[reg / 4];
		if (size < 4) value >>= 8 * (addr & 3);
		return true;
	}
	for (int b = 0; b < 4; b++) {
		gpio_bank &g = m_gpio[b];
		if (!g.addr || page != g.addr) continue;
		if (write) {
			const uint32_t before = g.dataout;
			if (reg == GPIO_DATAOUT) g.dataout = value;
			else if (reg == GPIO_SETDATAOUT) g.dataout |= value;
			else if (reg == GPIO_CLEARDATAOUT) g.dataout &= ~value;
			else if (reg == GPIO_OE) g.oe = value;
			else g.regs[reg / 4] = value;
			if (g.dataout != before) gpio_changed(b, before);
			return true;
		}
		if (reg == GPIO_DATAIN) value = gpio_datain(b);
		else if (reg == GPIO_DATAOUT) value = g.dataout;
		else if (reg == GPIO_OE) value = g.oe;
		else value = g.regs[reg / 4];
		if (size < 4) value >>= 8 * (addr & 3);
		return true;
	}
	return false;
}

// ---------------------------------------------------------------- GPIO: the cabinet bus

uint8_t cgc_cc::bus_out() const
{
	uint8_t v = 0;
	for (int i = 0; i < 8; i++) if (pin(BUS_OUT[i])) v |= uint8_t(1u << i);
	return v;
}

void cgc_cc::gpio_changed(int bank, uint32_t before)
{
	// the AUX J8 outputs (z5_gpio_set_aux_J8): GPIO 65, 30, 31, 61 for its bits 0-3
	static constexpr int AUX[4] = { 65, 30, 31, 61 };
	for (int k = 0; k < 4; k++) {
		const uint32_t mask = 1u << (AUX[k] & 31);
		if ((AUX[k] >> 5) == bank && ((before ^ m_gpio[bank].dataout) & mask) && m_aux_logged++ < 100)
			log("cc aux J8: bit " + std::to_string(k) + " (GPIO " + std::to_string(AUX[k]) + ") " + ((m_gpio[bank].dataout & mask) ? "on" : "off") + " (packet " + std::to_string(m_pic_packets) + ")");
	}
	for (int k = 0; k < 2; k++) {
		const int p = BUS_LATCH[k];
		if ((p >> 5) != bank) continue;
		const uint32_t mask = 1u << (p & 31);
		if (!(before & mask) && (m_gpio[bank].dataout & mask)) m_cab_out[k] = bus_out();
	}
}

// DATAIN: an output reads back what it drives; an input is pulled up, but for the bus's pins while
// the program enables one of the cabinet's bytes onto it
uint32_t cgc_cc::gpio_datain(int bank) const
{
	const gpio_bank &g = m_gpio[bank];
	uint32_t v = (g.dataout & ~g.oe) | g.oe;
	uint8_t bus = 0xff;
	bool driven = false;
	for (int k = 0; k < 2; k++)
		if (!pin(BUS_READ[k])) { bus &= uint8_t(~(m_cab_closed >> (8 * k))); driven = true; }
	if (driven) {
		for (int i = 0; i < 8; i++) {
			if ((BUS_IN[i] >> 5) != bank) continue;
			const uint32_t mask = 1u << (BUS_IN[i] & 31);
			if ((bus >> i) & 1) v |= mask; else v &= ~mask;
		}
		const_cast<cgc_cc *>(this)->m_cab_reads++;
	}
	return v;
}

// ---------------------------------------------------------------- the SPI bus

uint8_t cgc_cc::spi_exchange(uint8_t tx)
{
	if (pin(SPI_SELECT)) return fram_byte(tx);
	// the PIC: one byte of the packet each time
	if (m_pic_index >= PIC_PACKET) { m_pic_index = 0; pic_prepare(); }
	const uint8_t rx = m_pic_reply[m_pic_index];
	m_pic_rx[m_pic_index++] = tx;
	if (m_pic_index == PIC_PACKET) pic_packet();
	return rx;
}

// The PIC's answer, clocked out as the next packet comes in: 'C' at the second place
void cgc_cc::pic_prepare()
{
	uint8_t d[12] = {};
	std::memcpy(d + 1, m_pic_switches, 8);
	d[9] = m_pic_query;
	d[10] = m_pic_answer;
	// a byte from the UART each time: the six switches of one group, the groups in turn
	m_uart_group ^= 1;
	d[0] = 0x80;
	d[11] = uint8_t(((m_uart_group + 1) << 6) | ((m_uart_closed >> (6 * m_uart_group)) & 0x3f));
	std::memset(m_pic_reply, 0, sizeof(m_pic_reply));
	m_pic_reply[1] = 'C';
	uint8_t sum = 'C';
	for (int i = 0; i < 12; i++) { m_pic_reply[2 + i] = d[i]; sum = uint8_t(sum + d[i]); }
	m_pic_reply[14] = sum;
	m_pic_reply[15] = m_ccp_status; // the copy-protection answer to the packet before
}

void cgc_cc::pic_packet()
{
	m_pic_packets++;
	uint8_t sum = 1;
	for (int i = 0; i < PIC_PACKET - 1; i++) sum = uint8_t(sum + m_pic_rx[i]);
	if (m_pic_rx[0] != 0x13 || sum != m_pic_rx[PIC_PACKET - 1]) {
		if (m_pic_bad++ < 8) log("cc pic: unexpected packet " + bytes_hex(m_pic_rx, PIC_PACKET));
		return;
	}
	if (m_pic_packets <= 2 || std::memcmp(m_pic_last, m_pic_rx, PIC_PACKET - 1)) {
		if (m_pic_packets <= 64) log("cc pic: packet " + std::to_string(m_pic_packets) + ": " + bytes_hex(m_pic_rx, PIC_PACKET));
	}
	std::memcpy(m_pic_last, m_pic_rx, PIC_PACKET);
	track_outputs();
	ccp_answer(m_pic_rx);
	// the command channel (bytes 15-16): each command's last argument
	if (m_pic_rx[15]) {
		const uint8_t cmd = m_pic_rx[15], arg = m_pic_rx[16];
		if ((cmd & 0xf0) == 0x40) { // the J118 RGB LED (z5_io_j118)
			m_j118[0] = uint8_t(cmd & 0x0f);
			m_j118[1] = uint8_t(arg >> 4);
			m_j118[2] = uint8_t(arg & 0x0f);
		}
		if (!m_cmd_seen[cmd] || m_cmd_arg[cmd] != arg) {
			if (m_cmd_logged++ < 300) log("cc pic: command " + hex(cmd) + " " + hex(arg) + " (packet " + std::to_string(m_pic_packets) + ")");
			m_cmd_seen[cmd] = 1;
			m_cmd_arg[cmd] = arg;
		}
	}
	// a query (command 0x30 in byte 15, the query in 16): answered in the packets that follow
	if (m_pic_rx[15] == 0x30 && m_pic_rx[16] >= 0xe1 && m_pic_rx[16] <= 0xe7) {
		m_pic_query = m_pic_rx[16];
		m_pic_answer = pic_query_answer(m_pic_query);
	}
}

// The outputs as this packet and the cabinet bus's latches have them (z5_lamp_stuff, z5_flash_stuff,
// z5_flipper_stuff, z5_pfpwm_stuff, z5_sol_stuff fill them, a set bit driving the output). Byte 3's
// bit 2 is lamp 34's place, which the program uses for its copy-protection flag (no lamp is wired
// there)
void cgc_cc::track_outputs()
{
	const uint8_t *p = m_pic_last;
	auto bit = [](uint8_t b, int n) { return uint32_t((b >> n) & 1); };
	auto push = [&](int n, uint32_t on) { m_history[n] = (m_history[n] << 1) | on; };
	for (int k = 0; k < 16; k++) push(OUT_LAMP + k, bit(m_cab_out[k >> 3], k & 7));
	for (int k = 16; k < 80; k++) push(OUT_LAMP + k, bit(p[1 + ((k - 16) >> 3)], k & 7));
	for (int n = 0; n < 16; n++) push(OUT_FLASH + n, bit(p[9 + (n >> 3)], n & 7));
	for (int n = 0; n < 4; n++) push(OUT_FLIP + n, bit(p[11], n));
	for (int n = 0; n < 4; n++) push(OUT_PWM + n, bit(p[11], 4 + n));
	for (int n = 0; n < 24; n++) push(OUT_SOL + n, bit(p[12 + (n >> 3)], n & 7));
	push(OUT_J8 + 0, pin(65));
	push(OUT_J8 + 1, pin(30));
	push(OUT_J8 + 2, pin(31));
	// the RGB commands (z5_rgb_stuff): [fade speed, channel, level], a channel sent when it changes
	// and each once a second; an unused slot is three zeros (the speed is never 0)
	for (int g = 0; g < 2; g++) {
		const uint8_t speed = p[17 + 3 * g], ch = p[18 + 3 * g], level = p[19 + 3 * g];
		if (!speed || ch >= RGB_CHANNELS) continue;
		if (m_rgb_commands++ < 64 && (m_rgb[ch] != level || m_rgb2[ch] != speed))
			log("cc rgb: channel " + std::to_string(ch) + " = " + std::to_string(level) + " (fade " + std::to_string(speed) + ")");
		m_rgb[ch] = level;
		m_rgb2[ch] = speed;
	}
}

// The PIC's copy-protection answer, as the program computes what it expects (z5_cp_prepare_byte, in
// 1.15 at 0xc0fbc; CCP_SPI feeds it each packet, CCP_PIC checks the answer one packet later). From the
// packet's bytes 1-8 (b), its checksum (c), whether b is the same as the packet before's and for how
// many packets (k), and how many of b are 0 (z): with the key table T (four 256-byte tables, then the
// substitution box S at 0x400), t(i) = T[0x100 * min(z, 3) + i] (T[i] when z is 0),
//   x = S[S[S[t(k) ^ b1] ^ c] ^ b6]; x = rol3(S[b3 ^ x]) ^ b5
//   y = S[S[S[t(x) ^ b7] ^ b4] ^ b6]; answer = S[S[rol5(y) ^ b2] ^ b8]
// The table is the program's own, read from its memory: 1.15 keeps it at 0xd3ae8. Without it (the
// table is not where 1.15 has it) the answers stay 0, which the program counts as misses and nothing
// more
namespace {
// where each version keeps it (the same table in all): 1.15, 1.1.6, 1.1.7
constexpr uint32_t CCP_KEYS[] = { 0xd3ae8, 0x144dfc, 0x10aad8 };
constexpr uint32_t CCP_KEY_SIZE = 0x500;
}

void cgc_cc::ccp_answer(const uint8_t *p)
{
	if (!m_ccp_tried) {
		m_ccp_tried = true;
		for (const uint32_t at : CCP_KEYS) {
			std::vector<uint8_t> key(CCP_KEY_SIZE);
			bool box = m_read && m_read(at, key.data(), CCP_KEY_SIZE);
			if (box) { // its last 256 bytes must be a permutation
				uint8_t seen[256] = {};
				for (int i = 0; i < 256; i++) seen[key[0x400 + i]]++;
				for (int i = 0; i < 256; i++) if (seen[i] != 1) box = false;
			}
			if (box) { m_ccp_key = std::move(key); log("cc pic: copy-protection key table at " + hex(at)); break; }
		}
		if (m_ccp_key.empty()) log("cc pic: no copy-protection key table where 1.15, 1.1.6 or 1.1.7 keep it: the PIC's answers stay 0");
	}
	if (m_ccp_key.empty()) return;
	const uint8_t *b = p + 1, c = p[23];
	bool same = true;
	int zeros = 0;
	for (int i = 0; i < 8; i++) { if (b[i] != m_ccp_prev[i]) same = false; if (!b[i]) zeros++; }
	std::memcpy(m_ccp_prev, b, 8);
	m_ccp_repeat = same ? uint8_t(m_ccp_repeat + 1) : 0;
	const uint8_t *T = m_ccp_key.data(), *S = T + 0x400;
	auto t = [&](int i) { return T[0x100 * std::min(zeros, 3) + (i & 0xff)]; };
	auto rol = [](uint8_t v, int n) { return uint8_t((v << n) | (v >> (8 - n))); };
	uint8_t x = S[uint8_t(S[uint8_t(S[uint8_t(t(m_ccp_repeat) ^ b[0])] ^ c)] ^ b[5])];
	x = uint8_t(rol(S[uint8_t(b[2] ^ x)], 3) ^ b[4]);
	uint8_t y = S[uint8_t(S[uint8_t(S[uint8_t(t(x) ^ b[6])] ^ b[3])] ^ b[5])];
	m_ccp_status = S[uint8_t(S[uint8_t(rol(y, 5) ^ b[1])] ^ b[7])];
	m_ccp_answers++;
}

// The FRAM: a command a chip select
uint8_t cgc_cc::fram_byte(uint8_t tx)
{
	const int i = m_fram_index++;
	if (i == 0) {
		m_fram_cmd = tx;
		if (tx == 0x06) m_fram_wel = true;
		else if (tx == 0x04) m_fram_wel = false;
		return 0;
	}
	switch (m_fram_cmd) {
	case 0x05: return m_fram_wel ? 0x02 : 0x00; // RDSR
	case 0x03:                                  // READ
	case 0x02:                                  // WRITE
		if (i == 1) { m_fram_addr = uint16_t(tx << 8); return 0; }
		if (i == 2) { m_fram_addr = uint16_t(m_fram_addr | tx); return 0; }
		{
			const uint16_t a = uint16_t(m_fram_addr & (FRAM_SIZE - 1));
			m_fram_addr++;
			if (m_fram_cmd == 0x03) { m_fram_reads++; return m_fram[a]; }
			if (m_fram_wel) { m_fram[a] = tx; m_fram_writes++; }
			return 0;
		}
	}
	return 0;
}

// ---------------------------------------------------------------- switches

void cgc_cc::set_switch(int n, bool closed)
{
	if (n >= 0 && n < 16) {
		if (closed) m_cab_closed |= uint16_t(1u << n); else m_cab_closed &= uint16_t(~(1u << n));
	} else if (n >= 16 && n < 80) {
		const int b = n - 16;
		if (closed) m_pic_switches[b >> 3] &= uint8_t(~(1u << (b & 7))); else m_pic_switches[b >> 3] |= uint8_t(1u << (b & 7));
	} else if (n >= 80 && n < SWITCHES) {
		if (closed) m_uart_closed |= uint16_t(1u << (n - 80)); else m_uart_closed &= uint16_t(~(1u << (n - 80)));
		if (n == SALOON_SPINNER && closed) m_spinner_seen = true; // a spin between two answers still counts
	}
}

bool cgc_cc::switch_closed(int n) const
{
	if (n >= 0 && n < 16) return (m_cab_closed >> n) & 1;
	if (n >= 16 && n < 80) { const int b = n - 16; return !((m_pic_switches[b >> 3] >> (b & 7)) & 1); }
	if (n >= 80 && n < SWITCHES) return (m_uart_closed >> (n - 80)) & 1;
	return false;
}

std::string cgc_cc::summary() const
{
	char b[256], s[160];
	std::snprintf(b, sizeof(b), "cc: pic packets %llu (%llu bad), fram reads %llu writes %llu, cabinet reads %llu; cabinet outputs %02x %02x",
		(unsigned long long)m_pic_packets, (unsigned long long)m_pic_bad, (unsigned long long)m_fram_reads, (unsigned long long)m_fram_writes,
		(unsigned long long)m_cab_reads, m_cab_out[0], m_cab_out[1]);
	std::snprintf(s, sizeof(s), "\ncc: saloon board reports %llu (%llu unreadable), door %u/255 status %u",
		(unsigned long long)m_saloon.reports, (unsigned long long)m_saloon.bad, m_saloon.position, m_saloon.status);
	return std::string(b) + s + "\ncc: last pic packet " + bytes_hex(m_pic_last, PIC_PACKET);
}

// The Saloon kit's board -------------------------------------------------------------------------

namespace {
// where each version keeps usbcp's tables, TX (16 rows of 25) and RX (16 of 16): 1.15, 1.1.6, 1.1.7
constexpr uint32_t USBCP_TABLES[][2] = { { 0xc23ac, 0xc22ac }, { 0x143438, 0x1435c8 }, { 0x1090c0, 0x109250 } };
constexpr uint32_t USBCP_TX_ROW = 25, USBCP_RX_ROW = 16;
// the door's travel either way, and a nudge of the motor (the service menu's MOTOR FWD / REV): the
// board's timing is not known, these are a model's
constexpr uint64_t DOOR_TRAVEL_NS = 350000000, DOOR_NUDGE_NS = 60000000;
constexpr uint8_t SALOON_FIRMWARE = 0x10; // shown as FIRMWARE V 1.0
enum : uint8_t { DOOR_UNKNOWN = 0, DOOR_CLOSED = 1, DOOR_OPENING = 2, DOOR_OPEN = 3, DOOR_CLOSING = 4 };

bool permutations(const std::vector<uint8_t> &t, uint32_t row)
{
	for (uint32_t r = 0; r < 16; r++) {
		uint8_t seen[32] = {};
		for (uint32_t i = 0; i < row; i++) if (t[r * row + i] >= row || seen[t[r * row + i]]++) return false;
	}
	return true;
}
}

bool cgc_cc::usbcp_tables()
{
	if (m_usbcp_tried) return !m_usbcp_tx.empty();
	m_usbcp_tried = true;
	for (const auto &at : USBCP_TABLES) {
		std::vector<uint8_t> tx(16 * USBCP_TX_ROW), rx(16 * USBCP_RX_ROW);
		if (!m_read || !m_read(at[0], tx.data(), uint32_t(tx.size())) || !m_read(at[1], rx.data(), uint32_t(rx.size()))) continue;
		if (!permutations(tx, USBCP_TX_ROW) || !permutations(rx, USBCP_RX_ROW)) continue;
		m_usbcp_tx = std::move(tx);
		m_usbcp_rx = std::move(rx);
		log("cc saloon: usbcp tables at " + hex(at[0]) + " and " + hex(at[1]));
		return true;
	}
	log("cc saloon: no usbcp tables where 1.15, 1.1.6 or 1.1.7 keep them: the board does not answer");
	return false;
}

void cgc_cc::door_move(uint64_t now_ns)
{
	const uint64_t dt = now_ns > m_door_ns ? now_ns - m_door_ns : 0;
	m_door_ns = now_ns;
	if (m_door_dir) m_door = std::min(1.0, std::max(0.0, m_door + m_door_dir * double(dt) / double(DOOR_TRAVEL_NS)));
	if ((m_door_dir > 0 && m_door >= 1.0) || (m_door_dir < 0 && m_door <= 0.0)) m_door_dir = 0; // at its stop
	if (m_nudge_until_ns && now_ns >= m_nudge_until_ns) { m_door_dir = 0; m_nudge_until_ns = 0; }
	m_saloon.position = uint8_t(m_door * 255.0 + 0.5);
}

uint8_t cgc_cc::door_status() const
{
	if (m_door_dir > 0) return DOOR_OPENING;
	if (m_door_dir < 0) return DOOR_CLOSING;
	return m_door >= 1.0 ? DOOR_OPEN : m_door <= 0.0 ? DOOR_CLOSED : DOOR_UNKNOWN;
}

// A report from the program: unscramble it (the row whose key byte, byte 12, picks it, and whose
// checksum holds), follow the door command and the lamps, and make the answer
int32_t cgc_cc::saloon_report(const uint8_t *report, uint32_t len, uint64_t now_ns)
{
	if (len < 64) return -22; // EINVAL
	if (!usbcp_tables()) return int32_t(len);
	m_saloon.present = true;
	uint8_t p[USBCP_TX_ROW] = {}, key = 0, mask = 0, sum = 0;
	bool ok = false;
	for (uint32_t r = 0; r < 16 && !ok; r++) {
		uint8_t t[USBCP_TX_ROW];
		for (uint32_t i = 0; i < USBCP_TX_ROW; i++) t[m_usbcp_tx[r * USBCP_TX_ROW + i]] = report[i];
		key = t[12];
		if (((key ^ (key >> 4)) & 15) != r) continue;
		mask = t[18]; // byte 18 goes out as 0
		for (uint32_t i = 0; i < USBCP_TX_ROW; i++) p[i] = i == 0 || i == 12 ? t[i] : uint8_t(t[i] ^ mask);
		uint8_t s = 0x13; // the checksum: bytes 0-23 as they were before the XOR, from 0x13
		for (uint32_t i = 0; i < 24; i++) s = uint8_t(s + p[i]);
		if (s == p[24]) { ok = true; sum = s; }
	}
	if (!ok) {
		if (m_saloon.bad++ < 4) log("cc saloon: a report that does not unscramble: " + bytes_hex(report, 25));
		return int32_t(len);
	}
	m_saloon.reports++;
	door_move(now_ns);
	const uint8_t cmd = p[16], dir = p[17];
	if (cmd && (cmd != m_saloon.command || cmd == 3) && m_door_logged++ < 200)
		log("cc saloon: door command " + std::to_string(cmd) + (cmd == 3 ? dir == 0x10 ? " (motor opening)" : " (motor closing)" : cmd == 1 ? " (open)" : " (close)") +
			" at status " + std::to_string(door_status()));
	if (cmd) m_saloon.command = cmd;
	if (cmd == 1 && m_door < 1.0) { m_door_dir = 1; m_nudge_until_ns = 0; }
	else if (cmd == 2 && m_door > 0.0) { m_door_dir = -1; m_nudge_until_ns = 0; }
	else if (cmd == 3 && (dir == 0x10 || dir == 0xf0)) { m_door_dir = dir == 0x10 ? 1 : -1; m_nudge_until_ns = now_ns + DOOR_NUDGE_NS; }
	door_move(now_ns);
	m_saloon.status = door_status();
	for (int i = 0; i < SALOON_LAMPS; i++) {
		const uint8_t v = p[2 + i];
		const uint32_t phase = uint32_t(m_saloon.reports % 64); // a pulse: 0-16-0 over 64 reports
		m_saloon.lamps[i] = v == 100 ? uint8_t((phase < 32 ? phase : 64 - phase) / 2) : std::min<uint8_t>(v, 16);
	}

	// the answer, unscrambled as the program reads it
	uint8_t a[64] = {};
	a[0] = 0x20;
	a[3] = SALOON_FIRMWARE;
	a[4] = 0;                       // the switches are at 16 + this
	a[7] = m_saloon.status;
	a[10] = 0x18;
	a[15] = 2;                      // the motor: OK
	a[16] = uint8_t((m_door >= 1.0 ? 1 : 0) | (m_door <= 0.0 ? 2 : 0) | (switch_closed(SALOON_SPINNER) || m_spinner_seen ? 4 : 0));
	m_spinner_seen = false;
	a[36] = p[1];                   // the report's sequence number
	uint8_t c = sum;
	for (int i = 0; i < 16; i++) c = uint8_t(c + a[i]);
	a[35] = c;
	// scrambled: bytes 1-15 XORed with the report's mask, the first 16 shuffled by the RX row its key picks
	const uint8_t *row = &m_usbcp_rx[USBCP_RX_ROW * ((key ^ (key >> 4)) & 15)];
	for (uint32_t i = 0; i < USBCP_RX_ROW; i++) m_saloon_answer[i] = uint8_t(a[row[i]] ^ (row[i] ? mask : 0));
	std::memcpy(m_saloon_answer + 16, a + 16, 48);
	m_saloon_ready = true;
	return int32_t(len);
}

int32_t cgc_cc::read(const std::string &path, uint8_t *dst, uint32_t len, uint64_t now_ns)
{
	(void)now_ns;
	if (path != SALOON_NODE || !m_saloon_ready) return 0; // nothing yet: the program reads without blocking
	const uint32_t n = std::min<uint32_t>(len, 64);
	std::memcpy(dst, m_saloon_answer, n);
	m_saloon_ready = false;
	return int32_t(n);
}

// hidraw's ioctls: the program asks the descriptor's size and the descriptor, the name, the
// physical path and the IDs, then sends feature reports
int32_t cgc_cc::ioctl(const std::string &path, uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note)
{
	if (path != SALOON_NODE || (req & 0xff00) != 0x4800) return -25; // ENOTTY
	const uint32_t size = (req >> 16) & 0x3fff;
	auto put = [&](const void *src, uint32_t n) { return m_write && m_write(arg, src, n) ? 0 : -14; };
	auto text = [&](const char *s) { const uint32_t n = std::min<uint32_t>(uint32_t(std::strlen(s)) + 1, size); return put(s, n) ? -14 : int32_t(n); };
	switch (req & 0xff) {
	case 0x01: { const uint32_t n = 0; return put(&n, 4); }                // HIDIOCGRDESCSIZE
	case 0x02: return 0;                                                    // HIDIOCGRDESC: empty
	case 0x03: {                                                            // HIDIOCGRAWINFO
		const uint8_t info[8] = { 3, 0, 0, 0, 0x13, 0x43, 0x24, 0x02 };   // BUS_USB, 4313:0224
		return put(info, 8);
	}
	case 0x04: return text("USB Saloon");                                  // HIDIOCGRAWNAME
	case 0x05: return text("usb-musb-hdrc.1-1/input0");                    // HIDIOCGRAWPHYS: the host port
	case 0x06: {                                                            // HIDIOCSFEATURE
		std::vector<uint8_t> r(size);
		if (!m_read || !m_read(arg, r.data(), size)) return -14;
		return saloon_report(r.data(), size, now_ns);
	}
	case 0x07: {                                                            // HIDIOCGFEATURE: nothing to say
		std::vector<uint8_t> r(size, 0);
		if (size && m_read) m_read(arg, r.data(), 1); // the report number stays
		return put(r.data(), size) ? -14 : int32_t(size);
	}
	}
	note = "cc saloon: hidraw ioctl " + hex(req) + " not modelled";
	return -25;
}
