// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the board of Chicago Gaming's WPC remakes. See cgc_wpc.h
//
// The pins and the protocol are those emumm drives (the names are its own): backbox_io and
// sam_bbio_xfer for the cabinet bus, spi_setup, spix and SPIDataTxRx for the McSPI, send_spi_packet
// (MM) and sam_io, io_find_playfield_switches and io_ready_input_from_io (AFM, MB) for the PIC,
// sam_fram_* for the FRAM, cp_prepare_byte (cp_le in MB) for the copy-protection answer. The cape is
// Cactus Canyon's (cgc_cc.cpp has the same pins)

#include "cgc_wpc.h"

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

int bit_of(uint8_t mask) { for (int i = 0; i < 8; i++) if (mask == (1u << i)) return i; return -1; }

constexpr uint32_t GPIO_PHYS[4] = { 0x44e07000, 0x4804c000, 0x481ac000, 0x481ae000 };
constexpr uint32_t MCSPI0_PHYS = 0x48030000;

constexpr uint32_t GPIO_OE = 0x134, GPIO_DATAIN = 0x138, GPIO_DATAOUT = 0x13c, GPIO_CLEARDATAOUT = 0x190, GPIO_SETDATAOUT = 0x194;
constexpr uint32_t MCSPI_SYSSTATUS = 0x114, MCSPI_CH0CONF = 0x12c, MCSPI_CH0STAT = 0x130, MCSPI_CH0CTRL = 0x134,
	MCSPI_TX0 = 0x138, MCSPI_RX0 = 0x13c;
constexpr uint32_t CH0CONF_FORCE = 1u << 20;

// The cape's pins (GPIO numbers), from the program's GPIO_pin_info: entries 0-3, then 12, 6, 7, 10,
// 5, 4, 9, 8 the bus in, 14-17, 21, 20, 19, 22 the bus out, 23 the SPI device
constexpr int BUS_LATCH[2] = { 66, 67 };
constexpr int BUS_READ[2] = { 69, 68 };
constexpr int BUS_OUT[8] = { 60, 50, 48, 51, 112, 115, 49, 20 };
constexpr int BUS_IN[8] = { 22, 23, 26, 27, 44, 45, 46, 47 };
constexpr int SPI_SELECT = 7;

} // anonymous namespace

// ---------------------------------------------------------------- /dev/mem

bool cgc_wpc::wants_mmio(uint64_t phys) const
{
	if (phys == MCSPI0_PHYS) return true;
	for (uint32_t p : GPIO_PHYS) if (phys == p) return true;
	return false;
}

void cgc_wpc::mmio_mapped(uint64_t phys, uint32_t addr, uint32_t len)
{
	(void)len;
	if (phys == MCSPI0_PHYS) {
		m_spi_addr = addr;
		m_spi_regs[MCSPI_SYSSTATUS / 4] = 1; // RESETDONE
		log("wpc: McSPI0 mapped at " + hex(addr));
		return;
	}
	for (int b = 0; b < 4; b++)
		if (phys == GPIO_PHYS[b]) {
			m_gpio[b].addr = addr;
			log("wpc: GPIO bank " + std::to_string(b) + " (" + hex(GPIO_PHYS[b]) + ") mapped at " + hex(addr));
		}
}

bool cgc_wpc::mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value)
{
	const uint32_t page = addr & ~0xfffu, reg = addr & 0xffc;
	if (m_spi_addr && page == m_spi_addr) {
		if (write) {
			if (reg == MCSPI_TX0) { m_spi_rx = spi_exchange(uint8_t(value)); return true; }
			if (reg == MCSPI_CH0CTRL) {
				// spi_setup enables the channel before each exchange, the PIC's packet or a FRAM access:
				// the PIC's answer is made then, from the switches as they are
				const bool enabled = value & 1;
				if (enabled && !(m_spi_regs[MCSPI_CH0CTRL / 4] & 1)) { m_pic_index = 0; pic_prepare(); }
			}
			if (reg == MCSPI_CH0CONF) {
				const bool forced = value & CH0CONF_FORCE;
				if (forced && !m_spi_forced && pin(SPI_SELECT)) { m_fram_index = 0; m_fram_cmd = 0; }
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

uint8_t cgc_wpc::bus_out() const
{
	uint8_t v = 0;
	for (int i = 0; i < 8; i++) if (pin(BUS_OUT[i])) v |= uint8_t(1u << i);
	return v;
}

void cgc_wpc::gpio_changed(int bank, uint32_t before)
{
	for (int k = 0; k < 2; k++) {
		const int p = BUS_LATCH[k];
		if ((p >> 5) != bank) continue;
		const uint32_t mask = 1u << (p & 31);
		if (!(before & mask) && (m_gpio[bank].dataout & mask)) m_cab_out[k] = bus_out();
	}
}

// DATAIN: an output reads back what it drives; an input is pulled up, but for the bus's pins while
// the program enables one of the cabinet's bytes onto it
uint32_t cgc_wpc::gpio_datain(int bank) const
{
	const gpio_bank &g = m_gpio[bank];
	uint32_t v = (g.dataout & ~g.oe) | g.oe;
	uint8_t bus = 0xff;
	bool driven = false;
	for (int k = 0; k < 2; k++)
		if (!pin(BUS_READ[k])) { bus &= wire_byte(8 + k); driven = true; }
	if (driven) {
		for (int i = 0; i < 8; i++) {
			if ((BUS_IN[i] >> 5) != bank) continue;
			const uint32_t mask = 1u << (BUS_IN[i] & 31);
			if ((bus >> i) & 1) v |= mask; else v &= ~mask;
		}
		const_cast<cgc_wpc *>(this)->m_cab_reads++;
	}
	return v;
}

// ---------------------------------------------------------------- the wiring

// The build's input tables, run backwards. The program fills them before its first exchange, from
// its own data: they are read at the first PIC packet or cabinet read
void cgc_wpc::load_wiring()
{
	if (m_wired) return;
	m_wired = true;
	for (auto &w : m_wires) for (auto &b : w) b = wire();
	auto read32 = [&](uint32_t addr, int32_t &v) { return m_read && m_read(addr, &v, 4); };
	int wired = 0;
	auto set = [&](int source, int bit, int kind, int byte, uint8_t mask, bool high) {
		if (source < 0 || source >= 10 || bit < 0 || bit > 7 || !mask) return;
		if (kind == 1 && (byte < 0 || byte > 7)) return;
		if (kind == 2 && (byte < 0 || byte > 1)) return;
		m_wires[source][bit] = { kind, byte, mask, high };
		wired++;
	};
	if (m_build.format == cgc_wpc_build::MAP_INT) {
		// category * 100 + col * 10 + row, from 0; MM's input code: Set_Switch_Data_Bit(col, row) for
		// category 1 (category 0: the byte and bit themselves), Set_SysSwitch_Data_Bit for 6
		auto one = [&](int source, int bit, int32_t v) {
			if (v < 0) return;
			const int cat = v / 100, c = (v % 100) / 10, r = v % 10;
			if (cat == 0 && source < 8) set(source, bit, 1, source, uint8_t(1u << bit), false); // the PIC's bytes only
			else if (cat == 1) set(source, bit, 1, c, uint8_t(1u << r), false);
			else if (cat == 6) set(source, bit, 2, c, uint8_t(1u << r), false);
		};
		const int bytes = m_build.pic_data - m_build.pic_switch_first;
		for (int k = 0; k < 8 * bytes && k < 64; k++) {
			int32_t v;
			if (read32(m_build.pic_map + 4 * k, v)) one(k / 8, k % 8, v);
		}
		for (int k = 0; k < 16 && m_build.cabinet_map; k++) {
			int32_t v;
			if (read32(m_build.cabinet_map + 4 * k, v)) one(8 + k / 8, k % 8, v);
		}
	} else {
		uint32_t table = m_build.pic_map, count = m_build.pic_map_count;
		uint32_t system = m_build.system_map, system_count = m_build.system_map_count;
		if (m_build.map_pointers) {
			int32_t p[4] = {};
			for (int i = 0; i < 4; i++) if (!read32(m_build.map_pointers + 4 * i, p[i])) p[i] = 0;
			if (p[0] && p[1] > 0 && p[1] < 256) { table = uint32_t(p[0]); count = uint32_t(p[1]); }
			if (p[2] && p[3] > 0 && p[3] < 256) { system = uint32_t(p[2]); system_count = uint32_t(p[3]); }
		}
		auto entries = [&](uint32_t at, uint32_t n, int kind) {
			std::vector<uint8_t> e(m_build.entry_size);
			for (uint32_t i = 0; i < n; i++) {
				if (!m_read || !m_read(at + i * m_build.entry_size, e.data(), m_build.entry_size)) return;
				uint32_t flags = 0;
				if (m_build.entry_size >= 12) std::memcpy(&flags, e.data() + 4, 4);
				set(e[2], bit_of(e[3]), kind, e[0], e[1], (flags & 0x10) != 0);
			}
		};
		entries(table, count, 1);
		entries(system, system_count, 2);
	}
	if (wired != m_wired_count) {
		log("wpc: " + std::to_string(wired) + " switch inputs wired from the program's tables");
		if (!wired) log("wpc: no switch tables where the build has them: every switch reads open");
		m_wired_count = wired;
	}
}

// A wire byte: the PIC's switch bytes 0-7, the cabinet's 8-9. A bit no switch is wired to reads 1
// (inactive, as on the board)
uint8_t cgc_wpc::wire_byte(int source) const
{
	const_cast<cgc_wpc *>(this)->load_wiring();
	uint8_t v = 0xff;
	for (int bit = 0; bit < 8; bit++) {
		const wire &w = m_wires[source][bit];
		if (!w.kind) continue;
		const bool level = ((w.kind == 1 ? m_matrix[w.byte] : m_system[w.byte]) & w.mask) != 0;
		if (level != w.active_high) v &= uint8_t(~(1u << bit));
	}
	return v;
}

void cgc_wpc::set_switches(const uint8_t matrix[8], const uint8_t system[2])
{
	std::memcpy(m_matrix, matrix, 8);
	std::memcpy(m_system, system, 2);
}

// ---------------------------------------------------------------- the SPI bus

uint8_t cgc_wpc::spi_exchange(uint8_t tx)
{
	if (pin(SPI_SELECT)) return fram_byte(tx);
	if (m_pic_index >= PIC_PACKET) { m_pic_index = 0; pic_prepare(); }
	const uint8_t rx = m_pic_reply[m_pic_index];
	m_pic_rx[m_pic_index++] = tx;
	if (m_pic_index == PIC_PACKET) pic_packet();
	return rx;
}

// The PIC's answer, clocked out as the next packet comes in: 'C' at the second place, the data, their
// sum with the 'C', the copy-protection answer to the packet before
void cgc_wpc::pic_prepare()
{
	uint8_t d[16] = {};
	const int n = std::min(m_build.pic_data, 12);
	d[0] = m_build.pic_first;
	for (int i = m_build.pic_switch_first; i < n; i++) d[i] = wire_byte(i - m_build.pic_switch_first);
	std::memset(m_pic_reply, 0, sizeof(m_pic_reply));
	m_pic_reply[1] = 'C';
	uint8_t sum = 'C';
	for (int i = 0; i < n; i++) { m_pic_reply[2 + i] = d[i]; sum = uint8_t(sum + d[i]); }
	m_pic_reply[2 + n] = sum;
	m_pic_reply[3 + n] = m_ccp_status;
}

void cgc_wpc::pic_packet()
{
	m_pic_packets++;
	uint8_t sum = 0x14;
	for (int i = 1; i < PIC_PACKET - 1; i++) sum = uint8_t(sum + m_pic_rx[i]);
	if (m_pic_rx[0] != 0x13 || sum != m_pic_rx[PIC_PACKET - 1]) {
		if (m_pic_bad++ < 8) log("wpc pic: unexpected packet " + bytes_hex(m_pic_rx, PIC_PACKET));
		return;
	}
	if (m_pic_packets <= 2 || (std::memcmp(m_pic_last, m_pic_rx, PIC_PACKET - 1) && m_pic_packets <= 64))
		log("wpc pic: packet " + std::to_string(m_pic_packets) + ": " + bytes_hex(m_pic_rx, PIC_PACKET));
	std::memcpy(m_pic_last, m_pic_rx, PIC_PACKET);
	ccp_answer(m_pic_rx);
	// the tables again now and then: MB's input code takes them through pointers it may change
	if (m_build.map_pointers && !(m_pic_packets & 1023)) m_wired = false;
}

// The PIC's copy-protection answer, as the program computes what it expects (cp_prepare_byte; MB's
// cp_le, the answer of the LE board), one packet later. From the packet's bytes 1-8 (b1-b8), its
// checksum (c, byte 17), whether b is the same as the packet before's and for how many packets (k),
// and how many of b are 0 (z): with the key table T (four 256-byte tables, then the substitution box S
// at 0x400), t(i) = T[0x100 * min(z, 3) + i],
//   x = S[b3 ^ S[S[S[t(k) ^ b1] ^ c] ^ b6]]; x = rol3(x) ^ b5
//   y = S[b6 ^ S[S[t(x) ^ b8] ^ b2]];        answer = S[S[rol5(y) ^ b4] ^ b7]
// (Cactus Canyon's Z5 takes the same steps over other bytes.) The program counts an answer it does
// not expect against the board (rgbpic_installed: more than 900 in a row say Chicago Gaming's board is
// there), and plays on either way
void cgc_wpc::ccp_answer(const uint8_t *p)
{
	constexpr uint32_t KEY_SIZE = 0x500;
	if (!m_ccp_tried) {
		m_ccp_tried = true;
		std::vector<uint8_t> key(KEY_SIZE);
		bool box = m_build.cp_key && m_read && m_read(m_build.cp_key, key.data(), KEY_SIZE);
		if (box) {
			uint8_t seen[256] = {};
			for (int i = 0; i < 256; i++) seen[key[0x400 + i]]++;
			for (int i = 0; i < 256; i++) if (seen[i] != 1) box = false;
		}
		if (box) { m_ccp_key = std::move(key); log("wpc pic: copy-protection key table at " + hex(m_build.cp_key)); }
		else log("wpc pic: no copy-protection key table at " + hex(m_build.cp_key) + ": the PIC's answers stay 0");
	}
	if (m_ccp_key.empty()) return;
	const uint8_t *b = p, c = p[PIC_PACKET - 1]; // b[1]-b[8]
	bool same = true;
	int zeros = 0;
	for (int i = 0; i < 8; i++) { if (b[1 + i] != m_ccp_prev[i]) same = false; if (!b[1 + i]) zeros++; }
	std::memcpy(m_ccp_prev, b + 1, 8);
	m_ccp_repeat = same ? uint8_t(m_ccp_repeat + 1) : 0;
	const uint8_t *T = m_ccp_key.data(), *S = T + 0x400;
	auto t = [&](int i) { return T[0x100 * std::min(zeros, 3) + (i & 0xff)]; };
	auto rol = [](uint8_t v, int n) { return uint8_t((v << n) | (v >> (8 - n))); };
	uint8_t x = S[uint8_t(b[3] ^ S[uint8_t(S[uint8_t(S[uint8_t(t(m_ccp_repeat) ^ b[1])] ^ c)] ^ b[6])])];
	x = uint8_t(rol(x, 3) ^ b[5]);
	const uint8_t y = S[uint8_t(b[6] ^ S[uint8_t(S[uint8_t(t(x) ^ b[8])] ^ b[2])])];
	m_ccp_status = S[uint8_t(S[uint8_t(rol(y, 5) ^ b[4])] ^ b[7])];
	m_ccp_answers++;
}

// The FRAM: a command a chip select
uint8_t cgc_wpc::fram_byte(uint8_t tx)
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

std::string cgc_wpc::summary() const
{
	char b[256];
	std::snprintf(b, sizeof(b), "wpc: pic packets %llu (%llu bad), copy-protection answers %llu, fram reads %llu writes %llu, cabinet reads %llu; cabinet outputs %02x %02x",
		(unsigned long long)m_pic_packets, (unsigned long long)m_pic_bad, (unsigned long long)m_ccp_answers,
		(unsigned long long)m_fram_reads, (unsigned long long)m_fram_writes, (unsigned long long)m_cab_reads, m_cab_out[0], m_cab_out[1]);
	return std::string(b) + "\nwpc: last pic packet " + bytes_hex(m_pic_last, PIC_PACKET);
}
