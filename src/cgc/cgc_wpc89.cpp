// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - a Williams WPC-89 CPU board (alphanumeric). See cgc_wpc89.h
//
// The WPC chip's registers and their behaviour follow src/wpc/wpc.c (the alphanumeric generation's
// part of it), which is where the reasons are.

#include "cgc_wpc89.h"

#include <algorithm>
#include <cstring>
#include <ctime>

namespace {
// 0x3FB0 + n
enum : int {
	SND_DATA = 0x2c, SND_CTRL = 0x2d,
	SOLENOID1 = 0x30, SOLENOID2 = 0x31, SOLENOID3 = 0x32, SOLENOID4 = 0x33, // 25-28, 1-8, 17-24, 9-16
	LAMPROW = 0x34, LAMPCOLUMN = 0x35, GILAMPS = 0x36, DIPSWITCH = 0x37,
	SWCOINDOOR = 0x38, SWROWREAD = 0x39, SWCOLSELECT = 0x3a,
	ALPHAPOS = 0x3b, ALPHA1LO = 0x3c, ALPHA1HI = 0x3d, ALPHA2LO = 0x3e, ALPHA2HI = 0x3f,
	FLIPPERS = 0x24, LED = 0x42,
	SHIFTADRH = 0x44, SHIFTADRL = 0x45, SHIFTBIT = 0x46, SHIFTBIT2 = 0x47,
	HIGHRESTIMER = 0x48, RTCHOUR = 0x4a, RTCMIN = 0x4b,
	ROMBANK = 0x4c, PROTMEM = 0x4d, PROTMEMCTRL = 0x4e, ZC_IRQ_ACK = 0x4f,
};
constexpr uint8_t PROTMEM_CODE = 0xb4;
constexpr uint64_t CYCLE_NS = 500;            // 2 MHz
constexpr uint64_t IRQ_NS = 1024000;          // 8 MHz / 8192: 976.5625 Hz
constexpr uint64_t ZC_NS = 8333333;           // 120 Hz: both zero crossings of 60 Hz
constexpr uint64_t FRAME_NS = 16666667;       // the 60 Hz the outputs are looked at
constexpr uint64_t SOLENOID_HOLD_NS = 34000000; // a pulsed hold's gaps: two looks
constexpr uint64_t NEVER = ~uint64_t(0);

// solenoid n (1-28): its latch register and bit
void solenoid_latch(int no, int &reg, int &bit)
{
	if (no <= 8) { reg = SOLENOID2; bit = no - 1; }
	else if (no <= 16) { reg = SOLENOID4; bit = no - 9; }
	else if (no <= 24) { reg = SOLENOID3; bit = no - 17; }
	else { reg = SOLENOID1; bit = no - 25; }
}

uint8_t reverse_nibble(uint8_t n) { return uint8_t(((n & 1) << 3) | ((n & 2) << 1) | ((n & 4) >> 1) | ((n & 8) >> 3)); }
} // anonymous namespace

bool cgc_wpc89::load(const uint8_t *rom, size_t size)
{
	//                                128K  256K        512K                    1024K
	static const int page_mask[] = { 0x07, 0x0f, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x3f };
	if (!rom || size < 0x20000 || size > 0x100000 || (size & 0x1ffff) || !page_mask[(size >> 17) - 1]) return false;
	m_rom.assign(rom, rom + size);
	m_page_mask = page_mask[(size >> 17) - 1];
	return true;
}

void cgc_wpc89::power_on(const uint8_t *ram, size_t ram_size)
{
	if (m_rom.empty()) return;
	std::memset(m_ram, 0, sizeof(m_ram));
	if (ram && ram_size == RAM_SIZE) std::memcpy(m_ram, ram, RAM_SIZE);
	else std::memset(m_ram, 0xff, RAM_SIZE); // a new machine's, as PinMAME starts one
	std::memset(m_reg, 0, sizeof(m_reg));
	m_bank = 0;
	m_prot_mask = 0;
	m_now = m_target = 0;
	m_next_irq = IRQ_NS;
	m_next_zc = ZC_NS;
	m_next_frame = FRAME_NS;
	m_highres_at = 0;
	m_last_zc = 0;
	m_frame_count = 0;
	m_zc = m_timer_firq = false;
	std::memset(m_sol_seen, 0, sizeof(m_sol_seen));
	std::memset(m_lamp_acc, 0, sizeof(m_lamp_acc));
	std::memset(m_lamps, 0, sizeof(m_lamps));
	for (auto &t : m_gi_on) t = NEVER;
	std::memset(m_gi, 0, sizeof(m_gi));
	std::memset(m_seg_acc, 0, sizeof(m_seg_acc));
	std::memset(m_display, 0, sizeof(m_display));
	m_frames = 0;
	m_led = m_led_acc = false;
	// the sound board is not there: the game waits for its boot reply (01) after a reset and asks
	// for its version (5F), as wmssnd.c's stand-in for a silent board answers
	m_reply_avail = false;
	m_reply_next = 0x01;
	m_reply_at = 1000000000;
	m_cpu.reset();
	m_on = true;
}

void cgc_wpc89::set_switch(int no, bool active)
{
	const int col = no / 10, row = no % 10 - 1;
	if (col < 1 || col > 8 || row < 0 || row > 7) return;
	if (active) m_sw[col] |= uint8_t(1u << row); else m_sw[col] &= uint8_t(~(1u << row));
}

bool cgc_wpc89::switch_active(int no) const
{
	const int col = no / 10, row = no % 10 - 1;
	return col >= 1 && col <= 8 && row >= 0 && row <= 7 && ((m_sw[col] >> row) & 1);
}

bool cgc_wpc89::solenoid(int no) const
{
	if (no < 1 || no > SOLENOIDS) return false;
	int reg, bit;
	solenoid_latch(no, reg, bit);
	if ((m_reg[reg] >> bit) & 1) return true;
	const uint64_t seen = m_sol_seen[no - 1];
	return seen && m_now + 1 - seen < SOLENOID_HOLD_NS;
}

void cgc_wpc89::run(uint64_t ns)
{
	if (!m_on) return;
	m_target += ns;
	while (m_now < m_target) {
		uint64_t next = std::min({ m_target, m_next_irq, m_next_zc, m_next_frame });
		if (m_highres_at) next = std::min(next, m_highres_at);
		if (m_reply_at) next = std::min(next, m_reply_at);
		while (m_now < next) {
			const int cycles = m_cpu.step();
			if (!cycles) { m_now = next; break; } // waiting for an interrupt
			m_now += uint64_t(cycles) * CYCLE_NS;
		}
		if (m_now >= m_next_irq) {
			m_next_irq += IRQ_NS;
			if (m_reg[ZC_IRQ_ACK] & 0x04) m_cpu.set_irq(true); // the periodic interrupt, when the game has it on
		}
		if (m_now >= m_next_zc) { zero_cross(); m_next_zc += ZC_NS; }
		if (m_now >= m_next_frame) { frame(); m_next_frame += FRAME_NS; }
		if (m_highres_at && m_now >= m_highres_at) { m_highres_at = 0; m_timer_firq = true; m_cpu.set_firq(true); }
		if (m_reply_at && m_now >= m_reply_at) { m_reply_at = 0; m_reply = m_reply_next; m_reply_avail = true; }
	}
}

// 120 times a second: the flag the game reads, and the GI strings. A triac conducts from its pulse
// to the next zero cross, so a string's brightness is the part of the half wave after the game
// switched it on (the game dims by delaying the pulse)
void cgc_wpc89::zero_cross()
{
	const uint64_t t = m_next_zc;
	m_zc = true;
	for (int i = 0; i < GIS; i++) {
		if (m_gi_on[i] >= t) m_gi[i] = 0;
		else {
			const uint64_t on = std::max(m_gi_on[i], m_last_zc);
			m_gi[i] = int(0.5 + 8.0 * (1.0 - double(on - m_last_zc) / double(t - m_last_zc)));
		}
		m_gi_on[i] = ((m_reg[GILAMPS] >> i) & 1) ? t : NEVER; // still on: the whole of the next half wave
	}
	m_last_zc = t;
}

// 60 times a second. The lamp matrix and the display are strobed a column at a time: what was lit
// over two looks is what shows
void cgc_wpc89::frame()
{
	if (++m_frame_count & 1) return;
	std::memcpy(m_lamps, m_lamp_acc, sizeof(m_lamps));
	std::memset(m_lamp_acc, 0, sizeof(m_lamp_acc));
	std::memcpy(m_display, m_seg_acc, sizeof(m_display));
	m_display[15] &= uint16_t(~0x8080); // the last character of a row has no dot or comma
	m_display[31] &= uint16_t(~0x8080);
	std::memset(m_seg_acc, 0, sizeof(m_seg_acc));
	m_frames++;
	m_led = m_led_acc;
	m_led_acc = false;
}

uint8_t cgc_wpc89::read(uint16_t addr)
{
	if (addr < 0x3fb0) return m_ram[addr];
	if (addr < 0x4000) return reg_read(addr - 0x3fb0);
	if (addr < 0x8000) return bank()[addr - 0x4000];
	return m_rom[m_rom.size() - 0x10000 + addr];
}

void cgc_wpc89::write(uint16_t addr, uint8_t data)
{
	if (addr < 0x3000) { // the protected memory: a part of the RAM is written only with the lock open
		if (m_reg[PROTMEM] == PROTMEM_CODE || (addr & m_prot_mask) != m_prot_mask) m_ram[addr] = data;
	} else if (addr < 0x3fb0) m_ram[addr] = data;
	else if (addr < 0x4000) reg_write(addr - 0x3fb0, data);
}

uint8_t cgc_wpc89::reg_read(int offset)
{
	switch (offset) {
	case FLIPPERS: return 0xff; // the Fliptronics board's switches: none
	case SWCOINDOOR: return m_sw[0];
	case SWROWREAD: { // the rows of the column that is strobed
		int col = 1;
		for (uint8_t en = m_reg[SWCOLSELECT]; en && !(en & 1); en >>= 1) col++;
		return m_sw[col];
	}
	case SHIFTADRH: return uint8_t(m_reg[SHIFTADRH] + ((m_reg[SHIFTADRL] + (m_reg[SHIFTBIT] >> 3)) >> 8));
	case SHIFTADRL: return uint8_t(m_reg[SHIFTADRL] + (m_reg[SHIFTBIT] >> 3));
	case SHIFTBIT: case SHIFTBIT2: return uint8_t(1u << (m_reg[offset] & 0x07));
	case HIGHRESTIMER: return m_timer_firq ? 0x80 : 0x00;
	case DIPSWITCH: return m_dip;
	case RTCHOUR: { // the clock: the date goes where the game keeps it, with its checksum
		const std::time_t now = std::time(nullptr);
		const std::tm *t = std::localtime(&now);
		if (!t) return 0;
		uint8_t *mem = m_ram + 0x1800;
		const uint8_t v[7] = { uint8_t((t->tm_year + 1900) >> 8), uint8_t(t->tm_year + 1900), uint8_t(t->tm_mon + 1), uint8_t(t->tm_mday), uint8_t(t->tm_wday + 1), 0, 1 };
		uint16_t sum = 0;
		for (int i = 0; i < 7; i++) { mem[i] = v[i]; sum = uint16_t(sum + v[i]); }
		sum = uint16_t(0xffff - sum);
		mem[7] = uint8_t(sum >> 8);
		mem[8] = uint8_t(sum);
		return uint8_t(t->tm_hour);
	}
	case RTCMIN: {
		const std::time_t now = std::time(nullptr);
		const std::tm *t = std::localtime(&now);
		return t ? uint8_t(t->tm_min) : 0;
	}
	case ZC_IRQ_ACK: // bit 7: the zero cross since the last read; bit 2: the periodic interrupt is on
		m_reg[offset] = uint8_t((m_zc ? 0x80 : 0x00) | (m_reg[offset] & 0x7f));
		m_zc = false;
		break;
	case SND_DATA: m_reply_avail = false; return m_reply;
	case SND_CTRL: return m_reply_avail ? 1 : 0;
	default: break;
	}
	return m_reg[offset];
}

void cgc_wpc89::reg_write(int offset, uint8_t data)
{
	switch (offset) {
	case ROMBANK: m_bank = data & m_page_mask; break;
	case SOLENOID1: case SOLENOID2: case SOLENOID3: case SOLENOID4: {
		const int first = offset == SOLENOID2 ? 0 : offset == SOLENOID4 ? 8 : offset == SOLENOID3 ? 16 : 24;
		for (int i = 0; i < 8 && first + i < SOLENOIDS; i++)
			if ((data >> i) & 1) m_sol_seen[first + i] = m_now + 1;
		break;
	}
	case LAMPROW: // row and column come in either order
		for (int c = 0; c < 8; c++) if ((m_reg[LAMPCOLUMN] >> c) & 1) m_lamp_acc[c] |= data;
		break;
	case LAMPCOLUMN:
		for (int c = 0; c < 8; c++) if ((data >> c) & 1) m_lamp_acc[c] |= m_reg[LAMPROW];
		break;
	case GILAMPS: // a triac pulsed now conducts to the next zero cross
		for (int i = 0; i < GIS; i++)
			if (((data >> i) & 1) && m_now < m_gi_on[i]) m_gi_on[i] = m_now;
		break;
	case ALPHA1LO: if (m_reg[ALPHAPOS] < 16) m_seg_acc[m_reg[ALPHAPOS]] |= data; break;
	case ALPHA1HI: if (m_reg[ALPHAPOS] < 16) m_seg_acc[m_reg[ALPHAPOS]] |= uint16_t(data << 8); break;
	case ALPHA2LO: if (m_reg[ALPHAPOS] < 16) m_seg_acc[16 + m_reg[ALPHAPOS]] |= data; break;
	case ALPHA2HI: if (m_reg[ALPHAPOS] < 16) m_seg_acc[16 + m_reg[ALPHAPOS]] |= uint16_t(data << 8); break;
	case SND_DATA:
		if (data == 0x5f) { m_reply_next = 0x01; m_reply_at = m_now + 10000000; } // its version, 10 ms on
		if (on_sound) on_sound(data);
		break;
	case SND_CTRL: // a reset: the board boots again
		m_reply_avail = false;
		m_reply_next = 0x01;
		m_reply_at = m_now + 1000000000;
		break;
	case ZC_IRQ_ACK:
		if (data & 0x80) m_cpu.set_irq(false); // the interrupt acknowledged
		break;
	case HIGHRESTIMER: // acknowledges its FIRQ, and runs for data / 32768 s
		m_timer_firq = false;
		m_cpu.set_firq(false);
		m_highres_at = data ? m_now + uint64_t(data) * 1000000000ull / 32768 : 0;
		break;
	case PROTMEMCTRL:
		if (m_reg[PROTMEM] == PROTMEM_CODE)
			m_prot_mask = uint16_t((reverse_nibble(data & 0x0f) + (data & 0xf0) + 0x10) << 8);
		break;
	case LED: m_led_acc = m_led_acc || (data & 0x80); break;
	default: break;
	}
	m_reg[offset] = data;
}
