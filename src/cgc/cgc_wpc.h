// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the board of Chicago Gaming's WPC remakes, as emumm drives it
//
// Chicago Gaming's remakes of Williams WPC-95 games (Medieval Madness, Attack From Mars, Monster
// Bash) run `emumm` on a BeagleBone Black with the BB-ChicagoGaming cape: Steve Ellenoff's WPC-95
// emulator (ARMv7, Debian 7.5), a 6809 running the stock Williams ROM, with Chicago Gaming's colour
// DMD, menus and DCS-replacement sound on top. Each build is shipped unstripped; the names below are
// its own. Its board, the cape Cactus Canyon's Z5 engine also drives (cgc_cc.h), through /dev/mem:
// - McSPI0 (0x48030000), byte by byte through channel 0 (spix: TXS, TX0, RXS, RX0; FORCE in CH0CONF
//   the chip select). GPIO 7 picks the device:
//   - low: the controller board's PIC, once a millisecond (send_spi_packet in MM, sam_io in AFM and
//     MB), 18 bytes, each in its own chip select. The program sends 0x13, 16 bytes of outputs (the
//     WPC lamp matrix's and solenoids' state, through the build's own maps, and the remake's extra
//     outputs) and their sum plus 0x14. The PIC clocks back 'C' somewhere in the first bytes, its
//     data, their sum with the 'C', and a copy-protection answer. MM's PIC sends seven data bytes
//     (its revision in the first's high nibble, then six switch bytes), AFM's and MB's nine (a
//     status and revision byte, then eight switch bytes); switches are active low
//   - high: the SPI FRAM (sam_fram_*): 06 WREN, 04 WRDI, 05 RDSR, 03 READ, 02 WRITE with a two-byte
//     address, a command a chip select
// - the GPIO banks: an 8-bit bus to the cabinet board (backbox_io, sam_bbio_xfer): two output bytes,
//   each latched by a rising GPIO 66 / 67, and two input bytes, the cabinet's switches (active low),
//   on the bus while GPIO 69 / 68 is low
//
// Each build maps the PIC's and the cabinet's input bits to WPC switches with its own tables, which
// the model reads from the program's memory and runs backwards: a switch is set in WPC terms, the raw
// level the Williams ROM reads (1 = closed, an opto's beam clear), and the model puts on the wire
// what makes the program's input code store that level in its WPC state block (emuio)

#pragma once

#include "cgc_devices.h"
#include "cgc_memory.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// The build's tables and the layout of its PIC's answer, as the driver knows them per build
struct cgc_wpc_build
{
	enum map_format : int {
		MAP_INT = 0,   // MM: ints, one a wire bit, category * 100 + col * 10 + row (category 1 a
		               // matrix switch, columns and rows from 0; 6 a system switch, bank and bit; 0 the
		               // identity; -1 none). pic_map: the PIC's switch bytes (8 bits each);
		               // cabinet_map: the cabinet's two bytes
		MAP_SAM = 1,   // AFM, MB: entries of entry_size bytes {column or bank, its bit's mask, source
		               // byte, source mask; flags}: source bytes 0-7 the PIC's switch bytes, 8 and 9 the
		               // cabinet's. pic_map the matrix's entries, system_map the system switches'
	};
	map_format format = MAP_INT;
	int pic_data = 7;              // the PIC's data bytes after the 'C' (MM 7, AFM and MB 9)
	int pic_switch_first = 1;      // the first switch byte among them (MM 1, after the revision byte)
	uint8_t pic_first = 0x10;      // the first data byte the PIC sends (its revision, status)
	uint32_t pic_map = 0, pic_map_count = 0;       // MAP_INT: ints; MAP_SAM: entries
	uint32_t map_pointers = 0;     // MAP_SAM: where the program keeps the tables it uses (MB's samio +
	                               // 0x10): the matrix table's address, its count, the system table's,
	                               // its count; 0: pic_map and system_map as they are
	uint32_t cabinet_map = 0;      // MAP_INT: the cabinet's 16 ints
	uint32_t system_map = 0, system_map_count = 0; // MAP_SAM
	uint32_t entry_size = 8;       // MAP_SAM: 8 (AFM) or 12 (MB: flags at +4, bit 4 = active high)
	uint32_t cp_key = 0;           // the copy-protection key table: four 256-byte tables, then the
	                               // substitution box at +0x400 (0: no answers)
};

class cgc_wpc : public cgc_title_devices
{
public:
	static constexpr uint32_t FRAM_SIZE = 32768;
	static constexpr int PIC_PACKET = 18;

	// read: the program's memory, for its switch tables and copy-protection key
	cgc_wpc(const cgc_wpc_build &build, std::function<void (const std::string &)> log,
	        std::function<bool (uint32_t, void *, uint32_t)> read)
		: m_build(build), m_log(std::move(log)), m_read(std::move(read)) {}

	bool wants_mmio(uint64_t phys) const override;
	void mmio_mapped(uint64_t phys, uint32_t addr, uint32_t len) override;
	bool mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value) override;

	// The switches as the Williams ROM reads them, raw (1 = closed, an opto's beam clear): the
	// matrix's columns 1-8 (bit r - 1 = row r, as WPC switch cr), and the two system banks, the coin
	// door's D1-D8 and the flipper switches F1-F8
	void set_switches(const uint8_t matrix[8], const uint8_t system[2]);
	std::vector<uint8_t> &fram() { return m_fram; }
	// The outputs as the program last sent them: the PIC packet (0x13, 16 bytes, the checksum), and
	// the two bytes latched on the cabinet bus
	const uint8_t *pic_packet() const { return m_pic_last; }
	const uint8_t *cabinet_outputs() const { return m_cab_out; }
	uint64_t pic_packets() const { return m_pic_packets; }
	// Copy-protection answers sent that the program will take
	uint64_t ccp_answers() const { return m_ccp_answers; }
	std::string summary() const;

private:
	cgc_wpc_build m_build;
	std::function<void (const std::string &)> m_log;
	std::function<bool (uint32_t, void *, uint32_t)> m_read;
	void log(const std::string &line) const { if (m_log) m_log(line); }

	// the wanted switch levels
	uint8_t m_matrix[8] = {}, m_system[2] = {};

	// the build's wiring, run backwards: for each wire bit (the PIC's switch bytes 0-7, the cabinet's
	// 8-9), the switch it carries and whether it reads active high
	struct wire { int kind = 0; int byte = 0; uint8_t mask = 0; bool active_high = false; }; // kind 0 none, 1 matrix (byte = column 0-7), 2 system (byte = bank)
	wire m_wires[10][8];
	bool m_wired = false;
	int m_wired_count = -1;
	void load_wiring();
	uint8_t wire_byte(int source) const;

	// GPIO: banks 0-3
	struct gpio_bank { uint32_t addr = 0, oe = 0xffffffff, dataout = 0; uint32_t regs[1024] = {}; };
	gpio_bank m_gpio[4];
	bool pin(int gpio) const { return (m_gpio[gpio >> 5].dataout >> (gpio & 31)) & 1; }
	uint32_t gpio_datain(int bank) const;
	void gpio_changed(int bank, uint32_t before);
	uint8_t bus_out() const;
	uint8_t m_cab_out[2] = {};
	uint64_t m_cab_reads = 0;

	// McSPI0's channel 0
	uint32_t m_spi_addr = 0;
	uint32_t m_spi_regs[1024] = {};
	uint8_t m_spi_rx = 0;
	bool m_spi_forced = false;
	uint8_t spi_exchange(uint8_t tx);

	// the PIC
	uint8_t m_pic_reply[PIC_PACKET] = {};
	uint8_t m_pic_rx[PIC_PACKET] = {}, m_pic_last[PIC_PACKET] = {};
	int m_pic_index = 0;
	uint64_t m_pic_packets = 0, m_pic_bad = 0;
	void pic_prepare();
	void pic_packet();

	// the copy-protection answer to the packet before
	std::vector<uint8_t> m_ccp_key;
	bool m_ccp_tried = false;
	uint8_t m_ccp_prev[8] = {}, m_ccp_repeat = 0, m_ccp_status = 0;
	uint64_t m_ccp_answers = 0;
	void ccp_answer(const uint8_t *packet);

	// the FRAM
	std::vector<uint8_t> m_fram = std::vector<uint8_t>(FRAM_SIZE, 0);
	int m_fram_index = 0;
	uint8_t m_fram_cmd = 0;
	uint16_t m_fram_addr = 0;
	bool m_fram_wel = false;
	uint64_t m_fram_reads = 0, m_fram_writes = 0;
	uint8_t fram_byte(uint8_t tx);
};
