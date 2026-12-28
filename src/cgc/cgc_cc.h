// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - Cactus Canyon's Z5 board, as the program drives it
//
// Chicago Gaming's Cactus Canyon remake runs its own engine, Z5 (`pin`, ARMv7, Debian 7.5), on a
// BeagleBone Black with the BB-ChicagoGaming cape. The program drives the cape's hardware itself
// through /dev/mem; the kernel's drivers are only set up (gpio.sh, spi.sh, /dev/spidev1.0's mode
// and clock):
// - McSPI0 (0x48030000), byte by byte through its channel 0 registers (z5_spix: TXS, TX0, RXS,
//   RX0; FORCE in CH0CONF is the chip select). Two devices share the bus, told apart by GPIO 7:
//   - low: the controller board's PIC (z5_spi_packet_xfer), 24-byte packets, each byte in its own
//     chip select. The program sends 0x13, 22 bytes of outputs and a checksum; the PIC clocks back,
//     at any of the first ten places, 'C', 12 data bytes, their sum with the 'C', and a status byte.
//     Data bytes 1-8 are the playfield's 64 switches (the program's switches 16-79), active low;
//     9 and 10 answer the program's queries (command 0x30 with 0xe1-0xe7 in the packet's bytes 15
//     and 16: firmware version and build); bit 7 of byte 0 says byte 11 is a byte from the PIC's
//     UART: six more switches (the program's 80-85 or 86-91, bits 0-5, active high) and which six
//     they are (bits 6-7: 1 or 2). The status byte is the PIC's copy-protection answer: a keyed hash
//     of the packet before (z5_cp_prepare_byte), which the program checks (CCP_PIC)
//   - high: the 8 KB SPI FRAM (z5_fram_*): 06 WREN, 04 WRDI, 05 RDSR, 03 READ and 02 WRITE with a
//     two-byte address, a command a chip select
// - the GPIO banks, among them an 8-bit bus to the cabinet board (z5_gpio_xfer): two output bytes,
//   each latched by a rising GPIO 66 / 67, and two input bytes, the cabinet's 16 switches (the
//   program's switches 0-15, active low), on the bus while GPIO 69 / 68 is low
//
// - the Saloon kit's board (the update kit's door mechanism and its spinner): a USB HID device,
//   VID 0x4313 PID 0x0224, that the program finds among
//   /dev/hidraw0-17 at power-up (z5_usbhid_populate_list; never again if it is not there). Every 8 ms
//   it sends the board a 64-byte feature report (HIDIOCSFEATURE) and reads its 64-byte answer, both
//   scrambled by usbcp (usbcp_encrypt_tx, usbcp_decrypt_rx): the report's first 25 bytes XORed with
//   one random byte (all but bytes 0 and 12), checksummed in byte 24 and shuffled by one of 16
//   permutations that another random byte, in byte 12, picks; the answer's first 16 the same way with
//   the report's own two random bytes, its checksum seeding the answer's (byte 35). The tables are the
//   program's (1.15, 1.1.6 and 1.1.7 keep the same ones), read from its memory. The report: 7, a
//   sequence number, the board's ten lamp levels (bytes 2-11, 0-16, 100 a pulse), the door command
//   (byte 16: 1 open, 2 close, 3 a nudge of the motor, byte 17 0x10 opening or 0xf0 closing). The
//   answer: 0x20, the firmware version (byte 3, two nibbles), the door's status (byte 7: 0 unknown, 1
//   closed, 2 opening, 3 open, 4 closing, 0xff stuck), the motor's (byte 15: 2 OK), the switches
//   (byte 16 + byte 4: bit 0 the door open, 1 the door closed, 2 the spinner: the program's 88-90,
//   WPC 11, 12, 23), the sequence number echoed (byte 36). Without the board the program falls back
//   from CODE (adjustment 26) UPDATE KIT to EXTENDED and shows SALOON MECH NOT FOUND
//
// Switches here are the program's own numbers, 0-91: 0-15 the cabinet, 16-79 the playfield matrix,
// 80-91 the switches the PIC passes on from its UART (the engine maps WPC numbers to them:
// z5_io_map_sw_wms_to_cgc; 88-90 come from the Saloon kit's board instead, its switch byte
// overwriting what the UART says every input cycle)

#pragma once

#include "cgc_devices.h"
#include "cgc_memory.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

class cgc_cc : public cgc_title_devices
{
public:
	static constexpr int SWITCHES = 92;
	static constexpr int SALOON_SPINNER = 90; // the Saloon board's spinner (WPC 23)
	static constexpr uint32_t FRAM_SIZE = 8192;
	static constexpr int PIC_PACKET = 24;

	// read: the program's memory, for the copy-protection key table it shares with the PIC and the
	// Saloon board's usbcp tables; write: its memory written, for the board's ioctl answers
	cgc_cc(std::function<void (const std::string &)> log, std::function<bool (uint32_t, void *, uint32_t)> read,
		std::function<bool (uint32_t, const void *, uint32_t)> write = {})
		: m_log(std::move(log)), m_read(std::move(read)), m_write(std::move(write)) {}

	// cgc_title_devices: the McSPI and GPIO pages of /dev/mem, and the Saloon kit's board as
	// /dev/hidraw0 (the other hidraw nodes are absent)
	bool claims(const std::string &path) const override { return path == SALOON_NODE; }
	bool absent(const std::string &path) const override { return path.rfind("/dev/hidraw", 0) == 0 && path != SALOON_NODE; }
	int32_t read(const std::string &path, uint8_t *dst, uint32_t len, uint64_t now_ns) override;
	int32_t ioctl(const std::string &path, uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note) override;
	bool readable(const std::string &path) const override { return path == SALOON_NODE && m_saloon_ready; }
	bool wants_mmio(uint64_t phys) const override;
	void mmio_mapped(uint64_t phys, uint32_t addr, uint32_t len) override;
	bool mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value) override;

	// Switch n (the program's number, 0-91): closed is the contact made
	void set_switch(int n, bool closed);
	bool switch_closed(int n) const;
	std::vector<uint8_t> &fram() { return m_fram; }
	// The outputs as the program last sent them: the PIC packet's 24 bytes (0x13, 22 bytes of
	// outputs, the checksum), and the two bytes latched on the cabinet bus
	const uint8_t *pic_packet() const { return m_pic_last; }
	const uint8_t *cabinet_outputs() const { return m_cab_out; }
	uint64_t pic_packets() const { return m_pic_packets; }

	// Every output's last 32 states, one a PIC packet (about a millisecond each), the newest in bit 0:
	// 0-79 the program's lamps (0-15 on the cabinet bus, 16-79 in the packet's bytes 1-8), 80-95 its
	// flashers 0-15 (bytes 9-10), 96-99 its flipper drivers 0-3 (byte 11 bits 0-3), 100-103 the PIC's
	// PWM outputs (byte 11 bits 4-7), 104-127 its coils 0-23 (bytes 12-14), 128-130 the J8 RGB LED's
	// red, green and blue (GPIO 65, 30, 31: software PWM, 8 steps of a packet)
	static constexpr int OUTPUTS = 131, OUT_LAMP = 0, OUT_FLASH = 80, OUT_FLIP = 96, OUT_PWM = 100, OUT_SOL = 104, OUT_J8 = 128;
	uint32_t history(int n) const { return n >= 0 && n < OUTPUTS ? m_history[n] : 0; }
	// The RGB channels (0-111) as the program last set them (the packet's bytes 17-22, up to two
	// commands of three bytes: a fade speed, never 0, the channel, the level): 0-8 the GI zones'
	// colours (GI3 green, GI3 red, GI2 blue, GI2 green, GI2 red, GI1 blue, GI1 green, GI1 red, GI3
	// blue), then the toys' and the topper's
	static constexpr int RGB_CHANNELS = 112;
	uint8_t rgb(int channel) const { return channel >= 0 && channel < RGB_CHANNELS ? m_rgb[channel] : 0; }
	// The command channel (bytes 15-16): each command's last argument, -1 before the first. 0x12 a
	// byte for the PIC's UART, 0x21-0x24 the PWM outputs' duty (0-255), 0x2a the flippers' strength,
	// 0x30 a query, 0x40-0x48 the J118 RGB LED (red in the command's low nibble, green and blue the
	// argument's nibbles, 0-8 each), 0x51-0x53 the LED controller and the topper's menu, 0x61-0x6a
	// the Bart topper's moves, 0xf1 the drop targets and settings
	int command_arg(int cmd) const { return cmd >= 0 && cmd < 256 && m_cmd_seen[cmd] ? m_cmd_arg[cmd] : -1; }
	uint8_t j118(int colour) const { return colour >= 0 && colour < 3 ? m_j118[colour] : 0; } // 0-8: red, green, blue
	// Copy-protection answers that matched what the program expects (all of them once the key is read)
	uint64_t ccp_answers() const { return m_ccp_answers; }

	// The Saloon kit's board as the program drives it: present once a report reached it; the door's
	// position (0 closed - 255 open) and status (as the board reports it: 0 unknown, 1 closed, 2
	// opening, 3 open, 4 closing); the last door command (1 open, 2 close, 3 the motor nudged); its ten
	// lamps' levels, 0-16 (a pulsing one as it stands): report bytes 2-11, BART 1-5 (the program's
	// lamps 79-83), none, SALOON GI (85), FLASH (84), LOCK 1 and LOCK 2 (copies of lamps 63 and 60)
	static constexpr const char *SALOON_NODE = "/dev/hidraw0";
	static constexpr int SALOON_LAMPS = 10;
	struct saloon_state
	{
		bool present = false;
		uint8_t position = 0, status = 1, command = 0;
		uint8_t lamps[SALOON_LAMPS] = {};
		uint64_t reports = 0, bad = 0;
	};
	const saloon_state &saloon() const { return m_saloon; }
	std::string summary() const;

private:
	std::function<void (const std::string &)> m_log;
	std::function<bool (uint32_t, void *, uint32_t)> m_read;
	std::function<bool (uint32_t, const void *, uint32_t)> m_write;
	void log(const std::string &line) const { if (m_log) m_log(line); }

	// GPIO: banks 0-3 (0x44e07000, 0x4804c000, 0x481ac000, 0x481ae000)
	struct gpio_bank { uint32_t addr = 0, oe = 0xffffffff, dataout = 0; uint32_t regs[1024] = {}; };
	gpio_bank m_gpio[4];
	bool pin(int gpio) const { return (m_gpio[gpio >> 5].dataout >> (gpio & 31)) & 1; }
	uint32_t gpio_datain(int bank) const;
	void gpio_changed(int bank, uint32_t before);
	uint8_t bus_out() const;   // the byte the program puts on the cabinet bus
	uint8_t m_cab_out[2] = {};
	uint16_t m_cab_closed = 0; // switches 0-15 closed (bit n)
	uint64_t m_cab_reads = 0;

	// McSPI0's channel 0
	uint32_t m_spi_addr = 0;
	uint32_t m_spi_regs[1024] = {};
	uint8_t m_spi_rx = 0;
	bool m_spi_enabled = false, m_spi_forced = false;
	uint8_t spi_exchange(uint8_t tx);

	// the PIC
	uint8_t m_pic_switches[8] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }; // active low
	uint16_t m_uart_closed = 0; // switches 80-91 closed (bit n - 80)
	int m_uart_group = 0;       // the six the last answer carried
	uint8_t m_pic_reply[PIC_PACKET] = {};
	uint8_t m_pic_rx[PIC_PACKET] = {}, m_pic_last[PIC_PACKET] = {};
	int m_pic_index = 0;
	uint8_t m_pic_query = 0, m_pic_answer = 0; // the query last asked, and its answer, sent until the next
	uint64_t m_pic_packets = 0, m_pic_bad = 0;
	uint32_t m_history[OUTPUTS] = {};
	uint8_t m_rgb[RGB_CHANNELS] = {}, m_rgb2[RGB_CHANNELS] = {};
	uint64_t m_rgb_commands = 0;
	uint8_t m_cmd_arg[256] = {}, m_cmd_seen[256] = {}; // the command channel: each command's last argument
	uint64_t m_cmd_logged = 0;
	uint64_t m_aux_logged = 0;
	uint8_t m_j118[3] = {};
	// the copy-protection answer: the PIC's state (the last packet's outputs, how many packets in a row
	// kept them) and the program's key table (0x500 bytes: four tables, then a substitution box)
	std::vector<uint8_t> m_ccp_key;
	bool m_ccp_tried = false;
	uint8_t m_ccp_prev[8] = {}, m_ccp_repeat = 0, m_ccp_status = 0;
	uint64_t m_ccp_answers = 0;
	void ccp_answer(const uint8_t *packet);
	void pic_prepare();
	void pic_packet();
	void track_outputs();

	// the FRAM
	std::vector<uint8_t> m_fram = std::vector<uint8_t>(FRAM_SIZE, 0);
	int m_fram_index = 0;
	uint8_t m_fram_cmd = 0;
	uint16_t m_fram_addr = 0;
	bool m_fram_wel = false;
	uint64_t m_fram_reads = 0, m_fram_writes = 0;
	uint8_t fram_byte(uint8_t tx);

	// the Saloon kit's board: the program's usbcp tables (TX 16 rows of 25 bytes, RX 16 of 16), the
	// door (0 closed - 1 open, moving one way, a nudge's end), the answer waiting to be read
	std::vector<uint8_t> m_usbcp_tx, m_usbcp_rx;
	bool m_usbcp_tried = false;
	bool usbcp_tables();
	saloon_state m_saloon;
	double m_door = 0.0;
	int m_door_dir = 0;
	uint64_t m_door_ns = 0, m_nudge_until_ns = 0;
	bool m_spinner_seen = false; // the spinner closed since the last answer
	uint64_t m_door_logged = 0;
	uint8_t m_saloon_answer[64] = {};
	bool m_saloon_ready = false;
	void door_move(uint64_t now_ns);
	uint8_t door_status() const;
	int32_t saloon_report(const uint8_t *report, uint32_t len, uint64_t now_ns);
};
