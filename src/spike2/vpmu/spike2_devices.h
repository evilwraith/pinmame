// license:BSD-3-Clause

// PinMAME Spike 2 subsystem - the CPU board's devices, as the game reaches them through /dev
//
// Ported from Spike 1's model (src/spike1/spike1_devices.h): each device answers the Linux driver
// interface the game uses, so the game's own driver code runs unchanged above it. Spike 2's CPU
// board is an i.MX6: the node bus is a UART (/dev/ttymxc1) with Spike 1's framing, the CPU
// board's own inputs come over SPI (/dev/spidev1.0), the EEPROMs sit on /dev/i2c-1.
//
// What differs from Spike 1:
// - The program is stripped, so the title's tables (boards, devices, switches, coils, LEDs) are
//   found by their structure in the program's data rather than by name (find_tables()).
// - A board identifies itself the Spike 2 way: GetVersion has an eleventh byte, and the version
//   must be the one of the firmware image the game holds for the board - read from the game's own
//   image record, which it builds from the title's encrypted .hex file (node_identity()).
// - GetStatus counts the frames a board took since the last GetStatus, as the game does.
//
// Bring-up stage: devices are modelled as the game's traffic shows they are needed, and what they
// do not model yet is logged once.

#pragma once

#include "spike2_memory.h"
#include "spike2_tv.h"

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

class spike2_devices
{
public:
	enum class kind { none, node_bus, cpu_spi, i2c, rtc, usb_serial, block, other };

	// A read/write/ioctl result that means "block until wait_ns, then call again"
	static constexpr int32_t WAIT = INT32_MIN;
	// A read result that means "no bytes, and the read is over" (a serial read's timeout ran out)
	static constexpr int32_t EMPTY = INT32_MIN + 1;

	struct config
	{
		bool trace = false;   // log every transfer, not only new kinds of traffic
		std::function<void (const std::string &)> log;
		uint64_t wall_base_ns = 0;   // host wall clock at start, for the RTC
		// The program's writable data, where its tables are (they are found by structure)
		uint32_t data_lo = 0, data_hi = 0;
		// ... in this memory when the program running is not the game: one that chooses the code, which
		// runs before the game and reads the game's boards (null: the running program's memory)
		spike2_memory *tables_memory = nullptr;
		// The title's files beside the game program (the node firmware): their names
		std::function<std::vector<std::string> ()> game_files;
		// One of them, whole, by name
		std::function<bool (const std::string &, std::vector<uint8_t> &)> read_game_file;
		// Balls in the trough at power-on; 0: as many as the trough has numbered switches
		uint32_t balls = 0;
		// Also answer for the boards the title marks optional (QR scanner, cabinet lights, topper)
		bool optional_boards = false;
		// The optional boards this model of the title has (bit n: node n), which answer anyway: the
		// title's software serves every model, so a Limited Edition's own equipment is "optional"
		// (Dungeons & Dragons LE's dragon steppers, node 10)
		uint32_t fitted_boards = 0;
		// The model code the cabinet's identity record (EEPROM 0x50, bytes 0-51) names when it is blank
		// - Batman 66's "I0" for an LE (provision_cabinet_record), "I3" for its SLE (which also gets a
		// blank edition record filled: provision_edition_record); empty: it stays blank
		std::string cabinet_model;
		// The manual's coil numbers by name, for a program with no table of them (an older version:
		// its parent set's, so a table made for the parent runs it); a program with the table keeps
		// its own (load_device_table)
		std::vector<std::pair<std::string, uint16_t>> coil_numbers;
		// The program's code, and its PLT entry for a function it imports (0 when it does not):
		// where the factory provisioning's constants are found
		uint32_t text_lo = 0, text_hi = 0;
		std::function<uint32_t (const std::string &)> plt;
		// The framebuffers' sizes, as the game asks them (FBIOGET_VSCREENINFO): /dev/fb0 the LCD,
		// /dev/fb2 the other display (Star Wars' playfield LCD, on the board's HDMI out)
		uint32_t fb0_width = 1360, fb0_height = 768, fb2_width = 480, fb2_height = 272;
	};

	// The i.MX6's unique-ID fuses (/sys/fsl_otp/HW_OCOTP_CFG0/1): this board's
	static constexpr uint32_t OTP_CFG0 = 0x5e2c1a07, OTP_CFG1 = 0x1d10c1d4;

	explicit spike2_devices(spike2_memory &mem) : m_mem(mem) {}

	void start(const config &cfg);
	// What the board keeps across power cycles - its EEPROMs - as one block (Spike 1's layout)
	std::vector<uint8_t> nvram() const;
	void set_nvram(const uint8_t *data, size_t size);
	void power_off() {}

	static kind kind_for_path(const std::string &path);

	// Per open file state the devices keep, owned by the caller's file table
	struct handle
	{
		kind type = kind::none;
		std::string path;
		uint16_t i2c_slave = 0;
		// a serial port's read timing (termios c_cc VMIN, VTIME in 0.1 s) and the read under way
		uint8_t vmin = 1, vtime = 0;
		uint64_t read_deadline_ns = 0;
		uint32_t spi_speed_hz = 0; // an SPI device's clock (SPI_IOC_WR_MAX_SPEED_HZ)
	};
	void mapped(const handle &h, uint32_t addr, uint32_t len);

	// Results follow the system-call convention - a byte count or value, or -errno - or WAIT (try
	// again at wait_ns). An ioctl that takes time (an SPI transfer on the wire) gives its result with
	// wait_ns set: the caller gets it then
	int32_t read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	bool readable(const handle &h, uint64_t now_ns) const;

	// Switches, as the title's own tables define them
	struct switch_info
	{
		uint16_t number = 0;        // the manual's Switch Reference number; the CPU board's are 101 and up
		uint8_t node = 0, position = 0;
		bool active_high = false;   // the wire reads 1 when the switch is closed
		std::string name;
	};
	const std::vector<switch_info> &switches() const { return m_switches; }
	const switch_info *find_switch(const std::string &name) const;
	void set_switch(uint8_t node, uint8_t position, bool closed, uint64_t now_ns);
	bool switch_closed(uint8_t node, uint8_t position) const { return (m_sw_closed[node & 127][(position >> 3) & 7] >> (position & 7)) & 1; }
	bool switch_active_high(uint8_t node, uint8_t position) const { return (m_sw_active_high[node & 127][(position >> 3) & 7] >> (position & 7)) & 1; }
	// For the log: the closures each switch showed the game since the last call ("46x40 53x2"), and
	// the count starts over
	std::string switch_tally();

	// Coils and LED channels, as the title's own tables name them
	struct output_info
	{
		uint16_t number = 0;        // the manual's Driver or Light Reference number
		uint8_t node = 0;
		uint16_t position = 0;     // an LED channel can be past 255 (a bank form update, see led_update())
		std::string name;
		uint16_t kind = 0;          // LED channels: the LED table's class bits
	};
	// the CPU board's inputs are numbered from 101, or from 1001 when the title's own switches go
	// past 100 (Dungeons & Dragons' cabinet: 96-104)
	static constexpr uint16_t CPU_SWITCH_BASE = 100;
	static constexpr uint16_t CPU_SWITCH_BASE_HIGH = 1000;
	static constexpr uint16_t TOPPER_SWITCH_BASE = 120;
	const std::vector<output_info> &coils() const { return m_coils; }
	const std::vector<output_info> &leds() const { return m_leds; }
	uint8_t coil_level(uint8_t node, uint8_t position, uint64_t now_ns) const;
	// the coil's rule (0x41) is on: its trigger fires it on the board
	bool coil_reflex_armed(uint8_t node, uint8_t position) const { return node <= 127 && position < COILS_PER_NODE && m_coil[node][position].reflex; }
	uint8_t led_level(uint8_t node, uint16_t position, uint64_t now_ns) const;
	// The CPU board (node 0), or a node board that answers the bus (the title's own, and the
	// optional ones this model fits)
	bool board_answers(uint8_t node) const;

	// Power: the coin door interlock switch carries the coils' 48 V (door open: none, unless the
	// interlock is pulled out to its service position); the node bus's own power is the game's
	// to switch (the bridge's command 0x07; with the door open the title's "COIN DOOR OPEN NODEBUS
	// POWER" adjustment decides). A coil drives only with both, an LED only with the node bus's.
	bool high_voltage() const { return !m_interlock_found || switch_closed(m_interlock_node, m_interlock_position); }
	bool node_bus_powered() const { return m_node_power; }
	bool motor_at(size_t i, int16_t &position, bool &moving, uint64_t now_ns) const;
	// For a list of the machine's devices: what the i-th motor of motor_at() is - its board, its kind,
	// what its position means and the switches that follow it - or "" past the last
	std::string motor_description(size_t i) const;
	// The motor_at() index of the toy this coil (or LED channel) drives, -1 for none. A toy on a
	// board's motor channel has no coil or LED of its own
	int toy_driven_by(const output_info &o, bool coil) const;
	// Whether this LED channel drives a motor, not a light: a motor command's channel (0x50), a drive
	// line a motor channel's set-up names (0x51 / 0x57), a line a toy the library moves runs on, or one of the
	// LED table's motor class (0x80).
	// Some titles give such lines the numbers of cabinet lamps (Batman 66's crane: 4-6, its Action Button)
	bool led_drives_motor(const output_info &led) const;
	// The mechanism behind an encoder motor channel (Bond 007's jetpack): its stops, in counts from
	// the edge of its home zone, and its speed at full duty. Unlinked, it has no stops and runs 50
	// counts a second; it stands just inside the home zone at power-on
	void link_encoder_motor(uint8_t node, uint8_t channel, int16_t low_stop, int16_t high_stop, uint16_t counts_per_s);
	// Batman 66's Villain Vision, an lcdnode (see tv_command): the still the board shows now (its
	// number, as the game asks for it) and its brightness, 0-255; false while the game has asked
	// for none or there is no such board
	bool tv_at(uint64_t now_ns, uint32_t &still, uint8_t &level, uint32_t *last = nullptr) const; // last: its run's end

	// Bring-up statistics
	uint64_t node_bytes_written() const { return m_node_written; }
	const std::map<uint32_t, uint64_t> &node_bus_counts() const { return m_nb_counts; }

private:
	// A 24xx-series serial EEPROM: a two-byte word address, then sequential bytes from there
	struct eeprom
	{
		uint16_t slave = 0;
		std::vector<uint8_t> data;
		uint32_t pointer = 0;
	};
	// A chip on I2C that the game reads and writes as 16-bit registers at 16-bit addresses (the
	// SGTL5000 codecs): what it writes is kept, and reads come back from that
	struct regfile
	{
		uint16_t slave = 0;
		std::map<uint16_t, uint16_t> reg;
		uint16_t pointer = 0;
	};

	spike2_memory &m_mem;
	config m_cfg;
	std::vector<eeprom> m_eeproms;
	std::vector<regfile> m_regfiles;
	uint64_t m_node_written = 0;

	// The title's tables, found by structure (find_tables())
	struct board
	{
		uint8_t node = 0;
		uint16_t kind = 0;          // index in the board kinds table
		bool optional = false;
		std::string name;           // e.g. "PLAYFIELD"
		std::string firmware;       // the board kind's firmware family, e.g. "pinnode"
		uint32_t kind_id = 0;       // the kind's part number as a number, e.g. 520531900 (520-5319-00)
	};
	std::vector<board> m_boards;    // by the device table's board index
	struct device { uint32_t number = 0; std::string name; uint16_t board = 0, position = 0, type = 0, flags = 0; };
	std::vector<device> m_devices;  // the device table
	bool find_tables();
	uint32_t m_coil_table[3] = {}, m_led_table[3] = {}, m_sw_table[3] = {}; // {entries, count, size}
	bool m_coil_packed = false; // the coil table's device index and number share a word (+28), as Deadpool's SDK has them

	// Node bus: the link to the playfield and cabinet node boards
	std::deque<uint8_t> m_nb_reply;          // reply bytes waiting for the game's read
	std::vector<uint8_t> m_nb_nodes;         // the boards that answer
	// How the game hears of a change: a board raises a service request when an input in its
	// service mask changes as it shows it, and the bridge's poll names the lowest address with a
	// request that may answer polls (traffic flags, command 0xf0); reading the inputs clears it
	struct service
	{
		bool request = false, may_answer = true;
		uint16_t mask[4] = { 0xffff, 0xffff, 0xffff, 0xffff }; // 0x71; no title sends it: every input
		uint64_t changed_ns = 0;             // its inputs' last change, for the age word
	};
	service m_service[128];
	// An lcdnode (Batman 66's Villain Vision): a small screen that shows stills it holds itself, by
	// number (spike2_tv.h)
	struct tv_board
	{
		uint8_t node = 0;
		spike2_tv_playback play;
		uint8_t level_from = 0, level_to = 0; // brightness, fading from..to since fade_ns
		uint64_t fade_ns = 0, fade_for_ns = 0;
	};
	tv_board m_tv;
	bool tv_command(const uint8_t *data, uint32_t n, uint64_t now_ns, std::string &note, uint8_t *reply, uint32_t reply_len);
	uint8_t tv_level(uint64_t now_ns) const;
	void service_reset(uint8_t node);
	std::map<uint32_t, uint64_t> m_nb_counts;   // (cmd << 8 | node) -> frames
	std::set<uint32_t> m_nb_logged;          // (node << 8 | command) already reported as not modelled
	uint32_t m_nb_received[128] = {};        // frames each board took since its last GetStatus
	bool m_node_power = true;                // the node bus's power (bridge command 0x07)
	void set_node_power(bool on, uint64_t now_ns);
	bool m_interlock_found = false;          // the coin door interlock switch
	uint8_t m_interlock_node = 0, m_interlock_position = 0;
	const board *board_at(uint8_t node) const;

	// What a board reports about itself: the firmware it runs (the image the game holds for its
	// kind and chip) and the chip
	struct identity
	{
		bool known = false, from_header = false, from_record = false;
		std::string file;            // the firmware file it was matched with
		uint8_t version[4] = {};     // major, minor, patch, and the fourth byte GetVersion ends with
		uint32_t part = 0;           // NXP part ID (the IAP ReadPartID value)
	};
	std::map<uint8_t, identity> m_identity;
	const identity &node_identity(uint8_t node);

	// A board's config block: 64 bytes in its flash, kept across firmware updates, that its firmware
	// reads back on 0xf2 [offset] eight at a time (pinnode 1.44.0's 0x2a9c: an offset past 0x38
	// reads from 0). The game reads it from every LPC13xx board on firmware 1.21.1 or later. A board
	// starts with its kind's factory block (config_block()), or zeros
	std::map<uint8_t, std::array<uint8_t, 64>> m_config;
	const std::array<uint8_t, 64> &config_block(uint8_t node);
	bool hex_header_version(const std::string &file, uint8_t version[4]);
	bool image_record_version(const std::string &family, uint32_t chip_family, uint8_t version[4]);

	// Spike 2's pinnode motor channel (0x51 sets it up), as pinnode 1.33.0 runs one (its own code in
	// a bench, 2026-12-09): it runs toward A (-1) or B (+1) until an input it watches is active - the
	// end it runs toward (0x53 A, 0x54 B), or its target (0x55, which no end stops) - or its countdown
	// runs out; 0x58 runs for a time, through the ends. After an arrival it keeps driving for the
	// set-up's settle 1, then waits out settle 2 with the drive off, "running" all the while. Jurassic
	// Park's T-Rex head: A Up, B Down. A channel with no ends (Black Knight: Sword of Rage's flail)
	// turns: it runs until its target, a stop, a new set-up or run, or the countdown
	struct motor
	{
		bool logged = false;
		int8_t input_a = -1, input_b = -1, until = -1;
		// The inputs as the board takes them: bit 6 used, bit 7 active when the wire is high (a switch
		// open: Elvira's house ramp is at Up or Down when that switch opens), bits 0-5 the input
		uint8_t id_a = 0, id_b = 0, id_until = 0, id_watch = 0;
		// The set-up's watch input (its fourth byte, 0x40 | input): each time it closes, the countdown
		// starts over - Black Knight's flail spins with Flail Motor Opto 1 there and a countdown of
		// 31250 / power ms, its stall time-out
		int8_t watch = -1;
		bool watch_was = false;
		int8_t drive = 0;              // -1 toward A, +1 toward B, 0 stopped (running: settling too)
		uint8_t power = 0;             // the run's power byte (0-255)
		// The set-up's soft start and stop (bytes 10 and 11): the board fades a run's drive line up from
		// nothing over `accel` units and down over `decel` as it stops, a unit 20.48 of its ticks (16 ms at
		// its 1280 Hz; pinnode 1.33.0's LED fade, 0x4934 and 0x4a40). JAWS' fin: 35 and 10, the game's Fin
		// Motor Acceltime / Deceltime. `run_start_ns`: when the drive this run has started from nothing
		uint8_t accel = 0, decel = 0;
		uint64_t run_start_ns = 0;
		uint64_t countdown_ns = 0;     // the run's countdown, 0: none (the game sends 0 for "no limit")
		uint64_t run_end_ns = 0;       // when it runs out: UINT64_MAX with none
		// What the run stops on: an end (0x53 / 0x54), a target (0x55; with none and flags bit 1, the
		// end it runs toward, status 0x80), only its time (0x58), or a pattern of A and B (0x5b)
		enum class run_kind : uint8_t { end, go, timed, pattern } kind = run_kind::end;
		bool stop_at_end = false;
		// 0x5b's: the A / B levels it runs to (bit 1 A, bit 0 B - pinnode 1.33.0 keeps only the second
		// byte's bit 0, so A wanted is always 0), and whether both ends are inputs (else no match ever)
		uint8_t pattern = 0;
		bool pattern_ok = false;
		// The set-up's settle times (ticks = ms, bytes 15-16 and 17-18: Batman 66's turntable 1250,
		// 0; Elvira's diverter 500), and this run's: driving until settle1_end_ns, running until
		// settle_end_ns
		uint16_t settle1 = 0, settle2 = 0;
		bool settling = false;
		uint64_t settle1_end_ns = 0, settle_end_ns = 0;
		// How the last run ended, which 0x52 reports until the next run starts: 0x08 at A, 0x10 at
		// B, 0x20 at its target (0x55), 0x40 the board gave up (time up), 0x80 at an end a 0x55 with
		// no target stopped at, 0x800 a timed run's time up. Not where the inputs are: Jurassic Park
		// reads 0x08 as "the head ended at Up" (0x1d1f08) - a level there failed every move away from
		// Up. `arrive`: this run's bit at its target; the first status after a start says running even
		// when the run has already ended. `figure`: the input it last stopped at, 0x52's first half -
		// Elvira and Batman 66 take their toy's place from it
		uint16_t result = 0, arrive = 0, figure = 0;
		bool moving_owed = false;
		// A channel with no ends whose drive lines' name has optos (Black Knight's FLAIL MOTOR A0 / A1
		// and FLAIL MOTOR OPTO 1 / 2): a flag on the shaft turns past them. Its angle, in degrees, as
		// of angle_ns; opto k sits at (k - 1) * 90 degrees (motor_find_optos)
		struct opto { int8_t input = -1; double at = 0.0; };
		std::vector<opto> optos;
		double angle = 0.0;
		uint64_t angle_ns = 0;
		// A channel set up with an encoder (both of 0x51's encoder inputs named) the board runs on
		// its own (encoder_command); none of the fields above apply to it
		int toy = -1;                  // its toy in m_toys, which the library moves
		bool encoder = false;
		struct encoder_run
		{
			// the set-up's inputs (bit 6 used, bit 7 active when the wire is high, bits 0-5 the input)
			// and outputs, the duty ramp and the least duty a go ends at, and the ticks to wait once a
			// home or away switch is found
			uint8_t home_in = 0, away_in = 0, watch_in = 0, enc_a = 0, enc_b = 0;
			uint8_t out_down = 0, out_up = 0, ramp = 0, least = 0;
			uint16_t settle[2] = {};
			int8_t sign_down = -1;          // which way out_down moves the mechanism (out_up: the other)
			// the board's loop
			uint8_t state = 1, phase = 0, speed = 0, flags = 0, duty = 0;
			bool down = false;
			uint16_t status = 0;
			int16_t position = 0, target = 0, start = 0, mid = 0;
			uint32_t acc = 0, step = 0;     // the duty times 256, and its change a tick
			uint16_t timeout = 0, timeout_left = 0, settle_left = 0;
			uint8_t last_raw = 0;           // the home, away and watch inputs active at the last tick
			int32_t counted = 0;            // the mechanism's count as the encoder last counted it
			uint64_t at_ns = 0;             // the loop has run up to here
		} enc;
	};
	std::map<uint32_t, motor> m_motors;      // (node << 8 | motor)
	// An encoder motor's mechanism: where it is, in counts from the edge of its home zone (the home
	// switch is closed below 0), its stops and its speed at full duty. It keeps its place over a
	// reset of the boards
	struct mechanism { double x = -0.5, low = -30000.0, high = 30000.0, counts_per_s = 50.0; };
	std::map<uint32_t, mechanism> m_mechanics; // (node << 8 | motor)
	// A motor toy the library runs as its mechanism (toy_rules in spike2_devices.cpp): the switches
	// along it, in order from its channel's A (a loop: in the order a +1 run passes them, each the
	// same share of a turn apart), how long a run takes from end to end (a loop: once round), each
	// switch's half window as a share of the track, and where it is, 0-1. It moves while its channel
	// drives, and stands still while the board settles (a cam's or Geneva drive's dwell). A lock switch
	// (Batman 66's turntable, 63) closes once it has stood at a place for lock_ns. A channel takes
	// the toy whose switch its set-up names first; it keeps its place over a reset of the boards
	// What drives a toy: a node board's motor channel (it runs the toy as its set-up and runs say),
	// a coil (a motor on a driver: one way round while it is on), or a motor's LED lines (an
	// H-bridge: an enable line, if any, and one line for each way)
	enum class toy_drive : uint8_t { channel, coil, lines };
	struct toy
	{
		std::string name;
		uint8_t node = 0;
		uint32_t key = UINT32_MAX;     // its motor channel (node << 8 | channel), once one names it
		toy_drive drive = toy_drive::channel;
		uint8_t out_node = 0;          // a coil's or LED lines' board
		int16_t out[3] = { -1, -1, -1 }; // a coil: [0]; LED lines: the enable (-1: none), toward B, toward A
		bool loop = false, open_at_place = false;
		uint64_t travel_ns = 1000000000ull;
		uint8_t ref_power = 0;         // a channel's: travel_ns is end to end at this power (0: at any power)
		double half = 0.03, x = 0.0;
		std::vector<std::pair<uint8_t, double>> places; // input, place 0-1
		int8_t lock = -1;
		uint64_t lock_ns = 0;
		uint64_t at_ns = 0;            // moved up to here
		uint64_t rest_ns = 0;          // standing still since; UINT64_MAX while it moves
	};
	std::vector<toy> m_toys;
	bool m_motors_busy = false;        // a toy's switches call back into the motors: once is enough
	void toys_find();
	void toy_attach(uint32_t key, motor &m, uint64_t now_ns, int8_t target = -1);
	void toy_run(uint8_t node, motor &m, toy &t, uint64_t now_ns);
	void toy_switches(toy &t, uint64_t now_ns);
	void toys_tick(uint64_t now_ns);   // the toys a coil or LED lines drive, up to now
	int toy_drive_at(const toy &t, uint64_t now_ns) const; // -1 toward A, +1 toward B, 0 stopped
	int pattern_bits(uint8_t node, uint8_t id) const; // 0x5b's view of an input: its bit if active, inputs 0-7 of a word only
	void motor_step(uint8_t node, motor &m, uint64_t now_ns);
	void encoder_command(uint8_t node, uint32_t key, uint8_t cmd, const uint8_t *data, uint32_t n, uint64_t now_ns);
	void encoders_run(uint64_t now_ns);
	void encoder_tick(uint8_t node, motor::encoder_run &e, mechanism &k, uint64_t now_ns);
	void encoder_drive(motor::encoder_run &e, uint8_t duty, bool down, int32_t timeout);
	bool encoder_input(uint8_t node, uint8_t id, bool &active) const; // false for an unused input
	uint8_t encoder_pins(uint8_t node, const motor::encoder_run &e) const;
	void encoder_switches(uint8_t node, const motor::encoder_run &e, const mechanism &k, uint64_t now_ns);
	void motor_find_optos(uint8_t node, motor &m, const uint8_t *lines, uint32_t count, uint64_t now_ns);
	void motor_run(uint8_t node, motor &m, motor::run_kind kind, uint8_t until, int8_t drive, uint8_t power, uint32_t ticks, bool stop_at_end,
		uint64_t now_ns);
	void motor_watch(uint8_t node, uint64_t now_ns);  // a channel stops on the input it watches
	void motor_turn(uint8_t node, motor &m, uint64_t now_ns);
	void motor_flags(uint64_t now_ns);
	bool motor_opto_made(const motor &m, double angle, const motor::opto &o) const;
	// the drive as the mech shows it: on through settle 1, off in settle 2
	int8_t motor_drive(const motor &m, uint64_t now_ns) const
	{
		if (m.settling) return now_ns < m.settle1_end_ns ? m.drive : 0;
		return m.drive && now_ns < m.run_end_ns ? m.drive : 0;
	}
	bool motor_input_active(uint8_t node, uint8_t id) const { bool a = false; return encoder_input(node, id, a) && a; }
	void motor_arrive(motor &m, uint16_t result, int8_t input, bool settle, uint64_t now_ns);
	// Spike 2's stepper board, tmc5041node: three TMC5041 chips of two motors each, motors 0-5. The
	// board turns the game's commands into the chip's ramps; one step of the protocol is a full step
	// (256 of the chip's microsteps). Its motors here: Bond's score reels (an axis that turns, its
	// opto once a turn) and Dungeons & Dragons' dragon (two linear axes, limit switches at the ends)
	struct stepper
	{
		// the game's set-up (0x32)
		bool set_up = false, logged = false;
		bool pinnode = false;          // a pinnode's own stepper (Jurassic Park's T-Rex sweep), not the stepper board's
		bool replace = false;          // a move may replace one still running (else it is refused)
		uint16_t home_distance = 0;    // the most a home travels
		uint32_t home_speed = 0;       // steps a second
		int8_t limit[2] = { -1, -1 };  // the inputs that stop a home: [0] going negative (set-up byte 5), [1] positive (byte 6)
		// the axis itself: positions in steps; a turning one counts them modulo a turn
		bool turning = false;
		int32_t length = 0;            // a linear axis: from its negative end (0) to its positive end
		// the move under way: from `from` to `to` over [start_ns, end_ns]; a home stops at its limit
		int32_t from = 0, to = 0;
		uint64_t start_ns = 0, end_ns = 0;
		bool homing = false, stopped = false; // a home under way; the last move was stopped (0x33)
		bool refused = false;          // a move was refused since the last status read (flag bit 5)
		// the board's own inputs for the motor, by name beside its limit switch's ("Reel 1 at
		// Destination Virtual", "Reel 1 Stopped Virtual", "Dragon LR Reset Detected"); -1 for none
		int8_t at_destination_input = -1, stopped_input = -1, reset_input = -1;
		uint64_t settled_ns = 0;       // when its status inputs show the end of the last move
	};
	std::map<uint32_t, stepper> m_steppers;  // (node << 8 | motor)
	static constexpr int32_t STEPS_PER_TURN = 200;     // a turning axis (Bond's reels: 20 steps a digit)
	static constexpr uint32_t PINNODE_STEPS_PER_S = 200; // a pinnode stepper's home, and a move that names no speed
	static constexpr int32_t OPTO_STEPS = 3;           // ... its home opto sees the notch over these steps
	static constexpr uint64_t STATUS_SETTLE_NS = 10000000; // the status inputs follow the motor's stop
	int32_t stepper_position(const stepper &s, uint64_t now_ns) const;
	bool stepper_moving(const stepper &s, uint64_t now_ns) const { return now_ns < s.end_ns; }
	bool stepper_at_limit(const stepper &s, int side, int32_t position) const;
	void stepper_move(stepper &s, int32_t to, uint64_t duration_ns, uint64_t now_ns);
	void stepper_home(stepper &s, uint8_t dir, uint64_t now_ns);
	void stepper_switches(uint64_t now_ns);
	// An input the stepper board drives itself (a limit, its own status) reads 0 on the wire while
	// asserted, as a closed switch does, whatever the title's active-high flag says
	void set_input_asserted(uint8_t node, uint8_t input, bool asserted, uint64_t now_ns);

	// Coils, as on Spike 1: a pulse and a hold phase, or a reflex on a switch the board watches
	static constexpr uint32_t COILS_PER_NODE = 16;
	struct coil
	{
		uint8_t power1 = 0, power2 = 0;
		uint64_t phase1_end_ns = 0, phase2_end_ns = 0;
		bool holding = false;
		bool reflex = false;
		// 0x41 switch bytes 2-4, and on Spike 2 8-9: the inputs that fire the coil, any of them; 5: the
		// end-of-stroke switch
		uint8_t trigger[5] = {}, eos = 0;
		// 0x41 switch byte 6: the input that ends the coil's run, however it started (Jurassic Park's
		// raptor motor runs until Motor 1, switch 44, closes)
		uint8_t stop = 0;
		uint8_t reflex_power1 = 0, reflex_power2 = 0;
		// the rule's times: 1 (the pulse), 2 (the hold after it, whether the rule or a short 0x40 fired
		// it), 3 (the lockout)
		uint32_t reflex_pulse_ms = 0, reflex_hold_ms = 0, reflex_holdoff_ms = 0;
		// a flipper's rule (0x41 byte 44 or 46 set): its hold lasts while the trigger stays active, not
		// its time 2
		bool hold_while_active = false;
		// the lockout's end: it runs from the fire, and a trigger that moves in it starts it again
		uint64_t holdoff_end_ns = 0;
		bool trigger_was_active = false;
		// the end-of-stroke switch (a held rule, 0x41 bytes 44 and 45 - see coil_reflex): once it
		// opens, at least time 2 after the fire, the pulse ends within byte 45's time; closing again
		// in the hold, the flipper knocked back, it fires the pulse again, byte 44 times a fire
		uint32_t eos_tail_ms = 0;
		uint8_t repulses = 0, repulses_left = 0;
		bool eos_was_active = false;
		uint64_t eos_min_end_ns = 0;   // the fire (or re-pulse) + time 2: the end-of-stroke cut no sooner
		uint64_t eos_cut_ns = 0;       // when the open end-of-stroke cuts the pulse (0: not open)
		uint64_t uncut_end_ns = 0;     // the pulse's end before that cut, should it close again first
		// inputs the board drives for the rule (0x41 bytes 33, 34 here - the spike2docs notes' 34,
		// 35: 0x40 | input, 0x80 for a 1 when on): "fired" while the coil it fired runs, "locked
		// out" while its lockout runs
		uint8_t fired_input = 0, locked_input = 0;
		bool from_rule = false;   // the coil runs because the rule fired it
		// A fire of MAX_CHECK_PULSE_MS or less is the game's driver check (at boot it fires every
		// coil for 1 ms, one at a time): too short to move anything, so nothing outside sees it
		bool check_pulse = false;
	};
	static constexpr uint32_t MAX_CHECK_PULSE_MS = 2;
	coil m_coil[128][COILS_PER_NODE];
	void rule_inputs(uint8_t node, uint64_t now_ns);
	// An input the board drives to a level of its own (0 or 1 on the wire)
	void set_input_level(uint8_t node, uint8_t input, bool level, uint64_t now_ns);
	uint16_t m_coil_mask[128] = {};
	// A pinnode's magnetic angle sensor (0x61; Bond 60th's free-turning wheel): its sample is on
	// twelve inputs from the base the game names - the angle's ten bits, then Weak - and the board
	// drives base + 11 itself, to 1 when the angle has moved past the threshold from the angle it
	// last reported (see 0x61)
	struct angle_sensor { bool on = false; uint8_t base = 0; uint16_t threshold = 0, reported = 0; };
	angle_sensor m_angle[128];
	uint16_t angle_sample(uint8_t node) const;
	void angle_watch(uint8_t node, uint64_t now_ns);
	// A pinnode's quadrature counters (0x60; Batman 66's Batmobile spinner, two optos): eight a board,
	// each on two inputs A and B, counting every change of them until the game reads the count (see
	// 0x60). count is the board's own signed figure, steps the changes, way the last direction
	struct quadrature { uint8_t a = 0, b = 0, state = 0, steps = 0; int8_t count = 0, way = 1; };
	static constexpr uint32_t QUADRATURE_COUNTERS = 8;
	quadrature m_quadrature[128][QUADRATURE_COUNTERS] = {};
	void quadrature_step(uint8_t node, uint8_t input);
	// A magnet sensor board's magnet (0x50 with six bytes; Metallica Remastered's coffin): the board
	// looks for a ball, grabs and holds it by itself, and tells the game on its own inputs 1-3. The
	// table gives it the ball (input 0) and takes the magnet from the mech (motor_at)
	struct magnet
	{
		enum class state : uint8_t { idle, ready, grabbing, holding };
		state is = state::idle;
		uint8_t mode = 0;              // MAGNET_IDLE ... MAGNET_GRAB, as sent
		uint32_t grab_ms = 0;
		uint64_t grab_end_ns = 0;
		uint64_t gone_ns = 0;          // holding, and the ball not seen since (0: seen)
	};
	magnet m_magnet[128];
	bool magnet_fitted(uint8_t node) const;
	void magnet_command(uint8_t node, const uint8_t *data, uint64_t now_ns);
	void magnet_watch(uint8_t node, uint64_t now_ns);
	void magnet_set(uint8_t node, magnet::state is, uint64_t now_ns);
	int magnet_level(uint8_t node) const; // 0 idle, 1 looking for a ball, 2 the magnet is on
	void coil_fire(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns, std::string &note);
	void coil_reflex(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns, std::string &note);
	void run_reflexes(uint8_t node, uint64_t now_ns);
	bool reflex_switch_active(uint8_t node, uint8_t sw) const;
	bool reflex_triggered(uint8_t node, const coil &c) const;

	// LEDs, as on Spike 1
	static constexpr uint32_t LED_CHANNELS = 96;  // a bank: what one update reaches
	static constexpr uint32_t LED_BANKS = 8;      // a board's channels: LED_BANKS x LED_CHANNELS
	static constexpr uint64_t LED_FADE_UNIT_NS = 16000000;
	struct led_channel {
		uint8_t from = 0, to = 0;
		uint64_t start_ns = 0, end_ns = 0;
		bool motor = false;    // driven by a motor command (0x50): its level is motor_level, which neither
		uint8_t motor_level = 0; // the LED mask nor the LED updates (every channel, 0 for these) change
		bool drive_line = false; // a drive line a motor channel's set-up names (0x51 / 0x57): the board's own
		uint8_t at(uint64_t now_ns) const;
	};
	std::vector<led_channel> m_led = std::vector<led_channel>(128 * LED_BANKS * LED_CHANNELS);
	uint8_t m_led_mask[128][LED_CHANNELS / 8] = {};
	bool led_update(uint8_t node, uint8_t cmd, const uint8_t *data, uint32_t len, uint64_t now_ns);
	bool led_update_run(uint8_t node, const uint8_t *data, uint32_t len, uint64_t now_ns);
	void led_set(uint8_t node, uint16_t position, uint8_t level, uint8_t fade, uint64_t now_ns);

	std::vector<output_info> m_coils, m_leds;

	// Switches: closed bits per board and position, and the title's switch list
	std::vector<switch_info> m_switches;
	uint8_t m_sw_closed[128][8] = {};
	uint8_t m_sw_active_high[128][8] = {};
	uint8_t m_sw_read[128][8] = {};    // closed as the board shows them to the game
	uint16_t m_sw_pending[128][64] = {};  // changes of the switch the board has not shown yet
	uint32_t m_sw_shown_closures[128][64] = {}; // closures shown the game, for switch_tally()
	uint64_t m_sw_shown_ns[128][64] = {}; // when the shown level last changed
	uint64_t m_sw_raw_ns[128][64] = {};   // when the first change not shown yet came
	// Each input's debounce (command 0x70: on and off times in board ticks), which the board
	// shows as the least time a level stands: here a closure, however short, stands its "off"
	// time and at least MIN_CLOSED_NS, an opening its "on" time and at least MIN_OPEN_NS - every
	// closure reaches the game
	uint8_t m_debounce[128][64][2] = {};
	static constexpr uint64_t MIN_CLOSED_NS = 40000000; // two of the game's 60 Hz switch passes (33.3 ms) and a margin
	static constexpr uint64_t MIN_OPEN_NS = 17000000;   // one pass: the game reads a board within ~8 ms of its request
	static constexpr uint16_t MAX_PENDING = 128;         // changes waiting to show: a spinner's ~3 s
	void inputs_update(uint8_t node, uint64_t now_ns);
	void load_device_table();
	void wire_bytes(uint8_t node, uint8_t *out, uint32_t len);
	int32_t cpu_spi_message(const handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &duration_ns, std::string &note);

	void log(const std::string &line) const { if (m_cfg.log) m_cfg.log(line); }
	bool first_time(const std::string &what) { return m_cfg.trace || m_unmodelled.insert(what).second; }
	std::set<std::string> m_unmodelled;
	eeprom *find_eeprom(uint16_t slave);
	static constexpr uint32_t FACTORY_AT = 0x40, FACTORY_END = 0x100; // the factory config in EEPROM 0x50
	static constexpr uint32_t CABINET_END = 52; // the cabinet's identity record, EEPROM 0x50 at 0
	bool m_cabinet_checked = false;
	void provision_cabinet_record(eeprom &e);
	static constexpr uint32_t EDITION_AT = 0x1e4, EDITION_SIZE = 16; // Batman 66's edition record, EEPROM 0x50
	bool m_edition_checked = false;
	void provision_edition_record(eeprom &e);
	bool m_factory_checked = false;
	void provision_factory_config(eeprom &e);
	bool find_factory_constants(uint8_t key_constant[16], uint8_t iv[16]);
	int32_t i2c_rdwr(uint32_t arg, uint64_t now_ns, std::string &note);
	// A chip the game reaches by SMBus: 8-bit registers and a pointer
	struct smbus_chip { std::map<uint8_t, uint8_t> reg; uint8_t pointer = 0; };
	std::map<uint16_t, smbus_chip> m_smbus;
	int32_t i2c_smbus(uint16_t slave, uint32_t arg, uint64_t now_ns, std::string &note);
	void rtc_registers(smbus_chip &chip, uint64_t now_ns);
	int32_t i2c_transfer(uint16_t slave, bool read, uint8_t *p, uint32_t len, uint64_t now_ns, std::string &trace);
	int32_t node_bus_write(uint32_t buf, uint32_t len, uint64_t now_ns, std::string &note);
	int32_t node_bus_read(uint32_t buf, uint32_t len);
	void node_bus_frame(const uint8_t *frame, uint32_t len, uint64_t now_ns, std::string &note);
	void node_bus_bridge(const uint8_t *msg, uint32_t len, uint64_t now_ns, std::string &note);
	void node_bus_reply(const uint8_t *data, uint32_t len, uint8_t status = 0);
	// where guest_read, guest_u32 and guest_name look: config::tables_memory while the tables are read
	spike2_memory *m_read_mem = nullptr;
	spike2_memory &read_mem() { return m_read_mem ? *m_read_mem : m_mem; }
	bool guest_read(uint32_t addr, void *dst, uint32_t len) { return read_mem().read(addr, dst, len); }
	uint32_t guest_u32(uint32_t addr) { uint32_t v = 0; read_mem().read32(addr, v); return v; }
	std::string guest_name(uint32_t list); // the English name of a name list: [u32 -> string] x languages
};
