// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the devices of Pedretti's 2.0 kits: FunHouse 2.0 / Rudy's
// Nightmare, and Whirlwind: Total Chaos
//
// Pedretti's kit for the 1990 Williams FunHouse is a Raspberry Pi 4 running `pinterface` (an ARMv8-A
// AArch32 Linux program) against a FAST FP-CPU-2000 board that drives the original playfield. The
// program talks to:
//
//   /dev/ttyACM0          the FAST board: lines ending in '\r', hex operands. ID:/VER: want the board's
//                         identity, which must be one of the serials the program allowlists; SA:
//                         wants the switch image; WD: is the watchdog; TL:, DL:, L1:, GI: drive coils,
//                         driver rules, lamps and GI strings
//   /dev/ttyACM1          the WPC emulation board (the classic game only): one VER: in Rudy's
//   /dev/ttyACM2          the FAST expansion board: RS@<addr>:<led><rrggbb> RGB writes
//   tcp:127.0.0.1:2222    the PinSound XL daemon: a greeting on connect, VERSION to #GETVERSION, then
//                         sound commands, one a line ('\n')
//
// Numbers are the kit's: switches by roster number 1-96 (FAST switch id = roster - 1, bit (n-1)%8 of
// SA: byte (n-1)/8, 1 = closed); drivers, lamps and GI 0-based on the wire (Williams solenoid = driver
// + 1, lamp matrix = wire lamp + 1, GI string = wire + 1).
//
// Whirlwind's kit (kit::WHIRLWIND) is the same program on the same boards, for a System 11B machine.
// Its FAST board differs in this:
//   - it has no list of serials: any identity with the board's name will do (plain_identity)
//   - DR: asks for the A/C select relay, driver 0x13. The program looks at the fifth character of the
//     answer, '1' while the relay is on, and has it changed before a coil of the other side fires
//   - A1:<xx> is the machine's auxiliary latch, five outputs, low when on: the two lightning, the
//     middle and the right thunder flashers of the back panel, the blower and the spinning wheels, as
//     the Williams game's solenoids 37-41 have them. The program writes it on every pass
//   - the GI relays and the flippers' are drivers (0x12, 0x17, 0x1e), held on and off; there is no GI:
//   - no driver is the mouth's
// The program flushes the line both ways right after each write: the board has not answered by then, so
// an answer to what was written in the last millisecond is still to come and is kept.

#pragma once

#include "cgc_devices.h"
#include "cgc_memory.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

class cgc_fh2 final : public cgc_title_devices
{
public:
	static constexpr int SWITCHES = 112;  // 14 bytes of SA: image
	static constexpr int DRIVERS = 64;
	static constexpr int LAMPS = 64;
	static constexpr int GIS = 8;
	static constexpr int RGBS = 128;
	enum class kit { FUNHOUSE, WHIRLWIND };

	explicit cgc_fh2(cgc_memory &mem, kit k = kit::FUNHOUSE) : m_mem(mem), m_kit(k) {}

	// The FAST board's identity line: "IS:NET FP-CPU-2000  02.21 " and 32 hex digits, one of the
	// program's allowlisted serials (cgc_fh2::identity_in finds the first in the program itself)
	void set_identity(const std::string &line) { m_identity = line; }
	static std::string identity_in(const uint8_t *program, size_t size);
	static std::string plain_identity(); // for a program without a list: the serial all zeros
	void set_log(std::function<void (const std::string &)> log) { m_log = std::move(log); }
	void reset();

	// cgc_title_devices
	bool claims(const std::string &path) const override;
	void opened(const std::string &path) override;
	int32_t read(const std::string &path, uint8_t *dst, uint32_t len, uint64_t now_ns) override;
	int32_t write(const std::string &path, const uint8_t *src, uint32_t len, uint64_t now_ns) override;
	int32_t ioctl(const std::string &path, uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note) override;
	bool readable(const std::string &path) const override;

	// ---- the playfield, as the host sees it
	// switch by roster number (1-based), as the next SA: reports it. A switch a driver's rule names
	// fires it, as the board does on its own (the ramp diverter, armed by the game, fires when the
	// ball reaches its switch)
	void set_switch(int roster, bool closed, uint64_t now_ns = 0);
	bool switch_closed(int roster) const;
	// a driver (0-based, Williams solenoid - 1): on now (a held driver, or a pulse not yet over).
	// Rudy's mouth: driver 0x14 (21, Mouth Motor) runs while the game moves it, driver 0x15 (22,
	// Up/Down Driver) is on while that run opens it - as the Williams machine drives them
	bool driver_on(int n, uint64_t now_ns) const;
	// pulses since the last call (a 30 ms tap starts and ends between two polls)
	uint32_t take_pulses(int n) { if (n < 0 || n >= DRIVERS) return 0; const uint32_t p = m_drv[n].pulses; m_drv[n].pulses = 0; return p; }
	// held on by the program (TL:n,3), not merely tapped
	bool driver_held(int n) const { return n >= 0 && n < DRIVERS && m_drv[n].control == 3; }
	// Whirlwind's auxiliary latch: bit n is the Williams game's solenoid 37 + n, 1 = on
	uint8_t aux() const { return m_aux; }
	bool lamp_on(int n) const { return n >= 0 && n < LAMPS && m_lamp[n]; }
	uint8_t gi_level(int n) const { return n >= 0 && n < GIS ? m_gi[n] : 0; }
	uint32_t rgb(int n) const { return n >= 0 && n < RGBS ? m_rgb[n] : 0; }

	// ---- sound: each PinSound line the program sent, for the host's player
	std::function<void (const std::string &)> on_sound;

	// ---- the WPC emulation board on /dev/ttyACM1, which runs the classic game (cgc_wpc89.h is the
	// board; this is its line to the program). The program turns it on with EMU:1 when Original is
	// picked on the select screen, and from then on only mirrors it. The board sends packets with a
	// four-byte head:
	//   "SEG:" + 32 16-bit masks, low byte first   the 2x16 alphanumeric display, the top row first, in
	//                                              WPC's segment order (0 top, 1 upper right, 2 lower
	//                                              right, 3 bottom, 4 lower left, 5 upper left, 6 middle
	//                                              left, 7 dot, 8-10 the upper diagonals and vertical, 11
	//                                              middle right, 12-14 the lower ones, 15 comma): the
	//                                              words a WPC display is driven with. The program draws
	//                                              them on the backbox panel
	//   "EV.." + 29 xx 06 rows                     lamp column 7's rows: the six Mystery Mirror lamps
	//                                              (71, 74-78), which the program shows on the mini panel
	//   "EV.." + 30 ...                            leave the classic game: the program answers EMU:0 and
	//                                              restarts itself (system("/etc/init.d/S90pinball
	//                                              restart")), back to the select screen
	bool emulation_on() const { return m_emu_on; }
	void emu_display(const uint16_t masks[32]);
	void emu_event(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3);
	// a message in the display's own segments (A-Z, 0-9, -), for a board that cannot run
	static void emu_text(const char *top, const char *bottom, uint16_t masks[32]);

	// ---- telemetry
	uint64_t watchdogs() const { return m_wd; }
	uint64_t last_watchdog_ns() const { return m_wd_ns; }
	uint64_t switch_polls() const { return m_sa; }
	const std::map<std::string, uint64_t> &verbs() const { return m_verbs; }
	uint64_t unknown_lines() const { return m_unknown; }
	std::string summary() const;

private:
	enum port { FAST, EMU, EXP, SOUND, PORTS };
	// A FAST driver (fastpinball.com/fast-serial-protocol/net/dl, /tl, /driver-mode). DL: makes its
	// rule - the trigger bits (0 enable, 3 one shot, 4 the switch inverted, 6 on by hand, 7 its switch
	// ignored), a switch, a mode and up to five times - and a new rule fires at once when it is one shot or its
	// switch is already active; after that the switch fires it. The game uses both: its "action"
	// rules (the trough's eject, Rudy's eyelids) name switch 0x0B, TestPosition, which is always
	// closed, so writing them fires them; the ramp diverter's waits for the ramp switch. TL: taps a
	// driver, holds it, frees it or switches it off. Whirlwind's ramp diverter is a rule with bit 6, on
	// as it is written, until TL: frees it. Rudy's mouth is the kit firmware's own mode f0
	// (one shot, bit 4 the direction - set opens -, the first time its run in ms); mode ff on the next
	// driver makes it the mouth's direction relay
	struct driver
	{
		bool ruled = false;             // a DL: rule, else the firmware's: a tap pulses the coil's time
		uint8_t trigger = 0;
		int sw = -1, off_sw = -1;       // FAST switch ids: the trigger, and the cancel (modes 20, 75)
		uint32_t mode = 0;
		uint32_t p[5] = {};
		uint8_t control = 0;            // the last TL: 0 automatic, 2 off, 3 held on
		uint64_t from_ns = 0, until_ns = 0; // a pulse: on in [from, until)
		bool held = false;              // a hold mode while its switch is active
		bool open = false;              // the mouth's run (f0): which way
		uint32_t pulses = 0, fired = 0;
	};
	void fire(int n, uint64_t now_ns, bool by_switch);
	unsigned coil_ms(int n) const;
	bool wire(int id) const { return id >= 0 && id < SWITCHES && ((m_switches[id / 8] >> (id % 8)) & 1); }

	cgc_memory &m_mem;
	const kit m_kit;
	std::function<void (const std::string &)> m_log;
	std::string m_identity;
	std::string m_line[PORTS];
	std::deque<uint8_t> m_reply[PORTS];
	uint8_t m_switches[SWITCHES / 8] = {};
	driver m_drv[DRIVERS];
	bool m_lamp[LAMPS] = {};
	uint8_t m_gi[GIS] = {};
	uint32_t m_rgb[RGBS] = {};
	uint8_t m_aux = 0;
	uint64_t m_write_ns = 0;                    // the last write to the FAST board
	uint64_t m_wd = 0, m_wd_ns = 0, m_sa = 0, m_unknown = 0;
	bool m_emu_on = false;
	std::deque<std::vector<uint8_t>> m_emu_out; // the emulation board's packets, whole
	size_t m_emu_pos = 0;                       // how far the program has read into the first
	std::map<std::string, uint64_t> m_verbs;

	static int port_of(const std::string &path);
	void queue(int port, const std::string &text);
	void fast_line(const std::string &line, uint64_t now_ns);
	void sound_line(const std::string &line);
	void log(const std::string &s) const { if (m_log) m_log(s); }
};
