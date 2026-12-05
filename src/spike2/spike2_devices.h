// license:BSD-3-Clause
// The devices a Stern SPIKE 2 game talks to, answered outside the game process (Phase 2 of
// backport/spike2-pinmame-driver-plan.md). The game stays a native process; what it reads and writes on
// its device files is handed to this model at the system-call boundary, as src/spike1 does for Spike 1.
//
// This class knows no process and no guest memory: bytes in, bytes out. That is what lets a recording
// of the game's traffic be replayed through it on any host (spike2_replay.cpp), which is how every
// answer here was checked against PAD's shim, the piece it replaces.
//
// The node bus (/dev/ttymxc1, the family src/spike1/spike1_devices.cpp documents):
//   poll     the byte 00; one byte back: the address of a board to service, 0 for none
//   bridge   [cmd][n][n bytes]; raw bytes back, how many depends on the command
//   frame    [0x80 | node][n][cmd][n - 2 data bytes][checksum: the bytes so far sum to 0][answer length]
//            answer: [answer length - 2 data bytes][checksum][status 0]; a board that is not there
//            does not answer
#pragma once

#include "spike2_motors.h"
#include "spike2_publish.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

class spike2_devices
{
public:
	spike2_devices() { m_mot.set_publisher(&m_pub); }
	spike2_devices(const spike2_devices &) = delete;
	spike2_devices &operator=(const spike2_devices &) = delete;

	struct board {
		uint8_t node = 0;
		std::string type;        // "pinnode", "ws2812node", ...: the firmware family
		uint32_t part = 0;       // the MCU part ID the board reports (GetVersion)
		uint32_t part_number = 0; // Stern's board number as an integer: 520531900 is 520-5319-00 (GetFullBoardID)
		uint8_t variant = 0;
		uint8_t version[3] = {};
		std::string name;
	};

	// The title's boards. Until the model reads them from the title itself (plan, Phase 2 step 1) they
	// come from the list PAD's nbdir.py writes: one "node=N type=... part=0x... partno=... variant=0x..
	// hexver=a.b.c ... name=..." line per board. Lines starting with '#' name boards the list leaves
	// out; "# skipped node=N ... type=magsensornode" boards are on the bus all the same and are kept.
	bool load_node_list(const std::string &path, std::string &error);
	void add_board(const board &b);
	const std::vector<board> &boards() const { return m_boards; }
	// A board the title declares and this machine does not have (an optional topper, the QR reader):
	// it does not answer. status_only: it answers GetStatus and nothing else, which is how PAD's
	// NB_SILENT / NB_SILENT_FF settings of a title's .conf treat such a board (Iron Maiden: 2 and 4).
	// The game keeps asking an absent board for its version for the whole run.
	void set_absent(uint8_t node, bool status_only = false);

	// The node bus as the game's descriptor sees it. A write may carry less or more than one message.
	void bus_write(const uint8_t *p, size_t n, uint64_t now_ns);
	size_t bus_read(uint8_t *p, size_t n);
	size_t bus_readable() const { return m_reply.size(); }

	// Inputs as the boards read them: board input `position` (0-63) at its electrical level. Which
	// switch that is, and which level is "closed", is the title's table, not the board's.
	void set_input(uint8_t node, uint8_t position, bool high);
	bool input(uint8_t node, uint8_t position) const;
	const uint8_t *inputs(uint8_t node) const { return m_nodes[node & 63].inputs; } // the eight bytes GetInputState answers with

	// What the boards were told, as the block the library's bridge reads (LED levels, coil fires and
	// times, coil rules): every addressed frame with a good checksum is decoded into it, whether or not
	// a board answers at that address, as PAD's shim does
	spike2_publisher &published() { return m_pub; }
	const spike2_publisher &published() const { return m_pub; }

	// The mechanisms the boards run by themselves (motors, steppers): they answer their status queries and
	// publish their positions here; the switches they move are the host's to apply (on_switch: the host
	// knows which switch a board input is and at which level it reads closed, then calls set_input)
	spike2_motors &mechanisms() { return m_mot; }

	// Every addressed frame a present board accepted, after its checksum was verified, for a host that
	// wants to watch them
	std::function<void(uint64_t now_ns, uint8_t node, uint8_t cmd, const uint8_t *data, size_t n)> on_frame;
	// One line per message the model did not understand, once per kind
	std::function<void(const std::string &)> on_note;

	// The poll's answer. scheduled: every board in turn, then 0, as PAD's shim answers (the reference
	// recordings). changed: only a board whose inputs changed since it was last read, as a real bridge
	// does; far fewer frames, not yet run against a game.
	enum class poll_mode { scheduled, changed };
	void set_poll_mode(poll_mode m) { m_poll_mode = m; }

	struct counters { uint64_t polls = 0, frames = 0, bridge = 0, bad_checksum = 0, unframed = 0, unanswered = 0, not_modelled = 0; };
	const counters &stats() const { return m_stats; }

private:
	struct node_state {
		bool present = false;
		bool silent = false, status_only = false;
		size_t board = 0;          // index into m_boards
		uint8_t inputs[8] = {};
		bool inputs_changed = true; // not read yet
		uint32_t received = 0;     // addressed frames since the last status read (GetStatus word A)
	};

	void message(const uint8_t *p, size_t n, uint64_t now_ns);
	void poll();
	void bridge(const uint8_t *p, size_t n);
	void frame(const uint8_t *p, size_t n, uint64_t now_ns);
	void reply(const uint8_t *data, size_t n);
	void note_once(uint32_t key, const std::string &text);

	std::vector<board> m_boards;
	node_state m_nodes[64];
	std::vector<uint8_t> m_poll_order; // the boards' addresses in the order they were added
	size_t m_poll_next = 0;
	poll_mode m_poll_mode = poll_mode::scheduled;
	std::vector<uint8_t> m_pending;    // bytes of a message not complete yet
	std::deque<uint8_t> m_reply;
	std::vector<uint32_t> m_noted;
	counters m_stats;
	spike2_publisher m_pub;
	spike2_motors m_mot;
};
