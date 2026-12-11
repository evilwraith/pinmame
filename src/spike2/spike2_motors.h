// license:BSD-3-Clause
// The mechanisms a node board runs by itself: a motor between two end stops (cmd 51 set-up, 53 / 54 /
// 55 moves, 52 status), a stepper (cmd 32 set-up, 34 home, 31 move, 38 + motor status) and a coil that
// runs until an input closes (a cmd 41 rule with a stop input, started by the short cmd 40). A board
// with one of these moves its own inputs: the motor arrives and its end stop closes. With no playfield
// behind the board that is this model's work, as it was PAD's shim's (hwshim.c v0.4.0, MIT: motor_note,
// motor_tick, motor_status, motor_path, motor_sweep, stepper_*, coil_motor_*), carried over statement
// for statement so a recording of the shim can be compared with it (spike2_replay.cpp). The reasoning
// for each rule is in that file's comments.
//
// Left out: the shim's spinning disc (cmd 61, an angle sensor: James Bond), which no title here has.
//
// Like spike2_devices this knows no process. A switch is named by its board and input; which switch
// of the title that is, and at which level it reads closed, is the host's table.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

class spike2_publisher;

class spike2_motors
{
public:
	// The shim's settings (its PAD_* environment), at their defaults
	struct tuning {
		long motor_ms = -1;          // PAD_MOTOR_MS: a move's time; -1 = 600 ms, or from the move's own speed (cmd 55)
		bool sweep = true;           // PAD_MOTOR_SWEEP: the position switches between two stops close in passing
		long stepper_sps = 5000;     // PAD_STEPPER_SPS: steps a second
		long stepper_travel = 7500;  // PAD_STEPPER_TRAVEL: steps from home to the far end
		bool stepper_home_swapped = false; // PAD_STEPPER_HOME=d
		bool stepper_live = true;    // PAD_STEPPER_LIVE: the published position follows a move; false: the destination at its start
		bool stepper_game_speed = true; // the stepper board as its firmware reads (VPMU): the axis' length and the home speed
		                             // from the set-up, a move timed by its own speed and ramps, the status flags 01/02/04/40/80.
		                             // false: PAD's shim's model (the settings above for every move, flags 02 and 04)
		bool motors = true, steppers = true, coil_motors = true; // PAD_NB_MOTOR, PAD_STEPPER, PAD_COIL_MOTOR
	};
	tuning cfg;

	// A mechanism closed (made) or opened the switch on a board's input
	std::function<void(uint8_t node, uint8_t input, bool made)> on_switch;
	// The title's switch id for a board input, 0 for none. Only the sweep asks: the inputs between two
	// stops count as position switches when their ids are one run. Not set: no sweep.
	std::function<unsigned(uint8_t node, uint8_t input)> switch_id;
	// What a mechanism was told and did, a line each (the shim's [motor] and [stepper] lines), 400 at most
	std::function<void(const std::string &)> on_note;
	// Where a stepper or a positioned motor is goes into the published block (step_cfg, step_pos)
	void set_publisher(spike2_publisher *pub) { m_pub = pub; }

	// One addressed frame as the game wrote it, checksum verified
	void frame(const uint8_t *p, size_t n, uint32_t now_ms);
	// A board's inputs are about to be read (GetInputState): what has arrived closes its switch first
	void scan(uint8_t node, uint32_t now_ms);
	// ... and the eight bytes it was answered with
	void scanned(uint8_t node, const uint8_t bits[8]);
	// A status query (cmd 52, cmd 38-3d) of a board with a mechanism: r, zeroed, gets the answer's `want`
	// data bytes. false: not one of these, or no mechanism set up on that board
	bool status(const uint8_t *p, size_t n, uint8_t *r, size_t want, uint32_t now_ms);

	// A toy a motor channel drives by timed runs (0x58) that the game ends itself (0x56) when it sees the
	// switch it wants: places inputs along the channel's travel, the first at its A end, the last at B, evenly
	// spaced; the toy's place is published as the channel's position, 0 at A to 1000 at B. The channel's set-up
	// must name inputs[0] and inputs[places - 1] as its A and B, else the toy is left out (another build of
	// the title). Dungeons & Dragons' topper chest: Topper Teeth, Closed, Gold; 400 ms end to end, shut at
	// the start (VPMU's motor toys, VPMUnleashed/vpmu src/spike2/spike2_devices.cpp)
	void add_toy(unsigned node, unsigned channel, const int8_t *inputs, unsigned places, uint32_t travel_ms, double half, double start, const char *name);

private:
	static constexpr unsigned NODES = 64, MOTORS = 4, STEPPERS = 6, COILS = 16;

	struct motor {
		uint8_t cfg = 0;
		int8_t stop[2] = { -1, -1 }; // the inputs cmd 53 and cmd 54 stop on
		int8_t at = -1;              // where it rests: 0 / 1 an end, 2 + input, -1 nowhere known
		int8_t going = -1;
		uint32_t due = 0;
		uint8_t enc = 0, homed = 0;  // an encoder motor: a position, not end stops
		int16_t pos = 0, from = 0, to = 0;
		uint32_t start = 0;
		uint8_t run55 = 0;           // moved by cmd 55 to a named input
		int8_t path_from = -1, path_to = -1, sweep_on = -1;
		uint32_t travel = 0;
		int8_t mv_from = -1, mv_to = -1;
		uint8_t said = 0;
	};
	struct stepper {
		uint8_t cfg = 0;
		int8_t sw[2] = { -1, -1 };   // home and far-end inputs
		int8_t in[2] = { -1, -1 };
		uint8_t homed = 0;
		int32_t length = 0;          // a linear axis: steps from home to the far end, from the set-up; 0: the setting
		uint32_t home_sps = 0;       // the set-up's home speed, steps a second; 0: the setting
		int8_t going = -1;
		int32_t pos = 0, from = 0, to = 0;
		uint32_t start = 0, due = 0;
		uint8_t made[2] = {};
		uint16_t said = 0;
	};
	struct coil_motor {
		int8_t stop = -1, at = -1, going = -1;
		uint32_t due = 0;
	};

	void say(const char *format, ...) __attribute__((format(printf, 2, 3)));
	void motor_switch(unsigned nid, int bit, bool made);
	unsigned motor_switch_id(unsigned nid, unsigned bit) const { return switch_id ? switch_id(uint8_t(nid), uint8_t(bit)) : 0; }
	uint32_t motor_ms() const { return cfg.motor_ms < 0 ? 600 : uint32_t(cfg.motor_ms); }
	uint32_t motor_travel(const motor &m, const uint8_t *p, int n, int from_bit, int to_bit) const;
	int motor_bit_now(const motor &m) const;
	int16_t motor_pos(const motor &m) const;
	bool motor_status(unsigned nid, unsigned k, uint8_t *p);
	void motor_sweep(unsigned nid, motor &m);
	void motor_path(unsigned nid, unsigned k, motor &m, int from, int to);
	int32_t motor_milli_now(const motor &m) const;
	void motor_tick(unsigned nid);
	void motor_note(const uint8_t *p, int n);

	void stepper_publish(unsigned nid, unsigned k, int32_t pos);
	int32_t stepper_pos(const stepper &s) const;
	void stepper_switches(unsigned nid, stepper &s);
	void stepper_tick(unsigned nid);
	void stepper_go(unsigned nid, unsigned k, int going, int32_t to, uint32_t ms);
	int32_t stepper_travel(const stepper &s) const;
	bool stepper_ends(stepper &s, unsigned dir) const;
	void stepper_note(const uint8_t *p, int n);
	bool stepper_status(unsigned nid, unsigned k, uint8_t *p);

	void coil_motor_tick(unsigned nid);
	void coil_motor_note(const uint8_t *p, int n);

	spike2_publisher *m_pub = nullptr;
	uint32_t m_now = 0;
	int m_say_budget = 400;
	int m_path_said = 0;
	motor m_motors[NODES][MOTORS];
	uint8_t m_motor_cfg[NODES] = {};
	uint8_t m_motor_in[NODES][8] = {}; // the inputs the board's last GetInputState was answered with
	uint8_t m_motor_in_ok[NODES] = {};
	struct toy {
		uint8_t on = 0, cfg = 0, places = 0;
		int8_t in[4] = { -1, -1, -1, -1 };
		uint32_t travel_ms = 400;
		double half = 0.08, pos = 0.5;
		int8_t dir = 0;              // -1 toward A, 1 toward B, 0 at rest
		uint32_t last = 0, until = 0;
		uint8_t made[4] = {};
		uint16_t result = 0;         // how the last run ended: 0x40 its time ran out
		int32_t said = -1;
		const char *name = "";
	};
	toy m_toys[NODES][MOTORS];
	void toy_tick(unsigned nid);
	bool toy_note(const uint8_t *p, int n);
	stepper m_steppers[NODES][STEPPERS];
	uint8_t m_stepper_cfg[NODES] = {};
	coil_motor m_coil_motors[NODES][COILS];
	uint8_t m_coil_motor_any[NODES] = {};
};
