// license:BSD-3-Clause
// The block a SPIKE 2 machine's lights and coils are published in: the layout of PAD's padled.h
// (version 9, MIT), which the library's bridge (spike2_bridge.cpp) reads from <stage>/dump/padled.
// While PAD's shim answers the devices the shim writes it; once the device model answers them
// (Phase 2 of backport/spike2-pinmame-driver-plan.md) the model does, field for field, so the bridge
// and both VPX trees see no difference. Everything is little-endian and naturally aligned, as the
// 32-bit game side wrote it.
#pragma once

#include <cstddef>
#include <cstdint>

struct spike2_padled
{
	static constexpr uint32_t MAGIC = 0x44454c50u; // 'PLED'
	static constexpr uint32_t VERSION = 9;
	static constexpr size_t BYTES = 16384;
	static constexpr unsigned NODES = 16, IDX = 96, COILS = 16;

	uint32_t magic, version;
	uint32_t gen;             // bumped after every decoded LED write
	uint32_t decoded;         // LED levels decoded, ever
	uint32_t skipped;         // frames of a lamp command that no shape fitted
	uint8_t val[NODES][IDX];  // an LED's level, 0-255
	uint8_t coil[NODES][COILS]; // wrapping count of the times a coil was fired
	uint8_t lvl[NODES][COILS];  // its last drive power
	uint32_t coil_gen, coil_decoded;
	uint32_t fade_head;       // fades written, ever; ring index = % 96
	struct fade_entry {
		uint32_t ms;
		uint8_t node, start, end, from, to, rise, fall, pad;
	} fade[96];
	uint8_t seen[NODES][IDX]; // the game has addressed this LED
	uint32_t wide_decoded, wide_skipped;
	uint32_t drive_t0;        // the clock origin of drive_until, CLOCK_MONOTONIC ms
	uint32_t drive_tps;       // board ticks per second
	uint32_t drive_until[NODES][COILS];   // ms (from drive_t0) at which the last command's pulse + hold end; 0 = off
	uint16_t drive_pulse_t[NODES][COILS], drive_hold_t[NODES][COILS]; // in ticks
	uint8_t drive_pulse_pwr[NODES][COILS], drive_hold_pwr[NODES][COILS];
	uint32_t drive_fires, drive_offs, drive_rule_fires;
	uint8_t hi[NODES][4 * IDX];           // a strip board's channels 96-479
	uint32_t paint_magic, paint_gen;      // PAD's mode runtime; never written here
	uint8_t paint[256][8];
	uint8_t rule_pwr[NODES][COILS];       // a coil the board fires itself: its power (0 = no rule) ...
	uint8_t rule_in[NODES][COILS];        // ... and 0x40 | the input that fires it
	static constexpr uint8_t SERVO = 0x80; // ours, in rule_in: no rule, a servo; rule_pwr is its level now, the setpoint
	uint32_t rule_sets;
	uint8_t step_cfg[NODES];              // bit k: stepper k has been homed or moved
	int32_t step_pos[NODES][4];
	uint32_t mag_mode;                    // the Mag Sensor board's mode (its cmd 50)
	// Not PAD's (its layout ends above; the version stays 9): the mechs of VPMU's device model, which numbers
	// a title's motors, steppers and toys from 0 (spike2_devices::motor_at). vpmu_mechs is how many there
	// are, 0 when another model answers the boards; a table written for VPMU reads them with GetMech(n)
	static constexpr unsigned VPMU_MECHS = 8;
	uint32_t vpmu_mechs;
	int32_t vpmu_mech[VPMU_MECHS];
};

static_assert(offsetof(spike2_padled, val) == 20, "padled layout");
static_assert(offsetof(spike2_padled, coil) == 1556, "padled layout");
static_assert(offsetof(spike2_padled, fade) == 2080, "padled layout");
static_assert(offsetof(spike2_padled, seen) == 3232, "padled layout");
static_assert(offsetof(spike2_padled, drive_until) == 4784, "padled layout");
static_assert(offsetof(spike2_padled, drive_pulse_t) == 5808, "padled layout");
static_assert(offsetof(spike2_padled, hi) == 7356, "padled layout");
static_assert(offsetof(spike2_padled, paint) == 13508, "padled layout");
static_assert(offsetof(spike2_padled, rule_pwr) == 15556, "padled layout");
static_assert(offsetof(spike2_padled, step_cfg) == 16072, "padled layout");
static_assert(offsetof(spike2_padled, step_pos) == 16088, "padled layout");
static_assert(offsetof(spike2_padled, mag_mode) == 16344, "padled layout");
static_assert(offsetof(spike2_padled, vpmu_mechs) == 16348, "padled layout");
static_assert(offsetof(spike2_padled, vpmu_mech) == 16352, "padled layout");
static_assert(sizeof(spike2_padled) <= spike2_padled::BYTES, "padled layout");
