// license:BSD-3-Clause
// What the node boards were told, as the block the library's bridge reads (spike2_padled.h): LED levels,
// coil fires and drive times, the rules a board fires its own coils by. The decoders are PAD's
// (hwshim.c v0.4.0, MIT: led_publish, led_wide_*, coil_publish, coil_drive_note, coil_rule_note,
// led_motor_publish), carried over statement for statement so that a recording of the shim's own block
// can be compared with this one byte for byte (spike2_replay.cpp); their reasoning is in that file's
// comments and is not repeated here. Left out: the shim's logging and its light show announcer, which
// publish nothing.
//
// Like spike2_devices this knows no process: frames in, a block of bytes out.
#pragma once

#include "spike2_padled.h"

#include <cstddef>
#include <cstdint>
#include <memory>

class spike2_publisher
{
public:
	spike2_publisher();

	// The block to write: <stage>/dump/padled mapped by the host, or (nullptr) one of this object's own
	void attach(spike2_padled *block);
	spike2_padled &block() { return *m_b; }
	const spike2_padled &block() const { return *m_b; }

	// CLOCK_MONOTONIC ms at the zero of the times frame() is given (the block's drive_t0)
	void set_clock_origin_ms(uint32_t ms) { m_origin_ms = ms; }
	// A Mag Sensor board (Metallica): its cmd 50 is the magnet's mode, not a motor
	void set_mag_sensor(uint8_t node) { if (node < spike2_padled::NODES) m_mag_sensor[node] = true; }
	// PAD's shim v0.4.0 counts coil fires on boards 8 and 9 only (its upstream fixed that in 87aefab:
	// "coil frames are published from every node"). true: as that shim, for comparing with its recordings
	void set_coil_count_as_shim(bool on) { m_coils_8_9_only = on; }
	// PAD's shim publishes nothing for the CPU board's own LEDs (cpu_led). true: as that shim
	void set_cpu_led_as_shim(bool on) { m_no_cpu_led = on; }

	// One addressed frame, checksum verified, as the game wrote it: [0x80 | node][n][cmd] ... [sum][answer length]
	void frame(const uint8_t *p, size_t n, uint32_t now_ms);
	// Where a board's stepper (or a motor run to a named input) is: step_pos, and its bit in step_cfg.
	// The mechanisms' model (spike2_motors) calls this; nothing is written before the block carries its magic
	void stepper(unsigned node, unsigned k, int32_t pos);
	// model=vpmu: mech i of VPMU's device model of count (spike2_padled::vpmu_mech)
	void vpmu_mech(unsigned i, unsigned count, int32_t pos);
	// An LED of the CPU board itself, node 0 in the games' own LED tables: its LED 0 is "BACKBOX GI", the
	// light behind the translite, set through the bridge (spike2_devices: command 09) and not by a frame.
	// PAD's shim publishes nothing for it. Kept until the block carries its magic
	void cpu_led(unsigned idx, uint8_t level);

private:
	static constexpr unsigned N = spike2_padled::NODES, I = spike2_padled::IDX;

	void led_map() { if (!m_mapped) led_map_now(); }
	void led_map_now();
	void led_publish(const uint8_t *p, int n);
	void led_motor_publish(const uint8_t *p, int n);
	void coil_publish(const uint8_t *p, int n);
	void coil_drive_note(const uint8_t *p, int n);
	void coil_rule_note(const uint8_t *p, int n);

	void led_hi(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt);
	void led_seen(unsigned node, unsigned idx);
	void led_pend_drop(unsigned node, unsigned idx);
	void led_pend_put(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt);
	void led_pend_settle(bool accepted);
	void led_strip_levels(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt);
	void led_val(unsigned node, unsigned idx, uint8_t v);
	void led_fade_entry(unsigned node, unsigned start, unsigned end, uint8_t from, uint8_t to, unsigned rise, unsigned fall);
	void led_wide_fades(unsigned node, const uint8_t *idx, const uint8_t *val, const uint8_t *fade, unsigned cnt);
	bool led_wide_dialect(bool accepted);
	bool led_wide_settled() const { return m_wide_verdict == 1; }
	bool led_wide_publish(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen);
	void led_pend_offer(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen);
	bool led_node_wide_publish(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen);

	std::unique_ptr<spike2_padled> m_own;
	spike2_padled *m_b = nullptr;
	uint32_t m_origin_ms = 0, m_now = 0;
	bool m_mag_sensor[N] = {};
	bool m_coils_8_9_only = false, m_no_cpu_led = false;
	bool m_mapped = false;        // the first frame with something to publish has arrived: the block carries its magic

	// the LEDs a board was told it has (cmd 84 / 85, one each), in the order given
	uint8_t m_known[N][I] = {}, m_order[N][I] = {}, m_count[N] = {};
	uint8_t m_wide_owns[N][I] = {};
	// levels that arrived before the dialect vote was in
	uint8_t m_pend_val[N][I] = {}, m_pend_has[N][I] = {};
	uint32_t m_pend_seq[N][I] = {};
	unsigned m_pend_n = 0, m_pub_seq = 0;
	uint8_t m_motor_out[N][I] = {};
	int m_wide_verdict = -1;      // the whole machine speaks the bit-packed lamp family: -1 not voted yet
	unsigned m_wide_seen = 0, m_wide_ok = 0;
	int8_t m_node_verdict[N] = {}; // one board does: 0 not voted yet
	uint16_t m_node_votes[N] = {}, m_node_yes[N] = {};
	uint8_t m_coil_configured[N][spike2_padled::COILS] = {};
	uint8_t m_cpu_led[I] = {}, m_cpu_led_set[I] = {};
};
