// license:BSD-3-Clause
// See spike2_motors.h. Each function is the one of the same name in PAD's hwshim.c (v0.4.0, MIT). The
// game side is 32-bit: times and positions are kept in 32 bits here as well, so the arithmetic is the
// shim's.

#include "spike2_motors.h"

#include "spike2_publish.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>

void spike2_motors::say(const char *format, ...)
{
	if (!on_note || m_say_budget <= 0) return;
	char text[256];
	va_list arg;
	va_start(arg, format);
	std::vsnprintf(text, sizeof(text), format, arg);
	va_end(arg);
	on_note(text);
	if (!--m_say_budget) on_note("mechanisms: no more lines");
}

// One edge of a switch a mechanism moves. The shim wrote it into its merged switch state, where the
// last edge from any source stands; here that merge is the host's
void spike2_motors::motor_switch(unsigned nid, int bit, bool made)
{
	if (bit < 0 || bit > 63 || nid >= NODES) return;
	if (on_switch) on_switch(uint8_t(nid), uint8_t(bit), made);
}

static int motor_place_bit(const int8_t stop[2], int place)
{
	return place < 2 ? stop[place] : place - 2;
}

uint32_t spike2_motors::motor_travel(const motor &m, const uint8_t *p, int n, int from_bit, int to_bit) const
{
	const uint32_t MOTOR_SPEED_K = 150000;
	uint32_t full, limit, span, dist;
	unsigned speed;
	if (cfg.motor_ms >= 0 || p[2] != 0x55 || n < 10 || !p[6]) return motor_ms();
	speed = p[6] > 128 ? 128 : p[6];
	full = MOTOR_SPEED_K / speed;
	limit = 10u * (p[7] | (p[8] << 8));
	if (limit && full > limit * 85 / 100) full = limit * 85 / 100;
	if (from_bit >= 0 && to_bit >= 0 && m.stop[0] >= 0 && m.stop[1] >= 0) {
		span = uint32_t(m.stop[0] > m.stop[1] ? m.stop[0] - m.stop[1] : m.stop[1] - m.stop[0]);
		dist = uint32_t(from_bit > to_bit ? from_bit - to_bit : to_bit - from_bit);
		if (span && dist <= span) full = full * dist / span;
	}
	return full < 50 ? 50 : full;
}

int spike2_motors::motor_bit_now(const motor &m) const
{
	int32_t a = m.mv_from, b = m.mv_to, t, e;
	if (m.going < 0) return m.at >= 0 ? motor_place_bit(m.stop, m.at) : -1;
	if (a < 0 || b < 0) return -1;
	t = int32_t(m.due - m.start);
	e = int32_t(m_now - m.start);
	if (t <= 0 || e >= t) return int(b);
	return int(a + ((b - a) * e * 2 + (b > a ? t : -t)) / (2 * t));
}

static int motor_bit_place(const int8_t stop[2], int bit)
{
	if (bit < 0) return -1;
	if (bit == stop[0]) return 0;
	if (bit == stop[1]) return 1;
	return 2 + bit;
}

int16_t spike2_motors::motor_pos(const motor &m) const
{
	uint32_t t = motor_ms(), e;
	if (m.going < 0) return m.pos;
	e = m_now - m.start;
	if (!t || e >= t) return m.to;
	return int16_t(m.from + int32_t(m.to - m.from) * int32_t(e) / int32_t(t));
}

// cmd 52: [position, u16][status: 01 moving, 08 an encoder motor homed, 20 an end-stop motor at rest][0]
bool spike2_motors::motor_status(unsigned nid, unsigned k, uint8_t *p)
{
	if (nid >= NODES || k >= MOTORS || !cfg.motors) return false;
	motor &m = m_motors[nid][k];
	if (!m.cfg) return false;
	if (!m.enc && !m.run55 && !(m.stop[0] > 7 && m.stop[1] > 7)) {
		// An end-stop motor whose stops are among inputs 0..7 (John Wick LE's car: stops on 4 and 3) used
		// to be answered with the node's switch byte. The word names the end it rests at, 08 the cmd 53
		// end, 10 the cmd 54 end, and nothing while it travels (PAD's shim since PAD-1904: with the switch
		// byte the game never saw its car out and dropped every hit on it; 01 while travelling wedged the
		// game at ball start).
		if (m.stop[0] < 0 || m.stop[1] < 0) return false;
		p[0] = p[1] = 0;
		p[2] = m.going >= 0 ? 0x00 : m.at == 0 ? 0x08 : m.at == 1 ? 0x10 : 0x00;
	} else if (m.enc) {
		const int16_t pos = motor_pos(m);
		p[0] = uint8_t(pos & 0xff);
		p[1] = uint8_t((pos >> 8) & 0xff);
		p[2] = m.going >= 0 ? 0x01 : (m.homed ? 0x08 : 0x00);
	} else {
		p[0] = p[1] = 0;
		p[2] = m.going >= 0 ? 0x01 : 0x20;
	}
	p[3] = 0;
	if (m.said != uint8_t(p[2] | 0x80)) {
		m.said = uint8_t(p[2] | 0x80);
		say("%u ms node %u motor %u status %02x %02x %02x %02x", m_now, nid, k, p[0], p[1], p[2], p[3]);
	}
	return true;
}

void spike2_motors::motor_sweep(unsigned nid, motor &m)
{
	int a = m.path_from, b = m.path_to, step, n, want = -1;
	uint32_t t = m.due - m.start, e;
	if (a >= 0 && b >= 0 && a != b && m.going >= 0 && t) {
		step = b > a ? 1 : -1;
		n = (b - a) * step - 1;
		e = m_now - m.start;
		if (n > 0 && e < t) {
			const int32_t h = int32_t(e) * (n + 1) * 2 / int32_t(t);
			if (h % 2 == 0 && h / 2 >= 1 && h / 2 <= n) want = a + step * int(h / 2);
		}
	}
	if (want == m.sweep_on) return;
	if (m.sweep_on >= 0) motor_switch(nid, m.sweep_on, false);
	if (want >= 0) motor_switch(nid, want, true);
	m.sweep_on = int8_t(want);
}

void spike2_motors::motor_path(unsigned nid, unsigned k, motor &m, int from, int to)
{
	int a, b, step, bit, ida, idb, istep;
	m.path_from = m.path_to = -1;
	if (m.sweep_on >= 0) motor_switch(nid, m.sweep_on, false);
	m.sweep_on = -1;
	if (!cfg.sweep || from < 0 || to < 0) return;
	a = motor_place_bit(m.stop, from);
	b = motor_place_bit(m.stop, to);
	if (a < 0 || b < 0 || a == b || a > 63 || b > 63) return;
	step = b > a ? 1 : -1;
	if ((b - a) * step < 2) return;
	ida = int(motor_switch_id(nid, unsigned(a)));
	idb = int(motor_switch_id(nid, unsigned(b)));
	istep = idb > ida ? 1 : -1;
	if (!ida || !idb || (idb - ida) * istep != (b - a) * step) {
		if (m_path_said++ < 4)
			say("node %u motor %u: passes no position switches between inputs %d and %d (switch ids %d and %d are no run of their own)", nid, k, a, b, ida, idb);
		return;
	}
	for (bit = a + step; bit != b; bit += step)
		if (int(motor_switch_id(nid, unsigned(bit))) != ida + istep * (bit - a) * step) return;
	m.path_from = int8_t(a);
	m.path_to = int8_t(b);
	say("%u ms node %u motor %u passes inputs %d..%d on its way (switches %d..%d)", m_now, nid, k, a + step, b - step, ida + istep, idb - istep);
}

// Where a positioned motor is, in thousandths of an input
int32_t spike2_motors::motor_milli_now(const motor &m) const
{
	int32_t a = m.mv_from, b = m.mv_to, t, e;
	if (m.going < 0) {
		const int bit = m.at >= 0 ? motor_place_bit(m.stop, m.at) : -1;
		return bit < 0 ? -1 : bit * 1000;
	}
	if (a < 0 || b < 0) return -1;
	t = int32_t(m.due - m.start);
	e = int32_t(m_now - m.start);
	if (t <= 0 || e >= t) return b * 1000;
	return a * 1000 + (b - a) * 1000 * e / t;
}

void spike2_motors::motor_tick(unsigned nid)
{
	if (nid >= NODES || !m_motor_cfg[nid] || !cfg.motors) return;
	for (unsigned k = 0; k < MOTORS; k++) {
		motor &m = m_motors[nid][k];
		if (m.cfg && !m.enc && m.run55) {
			const int32_t v = motor_milli_now(m);
			if (v >= 0) stepper_publish(nid, k, v);
		}
		if (m.cfg && !m.enc && m.going >= 0) motor_sweep(nid, m);
		if (!m.cfg || m.going < 0 || m_now < m.due) continue;
		if (!m.enc && m.sweep_on >= 0) {
			motor_switch(nid, m.sweep_on, false);
			m.sweep_on = -1;
		}
		if (m.enc) {
			m.pos = m.to;
			if (m.going == 0) m.homed = 1;
			say("%u ms node %u motor %u %s position %d", m_now, nid, k, m.going == 0 ? "homed at" : "arrived at", m.pos);
			m.going = -1;
			if (m.pos == 0) motor_switch(nid, m.stop[0], true);
			continue;
		}
		motor_switch(nid, motor_place_bit(m.stop, m.going), true);
		m.at = m.going;
		m.going = -1;
		if (m.at < 2) say("%u ms node %u motor %u arrived at end %d (input %d made)", m_now, nid, k, m.at, m.stop[int(m.at)]);
		else say("%u ms node %u motor %u arrived at input %d (made)", m_now, nid, k, m.at - 2);
	}
}

// ---- a toy on a motor channel's timed runs ------------------------------------------------------

void spike2_motors::add_toy(unsigned node, unsigned channel, const int8_t *inputs, unsigned places, uint32_t travel_ms, double half, double start, const char *name)
{
	if (node >= NODES || channel >= MOTORS || places < 2 || places > 4) return;
	toy &t = m_toys[node][channel];
	t = toy();
	t.on = 1;
	t.places = uint8_t(places);
	for (unsigned i = 0; i < places; i++) t.in[i] = inputs[i];
	t.travel_ms = travel_ms ? travel_ms : 400;
	t.half = half;
	t.pos = start;
	t.name = name;
}

void spike2_motors::toy_tick(unsigned nid)
{
	if (nid >= NODES) return;
	for (unsigned k = 0; k < MOTORS; k++) {
		toy &t = m_toys[nid][k];
		if (!t.on || !t.cfg) continue;
		if (t.dir) {
			const uint32_t to = (int32_t(m_now - t.until) >= 0) ? t.until : m_now;
			t.pos += double(t.dir) * double(int32_t(to - t.last)) / double(t.travel_ms);
			if (t.pos < 0) t.pos = 0;
			if (t.pos > 1) t.pos = 1;
			t.last = to;
			if (to == t.until) { // the run's time is up: the board stops driving
				t.dir = 0;
				t.result = 0x40;
				say("%u ms node %u motor %u (%s): the run's time is up at %d of 1000", m_now, nid, k, t.name, int(t.pos * 1000 + 0.5));
			}
		}
		for (unsigned i = 0; i < t.places; i++) {
			const double d = t.pos - double(i) / double(t.places - 1);
			const uint8_t made = (d < 0 ? -d : d) <= t.half ? 1 : 0;
			if (made == t.made[i]) continue;
			t.made[i] = made;
			motor_switch(nid, t.in[i], made != 0);
			say("%u ms node %u motor %u (%s): input %d %s at %d of 1000", m_now, nid, k, t.name, t.in[i], made ? "made" : "open", int(t.pos * 1000 + 0.5));
		}
		const int32_t place = int32_t(t.pos * 1000 + 0.5);
		if (place != t.said) {
			t.said = place;
			stepper_publish(nid, k, place);
		}
	}
}

// true: the frame was a toy's channel's, and the plain motor model does not see it
bool spike2_motors::toy_note(const uint8_t *p, int n)
{
	if (n < 5 || !(p[0] & 0x80)) return false;
	const unsigned nid = unsigned(p[0]) & 0x3f, k = p[3];
	if (nid >= NODES || k >= MOTORS) return false;
	toy &t = m_toys[nid][k];
	if (!t.on) return false;
	switch (p[2]) {
	case 0x51: case 0x57: { // the channel's set-up: [channel][input A][input B]..., each 0x40 | input
		if (n < 7) return true;
		const int a = (p[4] & 0x40) ? int(p[4] & 0x3f) : -1, b = (p[5] & 0x40) ? int(p[5] & 0x3f) : -1;
		if (a != t.in[0] || b != t.in[t.places - 1]) {
			say("node %u motor %u: its set-up names inputs %d and %d, not %s's %d and %d: the toy is left out", nid, k, a, b, t.name, t.in[0], t.in[t.places - 1]);
			t.on = 0;
			return false;
		}
		if (!t.cfg) say("node %u motor %u: %s, %u places along %u ms of travel, at %d of 1000", nid, k, t.name, unsigned(t.places), t.travel_ms, int(t.pos * 1000 + 0.5));
		t.cfg = 1;
		t.last = m_now;
		m_motor_cfg[nid] = 1;
		toy_tick(nid);
		return true;
	}
	case 0x58: { // a timed run: [channel][time, u16][power][flags: 04 toward A]. Through the ends; the game stops it
		if (!t.cfg || n < 8) return true;
		toy_tick(nid);
		const uint32_t ms = uint32_t(p[4]) | (uint32_t(p[5]) << 8);
		t.dir = !p[6] || !ms ? 0 : (p[7] & 0x04) ? -1 : 1;
		t.last = m_now;
		t.until = m_now + ms;
		t.result = 0;
		say("%u ms node %u motor %u (%s): run toward %s for %u ms at most, power %u, from %d of 1000", m_now, nid, k, t.name, t.dir < 0 ? "A" : t.dir > 0 ? "B" : "nowhere", ms, unsigned(p[6]), int(t.pos * 1000 + 0.5));
		return true;
	}
	case 0x56: // stop: [channel]. A time-out goes, as the firmware's
		if (!t.cfg) return true;
		toy_tick(nid);
		if (t.dir) say("%u ms node %u motor %u (%s): stopped at %d of 1000", m_now, nid, k, t.name, int(t.pos * 1000 + 0.5));
		t.dir = 0;
		t.result = 0;
		return true;
	case 0x53: case 0x54: case 0x55: case 0x5b:
		if (t.cfg) say("%u ms node %u motor %u (%s): command %02x is not a run this toy knows", m_now, nid, k, t.name, unsigned(p[2]));
		return true;
	}
	return false;
}

void spike2_motors::motor_note(const uint8_t *p, int n)
{
	if (n < 5 || !(p[0] & 0x80)) return;
	if (toy_note(p, n)) return;
	if (p[2] != 0x51 && p[2] != 0x53 && p[2] != 0x54 && p[2] != 0x55) return;
	const unsigned nid = unsigned(p[0]) & 0x3f, k = p[3];
	if (nid >= NODES || k >= MOTORS) return;
	motor &m = m_motors[nid][k];
	if (p[2] == 0x51) {
		if (n < 7 || m.cfg) return;
		m.cfg = 1;
		m.stop[0] = (p[4] & 0x40) ? int8_t(p[4] & 0x3f) : -1;
		m.stop[1] = (p[5] & 0x40) ? int8_t(p[5] & 0x3f) : -1;
		m.at = -1;
		m.going = -1;
		m.path_from = m.path_to = m.sweep_on = -1;
		m.mv_from = m.mv_to = -1;
		m.enc = n >= 9 && ((p[7] & 0x40) || (p[8] & 0x40));
		m_motor_cfg[nid] = 1;
		if (m.enc) say("node %u motor %u: encoder motor, home on input %d, encoder inputs %d and %d", nid, k, m.stop[0], p[7] & 0x3f, p[8] & 0x3f);
		else say("node %u motor %u: cmd 53 stops on input %d, cmd 54 on input %d", nid, k, m.stop[0], m.stop[1]);
		if (!m.enc && cfg.motors && m.stop[0] >= 0) {
			m.at = 0;
			motor_switch(nid, m.stop[0], true);
			say("node %u motor %u at rest at end 0 (input %d made)", nid, k, m.stop[0]);
		}
		return;
	}
	if (!m.cfg || !cfg.motors) return;
	motor_tick(nid);
	if (m.enc) {
		int16_t to;
		int going;
		if (p[2] == 0x53) {
			going = 0;
			to = 0;
		} else if (p[2] == 0x55 && n >= 6) {
			going = 1;
			to = int16_t(p[4] | (p[5] << 8));
		} else {
			return;
		}
		if (m.going == going && m.to == to) return;
		if (going == 1 && m.going < 0 && m.pos == to) return;
		m.from = motor_pos(m);
		m.to = to;
		m.going = int8_t(going);
		m.start = m_now;
		m.due = m.start + motor_ms();
		if (going == 0) m.homed = 0;
		if (m.from == 0 && to != 0) motor_switch(nid, m.stop[0], false);
		say("%u ms node %u motor %u %s %d (cmd %02x), %u ms", m_now, nid, k, going ? "sent to position" : "homing from position", going ? to : m.from, p[2], motor_ms());
		return;
	}
	int end;
	if (p[2] == 0x55) {
		if (!(p[4] & 0x40)) return;
		m.run55 = 1;
		end = 2 + (p[4] & 0x3f);
		if (end - 2 == m.stop[0]) end = 0;
		else if (end - 2 == m.stop[1]) end = 1;
	} else {
		end = p[2] == 0x53 ? 0 : 1;
	}
	if (m.going == end || (m.going < 0 && m.at == end)) return;
	{
		const int from_bit = motor_bit_now(m), to_bit = motor_place_bit(m.stop, end);
		const int from = m.going < 0 ? m.at : motor_bit_place(m.stop, from_bit);
		motor_path(nid, k, m, from, end);
		if (m.going < 0 && m.at >= 0) motor_switch(nid, motor_place_bit(m.stop, m.at), false);
		m.travel = motor_travel(m, p, n, from_bit, to_bit);
		m.mv_from = int8_t(from_bit);
		m.mv_to = int8_t(to_bit);
	}
	m.at = -1;
	m.going = int8_t(end);
	m.start = m_now;
	m.due = m.start + m.travel;
	if (end < 2) say("%u ms node %u motor %u sent to end %d (cmd %02x), arrives in %u ms", m_now, nid, k, end, p[2], m.travel);
	else say("%u ms node %u motor %u sent to input %d (cmd %02x), arrives in %u ms", m_now, nid, k, end - 2, p[2], m.travel);
}

// ---- steppers -----------------------------------------------------------------------------------

void spike2_motors::stepper_publish(unsigned nid, unsigned k, int32_t pos)
{
	if (m_pub) m_pub->stepper(nid, k, pos);
}

int32_t spike2_motors::stepper_pos(const stepper &s) const
{
	if (s.going < 0) return s.pos;
	if (m_now >= s.due || s.due <= s.start) return s.to;
	const uint32_t e = m_now - s.start;
	return s.from + (s.to - s.from) * int32_t(e) / int32_t(s.due - s.start);
}

// From home to the far end, in steps: the set-up's home distance for a linear axis (the stepper board:
// D&D's dragon 225, John Wick's topper 200), else the setting
int32_t spike2_motors::stepper_travel(const stepper &s) const
{
	return s.length > 0 ? s.length : int32_t(cfg.stepper_travel);
}

void spike2_motors::stepper_switches(unsigned nid, stepper &s)
{
	const int32_t pos = stepper_pos(s), travel = stepper_travel(s);
	const bool moving = s.going >= 0 && m_now < s.due;
	uint8_t made[2];
	made[0] = pos == 0 && !(moving && s.from == 0);
	made[1] = (pos < 0 ? -pos : pos) >= travel && !(moving && (s.from < 0 ? -s.from : s.from) >= travel);
	for (int e = 0; e < 2; e++) {
		motor_switch(nid, s.sw[e], made[e]);
		if (made[e] != s.made[e]) {
			s.made[e] = made[e];
			say("%u ms node %u stepper %s switch (input %d) %s", m_now, nid, e ? "far-end" : "home", s.sw[e], made[e] ? "made" : "open");
		}
	}
}

void spike2_motors::stepper_tick(unsigned nid)
{
	if (nid >= NODES || !m_stepper_cfg[nid] || !cfg.steppers) return;
	for (unsigned k = 0; k < STEPPERS; k++) {
		stepper &s = m_steppers[nid][k];
		if (!s.cfg || s.going < 0) continue;
		// the position a table reads is the live one while a move runs (spike2-vpx's shim since 0.7.1)
		if (cfg.stepper_live) stepper_publish(nid, k, stepper_pos(s));
		if (m_now < s.due) continue;
		s.pos = s.to;
		if (s.going == 0) s.homed = 1;
		const bool homing = s.going == 0;
		s.going = -1;
		stepper_switches(nid, s);
		say("%u ms node %u stepper %u %s, position %d", m_now, nid, k, homing ? "homed" : "arrived", s.pos);
	}
}

// A move from where it is to `to`. ms: how long the game's own figures make it (a home at the set-up's
// home speed, a move by its top speed and ramps); 0: by the setting's steps a second
void spike2_motors::stepper_go(unsigned nid, unsigned k, int going, int32_t to, uint32_t ms)
{
	stepper &s = m_steppers[nid][k];
	int32_t d;
	s.from = stepper_pos(s);
	s.to = to;
	s.going = int8_t(going);
	s.start = m_now;
	d = s.to - s.from;
	if (d < 0) d = -d;
	if (!ms || !cfg.stepper_game_speed) ms = uint32_t(d * 1000 / int32_t(cfg.stepper_sps));
	s.due = s.start + ms;
	if (s.due == s.start) s.due++;
	stepper_publish(nid, k, cfg.stepper_live ? s.from : to);
	stepper_switches(nid, s);
	say("%u ms node %u stepper %u %s %d -> %d (%d steps), %u ms", m_now, nid, k, going == 0 ? "homing" : "move", s.from, s.to, s.to - s.from, s.due - s.start);
}

// Which of the two inputs is home: the one the homing direction runs toward. true: it changed
bool spike2_motors::stepper_ends(stepper &s, unsigned dir) const
{
	int e = dir ? 0 : 1;
	const int was = s.sw[0];
	if (cfg.stepper_home_swapped) e = !e;
	if (s.in[e] < 0) e = !e;
	s.sw[0] = s.in[e];
	s.sw[1] = s.in[!e];
	return was != s.sw[0];
}

void spike2_motors::stepper_note(const uint8_t *p, int n)
{
	if (n < 5 || !(p[0] & 0x80)) return;
	if (p[2] != 0x31 && p[2] != 0x32 && p[2] != 0x34) return;
	const unsigned nid = unsigned(p[0]) & 0x3f, k = p[3];
	if (nid >= NODES || k >= STEPPERS) return;
	stepper &s = m_steppers[nid][k];
	if (p[2] == 0x32) {
		if (n < 23 || p[1] != 0x14 || !((p[7] | p[8]) & 0x40)) return;
		if (s.cfg) return;
		s.cfg = 1;
		s.in[0] = (p[7] & 0x40) ? int8_t(p[7] & 0x3f) : -1;
		s.in[1] = (p[8] & 0x40) ? int8_t(p[8] & 0x3f) : -1;
		stepper_ends(s, 0);
		s.going = -1;
		s.homed = 0;
		// The stepper board's set-up, as VPMU's reading of its firmware has it (VPMUnleashed/vpmu,
		// src/spike2/README.md): [motor][keep position][home distance, u16][limit A][limit B][run, hold
		// current][home speed, u32, steps a second][...]. A home distance of 0x7fff is an axis that turns;
		// any other is a linear axis that long
		{
			const uint32_t distance = uint32_t(p[5]) | (uint32_t(p[6]) << 8);
			s.length = (cfg.stepper_game_speed && distance && distance != 0x7fff) ? int32_t(distance) : 0;
			s.home_sps = uint32_t(p[11]) | (uint32_t(p[12]) << 8) | (uint32_t(p[13]) << 16) | (uint32_t(p[14]) << 24);
			if (s.home_sps > 100000) s.home_sps = 0;
		}
		s.pos = -stepper_travel(s) / 2;
		m_stepper_cfg[nid] = 1;
		say("node %u stepper %u: inputs %d (byte 7) and %d (byte 8), far end %d steps from home, home at %u steps/s (0: %ld)", nid, k, s.in[0], s.in[1], stepper_travel(s), s.home_sps, cfg.stepper_sps);
		if (cfg.steppers) stepper_switches(nid, s);
		return;
	}
	if (!s.cfg || !cfg.steppers) return;
	stepper_tick(nid);
	if (p[2] == 0x34) {
		if (n >= 6 && stepper_ends(s, p[4])) {
			s.going = -1;
			s.homed = 0;
			s.pos = -stepper_travel(s) / 2;
			stepper_switches(nid, s);
			say("%u ms node %u stepper %u: home toward direction %u = input %d, far end input %d", m_now, nid, k, p[4], s.sw[0], s.sw[1]);
		}
		if (s.going == 0) return;
		{
			// a home runs at the set-up's home speed
			int32_t d = stepper_pos(s);
			if (d < 0) d = -d;
			stepper_go(nid, k, 0, 0, s.home_sps ? uint32_t(int64_t(d) * 1000 / s.home_sps) : 0);
		}
		return;
	}
	if (n >= 6) {
		// a linear axis ends at its length; one of unknown length some way past the setting
		const int32_t steps = int16_t(p[4] | (p[5] << 8)), reach = s.length > 0 ? s.length : int32_t(cfg.stepper_travel) + 2000;
		int32_t to;
		uint32_t ms = 0;
		if (!steps) return;
		to = stepper_pos(s) + steps;
		if ((to < 0 ? -to : to) > reach) to = to < 0 ? -reach : reach;
		if (n >= 18) {
			// 0x31 [motor][distance, s16][top speed][acceleration][deceleration, u32 each]: steps a second
			// and steps a second squared, a trapezoid, or a triangle when the move is too short for its
			// top speed (VPMU's reading; D&D's dragon moves at 144, Bond's reels spin at 600)
			const auto u32 = [p](int at) { return double(uint32_t(p[at]) | (uint32_t(p[at + 1]) << 8) | (uint32_t(p[at + 2]) << 16) | (uint32_t(p[at + 3]) << 24)); };
			double v = u32(6), t;
			const double a = u32(10), dc = u32(14), dist = steps < 0 ? -steps : steps;
			if (v >= 1 && v <= 100000) {
				if (a <= 0 || dc <= 0) t = dist / v;
				else if (v * v / (2 * a) + v * v / (2 * dc) <= dist) t = v / a + v / dc + (dist - v * v / (2 * a) - v * v / (2 * dc)) / v;
				else { v = std::sqrt(2 * dist * a * dc / (a + dc)); t = v / a + v / dc; }
				if (t > 0 && t < 120) ms = uint32_t(t * 1000) + 1;
			}
		}
		stepper_go(nid, k, 1, to, ms);
	}
}

// cmd 38 + stepper: [position, s16][progress, u16][flags]. The flags as VPMU's reading of the board's
// firmware has them: 01 set up, 02 moving, 04 at a limit, 40 homing, 80 at its destination. A game ends a
// move it sent on 80 (D&D's dragon; John Wick's later homes, spike2-vpx 62e2de657) and takes 04 for the
// first home after a set-up. With tuning.stepper_game_speed off: PAD's shim's two, 02 moving and 04 homed.
bool spike2_motors::stepper_status(unsigned nid, unsigned k, uint8_t *p)
{
	if (nid >= NODES || k >= STEPPERS || !cfg.steppers) return false;
	stepper &s = m_steppers[nid][k];
	if (!s.cfg) return false;
	stepper_tick(nid);
	const int32_t pos = stepper_pos(s);
	p[0] = uint8_t(pos & 0xff);
	p[1] = uint8_t((pos >> 8) & 0xff);
	if (cfg.stepper_game_speed) {
		const bool moving = s.going >= 0;
		const uint32_t progress = uint32_t(pos > s.from ? pos - s.from : s.from - pos) * 256u;
		p[2] = uint8_t(progress >> 16);
		p[3] = uint8_t(progress >> 24);
		p[4] = uint8_t(0x01 | (moving ? 0x02 : 0) | ((s.made[0] || s.made[1]) ? 0x04 : 0) | ((moving && s.going == 0) ? 0x40 : 0) | (moving ? 0 : 0x80));
	} else {
		p[2] = uint8_t(s.to & 0xff);
		p[3] = uint8_t((s.to >> 8) & 0xff);
		p[4] = uint8_t((s.going >= 0 ? 0x02 : 0) | (s.homed ? 0x04 : 0));
	}
	if (s.said != uint16_t(p[4] | 0x100)) {
		s.said = uint16_t(p[4] | 0x100);
		say("%u ms node %u stepper %u status flags %02x position %d", m_now, nid, k, p[4], pos);
	}
	return true;
}

// ---- a coil that runs until an input closes -----------------------------------------------------

void spike2_motors::coil_motor_tick(unsigned nid)
{
	if (nid >= NODES || !m_coil_motor_any[nid]) return;
	for (unsigned k = 0; k < COILS; k++) {
		coil_motor &c = m_coil_motors[nid][k];
		if (c.going < 0 || m_now < c.due) continue;
		motor_switch(nid, c.going, true);
		c.at = c.going;
		c.going = -1;
		say("%u ms node %u coil %u reached its stop switch (input %d made)", m_now, nid, k, c.at);
	}
}

void spike2_motors::coil_motor_note(const uint8_t *p, int n)
{
	if (n < 6 || !(p[0] & 0x80) || (p[2] != 0x41 && p[2] != 0x40)) return;
	const unsigned nid = unsigned(p[0]) & 0x3f, k = p[3];
	if (nid >= NODES || k >= COILS || !cfg.coil_motors) return;
	coil_motor &c = m_coil_motors[nid][k];
	m_coil_motor_any[nid] = 1;
	coil_motor_tick(nid);
	if (p[2] == 0x41) {
		int8_t stop = -1;
		// a stop input, no firing input, no hold and no 0x80 on the stop: a held coil a switch releases is not a motor
		if (n >= 31 && (p[30] & 0x40) && !(p[30] & 0x80) && !(p[26] & 0x40) && !p[7]) stop = int8_t(p[30] & 0x3f);
		if (stop == c.stop) return; // the board re-init's re-send
		if (stop >= 0) {
			say("%u ms node %u coil %u: runs until input %d", m_now, nid, k, stop);
		} else if (c.going >= 0) {
			say("%u ms node %u coil %u: rule cleared before input %d - stopped", m_now, nid, k, c.going);
			c.going = -1;
		}
		c.stop = stop;
		return;
	}
	if (p[1] != 3 || c.stop < 0) return; // only the short 40, on a motor
	if (c.going == c.stop || (c.going < 0 && c.at == c.stop)) return;
	if (c.at >= 0) motor_switch(nid, c.at, false); // the cam leaves it
	c.at = -1;
	c.going = c.stop;
	c.due = m_now + motor_ms();
	say("%u ms node %u coil %u on, input %d in %u ms", m_now, nid, k, c.going, motor_ms());
}

// ---- the host's entry points --------------------------------------------------------------------

void spike2_motors::frame(const uint8_t *p, size_t n, uint32_t now_ms)
{
	m_now = now_ms;
	motor_note(p, int(n));
	coil_motor_note(p, int(n));
	stepper_note(p, int(n));
}

void spike2_motors::scan(uint8_t node, uint32_t now_ms)
{
	m_now = now_ms;
	motor_tick(node);
	coil_motor_tick(node);
	stepper_tick(node);
	toy_tick(node);
}

void spike2_motors::scanned(uint8_t node, const uint8_t bits[8])
{
	if (node >= NODES) return;
	for (unsigned q = 0; q < 8; q++) m_motor_in[node][q] = bits[q];
	m_motor_in_ok[node] = 1;
}

bool spike2_motors::status(const uint8_t *p, size_t n, uint8_t *r, size_t want, uint32_t now_ms)
{
	if (n <= 3) return false;
	const unsigned nid = unsigned(p[0]) & 0x3f;
	m_now = now_ms;
	if (p[2] == 0x52 && want >= 4 && p[3] < MOTORS && m_toys[nid][p[3]].on && m_toys[nid][p[3]].cfg) {
		// a toy's channel: [figure, u16][status, u16]: 01 running, 02 toward A, else how the last run ended
		toy &t = m_toys[nid][p[3]];
		toy_tick(nid);
		const uint16_t st = t.dir ? uint16_t(0x01 | (t.dir < 0 ? 0x02 : 0)) : t.result;
		r[0] = r[1] = 0;
		r[2] = uint8_t(st & 0xff);
		r[3] = uint8_t(st >> 8);
		return true;
	}
	if (p[2] == 0x52 && want >= 3 && m_motor_cfg[nid]) {
		motor_tick(nid);
		// a motor with no status of its own answers with the board's first input byte, as last read
		if (!(want >= 4 && motor_status(nid, p[3], r)) && m_motor_in_ok[nid] && cfg.motors) r[2] = m_motor_in[nid][0];
		return true;
	}
	if (p[2] >= 0x38 && p[2] <= 0x3d && want >= 5 && m_stepper_cfg[nid]) {
		stepper_status(nid, unsigned(p[2]) - 0x38, r);
		return true;
	}
	return false;
}
