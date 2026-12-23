// license:BSD-3-Clause
// See spike2_publish.h. Each function is the one of the same name in PAD's hwshim.c (v0.4.0, MIT), with
// the block reached through m_b and the shim's logging left out.

#include "spike2_publish.h"

#include <cstring>

namespace {

// A coil command this short is the game checking the coil's driver at boot, not a fire: a power and no time where
// a tick is 10 ms, one tick where it is 1 ms (VPMU's model reads them so, MAX_CHECK_PULSE_MS there)
constexpr uint32_t CHECK_PULSE_MS = 2;

bool led_insert_node(unsigned node) { return node == 1 || node == 8 || node == 9; }

unsigned popcount8(unsigned v)
{
	unsigned n = 0;
	for (v &= 0xff; v; v >>= 1) n += v & 1;
	return n;
}

bool led_wide_long(unsigned cmd, const uint8_t *body, unsigned blen)
{
	if (!blen || !(body[0] & 0x80)) return false;
	if (cmd & 0x20) return true;
	return blen >= 2 && int(body[1] & 0x0f) - int(body[1] >> 4) + 1 > 8;
}

// The bit-packed lamp family: which LEDs a command names (idx), their levels (val) and fade times
// (fade, may be null). The walk must end exactly on the body's last byte or the frame is not one.
bool led_wide_walk(const uint8_t *body, unsigned blen, unsigned cmd, uint8_t *idx, uint8_t *val, uint8_t *fade, unsigned *nout)
{
	const unsigned A = cmd & 0x03, B = cmd & 0x1c, M = cmd & 0x20;
	unsigned p = 0, cnt = 0, i, k, sel = 0, sl = 0;
	if (!blen) return false;
	if (B == 0x10) return false;
	if (led_wide_long(cmd, body, blen)) {
		unsigned first_g, last_g, span, hdr2, fill, sent;
		uint8_t win[12];
		if (blen < (M ? 3u : 2u) || (body[0] & 0x30)) return false;
		first_g = body[1] >> 4;
		last_g = body[1] & 0x0f;
		if (last_g < first_g || last_g > 11) return false;
		span = last_g - first_g + 1;
		fill = (body[0] & 0x40) ? 0xff : 0x00;
		hdr2 = M ? body[2] : 0xff;
		p = M ? 3 : 2;
		for (i = 0; i < span; i++) {
			sent = i < 4 ? (body[0] >> i & 1) : (hdr2 >> (i - 4) & 1);
			if (sent) {
				if (p >= blen) return false;
				win[i] = body[p++];
			} else {
				win[i] = uint8_t(fill);
			}
		}
		for (i = 0; i < span; i++)
			for (k = 0; k < 8; k++)
				if (win[i] >> k & 1) {
					const unsigned e = (first_g + i) * 8 + k;
					if (e >= 96 || cnt >= 96) return false;
					idx[cnt++] = uint8_t(e);
				}
		if (!cnt) return false;
		if (unsigned(idx[0] >> 3) != first_g || unsigned(idx[cnt - 1] >> 3) != last_g) return false;
	} else if (body[0] & 0x80) {
		unsigned first_g, last_g, span, blk, t = 0, fill, flags;
		uint8_t win[12];
		if (blen < 2 || M) return false;
		first_g = body[1] >> 4;
		last_g = body[1] & 0x0f;
		if (last_g < first_g || last_g > 11) return false;
		span = last_g - first_g + 1;
		if (span > 8) return false;
		fill = (body[0] & 0x40) ? 0xff : 0x00;
		flags = body[0] & 0x3f;
		blk = (span == 1) ? 1 : 2 + popcount8(flags);
		if (2 + blk > blen) return false;
		for (i = 0; i < span; i++)
			win[i] = (i == 0 || i == span - 1 || (flags >> (i - 1) & 1)) ? body[2 + t++] : uint8_t(fill);
		if (t != blk) return false;
		p = 2 + blk;
		for (i = 0; i < span; i++)
			for (k = 0; k < 8; k++)
				if (win[i] >> k & 1) {
					const unsigned e = (first_g + i) * 8 + k;
					if (e >= 96 || cnt >= 96) return false;
					idx[cnt++] = uint8_t(e);
				}
		if (!cnt) return false;
		if (unsigned(idx[0] >> 3) != first_g || unsigned(idx[cnt - 1] >> 3) != last_g) return false;
	} else if (M) {
		for (;;) {
			if (p >= blen || cnt >= 96) return false;
			idx[cnt++] = body[p] & 0x7f;
			if (body[p++] & 0x80) break;
		}
		if (cnt < 2) return false;
	} else {
		if (body[0] > 95) return false;
		idx[cnt++] = body[0];
		p = 1;
	}
	for (i = 1; i < cnt; i++)
		if (idx[i] <= idx[i - 1]) return false;
	if (B & 0x08) {
		sl = (cnt + 7) / 8;
		if (p + sl > blen) return false;
		sel = p;
		for (k = cnt; k < sl * 8; k++)
			if (body[sel + (k >> 3)] >> (k & 7) & 1) return false;
		p += sl;
	}
	if (A == 0) {
		for (i = 0; i < cnt; i++) val[i] = 0x00;
	} else if (A == 1) {
		for (i = 0; i < cnt; i++) val[i] = 0xff;
	} else if (A == 2) {
		if (p + cnt > blen) return false;
		for (i = 0; i < cnt; i++) val[i] = body[p + i];
		p += cnt;
	} else {
		if (p + 1 > blen) return false;
		for (i = 0; i < cnt; i++) val[i] = body[p];
		p++;
	}
	if (B == 0) {
		if (p + cnt > blen) return false;
		if (fade) for (i = 0; i < cnt; i++) fade[i] = body[p + i];
		p += cnt;
	} else {
		uint8_t base = 0;
		if (B & 0x10) {
			if (p + 1 > blen) return false;
			base = body[p++];
		}
		if (fade) for (i = 0; i < cnt; i++) fade[i] = base;
		if ((B & 0x0c) == 0x08) {
			if (p + 1 > blen) return false;
			if (fade)
				for (k = 0; k < cnt; k++)
					if (body[sel + (k >> 3)] >> (k & 7) & 1) fade[k] = body[p];
			p++;
		} else if ((B & 0x0c) == 0x0c) {
			if (!sl) return false;
			for (k = 0; k < cnt; k++)
				if (body[sel + (k >> 3)] >> (k & 7) & 1) {
					if (p >= blen) return false;
					if (fade) fade[k] = body[p];
					p++;
				}
		}
	}
	if (p != blen) return false;
	*nout = cnt;
	return true;
}

// A strip board's bank prefix: the bank (0-7) with the command and body moved past it, -1 for a frame
// that is not one, 0 for a command without a prefix
int led_wide_strip_bank(unsigned *cmd, const uint8_t **body, unsigned *blen)
{
	if ((*cmd & 0x1c) != 0x10) return 0;
	if (*blen < 2) return -1;
	const unsigned pre = (*body)[0];
	if (pre & 0x03) return -1;
	*cmd = (*cmd & ~0x1cu) | (pre & 0x1cu);
	(*body)++;
	(*blen)--;
	return int(pre >> 5);
}

uint8_t led_level70(unsigned lo, unsigned hi)
{
	constexpr unsigned FULL = 0x800;
	unsigned v = lo | (hi << 8);
	if (v > FULL) v = FULL;
	return uint8_t(v * 255u / FULL);
}

} // namespace

spike2_publisher::spike2_publisher()
{
	attach(nullptr);
}

void spike2_publisher::attach(spike2_padled *block)
{
	if (!block) {
		if (!m_own) {
			// room for the whole block: the struct is shorter than the file PAD's readers map
			m_own.reset(static_cast<spike2_padled *>(::operator new(spike2_padled::BYTES)));
			std::memset(static_cast<void *>(m_own.get()), 0, spike2_padled::BYTES);
		}
		block = m_own.get();
	}
	m_b = block;
	if (m_mapped) led_map_now();
}

// The shim maps the block the first time a frame has something to publish, and writes the magic then;
// the library's bridge takes the magic for "the game is talking to its boards" (spike2_ready). Until
// then nothing is written, as in the shim, whose writes all wait for the mapping.
void spike2_publisher::stepper(unsigned node, unsigned k, int32_t pos)
{
	if (!m_mapped || node >= N || k >= 4) return;
	m_b->step_pos[node][k] = pos;
	m_b->step_cfg[node] |= uint8_t(1u << k);
}

void spike2_publisher::servo(unsigned node, unsigned idx, uint8_t level)
{
	if (!m_mapped || node >= N || idx >= spike2_padled::COILS) return;
	m_b->rule_pwr[node][idx] = level;
	m_b->rule_in[node][idx] = spike2_padled::SERVO;
}

void spike2_publisher::vpmu_mech(unsigned i, unsigned count, int32_t pos)
{
	if (!m_mapped || i >= spike2_padled::VPMU_MECHS) return;
	m_b->vpmu_mech[i] = pos;
	if (m_b->vpmu_mechs != count) m_b->vpmu_mechs = count;
}

void spike2_publisher::led_map_now()
{
	m_mapped = true;
	m_b->magic = spike2_padled::MAGIC;
	m_b->version = spike2_padled::VERSION;
	for (unsigned i = 0; i < I; i++)
		if (m_cpu_led_set[i]) cpu_led(i, m_cpu_led[i]);
}

void spike2_publisher::cpu_led(unsigned idx, uint8_t level)
{
	if (idx >= I || m_no_cpu_led) return;
	m_cpu_led[idx] = level;
	m_cpu_led_set[idx] = 1;
	if (!m_mapped) return;
	m_b->val[0][idx] = level;
	m_b->seen[0][idx] = 1;
	m_b->gen++;
}

void spike2_publisher::frame(const uint8_t *p, size_t n, uint32_t now_ms)
{
	m_now = now_ms;
	// the order the shim's write path calls them in
	led_publish(p, int(n));
	led_motor_publish(p, int(n));
	coil_publish(p, int(n));
	coil_drive_note(p, int(n));
	coil_rule_note(p, int(n));
}

void spike2_publisher::led_hi(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt)
{
	if (!m_mapped || node >= N || bank < 1 || bank > 4) return;
	for (unsigned i = 0; i < cnt; i++)
		if (idx[i] < 96) m_b->hi[node][unsigned(bank - 1) * 96u + idx[i]] = val[i];
}

void spike2_publisher::led_seen(unsigned node, unsigned idx)
{
	if (m_mapped && node < N && idx < I) m_b->seen[node][idx] = 1;
}

void spike2_publisher::led_pend_drop(unsigned node, unsigned idx)
{
	if (m_pend_n && node < N && idx < I && m_pend_has[node][idx] && m_pend_seq[node][idx] != m_pub_seq) {
		m_pend_has[node][idx] = 0;
		m_pend_n--;
	}
}

void spike2_publisher::led_pend_put(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt)
{
	if (bank != 0 || node >= N) return;
	for (unsigned i = 0; i < cnt; i++) {
		if (idx[i] >= 96) continue;
		if (!m_pend_has[node][idx[i]]) {
			m_pend_has[node][idx[i]] = 1;
			m_pend_n++;
		}
		m_pend_val[node][idx[i]] = val[i];
		m_pend_seq[node][idx[i]] = m_pub_seq;
	}
}

void spike2_publisher::led_pend_settle(bool accepted)
{
	unsigned n = 0;
	if (!m_pend_n) return;
	for (unsigned node = 0; node < N; node++)
		for (unsigned i = 0; i < I; i++) {
			if (!m_pend_has[node][i]) continue;
			m_pend_has[node][i] = 0;
			if (!accepted || !m_mapped) continue;
			m_b->val[node][i] = m_pend_val[node][i];
			led_seen(node, i);
			m_wide_owns[node][i] = 1;
			n++;
		}
	m_pend_n = 0;
	if (n && m_mapped) m_b->gen++;
}

void spike2_publisher::led_strip_levels(unsigned node, int bank, const uint8_t *idx, const uint8_t *val, unsigned cnt)
{
	if (bank > 0) {
		led_hi(node, bank, idx, val, cnt);
		return;
	}
	if (!m_mapped || node >= N) return;
	for (unsigned i = 0; i < cnt; i++) {
		if (idx[i] >= 96) continue;
		m_b->val[node][idx[i]] = val[i];
		led_seen(node, idx[i]);
		led_pend_drop(node, idx[i]);
	}
}

void spike2_publisher::led_val(unsigned node, unsigned idx, uint8_t v)
{
	if (!m_mapped || node >= N || idx >= I) return;
	if (m_motor_out[node][idx]) v = m_motor_out[node][idx];
	m_b->val[node][idx] = v;
	led_seen(node, idx);
	led_pend_drop(node, idx);
}

// cmd 50: a motor on two of a board's outputs (speed on one, the other off); on a Mag Sensor board the
// magnet's mode
void spike2_publisher::led_motor_publish(const uint8_t *p, int n)
{
	if (n < 6 || !(p[0] & 0x80) || p[2] != 0x50) return;
	const unsigned node = p[0] & 0x3f;
	if (n == 11 && p[1] == 8 && p[3] <= 3 && node < N && m_mag_sensor[node]) {
		led_map();
		m_b->mag_mode = p[3];
		return;
	}
	const unsigned a = p[3], b = p[4];
	const uint8_t v = p[5];
	if (node >= N || a >= 96 || b >= 96 || a == b) return;
	m_motor_out[node][a] = 0;
	m_motor_out[node][b] = 0;
	led_val(node, a, v);
	led_val(node, b, 0);
	m_motor_out[node][a] = v;
}

// cmd 40: one coil by its index. The long form carries power and times; the first one a coil gets is
// its set-up at boot and is not a fire. The short form fires it by the rule a cmd 41 just set.
void spike2_publisher::coil_publish(const uint8_t *p, int n)
{
	const bool brief = (n == 6 && p[1] == 0x03);
	if ((n != 14 && !brief) || !(p[0] & 0x80) || p[2] != 0x40) return;
	const unsigned node = unsigned(p[0]) & 0x3f;
	if (m_coils_8_9_only ? (node != 8 && node != 9) : node >= N) return;
	const unsigned idx = p[3];
	if (idx >= spike2_padled::COILS) return;
	led_map();
	if (!brief) {
		m_b->lvl[node][idx] = p[4];
		if (!m_coil_configured[node][idx]) { m_coil_configured[node][idx] = 1; return; }
		if (m_board_runs && (unsigned(p[5] | p[6] << 8) + unsigned(p[8] | p[9] << 8)) * 1000u / m_tps <= CHECK_PULSE_MS) return;
	}
	m_b->coil[node][idx]++;
	m_b->coil_decoded++;
	m_b->coil_gen++;
}

// What a coil is driven to and until when: cmd 40 (pulse power and time, hold power and time), cmd 4d
// (off), the short cmd 40 (by its rule)
void spike2_publisher::coil_drive_note(const uint8_t *p, int n)
{
	if (n < 6 || !(p[0] & 0x80) || n != int(p[1]) + 3) return;
	const unsigned node = unsigned(p[0]) & 0x3f, idx = p[3];
	enum { NONE, FIRE, OFF, RULE } k = NONE;
	unsigned pulse_pwr = 0, pulse_t = 0, hold_pwr = 0, hold_t = 0;
	if (p[2] == 0x40 && p[1] == 0x0b) {
		pulse_pwr = p[4];
		pulse_t = unsigned(p[5]) | unsigned(p[6]) << 8;
		hold_pwr = p[7];
		hold_t = unsigned(p[8]) | unsigned(p[9]) << 8;
		k = FIRE;
	}
	else if (p[2] == 0x40 && p[1] == 0x03) k = RULE;
	else if (p[2] == 0x4d && p[1] == 0x03) k = OFF;
	if (k == NONE || node >= N || idx >= spike2_padled::COILS) return;
	uint32_t until = 0;
	if (k == FIRE && (pulse_pwr || hold_pwr)) {
		until = m_now + pulse_t * 1000u / m_tps + hold_t * 1000u / m_tps;
		if (!until) until = 1; // 0 means off
	}
	led_map();
	m_b->drive_t0 = m_origin_ms;
	m_b->drive_tps = m_tps;
	if (k == RULE) {
		m_b->drive_rule_fires++;
		return;
	}
	m_b->drive_until[node][idx] = until;
	m_b->drive_pulse_t[node][idx] = uint16_t(pulse_t);
	m_b->drive_hold_t[node][idx] = uint16_t(hold_t);
	m_b->drive_pulse_pwr[node][idx] = uint8_t(pulse_pwr);
	m_b->drive_hold_pwr[node][idx] = uint8_t(hold_pwr);
	if (k == FIRE) m_b->drive_fires++;
	else m_b->drive_offs++;
}

// cmd 41: the rule a board fires a coil by from one of its own inputs (flippers, slingshots, bumpers);
// the short form, or power 0, clears it
void spike2_publisher::coil_rule_note(const uint8_t *p, int n)
{
	if (n == 6 && (p[0] & 0x80) && p[1] == 3 && p[2] == 0x41) {
		const unsigned node = unsigned(p[0]) & 0x3f, idx = p[3];
		if (node >= N || idx >= spike2_padled::COILS) return;
		led_map();
		board_rule(node, idx, nullptr, 0);
		m_b->rule_pwr[node][idx] = 0;
		m_b->rule_in[node][idx] = 0;
		m_b->rule_sets++;
		return;
	}
	if (n < 31 || !(p[0] & 0x80) || p[2] != 0x41 || n != int(p[1]) + 3) return;
	const unsigned node = unsigned(p[0]) & 0x3f, idx = p[3];
	if (node >= N || idx >= spike2_padled::COILS) return;
	led_map();
	m_b->rule_pwr[node][idx] = p[4];
	m_b->rule_in[node][idx] = p[26];
	m_b->rule_sets++;
	board_rule(node, idx, p + 3, n - 5);
}

// Which rules run their coil for a time of their own, or are fired by more than the one switch the block has room
// for: the bytes as the boards' firmware reads them (vpmu/spike2_devices.cpp, "coils"): switch bytes at 23, 24, 25,
// 29 and 30 fire the coil, 0x40 marks one used; the second power (3) runs for the second time (4, 5) unless byte 44
// or 46 marks a flipper. D&D's cube magnet: byte 29 alone, 900 ms at 255 and 1600 ms at 48. Such a rule's rule_in
// stays 0: the library would hold the coil exactly as long as the switch at byte 23 is made
void spike2_publisher::board_rule(unsigned node, unsigned idx, const uint8_t *data, int len)
{
	if (!m_board_runs) return;
	const uint16_t key = uint16_t(node << 8 | idx);
	for (size_t i = 0; i < m_runs.size(); i++)
		if (m_runs[i] == key && !m_run[node][idx].on) { m_runs.erase(m_runs.begin() + long(i)); break; }
	if (!data || len < 47) return;
	const bool flipper = data[44] || data[46];
	const bool more = ((data[24] | data[25] | data[29] | data[30]) & 0x40) != 0;
	run &r = m_run[node][idx];
	const uint16_t hold = uint16_t(data[5] | data[6] << 8);
	if (flipper || !(more || (data[4] && hold))) return;
	r.pulse_pwr = data[1];
	r.pulse_t = uint16_t(data[2] | data[3] << 8);
	r.hold_pwr = data[4];
	r.hold_t = data[4] ? (hold ? hold : uint16_t(0xffff)) : uint16_t(0); // no second time: as long as the switch, ended below
	m_b->rule_in[node][idx] = 0;
	for (const uint16_t k : m_runs) if (k == key) return;
	m_runs.push_back(key);
}

bool spike2_publisher::board_run(unsigned node, unsigned idx, uint8_t level, uint32_t now_ms)
{
	run &r = m_run[node][idx];
	uint32_t &until = m_b->drive_until[node][idx];
	if (level && !r.on) {
		r.on = true;
		m_b->drive_t0 = m_origin_ms;
		m_b->drive_tps = m_tps;
		m_b->drive_pulse_t[node][idx] = r.pulse_t;
		m_b->drive_hold_t[node][idx] = r.hold_t;
		m_b->drive_pulse_pwr[node][idx] = r.pulse_pwr;
		m_b->drive_hold_pwr[node][idx] = r.hold_pwr;
		until = now_ms + r.pulse_t * 1000u / m_tps + r.hold_t * 1000u / m_tps;
		if (!until) until = 1;
		m_b->lvl[node][idx] = r.pulse_pwr;
		m_b->coil[node][idx]++;
		m_b->coil_decoded++;
		m_b->coil_gen++;
		m_b->drive_rule_fires++;
		return true;
	}
	if (!level && r.on) {
		r.on = false;
		until = 0; // its time, or the rule's stop input, or the game took the rule off
		m_b->drive_offs++;
		return true;
	}
	return false;
}

void spike2_publisher::led_fade_entry(unsigned node, unsigned start, unsigned end, uint8_t from, uint8_t to, unsigned rise, unsigned fall)
{
	spike2_padled::fade_entry &f = m_b->fade[m_b->fade_head % 96u];
	f.ms = m_now;
	f.node = uint8_t(node);
	f.start = uint8_t(start);
	f.end = uint8_t(end);
	f.from = from;
	f.to = to;
	f.rise = uint8_t(rise);
	f.fall = uint8_t(fall);
	f.pad = 0;
	m_b->fade_head++;
}

void spike2_publisher::led_wide_fades(unsigned node, const uint8_t *idx, const uint8_t *val, const uint8_t *fade, unsigned cnt)
{
	constexpr unsigned unit10 = 100; // tenths of a ms per fade unit (the shim's PAD_FADE_B_UNIT_MS default)
	unsigned have = 0, s0 = 0, s1 = 0, u0 = 0;
	uint8_t f0 = 0, t0 = 0;
	if (!m_mapped || node >= N || !fade) return;
	const auto entry = [&] { led_fade_entry(node, s0, s1, f0, t0, t0 >= f0 ? u0 : 0, t0 >= f0 ? 0 : u0); };
	for (unsigned i = 0; i < cnt; i++) {
		const uint8_t to = val[i];
		if (idx[i] >= 96 || !fade[i]) continue;
		const uint8_t old = m_b->val[node][idx[i]];
		if (old == to) continue;
		unsigned units = (fade[i] * unit10 + 60) / 120;
		if (units < 1) units = 1;
		if (units > 255) units = 255;
		if (have && idx[i] == s1 + 1 && old == f0 && to == t0 && units == u0) {
			s1 = idx[i];
			continue;
		}
		if (have) entry();
		have = 1; s0 = s1 = idx[i]; f0 = old; t0 = to; u0 = units;
	}
	if (have) entry();
}

// The vote on whether this machine's boards speak the bit-packed family: the first 200 frames offered,
// at least half of them parsed exactly
bool spike2_publisher::led_wide_dialect(bool accepted)
{
	constexpr unsigned SAMPLE = 200;
	if (m_wide_verdict >= 0) return m_wide_verdict != 0;
	m_wide_seen++;
	m_wide_ok += accepted ? 1u : 0u;
	if (m_wide_seen < SAMPLE) return false;
	m_wide_verdict = (m_wide_ok * 100 >= m_wide_seen * 50) ? 1 : 0;
	led_pend_settle(m_wide_verdict != 0);
	return m_wide_verdict != 0;
}

bool spike2_publisher::led_wide_publish(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen)
{
	uint8_t idx[96], val[96], fade[96];
	unsigned cnt = 0, i;
	if ((cmd & 0xc0) != 0x80 || blen < 1) return false;
	const int bank = led_wide_strip_bank(&cmd, &body, &blen);
	if (bank < 0 || led_wide_long(cmd, body, blen) || !led_wide_walk(body, blen, cmd, idx, val, fade, &cnt)) {
		led_wide_dialect(false);
		led_map();
		if (bank >= 0 && led_wide_settled() && led_wide_long(cmd, body, blen) && led_wide_walk(body, blen, cmd, idx, val, nullptr, &cnt)) {
			if (led_insert_node(node) && bank == 0)
				for (i = 0; i < cnt; i++)
					if (node < N && idx[i] < 96) m_wide_owns[node][idx[i]] = 1;
			led_strip_levels(node, bank, idx, val, cnt);
			m_b->wide_decoded++;
			return true;
		}
		if (bank >= 0 && m_wide_verdict < 0 && !led_wide_settled() && led_wide_long(cmd, body, blen)
				&& led_wide_walk(body, blen, cmd, idx, val, nullptr, &cnt))
			led_pend_put(node, bank, idx, val, cnt);
		m_b->wide_skipped++;
		return false;
	}
	if (!led_wide_dialect(true)) {
		if (m_wide_verdict < 0) led_pend_put(node, bank, idx, val, cnt);
		return false;
	}
	led_map();
	if (bank > 0) {
		led_hi(node, bank, idx, val, cnt);
		m_b->wide_decoded++;
		return true;
	}
	led_wide_fades(node, idx, val, fade, cnt);
	for (i = 0; i < cnt; i++) {
		if (node < N && idx[i] < 96) m_wide_owns[node][idx[i]] = 1;
		led_val(node, idx[i], val[i]);
	}
	m_b->decoded += cnt;
	m_b->gen++;
	m_b->wide_decoded++;
	return true;
}

void spike2_publisher::led_pend_offer(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen)
{
	uint8_t idx[96], val[96];
	unsigned cnt = 0;
	if (m_wide_verdict >= 0 || led_wide_settled()) return;
	if ((cmd & 0xc0) != 0x80 || blen < 1) return;
	const int bank = led_wide_strip_bank(&cmd, &body, &blen);
	if (bank < 0 || !led_wide_walk(body, blen, cmd, idx, val, nullptr, &cnt)) return;
	led_pend_put(node, bank, idx, val, cnt);
}

// One board's own vote (a machine of the older generation can carry a board of the newer): 200 frames
// naming several LEDs, at least nine in ten parsed exactly
bool spike2_publisher::led_node_wide_publish(unsigned node, unsigned cmd, const uint8_t *body, unsigned blen)
{
	uint8_t idx[96], val[96], fade[96];
	unsigned cnt = 0, i;
	if (node >= N || (cmd & 0xc0) != 0x80 || blen < 1 || led_wide_settled()) return false;
	if (m_node_verdict[node] < 0) return false;
	const int bank = led_wide_strip_bank(&cmd, &body, &blen);
	const bool ok = bank >= 0 && led_wide_walk(body, blen, cmd, idx, val, fade, &cnt);
	if (!m_node_verdict[node]) {
		if (ok && cnt < 2) return false;
		m_node_votes[node]++;
		m_node_yes[node] += ok ? 1u : 0u;
		if (m_node_votes[node] < 200) return false;
		m_node_verdict[node] = int8_t(m_node_yes[node] * 100u >= m_node_votes[node] * 90u ? 1 : -1);
		return false;
	}
	if (!ok || m_wide_verdict < 0) return false;
	led_map();
	if (bank > 0) {
		led_hi(node, bank, idx, val, cnt);
		m_b->wide_decoded++;
		return true;
	}
	led_wide_fades(node, idx, val, fade, cnt);
	for (i = 0; i < cnt; i++) {
		m_wide_owns[node][idx[i]] = 1;
		led_val(node, idx[i], val[i]);
	}
	m_b->decoded += cnt;
	m_b->gen++;
	m_b->wide_decoded++;
	return true;
}

void spike2_publisher::led_publish(const uint8_t *p, int n)
{
	static const struct { int extra, gap; } shape[3] = { { 1, 1 }, { 2, 1 }, { 3, 2 } };
	unsigned i;
	if (n < 5 || !(p[0] & 0x80)) return;
	const unsigned node = p[0] & 0x3f, cmd = p[2];
	m_pub_seq++;
	if (node >= N) return; // (the shim indexes its tables with any address; no board sits above 15)
	if (n == 6 && (cmd == 0x84 || cmd == 0x85)) {
		if (p[3] < 96) {
			if (!m_known[node][p[3]] && m_count[node] < 96) m_order[node][m_count[node]++] = p[3];
			m_known[node][p[3]] = 1;
		}
		if (!(m_node_verdict[node] > 0 || led_wide_settled())) return;
	}
	if (n >= 6 && led_node_wide_publish(node, cmd, p + 3, unsigned(n) - 5)) return;
	if (n >= 6 && (!led_insert_node(node) || led_wide_settled()) && led_wide_publish(node, cmd, p + 3, unsigned(n) - 5)) return;
	if (!led_insert_node(node)) return;
	if (n == 7 && (cmd == 0x94 || cmd == 0x95)) {
		if (p[3] < 96) {
			led_map();
			led_fade_entry(node, p[3], p[3], p[4], p[4], 0, 33);
			led_seen(node, p[3]);
			m_b->decoded++;
			m_b->gen++;
		}
		return;
	}
	if (n == 8 && cmd == 0x70) {
		if (p[3] < 96) {
			led_map();
			if (m_wide_owns[node][p[3]]) return;
			led_val(node, p[3], led_level70(p[4], p[5]));
			m_b->decoded++;
			m_b->gen++;
		}
		return;
	}
	if (cmd != 0x97 && cmd != 0xa2 && cmd != 0xa3 && cmd != 0xa4 && cmd != 0xa5 && cmd != 0xa6 && cmd != 0xb4 && cmd != 0xb5) {
		led_pend_offer(node, cmd, p + 3, unsigned(n) - 5);
		return;
	}
	led_map();
	const uint8_t *body = p + 3;
	const unsigned blen = unsigned(n) - 5;
	if ((cmd == 0xb4 || cmd == 0xb5) && (blen == 3 || blen == 4)) {
		const unsigned s0 = body[0], e7 = body[blen - 2], rate = body[blen - 1];
		const bool mid_ok = blen == 3 || (body[1] < 96 && m_known[node][body[1]] && body[1] >= body[0]);
		if ((e7 & 0x80) && s0 < 96 && m_known[node][s0] && (e7 & 0x7f) < 96 && m_known[node][e7 & 0x7f] && s0 <= (e7 & 0x7f) && mid_ok) {
			const unsigned e0 = e7 & 0x7f;
			const uint8_t frm = m_b->val[node][s0];
			const uint8_t to = (cmd == 0xb4) ? 0xff : 0x00;
			// (the shim takes its ring slot before the levels are written and fills it after; the same entry)
			for (unsigned k = s0; k <= e0; k++)
				if (m_known[node][k]) led_val(node, k, to);
			m_b->decoded += (e0 - s0 + 1);
			m_b->gen++;
			led_fade_entry(node, s0, e0, frm, to, cmd == 0xb4 ? rate : 0, cmd == 0xb4 ? 0 : rate);
			return;
		}
	}
	for (int s = 0; s < 3; s++) {
		const unsigned extra = unsigned(shape[s].extra), gap = unsigned(shape[s].gap);
		if (blen < extra + 2 || ((blen - extra) & 1)) continue;
		const unsigned cnt = (blen - extra) / 2;
		if (!cnt) continue;
		if (cnt == 1 && extra == 1 && body[1] != 0x0f) continue;
		for (i = 0; i < cnt; i++)
			if (body[i] >= 96 || !m_known[node][body[i]]) break;
		if (i != cnt) continue;
		for (i = 0; i < cnt; i++) led_val(node, body[i], body[cnt + gap + i]);
		m_b->decoded += cnt;
		m_b->gen++;
		return;
	}
	if (cmd == 0xa6 && blen >= 4) {
		for (unsigned mlen = 1; 3 + mlen <= blen; mlen++) {
			unsigned bits = 0, j, k, wrote = 0;
			bool ok = true;
			for (j = 0; j < mlen; j++)
				for (k = 0; k < 8; k++) bits += (body[3 + j] >> k) & 1;
			if (3 + mlen + bits != blen) continue;
			for (j = 0; j < mlen && ok; j++)
				for (k = 0; k < 8; k++)
					if ((body[3 + j] >> k) & 1)
						if (j * 8 + k >= m_count[node]) { ok = false; break; }
			if (!ok) break;
			for (j = 0; j < mlen; j++)
				for (k = 0; k < 8; k++)
					if ((body[3 + j] >> k) & 1) led_val(node, m_order[node][j * 8 + k], body[3 + mlen + wrote++]);
			m_b->decoded += wrote;
			m_b->gen++;
			return;
		}
	}
	if (cmd == 0xa2 && blen > 6 && (blen % 3) == 0) {
		unsigned nref = 0, k;
		bool okA = false;
		for (k = 0; k < blen; k++) {
			const unsigned v = body[k] & 0x7f;
			if (v >= 96 || !m_known[node][v]) break;
			nref++;
			if (body[k] & 0x80) { okA = true; break; }
		}
		if (okA && blen == 3 * nref && nref >= 3) {
			const uint8_t *frm = body + nref, *to = body + 2 * nref;
			for (k = 0; k < nref; k++) {
				const unsigned lamp = body[k] & 0x7f;
				led_val(node, lamp, to[k]);
				led_fade_entry(node, lamp, lamp, frm[k], to[k], to[k] >= frm[k] ? 0x0a : 0, to[k] >= frm[k] ? 0 : 0x0a);
			}
			m_b->decoded += nref;
			m_b->gen++;
			return;
		}
	}
	if (blen == 6 && body[0] < 96 && m_known[node][body[0]] && (body[1] & 0x80) && (body[1] & 0x7f) < 96 && m_known[node][body[1] & 0x7f]
			&& body[0] <= (body[1] & 0x7f)) {
		led_fade_entry(node, body[0], body[1] & 0x7f, body[2], body[3], body[4], body[5]);
		return;
	}
	if (led_wide_publish(node, cmd, body, blen)) return;
	const bool is_range = blen == 2 && body[0] < 96 && m_known[node][body[0]] && (body[1] & 0x80) && (body[1] & 0x7f) < 96 && m_known[node][body[1] & 0x7f];
	if (!is_range) m_b->skipped++;
}
