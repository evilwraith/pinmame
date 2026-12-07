// license:BSD-3-Clause
// See spike2_devices.h. Every answer below is the one PAD's shim (hwshim.c, MIT) gave the same game
// in the reference recordings (backport/tools/spike2-probe/phase2), unless a comment says otherwise.

#include "spike2_devices.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace {

// The boards' tick rate, which GetVersion reports and the game scales coil and motor times with
constexpr uint16_t NODE_TICK_HZ = 100;

std::string hex_bytes(const uint8_t *p, size_t n, size_t most = 24)
{
	std::string s;
	char b[4];
	for (size_t i = 0; i < n && i < most; i++) { std::snprintf(b, sizeof(b), "%s%02x", i ? " " : "", p[i]); s += b; }
	if (n > most) s += " ...";
	return s;
}

} // namespace

bool spike2_devices::load_node_list(const std::string &path, std::string &error)
{
	std::ifstream in(path);
	if (!in) { error = "cannot read " + path; return false; }
	std::string line;
	size_t added = 0;
	while (std::getline(in, line)) {
		const size_t at = line.find("node=");
		if (at == std::string::npos) continue;
		// "# skipped node=N ..." lines: only a board with a type is on the bus (older lists left the
		// Mag Sensor out for want of an identity); node 0 is the CPU itself
		const bool skipped = !line.empty() && line[0] == '#';
		board b;
		std::istringstream fields(line.substr(at));
		std::string f;
		bool in_name = false;
		while (fields >> f) {
			if (in_name) { b.name += ' ' + f; continue; }
			const size_t eq = f.find('=');
			if (eq == std::string::npos) continue;
			const std::string k = f.substr(0, eq), v = f.substr(eq + 1);
			if (k == "node") b.node = uint8_t(std::strtoul(v.c_str(), nullptr, 10));
			else if (k == "type") b.type = v;
			else if (k == "part") b.part = uint32_t(std::strtoul(v.c_str(), nullptr, 0));
			else if (k == "partno") b.part_number = uint32_t(std::strtoul(v.c_str(), nullptr, 10));
			else if (k == "variant") b.variant = uint8_t(std::strtoul(v.c_str(), nullptr, 0));
			else if (k == "hexver") std::sscanf(v.c_str(), "%hhu.%hhu.%hhu", &b.version[0], &b.version[1], &b.version[2]);
			else if (k == "name") { b.name = v; in_name = true; } // the rest of the line
		}
		if (!b.node || b.node > 63 || b.type.empty()) continue;
		if (skipped && !b.part) continue; // named, but with nothing to answer with
		add_board(b);
		added++;
	}
	if (!added) { error = "no board in " + path; return false; }
	return true;
}

void spike2_devices::add_board(const board &b)
{
	if (b.node > 63 || m_nodes[b.node].present) return;
	m_nodes[b.node].present = true;
	m_nodes[b.node].board = m_boards.size();
	m_boards.push_back(b);
	m_poll_order.push_back(b.node);
	if (b.type == "magsensornode") m_pub.set_mag_sensor(b.node);
}

void spike2_devices::set_absent(uint8_t node, bool status_only)
{
	if (node > 63) return;
	m_nodes[node].silent = true;
	m_nodes[node].status_only = status_only;
}

void spike2_devices::set_input(uint8_t node, uint8_t position, bool high)
{
	if (node > 63 || position > 63) return;
	if (!node) m_cabinet_known = true;
	node_state &s = m_nodes[node];
	const uint8_t bit = uint8_t(1u << (position & 7));
	const uint8_t was = s.inputs[position >> 3];
	const uint8_t now = high ? uint8_t(was | bit) : uint8_t(was & ~bit);
	if (now == was) return;
	s.inputs[position >> 3] = now;
	s.inputs_changed = true;
}

bool spike2_devices::input(uint8_t node, uint8_t position) const
{
	return node <= 63 && position <= 63 && (m_nodes[node].inputs[position >> 3] >> (position & 7)) & 1;
}

void spike2_devices::note_once(uint32_t key, const std::string &text)
{
	if (!on_note || std::find(m_noted.begin(), m_noted.end(), key) != m_noted.end()) return;
	m_noted.push_back(key);
	on_note(text);
}

// The game writes one message a call, but nothing says it must: take the stream apart by its own
// lengths. A poll is the byte 00 where a message would start
void spike2_devices::bus_write(const uint8_t *p, size_t n, uint64_t now_ns)
{
	m_pending.insert(m_pending.end(), p, p + n);
	size_t at = 0;
	while (at < m_pending.size()) {
		const uint8_t *m = m_pending.data() + at;
		const size_t have = m_pending.size() - at;
		size_t want;
		if (m[0] == 0x00) want = 1;
		else if (have < 2) break;
		else want = size_t(m[1]) + (m[0] & 0x80 ? 3 : 2);
		if (have < want) break;
		message(m, want, now_ns);
		at += want;
	}
	m_pending.erase(m_pending.begin(), m_pending.begin() + long(at));
	if (m_pending.size() > 4096) { // no message is this long: the stream lost its framing
		m_stats.unframed++;
		note_once(0xfffe0000u, "node bus: unframed bytes dropped: " + hex_bytes(m_pending.data(), m_pending.size()));
		m_pending.clear();
	}
}

size_t spike2_devices::bus_read(uint8_t *p, size_t n)
{
	const size_t take = std::min(n, m_reply.size());
	for (size_t i = 0; i < take; i++) { p[i] = m_reply.front(); m_reply.pop_front(); }
	return take;
}

void spike2_devices::message(const uint8_t *p, size_t n, uint64_t now_ns)
{
	if (n == 1) poll();
	else if (p[0] & 0x80) frame(p, n, now_ns);
	else bridge(p, n);
}

void spike2_devices::poll()
{
	m_stats.polls++;
	uint8_t next = 0;
	if (m_poll_mode == poll_mode::scheduled) {
		// each board once, then 0: the game reads the board it is given and polls again, and waits
		// for its next tick on a 0
		if (m_poll_next < m_poll_order.size()) next = m_poll_order[m_poll_next++];
		else m_poll_next = 0;
	} else {
		for (size_t i = 0; i < m_poll_order.size(); i++) {
			const uint8_t node = m_poll_order[(m_poll_next + i) % m_poll_order.size()];
			if (!m_nodes[node].inputs_changed) continue;
			next = node;
			m_poll_next = (m_poll_next + i + 1) % m_poll_order.size();
			break;
		}
	}
	m_reply.push_back(next);
}

// [cmd][n][n bytes] to the bridge itself. The answer's length is not in the message: it comes from
// the command
void spike2_devices::bridge(const uint8_t *p, size_t n)
{
	m_stats.bridge++;
	switch (p[0]) {
	case 0x03: // version: 0.5.0
		m_reply.insert(m_reply.end(), { 0x00, 0x05, 0x00 });
		return;
	case 0x05: // status word: nothing to report (the Spike 1 bridge's; not seen from a SPIKE 2 game yet)
		m_reply.insert(m_reply.end(), 4, 0);
		return;
	case 0x0a: // state: bit 0 the 48 V supply, bit 1 the interlock: both on
		m_reply.insert(m_reply.end(), { 0x03, 0x00 });
		return;
	case 0x09: // [09][02][level, u16]: the CPU board's backbox light, 0-255. Sent after [0b 01 06] when the
		// boards are found (255), faded to 38 in a second when the coin door opens and set to 255 again when
		// it shuts (4kp, Metallica, 2026-12-07: the game's "coin door open backbox brightness"). In the
		// games' LED tables this light is "BACKBOX GI", node 0 LED 0: published as that
		if (n >= 4 && p[1] == 2) {
			const int level = p[2] | (p[3] << 8);
			if (level != m_bridge_level) {
				if (on_note && (m_bridge_level < 0 || level == 0 || level >= 255 || m_bridge_notes++ < 6))
					on_note("node bus: the CPU board's backbox light at " + std::to_string(level) + " of 255");
				m_bridge_level = level;
				m_pub.cpu_led(0, uint8_t(level > 255 ? 255 : level));
			}
		}
		return;
	case 0x06: case 0x07: case 0x08: case 0x0b: // settings, sent without waiting for an answer
		if (on_note && n >= 3 && n <= 8) { // each value once, as it changes: the work list for what they are
			const uint32_t v = p[2] | (n > 3 ? uint32_t(p[3]) << 8 : 0);
			if (m_bridge_set[p[0]] != int(v)) {
				m_bridge_set[p[0]] = int(v);
				if (m_bridge_notes++ < 40) on_note("node bus: bridge command " + hex_bytes(p, n));
			}
		}
		return;
	}
	m_stats.not_modelled++;
	note_once(0xffff0000u | p[0], "node bus: bridge command not modelled: " + hex_bytes(p, n));
}

void spike2_devices::reply(const uint8_t *data, size_t n)
{
	uint8_t sum = 0;
	for (size_t i = 0; i < n; i++) { m_reply.push_back(data[i]); sum = uint8_t(sum + data[i]); }
	m_reply.push_back(uint8_t(0 - sum));
	m_reply.push_back(0); // status
}

void spike2_devices::frame(const uint8_t *p, size_t n, uint64_t now_ns)
{
	if (n < 5) { m_stats.unframed++; return; }
	uint8_t sum = 0;
	for (size_t i = 0; i + 1 < n; i++) sum = uint8_t(sum + p[i]);
	const uint8_t node = p[0] & 0x3f, cmd = p[2], reply_len = p[n - 1];
	if (sum) {
		m_stats.bad_checksum++;
		note_once(0xfffd0000u | cmd, "node bus: bad checksum: " + hex_bytes(p, n));
		return;
	}
	m_stats.frames++;
	const uint32_t now_ms = uint32_t(now_ns / 1000000u);
	m_pub.frame(p, n, now_ms);
	m_mot.frame(p, n, now_ms);
	node_state &s = m_nodes[node];
	// node 0 is every board at once (a broadcast, never answered); a board that is not there is silence,
	// which is how the game finds out which of the 31 addresses are fitted
	if (node && s.present && s.silent && s.status_only && cmd != 0xff) s.received++; // it hears every frame and answers one kind
	if (node && (!s.present || (s.silent && !(s.status_only && cmd == 0xff)))) { m_stats.unanswered++; return; }
	const uint8_t *data = p + 3;
	const size_t data_n = n - 5;
	const size_t want = reply_len >= 2 ? size_t(reply_len) - 2 : 0;
	if (!node) {
		if (cmd == 0xf1) for (node_state &b : m_nodes) b.received = 0; // reset the boards' statistics
		if (on_frame) on_frame(now_ns, node, cmd, data, data_n);
		return;
	}
	if (cmd == 0xf1) s.received = 0; // the frame that resets the count is not counted
	else s.received++;
	if (on_frame) on_frame(now_ns, node, cmd, data, data_n);
	if (!want) return; // a command: coils, LEDs, set-up. Nothing to answer
	const board &b = m_boards[s.board];
	uint8_t r[64] = {};
	if (want > sizeof(r)) {
		m_stats.not_modelled++;
		note_once(0xfffc0000u | cmd, "node bus: answer longer than any known: " + hex_bytes(p, n));
		return;
	}
	if (m_mot.status(p, n, r, want, now_ms)) { reply(r, want); return; } // a motor's or a stepper's own state
	switch (cmd) {
	case 0x11: // GetInputState: eight input bytes (input i = byte i / 8, bit i % 8), then a u16 the game does not use
		if (want >= 8) m_mot.scan(node, now_ms); // a mechanism that has arrived closes its switch before the read
		std::memcpy(r, s.inputs, std::min<size_t>(want, 8));
		if (want >= 8) m_mot.scanned(node, s.inputs);
		s.inputs_changed = false;
		break;
	case 0xfe: // GetVersion: [0: running its application][major][minor][patch][MCU part ID, 4][tick rate, u16][variant]
		if (want != 11) break;
		std::memcpy(r + 1, b.version, 3);
		for (int i = 0; i < 4; i++) r[4 + i] = uint8_t(b.part >> (8 * i));
		r[8] = uint8_t(NODE_TICK_HZ & 0xff); r[9] = uint8_t(NODE_TICK_HZ >> 8);
		r[10] = b.variant;
		break;
	case 0xf9: // GetFullBoardID, in two halves: the first carries Stern's board number at 8..11
		if (want == 16 && data_n >= 1 && data[0] == 0)
			for (int i = 0; i < 4; i++) r[8 + i] = uint8_t(b.part_number >> (8 * i));
		break;
	case 0xff: // GetStatus: [addressed frames received since the last status read, this one included, u32][fault bits, u32]
		if (want != 8) break;
		for (int i = 0; i < 4; i++) r[i] = uint8_t(s.received >> (8 * i));
		s.received = 0;
		break;
	case 0xfc: // 16 zeros on every board
	case 0xf2: // the board's own registers (LED strings, the QR reader): zeros, nothing to report
		break;
	default:
		// A query the model does not know still gets an answer the transfer code accepts, zeros, so
		// the game carries on; the note names each one once, which is the work list
		m_stats.not_modelled++;
		note_once((uint32_t(node) << 8) | cmd, "node bus: node " + std::to_string(node) + " (" + b.type + ") query not modelled, answered with zeros: " + hex_bytes(p, n));
		break;
	}
	reply(r, want);
}

// ---- the CPU board's own devices ----------------------------------------------------------------

void spike2_devices::spi_transfer(const uint8_t *, uint8_t *rx, size_t n)
{
	// every cabinet switch open: the word PAD's shim hands a game whose switch table it has not found,
	// "instead of leaving its buffer untouched (which reads as every switch made)"
	static const uint8_t at_rest[8] = { 0xff, 0x0f, 0x0f, 0, 0, 0, 0, 0 };
	m_stats.spi++;
	const uint8_t *word = m_cabinet_known ? m_nodes[0].inputs : at_rest;
	for (size_t i = 0; i < n && i < 8; i++) rx[i] = word[i];
}

spike2_devices::i2c_slave &spike2_devices::slave(uint16_t addr)
{
	return m_i2c[addr];
}

// The identity record of the machine's store (hwshim.c nv_ident_seed): twelve bytes [serial, u32][model,
// 4 characters]["line frequency", u16][checksum, u16], each stored as a 32-bit product with a key from
// a generator seeded by the first word. Blank on a store that was never a machine's; the game then
// reads its model from uninitialised memory. Model 999 = the game uses its own build's model.
void spike2_devices::store_identity_seed()
{
	uint8_t *e = slave(I2C_STORE).bytes.data();
	uint8_t rec[12];
	uint32_t serial = 0, state, key, sum = 0, w;
	for (unsigned i = 0; i < 52; i++) if (e[i]) return;
	for (unsigned i = 0x100; i < 0x120 && e[i]; i++) serial = (e[i] >= '0' && e[i] <= '9') ? serial * 10 + uint32_t(e[i] - '0') : 0;
	rec[0] = uint8_t(serial); rec[1] = uint8_t(serial >> 8); rec[2] = uint8_t(serial >> 16); rec[3] = uint8_t(serial >> 24);
	rec[4] = '9'; rec[5] = '9'; rec[6] = '9'; rec[7] = 0;
	rec[8] = 0; rec[9] = 0;
	for (unsigned i = 0; i < 10; i++) sum += rec[i];
	sum = ~sum & 0xffffu;
	rec[10] = uint8_t(sum); rec[11] = uint8_t(sum >> 8);
	state = 0x50414400u ^ serial;
	e[0] = uint8_t(state); e[1] = uint8_t(state >> 8); e[2] = uint8_t(state >> 16); e[3] = uint8_t(state >> 24);
	for (unsigned i = 0; i < 12; i++) {
		state = state * 0x19660du + 1u;
		key = state >> 8;
		if (!key) key = 1;
		w = rec[i] * key;
		e[4 + 4 * i] = uint8_t(w); e[5 + 4 * i] = uint8_t(w >> 8); e[6 + 4 * i] = uint8_t(w >> 16); e[7 + 4 * i] = uint8_t(w >> 24);
	}
	if (on_note) on_note("i2c: the store's identity record was blank (an unconfigured machine): wrote one, serial " + std::to_string(serial) + ", model 999");
}

void spike2_devices::i2c_first_use()
{
	m_i2c_used = true;
	store_identity_seed();
	for (uint16_t addr : { uint16_t(0x0a), uint16_t(0x2a) }) { // "ready" (hwshim.c i2c_ready_arm)
		i2c_slave &s = slave(addr);
		s.bytes[0x24] = 0x01;
		s.bytes[0x25] = 0x11;
	}
}

void spike2_devices::i2c_message(uint16_t addr, bool read, uint8_t *buf, size_t n)
{
	if (!m_i2c_used) i2c_first_use();
	m_stats.i2c++;
	i2c_slave &s = slave(addr);
	uint32_t p = s.pointer;
	if (read) {
		for (size_t i = 0; i < n; i++) buf[i] = s.bytes[(p + i) % I2C_BYTES];
		s.pointer = uint32_t((p + n) % I2C_BYTES);
		return;
	}
	size_t off = 0;
	if (n >= 2) { p = (uint32_t(buf[0]) << 8) | buf[1]; off = 2; }
	else if (n == 1) { p = buf[0]; off = 1; }
	for (size_t i = off; i < n; i++) s.bytes[(p + i - off) % I2C_BYTES] = buf[i];
	s.pointer = uint32_t((p + (n - off)) % I2C_BYTES);
	if (addr == I2C_STORE && n > off && on_store_written) on_store_written();
}
