// license:BSD-3-Clause
// spike2_replay <bus.rec> <node list> [-v] [absent=<node>,<node>] [status=<node>,...] [padmap=<file>] [seeded]: a recording of one game's device traffic, replayed through
// the device model, every answer compared with the one PAD's shim gave (Phase 2 of
// backport/spike2-pinmame-driver-plan.md; the recording comes from a `record` build of the shim,
// backport/tools/spike2-probe/phase0/p0patch.py, and busrec.py reads the same file).
//
// Two answers depend on state the recording does not carry and are compared by form only: which
// board a poll names (the shim's order comes from the game's memory), and the input bytes of a
// switch read (the rig held switches down). For those the tool feeds the model what the shim
// answered, so everything after them is compared on the same state.
//
// A board's mechanisms (spike2_motors) move switches, and the shim's switch reads carry the result: at
// every read the level of each input a mechanism has moved is set beside the model's state of it. The
// recording does not say at which level a switch reads closed, so the tally is given both ways; a
// mechanism that is modelled as the shim's moves in step with one of them. padmap= gives the title's
// switch ids ("swid <node> <input> <id>" lines), which the sweep between two stops asks for.
//
// The CPU board's own devices: every SPI transfer ('S' records: what the game sent, then what it was
// answered) goes through the model with board 0's inputs set from the shim's answer, as a board's
// switch read is, so that part checks the path and not the word. An I2C message ('I' records) is
// replayed as it is; the recording does not carry what a slave held when the run began, so bytes the
// run has not written are taken from the shim the first time they are read, and compared every time
// after.
//
// A recording made with the rec2 shim also carries what the shim published (its padled block, as the
// bytes that changed before each bus write): the model's block is compared with it at every such point.
//
// spike2_replay boards <game binary> <folder of its .hex files> [<node list>]: the title's boards as
// spike2_boards reads them from the title, one line each, and with a list of PAD's nbdir.py every
// field the model answers with compared against it.
//
// Build: g++ -std=c++17 -O2 -o spike2_replay spike2_replay.cpp spike2_devices.cpp spike2_publish.cpp spike2_motors.cpp spike2_boards.cpp

#include "spike2_boards.h"
#include "spike2_devices.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace {

struct record { char kind, cls; uint32_t ms, aux; std::vector<uint8_t> payload; };

std::vector<record> load(const char *path)
{
	std::ifstream in(path, std::ios::binary);
	std::vector<uint8_t> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	std::vector<record> out;
	for (size_t o = 0; o + 12 <= d.size();) {
		const size_t n = d[o + 2] | (d[o + 3] << 8);
		if (o + 12 + n > d.size()) break; // cut when the game was killed
		record r;
		r.kind = char(d[o]); r.cls = char(d[o + 1]);
		std::memcpy(&r.ms, &d[o + 4], 4); std::memcpy(&r.aux, &d[o + 8], 4);
		r.payload.assign(d.begin() + long(o + 12), d.begin() + long(o + 12 + n));
		out.push_back(std::move(r));
		o += 12 + n;
	}
	return out;
}

std::string hex(const std::vector<uint8_t> &v, size_t most = 40)
{
	std::string s;
	char b[4];
	for (size_t i = 0; i < v.size() && i < most; i++) { std::snprintf(b, sizeof(b), "%s%02x", i ? " " : "", v[i]); s += b; }
	if (v.size() > most) s += " ...";
	return s;
}

struct tally { uint64_t n = 0, same = 0, form = 0; std::string first_diff; };

// The published block (spike2_padled.h), field by field, for the comparison with the shim's own ('L'
// records of a rec2 recording). Times are compared within a few ms: the shim read its clock when it
// decoded a frame, the replay has the time the frame was recorded at.
struct field { const char *name; size_t off, len; int unit; enum { bytes, ms32, fades, steps, skip } how; };
#define F(m, how) { #m, offsetof(spike2_padled, m), sizeof(spike2_padled::m), 1, field::how }
const field FIELDS[] = {
	F(magic, bytes), F(version, bytes), F(gen, bytes), F(decoded, bytes), F(skipped, bytes), F(val, bytes), F(coil, bytes), F(lvl, bytes), F(coil_gen, bytes),
	F(coil_decoded, bytes), F(fade_head, bytes), F(fade, fades), F(seen, bytes), F(wide_decoded, bytes), F(wide_skipped, bytes),
	F(drive_t0, skip), F(drive_tps, bytes), F(drive_until, ms32), F(drive_pulse_t, bytes), F(drive_hold_t, bytes),
	F(drive_pulse_pwr, bytes), F(drive_hold_pwr, bytes), F(drive_fires, bytes), F(drive_offs, bytes), F(drive_rule_fires, bytes),
	F(hi, bytes), F(rule_pwr, bytes), F(rule_in, bytes), F(rule_sets, bytes),
	F(step_cfg, bytes), F(step_pos, steps),
	F(mag_mode, bytes),
};
#undef F
constexpr uint32_t MS_SLACK = 5;
constexpr int32_t STEP_SLACK = 100; // a position on its way is a function of the time it was asked at

uint32_t u32at(const uint8_t *p) { uint32_t v; std::memcpy(&v, p, 4); return v; }

// The first place a field differs, "" when it does not
std::string field_diff(const field &f, const uint8_t *shim, const uint8_t *model)
{
	char line[200];
	if (f.how == field::skip) return "";
	if (f.how == field::bytes) {
		if (!std::memcmp(shim + f.off, model + f.off, f.len)) return "";
		size_t i = 0;
		while (shim[f.off + i] == model[f.off + i]) i++;
		if (f.len <= 4) std::snprintf(line, sizeof(line), "shim %u, model %u", u32at(shim + f.off), u32at(model + f.off));
		else std::snprintf(line, sizeof(line), "at [%zu] (of %zu): shim %02x, model %02x", i, f.len, shim[f.off + i], model[f.off + i]);
		return line;
	}
	if (f.how == field::steps) {
		for (size_t i = 0; i < f.len; i += 4) {
			const int32_t a = int32_t(u32at(shim + f.off + i)), b = int32_t(u32at(model + f.off + i));
			if ((a > b ? a - b : b - a) > STEP_SLACK) {
				std::snprintf(line, sizeof(line), "at [%zu]: shim %d, model %d", i / 4, a, b);
				return line;
			}
		}
		return "";
	}
	if (f.how == field::ms32) {
		for (size_t i = 0; i < f.len; i += 4) {
			const uint32_t a = u32at(shim + f.off + i), b = u32at(model + f.off + i);
			if ((a == 0) != (b == 0) || (a > b ? a - b : b - a) > MS_SLACK) {
				std::snprintf(line, sizeof(line), "at [%zu]: shim %u, model %u", i / 4, a, b);
				return line;
			}
		}
		return "";
	}
	for (size_t i = 0; i < f.len; i += 12) { // fades: [ms][node, start, end, from, to, rise, fall, pad]
		const uint32_t a = u32at(shim + f.off + i), b = u32at(model + f.off + i);
		if (std::memcmp(shim + f.off + i + 4, model + f.off + i + 4, 8) || (a > b ? a - b : b - a) > MS_SLACK) {
			std::snprintf(line, sizeof(line), "entry %zu: shim %u ms %s, model %u ms %s", i / 12, a,
				hex(std::vector<uint8_t>(shim + f.off + i + 4, shim + f.off + i + 12)).c_str(), b,
				hex(std::vector<uint8_t>(model + f.off + i + 4, model + f.off + i + 12)).c_str());
			return line;
		}
	}
	return "";
}

} // namespace

// The boards read from the title, and against a list of nbdir.py's
int boards(int argc, char **argv)
{
	spike2_board_list list;
	std::string error;
	if (!spike2_read_boards(argv[2], argv[3], list, error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 2; }
	for (const spike2_board_list::row &r : list.boards)
		std::printf("node=%u type=%s code=%u part=0x%08x partno=%u class=%u variant=0x%02x hexver=%u.%u.%u hex=%s group=%u name=%s\n", r.board.node, r.board.type.c_str(), r.code,
			r.board.part, r.board.part_number, r.cls, r.board.variant, r.board.version[0], r.board.version[1], r.board.version[2], r.file.c_str(), r.group, r.board.name.c_str());
	for (const std::string &s : list.left_out) std::printf("# left out: %s\n", s.c_str());
	if (argc < 5) return 0;
	spike2_devices pad;
	if (!pad.load_node_list(argv[4], error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 2; }
	unsigned apart = 0;
	const auto differ = [&](unsigned node, const char *what, const std::string &ours, const std::string &theirs) {
		std::printf("DIFFERENT node %u %s: the title %s, the list %s\n", node, what, ours.c_str(), theirs.c_str());
		apart++;
	};
	const auto hex = [](uint32_t v) { char s[16]; std::snprintf(s, sizeof(s), "0x%x", v); return std::string(s); };
	for (const spike2_board_list::row &r : list.boards) {
		const spike2_devices::board &a = r.board;
		const auto it = std::find_if(pad.boards().begin(), pad.boards().end(), [&](const spike2_devices::board &b) { return b.node == a.node; });
		if (it == pad.boards().end()) { differ(a.node, "board", a.type, "none"); continue; }
		if (a.type != it->type) differ(a.node, "type", a.type, it->type);
		if (a.part != it->part) differ(a.node, "processor", hex(a.part), hex(it->part));
		if (a.part_number != it->part_number) differ(a.node, "part number", std::to_string(a.part_number), std::to_string(it->part_number));
		if (a.variant != it->variant) differ(a.node, "variant", hex(a.variant), hex(it->variant));
		if (std::memcmp(a.version, it->version, 3)) differ(a.node, "version", hex(a.version[0] << 16 | a.version[1] << 8 | a.version[2]), hex(it->version[0] << 16 | it->version[1] << 8 | it->version[2]));
		if (a.name != it->name) differ(a.node, "name", a.name, it->name);
	}
	for (const spike2_devices::board &b : pad.boards())
		if (std::none_of(list.boards.begin(), list.boards.end(), [&](const spike2_board_list::row &r) { return r.board.node == b.node; })) differ(b.node, "board", "none", b.type);
	std::printf("%zu boards from the title, %zu in the list, %u fields apart\n", list.boards.size(), pad.boards().size(), apart);
	return apart ? 1 : 0;
}

int main(int argc, char **argv)
{
	if (argc >= 4 && !std::strcmp(argv[1], "boards")) return boards(argc, argv);
	if (argc >= 3 && !std::strcmp(argv[1], "panels")) { // the panels a game program sets the timing of (spike2_read_panel)
		for (int i = 2; i < argc; i++) {
			unsigned w = 0, h = 0, w2 = 0, h2 = 0;
			const bool lcd = spike2_read_panel(argv[i], "/dev/fb0", w, h), other = spike2_read_panel(argv[i], "/dev/fb2", w2, h2);
			std::printf("%s:", argv[i]);
			if (lcd) std::printf(" fb0 %ux%u", w, h);
			if (other) std::printf(" fb2 %ux%u", w2, h2);
			std::printf("%s\n", lcd || other ? "" : " no panel record");
		}
		return 0;
	}
	if (argc < 3) { std::fprintf(stderr, "usage: spike2_replay <bus.rec> <node list> [-v]\n"); return 2; }
	bool verbose = false, seeded = false;
	spike2_devices dev;
	std::string error;
	if (!dev.load_node_list(argv[2], error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 2; }
	// absent= and status= are a title's NB_SILENT and NB_SILENT_FF (its .conf): boards this machine lacks
	std::vector<int> absent, status;
	std::map<unsigned, unsigned> swids; // node * 64 + input -> the title's switch id
	for (int i = 3; i < argc; i++) {
		if (!std::strcmp(argv[i], "-v")) { verbose = true; continue; }
		if (!std::strcmp(argv[i], "seeded")) { seeded = true; continue; }
		if (!std::strncmp(argv[i], "padmap=", 7)) {
			std::ifstream in(argv[i] + 7);
			std::string word;
			unsigned node, input, id;
			for (std::string line; std::getline(in, line);)
				if (std::sscanf(line.c_str(), "swid %u %u %u", &node, &input, &id) == 3 && node < 64 && input < 64) swids[node * 64 + input] = id;
			if (swids.empty()) { std::fprintf(stderr, "no swid line in %s\n", argv[i] + 7); return 2; }
			continue;
		}
		const bool a = !std::strncmp(argv[i], "absent=", 7), s = !std::strncmp(argv[i], "status=", 7);
		if (!a && !s) { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
		for (const char *p = argv[i] + 7; *p;) { char *e; const long v = std::strtol(p, &e, 10); if (e == p) break; (a ? absent : status).push_back(int(v)); p = *e ? e + 1 : e; }
	}
	for (int n : absent) dev.set_absent(uint8_t(n), std::find(status.begin(), status.end(), n) != status.end());
	std::vector<std::string> notes;
	dev.on_note = [&](const std::string &s) { notes.push_back(s); };
	const std::vector<record> recs = load(argv[1]);

	// the mechanisms: what they say, and the inputs they move beside the shim's reads of them
	struct moved { int made = -1; uint64_t edges = 0, reads = 0, closed_high = 0, closed_low = 0; uint32_t last_ms = 0; bool last_agree[2] = { true, true }; uint64_t runs[2] = {}; };
	std::map<unsigned, moved> moves;
	std::vector<std::string> mech_notes;
	dev.mechanisms().on_note = [&](const std::string &s) { mech_notes.push_back(s); };
	dev.mechanisms().on_switch = [&](uint8_t node, uint8_t input, bool made) {
		moved &m = moves[node * 64u + input];
		if (m.made != int(made)) m.edges++;
		m.made = made;
	};
	if (!swids.empty())
		dev.mechanisms().switch_id = [&](uint8_t node, uint8_t input) { const auto it = swids.find(node * 64u + input); return it == swids.end() ? 0u : it->second; };

	// the published block: PAD's shim v0.4.0 counts coil fires on boards 8 and 9 only
	dev.published().set_coil_count_as_shim(true);
	dev.published().set_cpu_led_as_shim(true); // and nothing for the CPU board's backbox light (bridge command 09)
	std::vector<uint8_t> shim_block(spike2_padled::BYTES, 0);
	const uint8_t *model_block = reinterpret_cast<const uint8_t *>(&dev.published().block());
	bool block_moved = false;
	uint64_t snapshots = 0, snapshots_differ = 0;
	struct field_tally { uint64_t differ = 0; uint32_t first_ms = 0, last_ms = 0; std::string first; };
	std::map<std::string, field_tally> block_by;

	// the CPU board's devices
	uint64_t spi_n = 0, spi_same = 0, i2c_n = 0, i2c_reads = 0, i2c_same = 0, i2c_learned = 0, i2c_checked = 0, store_writes = 0;
	std::string spi_first, i2c_first;
	std::map<uint16_t, std::vector<bool>> i2c_known;
	const auto known = [&](uint16_t addr) -> std::vector<bool> & {
		std::vector<bool> &k = i2c_known[addr];
		if (k.empty()) {
			k.assign(spike2_devices::I2C_BYTES, false);
			if (addr == 0x0a || addr == 0x2a) k[0x24] = k[0x25] = true; // the model's own "ready"
			if (addr == spike2_devices::I2C_STORE && seeded) for (size_t i = 0; i < 52; i++) k[i] = true; // ... and its identity record
		}
		return k;
	};
	dev.on_store_written = [&] { store_writes++; };
	// seeded: the run's store had no identity record of a machine, so the shim wrote its own and the model's must equal it

	// the node bus as request / answer pairs: a write, then every read up to the next write
	std::map<std::string, tally> by;
	uint64_t frames = 0, same = 0, form = 0, differ = 0;
	for (size_t i = 0; i < recs.size(); i++) {
		const record &w = recs[i];
		if (w.cls == 'T' && w.kind == 'L') { // bytes of the shim's block that changed before this point
			if (w.aux + w.payload.size() <= shim_block.size()) std::memcpy(shim_block.data() + w.aux, w.payload.data(), w.payload.size());
			block_moved = true;
			continue;
		}
		if (w.cls == 'S' && w.kind == 'x' && w.payload.size() >= 2) { // [what the game sent][what it was answered]
			const size_t l = w.payload.size() / 2;
			const uint8_t *tx = w.payload.data(), *shim = tx + l;
			for (uint8_t pos = 0; pos < 64 && pos / 8 < l; pos++) dev.set_input(0, pos, (shim[pos >> 3] >> (pos & 7)) & 1);
			uint8_t rx[64] = {};
			dev.spi_transfer(tx, rx, l);
			spi_n++;
			if (!std::memcmp(rx, shim, std::min<size_t>(l, 8))) spi_same++;
			else if (spi_first.empty()) spi_first = std::to_string(w.ms) + " ms  shim " + hex(std::vector<uint8_t>(shim, shim + l)) + ", model " + hex(std::vector<uint8_t>(rx, rx + l));
			continue;
		}
		if (w.cls == 'I' && w.kind == 'm') { // one message: aux = slave | flags << 16, the buffer as it was after the call
			const uint16_t addr = uint16_t(w.aux & 0xffff);
			const bool read = (w.aux >> 16) & 1;
			std::vector<uint8_t> buf = w.payload;
			std::vector<bool> &k = known(addr);
			i2c_n++;
			if (read) {
				const uint32_t p = dev.i2c_pointer(addr);
				for (size_t j = 0; j < buf.size(); j++) {
					const size_t at = (p + j) % spike2_devices::I2C_BYTES;
					if (!k[at]) { dev.i2c_bytes(addr)[at] = buf[j]; k[at] = true; i2c_learned++; } else i2c_checked++;
				}
				std::vector<uint8_t> model(buf.size());
				dev.i2c_message(addr, true, model.data(), model.size());
				i2c_reads++;
				if (model == buf) i2c_same++;
				else if (i2c_first.empty()) {
					char line[400];
					std::snprintf(line, sizeof(line), "%u ms  slave %02x read of %zu at %04x\n      shim  %s\n      model %s", w.ms, addr, buf.size(), p, hex(buf).c_str(), hex(model).c_str());
					i2c_first = line;
				}
			} else {
				dev.i2c_message(addr, false, buf.data(), buf.size());
				const size_t off = buf.size() >= 2 ? 2 : buf.size();
				const uint32_t p = buf.size() >= 2 ? (uint32_t(buf[0]) << 8) | buf[1] : buf.empty() ? 0 : buf[0];
				for (size_t j = off; j < buf.size(); j++) k[(p + j - off) % spike2_devices::I2C_BYTES] = true;
			}
			continue;
		}
		if (w.cls != 'T' || w.kind != 'w') continue;
		if (block_moved) { // the shim's block as it stood before this write: the model has seen the same frames
			block_moved = false;
			snapshots++;
			bool any = false;
			for (const field &f : FIELDS) {
				const std::string d = field_diff(f, shim_block.data(), model_block);
				if (d.empty()) continue;
				any = true;
				field_tally &t = block_by[f.name];
				if (!t.differ++) { t.first_ms = w.ms; t.first = d; }
				t.last_ms = w.ms;
				if (verbose) std::printf("block %u ms  %s: %s\n", w.ms, f.name, d.c_str());
			}
			snapshots_differ += any;
		}
		std::vector<uint8_t> shim;
		for (size_t j = i + 1; j < recs.size() && !(recs[j].cls == 'T' && recs[j].kind == 'w'); j++)
			if (recs[j].cls == 'T' && recs[j].kind == 'r') shim.insert(shim.end(), recs[j].payload.begin(), recs[j].payload.end());
		const std::vector<uint8_t> &q = w.payload;
		const bool addressed = q.size() > 2 && (q[0] & 0x80);
		const bool is_poll = q.size() == 1 && q[0] == 0;
		const uint8_t cmd = addressed ? q[2] : q.empty() ? 0 : q[0];
		const uint8_t node = addressed ? q[0] & 0x3f : 0;
		// a switch read: give the model the inputs the shim reported, then ask
		if (addressed && cmd == 0x11 && shim.size() >= 8) // (an absent board is not asked)
			for (uint8_t pos = 0; pos < 64; pos++) dev.set_input(node, pos, (shim[pos >> 3] >> (pos & 7)) & 1);
		dev.bus_write(q.data(), q.size(), uint64_t(w.ms) * 1000000ull);
		std::vector<uint8_t> model(dev.bus_readable());
		dev.bus_read(model.data(), model.size());
		if (addressed && cmd == 0x11 && shim.size() >= 8) // the inputs a mechanism has moved, as the shim read them just now
			for (auto &kv : moves) {
				if (kv.first / 64 != node || kv.second.made < 0) continue;
				moved &m = kv.second;
				const unsigned pos = kv.first % 64;
				const bool high = (shim[pos >> 3] >> (pos & 7)) & 1;
				m.reads++;
				const bool agree[2] = { high == bool(m.made), high != bool(m.made) };
				(agree[0] ? m.closed_high : m.closed_low)++;
				for (int k = 0; k < 2; k++) { if (!agree[k] && m.last_agree[k]) m.runs[k]++; m.last_agree[k] = agree[k]; }
			}
		char key[32];
		if (is_poll) std::snprintf(key, sizeof(key), "poll");
		else if (addressed) std::snprintf(key, sizeof(key), "%02x", cmd);
		else std::snprintf(key, sizeof(key), "bridge %02x", cmd);
		tally &t = by[key];
		t.n++; frames++;
		if (model == shim) { t.same++; same++; }
		else if (is_poll && model.size() == shim.size()) { t.form++; form++; } // another board's turn
		else {
			differ++;
			if (t.first_diff.empty() || verbose) {
				char line[512];
				std::snprintf(line, sizeof(line), "%u ms  %s\n      shim  %s\n      model %s", w.ms, hex(q).c_str(), hex(shim).c_str(), hex(model).c_str());
				if (verbose) std::printf("%s\n", line); else t.first_diff = line;
			}
		}
	}
	std::printf("%s: %llu node bus messages, %llu answered as the shim did, %llu the same form (poll order), %llu differ\n",
		argv[1], (unsigned long long)frames, (unsigned long long)same, (unsigned long long)form, (unsigned long long)differ);
	for (const auto &kv : by) {
		const tally &t = kv.second;
		std::printf("  %-10s %8llu  same %8llu%s%s\n", kv.first.c_str(), (unsigned long long)t.n, (unsigned long long)t.same,
			t.form ? ("  form " + std::to_string(t.form)).c_str() : "", t.n == t.same + t.form ? "" : "  DIFFERS");
		if (!t.first_diff.empty()) std::printf("    first: %s\n", t.first_diff.c_str());
	}
	const spike2_devices::counters &c = dev.stats();
	std::printf("model: %zu boards, %llu polls, %llu frames, %llu bridge, %llu to absent boards, %llu bad checksum, %llu unframed, %llu not modelled\n",
		dev.boards().size(), (unsigned long long)c.polls, (unsigned long long)c.frames, (unsigned long long)c.bridge,
		(unsigned long long)c.unanswered, (unsigned long long)c.bad_checksum, (unsigned long long)c.unframed, (unsigned long long)c.not_modelled);
	if (spi_n) std::printf("SPI: %llu transfers, %llu answered with the word the shim gave (board 0's inputs were set from it)%s%s\n",
		(unsigned long long)spi_n, (unsigned long long)spi_same, spi_first.empty() ? "" : "\n    first: ", spi_first.c_str());
	if (i2c_n) std::printf("I2C: %llu messages, %llu reads, %llu the same (%llu bytes compared with what the run had read or written before, %llu taken from the shim at their first read), %llu writes into the store%s%s\n",
		(unsigned long long)i2c_n, (unsigned long long)i2c_reads, (unsigned long long)i2c_same, (unsigned long long)i2c_checked, (unsigned long long)i2c_learned,
		(unsigned long long)store_writes, i2c_first.empty() ? "" : "\n    first: ", i2c_first.c_str());
	for (const std::string &s : notes) std::printf("note: %s\n", s.c_str());
	for (const std::string &s : mech_notes) std::printf("mechanism: %s\n", s.c_str());
	for (const auto &kv : moves) {
		const moved &m = kv.second;
		const int k = m.closed_high >= m.closed_low ? 0 : 1; // the reading that fits
		std::printf("moved input: node %u input %u (switch id %u): %llu edges in the model, %llu reads by the shim: closed reads %s in %llu, the other way in %llu (%llu stretches)\n",
			kv.first / 64, kv.first % 64, swids.count(kv.first) ? swids[kv.first] : 0, (unsigned long long)m.edges, (unsigned long long)m.reads,
			k ? "low" : "high", (unsigned long long)(k ? m.closed_low : m.closed_high), (unsigned long long)(k ? m.closed_high : m.closed_low), (unsigned long long)m.runs[k]);
	}
	if (snapshots) {
		std::printf("published block: %llu snapshots of the shim's block compared, %llu with a difference\n",
			(unsigned long long)snapshots, (unsigned long long)snapshots_differ);
		for (const field &f : FIELDS) {
			const auto it = block_by.find(f.name);
			if (f.how == field::skip) std::printf("  %-16s not compared\n", f.name);
			else if (it == block_by.end()) std::printf("  %-16s same\n", f.name);
			else std::printf("  %-16s DIFFERS in %llu snapshots, %u to %u ms; first: %s\n", f.name, (unsigned long long)it->second.differ,
				it->second.first_ms, it->second.last_ms, it->second.first.c_str());
		}
		const spike2_padled &b = dev.published().block();
		std::printf("  model at the end: gen %u, %u LED levels decoded, %u skipped, %u wide frames (%u refused), %u coil fires, %u coil commands, %u offs, %u rules\n",
			b.gen, b.decoded, b.skipped, b.wide_decoded, b.wide_skipped, b.coil_decoded, b.drive_fires, b.drive_offs, b.rule_sets);
	}
	return differ || snapshots_differ || spi_same != spi_n || i2c_same != i2c_reads ? 1 : 0;
}
