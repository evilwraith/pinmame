// license:BSD-3-Clause
// spike2_replay <bus.rec> <node list> [-v] [absent=<node>,<node>] [status=<node>,...]: a recording of one game's device traffic, replayed through
// the device model, every answer compared with the one PAD's shim gave (Phase 2 of
// backport/spike2-pinmame-driver-plan.md; the recording comes from a `record` build of the shim,
// backport/tools/spike2-probe/phase0/p0patch.py, and busrec.py reads the same file).
//
// Two answers depend on state the recording does not carry and are compared by form only: which
// board a poll names (the shim's order comes from the game's memory), and the input bytes of a
// switch read (the rig held switches down). For those the tool feeds the model what the shim
// answered, so everything after them is compared on the same state.
//
// Build: g++ -std=c++17 -O2 -o spike2_replay spike2_replay.cpp spike2_devices.cpp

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

} // namespace

int main(int argc, char **argv)
{
	if (argc < 3) { std::fprintf(stderr, "usage: spike2_replay <bus.rec> <node list> [-v]\n"); return 2; }
	bool verbose = false;
	spike2_devices dev;
	std::string error;
	if (!dev.load_node_list(argv[2], error)) { std::fprintf(stderr, "%s\n", error.c_str()); return 2; }
	// absent= and status= are a title's NB_SILENT and NB_SILENT_FF (its .conf): boards this machine lacks
	std::vector<int> absent, status;
	for (int i = 3; i < argc; i++) {
		if (!std::strcmp(argv[i], "-v")) { verbose = true; continue; }
		const bool a = !std::strncmp(argv[i], "absent=", 7), s = !std::strncmp(argv[i], "status=", 7);
		if (!a && !s) { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 2; }
		for (const char *p = argv[i] + 7; *p;) { char *e; const long v = std::strtol(p, &e, 10); if (e == p) break; (a ? absent : status).push_back(int(v)); p = *e ? e + 1 : e; }
	}
	for (int n : absent) dev.set_absent(uint8_t(n), std::find(status.begin(), status.end(), n) != status.end());
	std::vector<std::string> notes;
	dev.on_note = [&](const std::string &s) { notes.push_back(s); };
	const std::vector<record> recs = load(argv[1]);

	// the node bus as request / answer pairs: a write, then every read up to the next write
	std::map<std::string, tally> by;
	uint64_t frames = 0, same = 0, form = 0, differ = 0;
	for (size_t i = 0; i < recs.size(); i++) {
		const record &w = recs[i];
		if (w.cls != 'T' || w.kind != 'w') continue;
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
	for (const std::string &s : notes) std::printf("note: %s\n", s.c_str());
	return differ ? 1 : 0;
}
