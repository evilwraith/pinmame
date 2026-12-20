// license:BSD-3-Clause
// See spike2_boards.h. The search is PAD's nbdir.py (v3), function for function.

#include "spike2_boards.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <map>
#include <set>

namespace {

struct segment { uint32_t off = 0, size = 0, va = 0; bool found = false; };

struct image {
	std::vector<uint8_t> b;
	segment rx, rw;

	uint32_t u32(size_t o) const { return o + 4 <= b.size() ? uint32_t(b[o]) | uint32_t(b[o + 1]) << 8 | uint32_t(b[o + 2]) << 16 | uint32_t(b[o + 3]) << 24 : 0; }
	uint16_t u16(size_t o) const { return o + 2 <= b.size() ? uint16_t(b[o] | b[o + 1] << 8) : 0; }
	static bool in(uint32_t va, const segment &s) { return va >= s.va && va - s.va < s.size; }
	static size_t at(uint32_t va, const segment &s) { return size_t(s.off) + (va - s.va); }
	// A printable string of under `cap` bytes; false when it does not end in time or is not ASCII
	bool text(size_t o, std::string &out, size_t cap = 64) const
	{
		out.clear();
		for (size_t i = o; i < o + cap && i < b.size(); i++) {
			if (!b[i]) return true;
			if (b[i] & 0x80) return false;
			out += char(b[i]);
		}
		return false;
	}
};

const char *const TYPE_NAMES[] = { "pinnode", "ws2812pinnode", "ws2812node", "coil4_lednode", "coil4node", "lcdnode", "hdminode",
	"hdmi_ws2812node", "afnode", "magsensornode", "node4", "tmc2590node", "tmc5041node", "netbridge" };

const char *const CLASS_NAMES[] = { nullptr, "LPC1112_101", "LPC1112_201", "LPC1113_302", "LPC1124_303", "LPC1313", "LPC812", "RP235x" };

// The processor ID answered for a class (0: none known)
uint32_t class_part(unsigned cls)
{
	switch (cls) {
	case 1: return 0x00020023; // LPC1112FHN33/103
	case 3: return 0x00030030; // LPC1113FBD48/303
	case 4: return 0x00140040; // LPC1124JBD48/303
	case 5: return 0x2c40102b; // LPC1313FHN33
	case 6: return 0x00008121; // LPC812M101JD20
	}
	return 0;
}

// The classes tried for a type, in order: the one the type's boards are known to be first
std::vector<unsigned> class_preference(const std::string &type)
{
	if (type == "pinnode") return { 1, 5 };
	if (type == "ws2812node" || type == "hdmi_ws2812node" || type == "coil4_lednode") return { 5 };
	if (type == "node4") return { 4 };
	if (type == "coil4node") return { 5, 1 };
	if (type == "magsensornode") return { 6 };
	if (type == "lcdnode") return { 3 };
	return { 5, 1, 4 };
}

bool load_segments(image &im, std::string &error)
{
	const std::vector<uint8_t> &b = im.b;
	if (b.size() < 52 || std::memcmp(b.data(), "\x7f" "ELF", 4)) { error = "not an ELF"; return false; }
	if (b[4] != 1) { error = "not a 32-bit ELF"; return false; }
	const uint32_t phoff = im.u32(28);
	const unsigned phentsize = im.u16(42), phnum = im.u16(44);
	for (unsigned i = 0; i < phnum; i++) {
		const size_t o = size_t(phoff) + size_t(i) * phentsize;
		if (o + 32 > b.size()) break;
		if (im.u32(o) != 1) continue; // PT_LOAD
		segment s;
		s.off = im.u32(o + 4), s.va = im.u32(o + 8), s.size = im.u32(o + 16), s.found = true;
		if (size_t(s.off) + s.size > b.size()) { error = "a segment runs past the file"; return false; }
		((im.u32(o + 24) & 2) ? im.rw : im.rx) = s;
	}
	if (!im.rx.found || !im.rw.found) { error = "no code or no data segment"; return false; }
	return true;
}

// A board model record whose type name is none of TYPE_NAMES (the reserved ones, the CPU's)
bool plausible_model(const image &im, size_t off)
{
	const uint32_t w0 = im.u32(off), w1 = im.u32(off + 4), w3 = im.u32(off + 12);
	return image::in(w0, im.rx) && image::in(w1, im.rw) && (w3 == 0 || image::in(w3, im.rx));
}

// The board models: where the first record's type name word is, and each record's type ("" for none known)
bool find_models(const image &im, size_t &base, std::vector<std::string> &types, std::string &error)
{
	std::map<uint32_t, std::string> anchors; // a type name's address
	const uint8_t *const rx = im.b.data() + im.rx.off;
	for (const char *t : TYPE_NAMES) {
		const size_t len = std::strlen(t) + 1; // with its NUL
		for (size_t i = 0; i + len <= im.rx.size; i++) {
			const void *hit = memmem(rx + i, im.rx.size - i, t, len);
			if (!hit) break;
			i = size_t(static_cast<const uint8_t *>(hit) - rx);
			// "ws2812pinnode" is not also a "pinnode"
			if (im.rx.off + i == 0 || im.b[im.rx.off + i - 1] == 0) anchors[im.rx.va + uint32_t(i)] = t;
		}
	}
	if (anchors.empty()) { error = "no board type name in the game"; return false; }

	const size_t lo = im.rw.off, n = im.rw.size;
	bool have = false;
	size_t best = 0, best_n = 0;
	for (size_t off = lo; off + 0x14 < lo + n; off += 4) {
		if (!anchors.count(im.u32(off))) continue;
		size_t first = off, last = off;
		while (first >= lo + 0x14 && (anchors.count(im.u32(first - 0x14)) || plausible_model(im, first - 0x14))) first -= 0x14;
		while (last + 0x14 + 0x14 <= lo + n && (anchors.count(im.u32(last + 0x14)) || plausible_model(im, last + 0x14))) last += 0x14;
		const size_t count = (last - first) / 0x14 + 1;
		if (count >= 8 && (!have || count > best_n)) have = true, best = first, best_n = count;
		if (have && off > best + best_n * 0x14) break;
	}
	if (!have) { error = "no board model table in the game"; return false; }
	base = best;
	types.clear();
	for (size_t i = 0; i < best_n; i++) {
		const auto it = anchors.find(im.u32(best + i * 0x14));
		types.push_back(it == anchors.end() ? std::string() : it->second);
	}
	return true;
}

struct dir_record { unsigned node, code; uint32_t flags, handler, cell, w3; size_t off; };

// The node directory: the longest run of records with a handler in the code, a name cell in the data,
// a node under 64 and a code under 256, the nodes all different and three handlers at most
bool find_directory(const image &im, std::vector<dir_record> &out, std::string &error)
{
	const size_t lo = im.rw.off, n = im.rw.size;
	if (n < 16) { error = "no node directory in the game"; return false; }
	const size_t end = lo + n - 16;
	std::vector<dir_record> best, run;
	for (size_t off = lo; off <= end;) {
		run.clear();
		size_t o = off;
		for (; o <= end; o += 16) {
			dir_record r;
			r.flags = im.u32(o), r.handler = im.u32(o + 4), r.cell = im.u32(o + 8), r.w3 = im.u32(o + 12), r.off = o;
			r.node = (r.w3 >> 16) & 0xff, r.code = r.w3 & 0xffff;
			// (w3's top byte is a flag of the board, not padding)
			if (!(image::in(r.handler, im.rx) && image::in(r.cell, im.rw) && r.node < 64 && r.code > 0 && r.code < 0x100)) break;
			run.push_back(r);
		}
		if (run.size() >= 5) {
			std::set<unsigned> nodes;
			std::set<uint32_t> handlers;
			for (const dir_record &r : run) nodes.insert(r.node), handlers.insert(r.handler);
			if (nodes.size() == run.size() && handlers.size() <= 3 && run.size() > best.size()) best = run;
		}
		off = o > off ? o + 16 : off + 4;
	}
	if (best.empty()) { error = "no node directory in the game"; return false; }
	out = best;
	return true;
}

// A board's English name: the first of the five the record's name cell points at
std::string board_name(const image &im, uint32_t cell)
{
	std::string s;
	const uint32_t p = im.u32(image::at(cell, im.rw));
	if (!image::in(p, im.rx) || !im.text(image::at(p, im.rx), s)) return "";
	for (char &c : s) if (c < ' ' || c > '~') c = '?';
	const size_t a = s.find_first_not_of(' '), z = s.find_last_not_of(' ');
	return a == std::string::npos ? "" : s.substr(a, z - a + 1);
}

struct firmware { uint8_t version[3] = {}; std::string file; };

// <type>-<class>-<major>_<minor>_<patch>.hex in the folder, by type and class
std::map<std::pair<std::string, unsigned>, firmware> firmware_files(const std::string &hexdir)
{
	std::map<std::pair<std::string, unsigned>, firmware> inv;
	DIR *const d = opendir(hexdir.c_str());
	if (!d) return inv;
	while (const dirent *e = readdir(d)) {
		const std::string nm = e->d_name;
		if (nm.size() < 5 || nm.compare(nm.size() - 4, 4, ".hex")) continue;
		const std::string stem = nm.substr(0, nm.size() - 4);
		const size_t v = stem.rfind('-');
		if (v == std::string::npos || v == 0) continue;
		const size_t c = stem.rfind('-', v - 1);
		if (c == std::string::npos || c == 0) continue;
		const std::string cls_name = stem.substr(c + 1, v - c - 1);
		unsigned cls = 0;
		for (unsigned k = 1; k < sizeof(CLASS_NAMES) / sizeof(CLASS_NAMES[0]); k++) if (cls_name == CLASS_NAMES[k]) cls = k;
		if (!cls) continue;
		unsigned a = 0, b = 0, p = 0;
		int used = 0;
		const std::string ver = stem.substr(v + 1);
		if (std::sscanf(ver.c_str(), "%3u_%3u_%3u%n", &a, &b, &p, &used) != 3 || size_t(used) != ver.size() || a > 255 || b > 255 || p > 255) continue;
		firmware f;
		f.version[0] = uint8_t(a), f.version[1] = uint8_t(b), f.version[2] = uint8_t(p), f.file = nm;
		// Two versions of one file: the later one (no title here ships two)
		firmware &have = inv[{ stem.substr(0, c), cls }];
		if (have.file.empty() || std::lexicographical_compare(have.version, have.version + 3, f.version, f.version + 3)) have = f;
	}
	closedir(d);
	return inv;
}

// The variant a firmware file is for: byte 14 of its first record, a type 06 record of 16 bytes
bool firmware_variant(const std::string &path, uint8_t &variant)
{
	std::ifstream in(path);
	std::string line;
	if (!in || !std::getline(in, line)) return false;
	while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
	if (line.size() != 1 + 2 * 21 || line[0] != ':') return false;
	uint8_t rec[21];
	unsigned sum = 0;
	for (size_t i = 0; i < 21; i++) {
		unsigned v = 0;
		for (size_t k = 0; k < 2; k++) {
			const char ch = line[1 + 2 * i + k];
			const int d = ch >= '0' && ch <= '9' ? ch - '0' : ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 : ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1;
			if (d < 0) return false;
			v = v * 16 + unsigned(d);
		}
		rec[i] = uint8_t(v), sum += v;
	}
	if (rec[0] != 0x10 || rec[1] || rec[2] || rec[3] != 0x06 || (sum & 0xff)) return false;
	variant = rec[4 + 14];
	return true;
}

std::string left_out(const dir_record &r, const std::string &name, const std::string &why)
{
	return "node " + std::to_string(r.node) + ", code " + std::to_string(r.code) + " (" + name + "): " + why;
}

} // namespace

bool spike2_read_boards(const std::string &game, const std::string &hexdir, spike2_board_list &out, std::string &error)
{
	out = spike2_board_list();
	image im;
	{
		std::ifstream in(game, std::ios::binary | std::ios::ate);
		if (!in) { error = "cannot read " + game; return false; }
		const std::streamoff size = in.tellg();
		if (size <= 0) { error = game + " is empty"; return false; }
		im.b.resize(size_t(size));
		in.seekg(0);
		if (!in.read(reinterpret_cast<char *>(im.b.data()), size)) { error = "cannot read " + game; return false; }
	}
	size_t models = 0;
	std::vector<std::string> types;
	std::vector<dir_record> dir;
	if (!load_segments(im, error) || !find_models(im, models, types, error) || !find_directory(im, dir, error)) { error = game + ": " + error; return false; }
	const auto inv = firmware_files(hexdir);

	// A board's group is its place in the directory as the binary has it, not by node
	std::map<unsigned, unsigned> group;
	for (size_t k = 0; k < dir.size(); k++) group[dir[k].node] = unsigned(k + 1);
	std::sort(dir.begin(), dir.end(), [](const dir_record &a, const dir_record &b) { return a.node < b.node; });

	for (const dir_record &r : dir) {
		const std::string name = board_name(im, r.cell);
		const size_t idx = size_t(r.code) - 2; // two reserved models come first
		const std::string type = r.code >= 2 && idx < types.size() ? types[idx] : std::string();
		if (type.empty()) { // the CPU's own record
			out.left_out.push_back(left_out(r, name, "not a node board"));
			continue;
		}
		unsigned pick = 0;
		for (const unsigned cls : class_preference(type))
			if (inv.count({ type, cls }) && class_part(cls)) { pick = cls; break; }
		if (!pick) {
			out.left_out.push_back(left_out(r, name, "no firmware file of type " + type + " for a processor class with a known ID"));
			continue;
		}
		const firmware &f = inv.at({ type, pick });
		spike2_board_list::row row;
		if (!firmware_variant(hexdir + '/' + f.file, row.board.variant)) {
			out.left_out.push_back(left_out(r, name, "no variant in the first record of " + f.file));
			continue;
		}
		row.board.node = uint8_t(r.node);
		row.board.type = type;
		row.board.part = class_part(pick);
		row.board.part_number = im.u32(models + idx * 0x14 - 4); // the record's second word; its type name is the third
		std::memcpy(row.board.version, f.version, 3);
		row.board.name = name;
		row.code = r.code, row.cls = pick, row.group = group[r.node], row.file = f.file;
		out.boards.push_back(row);
	}
	if (out.boards.empty()) { error = game + ": no node board with firmware in " + hexdir; return false; }
	return true;
}

bool spike2_read_panel(const std::string &game, const char *device, unsigned &width, unsigned &height)
{
	image im;
	{
		std::ifstream in(game, std::ios::binary | std::ios::ate);
		if (!in) return false;
		const std::streamoff size = in.tellg();
		if (size <= 0) return false;
		im.b.resize(size_t(size));
		in.seekg(0);
		if (!in.read(reinterpret_cast<char *>(im.b.data()), size)) return false;
	}
	std::string error;
	if (!load_segments(im, error)) return false;
	const uint8_t *const rx = im.b.data() + im.rx.off;
	const void *const hit = memmem(rx, im.rx.size, device, std::strlen(device) + 1);
	if (!hit) return false;
	const uint32_t text = im.rx.va + uint32_t(static_cast<const uint8_t *>(hit) - rx);

	// Every address a movw/movt pair builds (ARM, always: movw 0xE30xxxxx, movt 0xE34xxxxx; a movt completes
	// the last movw of its register within 16 instructions)
	struct pair { uint32_t at, reg, value; };
	std::vector<pair> r0, r1;
	struct { uint32_t at, imm; bool set; } low[16] = {};
	const uint32_t words = im.rx.size / 4;
	for (uint32_t i = 0; i < words; i++) {
		const uint32_t w = im.u32(size_t(im.rx.off) + size_t(i) * 4), reg = (w >> 12) & 15, imm = ((w >> 4) & 0xF000) | (w & 0xFFF);
		if ((w & 0xFFF00000) == 0xE3000000) low[reg] = { i, imm, true };
		else if ((w & 0xFFF00000) == 0xE3400000 && low[reg].set && i - low[reg].at <= 16) {
			const uint32_t value = imm << 16 | low[reg].imm;
			low[reg].set = false;
			if (reg == 0 && value == text) r0.push_back({ i, reg, value });
			else if (reg == 1 && (image::in(value, im.rx) || image::in(value, im.rw))) r1.push_back({ i, reg, value });
		}
	}
	for (const pair &site : r0) {
		// the nearest record, not the last in the window: the two calls stand back to back
		const pair *best = nullptr;
		for (const pair &c : r1) {
			const uint32_t d = c.at > site.at ? c.at - site.at : site.at - c.at;
			if (d <= 10 && (!best || d < (best->at > site.at ? best->at - site.at : site.at - best->at))) best = &c;
		}
		if (!best) continue;
		const segment &seg = image::in(best->value, im.rx) ? im.rx : im.rw;
		if (best->value - seg.va + 44 > seg.size) continue;
		const size_t rec = image::at(best->value, seg);
		const uint32_t x = im.u32(rec + 16), y = im.u32(rec + 32);
		if (x >= 100 && x <= 8192 && y >= 100 && y <= 8192) { width = x, height = y; return true; }
	}
	return false;
}
