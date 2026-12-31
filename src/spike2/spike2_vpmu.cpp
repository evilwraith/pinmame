// license:BSD-3-Clause

/* GameHost, SPIKE 2 - VPMU's device model in the helper. See spike2_vpmu.h and vpmu/UPSTREAM.md.
   This file and VPMU's two sources are compiled with -Dspike2_devices=spike2_vpmu_devices
   -Dspike2_memory=spike2_vpmu_memory: this fork's own model has a class of the first name. */

#include "spike2_vpmu.h"
#include "vpmu/spike2_devices.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/uio.h>

// ---- the game's memory ------------------------------------------------------------------------------

namespace {

bool task_read(int task, uint32_t addr, void *dst, size_t len)
{
	if (!len) return true;
	iovec local = { dst, len }, remote = { reinterpret_cast<void *>(uintptr_t(addr)), len };
	return process_vm_readv(task, &local, 1, &remote, 1, 0) == ssize_t(len);
}

bool task_write(int task, uint32_t addr, const void *src, size_t len)
{
	if (!len) return true;
	iovec local = { const_cast<void *>(src), len }, remote = { reinterpret_cast<void *>(uintptr_t(addr)), len };
	return process_vm_writev(task, &local, 1, &remote, 1, 0) == ssize_t(len);
}

uint32_t le32(const uint8_t *p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }

} // namespace

bool spike2_memory::load(const std::string &program, uint32_t &data_lo, uint32_t &data_hi, uint32_t &text_lo, uint32_t &text_hi, std::string &why)
{
	image.clear();
	data_lo = data_hi = text_lo = text_hi = 0;
	const int fd = open(program.c_str(), O_RDONLY | O_CLOEXEC);
	struct stat st = {};
	if (fd < 0 || fstat(fd, &st) != 0 || st.st_size < 52) {
		why = program + ": " + (fd < 0 ? strerror(errno) : "not a program");
		if (fd >= 0) close(fd);
		return false;
	}
	// read whole, in large pieces: the title is on a FUSE drive (see spike2_memmap.cpp)
	std::vector<uint8_t> file(size_t(st.st_size));
	size_t got = 0;
	while (got < file.size()) {
		const ssize_t n = ::read(fd, file.data() + got, std::min<size_t>(file.size() - got, 8u << 20));
		if (n <= 0) break;
		got += size_t(n);
	}
	close(fd);
	if (got != file.size() || memcmp(file.data(), "\177ELF", 4) != 0 || file[4] != 1 || file[5] != 1) {
		why = program + ": not a 32-bit little-endian ELF read whole";
		return false;
	}
	const uint32_t phoff = le32(&file[28]);
	const unsigned phentsize = file[42] | (file[43] << 8), phnum = file[44] | (file[45] << 8);
	for (unsigned i = 0; i < phnum; i++) {
		const size_t o = size_t(phoff) + size_t(i) * phentsize;
		if (o + 32 > file.size()) break;
		const uint8_t *ph = &file[o];
		if (le32(ph) != 1) continue; // PT_LOAD
		const uint32_t off = le32(ph + 4), va = le32(ph + 8), fsz = le32(ph + 16), fl = le32(ph + 24);
		if (uint64_t(off) + fsz > file.size()) continue;
		seg s;
		s.va = va;
		s.flags = uint8_t(((fl & 4) ? PROT_READ : 0) | ((fl & 2) ? PROT_WRITE : 0) | ((fl & 1) ? PROT_EXEC : 0));
		s.bytes.assign(file.begin() + off, file.begin() + off + fsz);
		if (fl & 2) { if (!data_hi) { data_lo = va; data_hi = va + fsz; } }
		else if (!text_hi) { text_lo = va; text_hi = va + fsz; }
		image.push_back(std::move(s));
	}
	if (!data_hi) why = program + ": no writable segment";
	return data_hi != 0;
}

uint8_t *spike2_memory::in_image(uint32_t addr, uint32_t len)
{
	for (seg &s : image)
		if (addr >= s.va && uint64_t(addr) - s.va + len <= s.bytes.size()) return s.bytes.data() + (addr - s.va);
	return nullptr;
}

uint8_t *spike2_memory::host(uint32_t addr, uint32_t len, bool for_write)
{
	if (!task) return in_image(addr, len);
	leases.emplace_back();
	lease &l = leases.back();
	l.addr = addr;
	l.for_write = for_write;
	l.bytes.resize(len);
	if (!task_read(task, addr, l.bytes.data(), len)) { leases.pop_back(); return nullptr; }
	return l.bytes.data();
}

bool spike2_memory::commit()
{
	bool ok = true;
	for (const lease &l : leases)
		if (l.for_write && !task_write(task, l.addr, l.bytes.data(), l.bytes.size())) ok = false;
	leases.clear();
	return ok;
}

bool spike2_memory::read(uint32_t addr, void *dst, uint32_t len)
{
	if (task && task_read(task, addr, dst, len)) return true;
	const uint8_t *p = in_image(addr, len);
	if (!p) return false;
	memcpy(dst, p, len);
	return true;
}

bool spike2_memory::write(uint32_t addr, const void *src, uint32_t len)
{
	if (task) return task_write(task, addr, src, len);
	uint8_t *p = in_image(addr, len);
	if (!p) return false;
	memcpy(p, src, len);
	return true;
}

bool spike2_memory::read_string(uint32_t addr, std::string &out, size_t limit)
{
	out.clear();
	char piece[64];
	for (size_t at = 0; at < limit;) {
		const uint32_t want = uint32_t(std::min<size_t>(sizeof(piece), limit - at));
		uint32_t have = want;
		// a string near the end of a mapping: shorter pieces down to one byte
		while (have && !read(uint32_t(addr + at), piece, have)) have /= 2;
		if (!have) return false;
		for (uint32_t i = 0; i < have; i++) {
			if (!piece[i]) return true;
			out += piece[i];
		}
		at += have;
	}
	return false;
}

// ---- the model -------------------------------------------------------------------------------------

struct spike2_vpmu::impl
{
	spike2_memory mem;
	spike2_devices dev { mem };
	spike2_devices::handle bus, spi, i2c[16];
	std::function<void(const std::string &)> log;
	unsigned long long writes = 0, reads = 0, bytes_in = 0, bytes_out = 0, waits = 0, faults = 0;
	// A pinnode's quadrature counter (bus command 0x60; Batman 66's Batmobile spinner): the game asks for the
	// count when it sees one of the counter's two inputs change, and nothing else shows what it was told.
	// Counted here, and the first answers that are not 0 said in the log
	bool quad_asked = false;
	uint8_t quad_frame[8] = {};
	unsigned long long quad_queries = 0, quad_counted = 0;
	unsigned quad_said = 0;
};

spike2_vpmu::spike2_vpmu() : m(new impl) {}
spike2_vpmu::~spike2_vpmu() { delete m; }

bool spike2_vpmu::start(const std::string &game, const std::string &folder, uint32_t fitted, const std::string &cabinet, std::function<void(const std::string &)> log, std::string &why)
{
	spike2_devices::config cfg;
	if (!m->mem.load(game, cfg.data_lo, cfg.data_hi, cfg.text_lo, cfg.text_hi, why)) return false;
	m->log = std::move(log);
	cfg.log = [this](const std::string &s) { if (m->log) m->log(s); };
	cfg.fitted_boards = fitted;
	// a blank store gets an identity record: model 999 (the game's own build), as PAD's shim and this
	// fork's own model write it, or an edition's own code
	cfg.cabinet_model = cabinet;
	cfg.game_files = [folder]() {
		std::vector<std::string> names;
		if (DIR *d = opendir(folder.c_str())) {
			while (const dirent *e = readdir(d)) names.push_back(e->d_name);
			closedir(d);
		}
		return names;
	};
	cfg.read_game_file = [folder](const std::string &name, std::vector<uint8_t> &out) {
		out.clear();
		FILE *f = fopen((folder + '/' + name).c_str(), "rb");
		if (!f) return false;
		uint8_t piece[65536];
		for (size_t n; (n = fread(piece, 1, sizeof(piece), f)) > 0;) out.insert(out.end(), piece, piece + n);
		fclose(f);
		return !out.empty();
	};
	m->dev.start(cfg);
	m->bus.type = spike2_devices::kind::node_bus;
	m->bus.path = "/dev/ttymxc1";
	m->bus.vmin = 0;
	m->bus.vtime = 0;
	m->spi.type = spike2_devices::kind::cpu_spi;
	m->spi.path = "/dev/spidev1.0";
	for (auto &h : m->i2c) {
		h.type = spike2_devices::kind::i2c;
		h.path = "/dev/i2c-1";
	}
	return true;
}

long spike2_vpmu::bus_write(int tid, uint32_t buf, uint32_t len, uint64_t now_ns)
{
	uint64_t wait = 0;
	std::string note;
	// one frame a write: [0x80 | node][length][command][data ...][checksum][answer's length]
	if (len >= 6 && len <= sizeof(m->quad_frame) && task_read(tid, buf, m->quad_frame, len) && (m->quad_frame[0] & 0x80) && m->quad_frame[2] == 0x60) {
		m->quad_asked = true;
		m->quad_queries++;
	}
	m->mem.task = tid;
	const int32_t r = m->dev.write(m->bus, buf, len, now_ns, wait, note);
	m->mem.commit();
	m->mem.task = 0;
	m->writes++;
	if (r > 0) m->bytes_in += unsigned(r);
	else if (r < 0) m->faults++;
	if (!note.empty() && m->log) m->log(note);
	return r;
}

long spike2_vpmu::bus_read(int tid, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns)
{
	std::string note;
	wait_ns = 0;
	m->mem.task = tid;
	const int32_t r = m->dev.read(m->bus, buf, len, now_ns, wait_ns, note);
	const bool wrote = m->mem.commit();
	m->mem.task = 0;
	if (!note.empty() && m->log) m->log(note);
	if (r == spike2_devices::WAIT) { m->waits++; return WAIT; }
	m->reads++;
	if (r == spike2_devices::EMPTY) return 0;
	if (r > 0 && !wrote) { m->faults++; return -EFAULT; }
	if (r > 0 && m->quad_asked) {
		m->quad_asked = false;
		uint8_t answer[4] = {};
		if (task_read(tid, buf, answer, std::min<uint32_t>(uint32_t(r), sizeof(answer))) && answer[0]) {
			const int count = int8_t(answer[0]);
			m->quad_counted += unsigned(count < 0 ? -count : count);
			if (m->quad_said < 12 && m->log) {
				m->quad_said++;
				char text[160];
				snprintf(text, sizeof(text), "node bus: node %d quadrature counter %d (inputs %d and %d) answered %d: query %llu, %llu steps counted so far%s",
					m->quad_frame[0] & 0x7f, m->quad_frame[5], m->quad_frame[3], m->quad_frame[4], count, m->quad_queries, m->quad_counted,
					m->quad_said == 12 ? " (the last one said)" : "");
				m->log(text);
			}
		}
	}
	if (r > 0) m->bytes_out += unsigned(r);
	else if (r < 0) m->faults++;
	return r;
}

void spike2_vpmu::set_read_timing(uint8_t vmin, uint8_t vtime)
{
	m->bus.vmin = vmin;
	m->bus.vtime = vtime;
}

void spike2_vpmu::set_switch(uint8_t node, uint8_t input, bool closed, uint64_t now_ns)
{
	m->dev.set_switch(node, input, closed, now_ns);
}

long spike2_vpmu::cpu_ioctl(int slot, int tid, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &hold_ns)
{
	if (slot >= 16) return -EBADF;
	spike2_devices::handle &h = slot < 0 ? m->spi : m->i2c[slot];
	uint64_t wait = 0;
	std::string note;
	m->mem.task = tid;
	const int32_t r = m->dev.ioctl(h, req, arg, now_ns, wait, note);
	const bool wrote = m->mem.commit();
	m->mem.task = 0;
	if (!note.empty() && m->log) m->log(note);
	hold_ns = wait > now_ns ? wait - now_ns : 0;
	if (r >= 0 && !wrote) return -EFAULT;
	return r;
}

void spike2_vpmu::i2c_closed(int slot)
{
	if (slot >= 0 && slot < 16) m->i2c[slot].i2c_slave = 0;
}

// VPMU's NVRAM image: [slave, u16][size, u32][bytes] per EEPROM
bool spike2_vpmu::store(uint16_t slave, std::vector<uint8_t> &bytes) const
{
	const std::vector<uint8_t> all = m->dev.nvram();
	for (size_t p = 0; all.size() - p >= 6;) {
		const uint16_t s = uint16_t(all[p] | (all[p + 1] << 8));
		const size_t n = size_t(all[p + 2]) | (size_t(all[p + 3]) << 8) | (size_t(all[p + 4]) << 16) | (size_t(all[p + 5]) << 24);
		p += 6;
		if (all.size() - p < n) return false;
		if (s == slave) {
			bytes.assign(all.begin() + long(p), all.begin() + long(p + n));
			return true;
		}
		p += n;
	}
	return false;
}

void spike2_vpmu::set_store(uint16_t slave, const std::vector<uint8_t> &bytes)
{
	std::vector<uint8_t> one;
	const uint32_t n = uint32_t(bytes.size());
	one.push_back(uint8_t(slave));
	one.push_back(uint8_t(slave >> 8));
	for (int i = 0; i < 4; i++) one.push_back(uint8_t(n >> (8 * i)));
	one.insert(one.end(), bytes.begin(), bytes.end());
	m->dev.set_nvram(one.data(), one.size());
}

uint8_t spike2_vpmu::led_level(uint8_t node, uint16_t channel, uint64_t now_ns) const
{
	return m->dev.led_level(node, channel, now_ns);
}

uint8_t spike2_vpmu::coil_level(uint8_t node, uint8_t coil, uint64_t now_ns) const
{
	return m->dev.coil_level(node, coil, now_ns);
}

std::vector<std::pair<uint8_t, uint8_t>> spike2_vpmu::servos() const
{
	std::vector<std::pair<uint8_t, uint8_t>> out;
	for (const auto &c : m->dev.coils()) {
		std::string name = c.name;
		for (char &ch : name) if (ch >= 'a' && ch <= 'z') ch = char(ch - 'a' + 'A');
		if (name.find("SERVO") != std::string::npos) out.emplace_back(c.node, uint8_t(c.position));
	}
	return out;
}

std::string spike2_vpmu::led_name(uint8_t node, uint16_t channel) const
{
	for (const auto &l : m->dev.leds())
		if (l.node == node && l.position == channel) return l.name;
	return std::string();
}

bool spike2_vpmu::switch_closed(uint8_t node, uint8_t input) const
{
	return m->dev.switch_closed(node, input);
}

bool spike2_vpmu::mech(unsigned i, int16_t &position, bool &moving, uint64_t now_ns) const
{
	return m->dev.motor_at(i, position, moving, now_ns);
}

std::string spike2_vpmu::report(uint64_t now_ns)
{
	char text[400];
	std::string mechs;
	for (size_t i = 0; i < 8; i++) {
		int16_t position = 0;
		bool moving = false;
		if (!m->dev.motor_at(i, position, moving, now_ns)) break;
		char one[48];
		snprintf(one, sizeof(one), " mech %zu at %d%s", i, int(position), moving ? " (moving)" : "");
		mechs += one;
	}
	snprintf(text, sizeof(text), "%llu writes (%llu bytes), %llu reads (%llu bytes), %llu waits, %llu faults; %zu switches, %zu coils, %zu LED channels;%s",
		m->writes, m->bytes_in, m->reads, m->bytes_out, m->waits, m->faults, m->dev.switches().size(), m->dev.coils().size(), m->dev.leds().size(),
		mechs.empty() ? " no mech yet" : mechs.c_str());
	std::string all = text;
	if (m->quad_queries) {
		snprintf(text, sizeof(text), "; %llu quadrature queries, %llu steps counted", m->quad_queries, m->quad_counted);
		all += text;
	}
	return all;
}
