// license:BSD-3-Clause

/* cgc-run's WPC remakes (Medieval Madness, Attack From Mars, Monster Bash): `emumm`, with VPMU's model of their
   board (cgc_wpc.h) unedited.

   The program works the board by loads and stores on registers it maps from /dev/mem, and VPMU's emulator hands the
   model each of them. A process of its own cannot be watched so. But the program does it all in a few functions,
   which are the same machine code in the three builds, and each build has its symbols. In the copy that runs, the
   part of a function that works the registers becomes one system call (numbers ARM Linux does not have), and this
   process drives the model's registers with what the function was given:
   - SPIDataTxRx: a packet to and from the controller board's PIC, once a millisecond
   - sam_bbio_xfer (Attack From Mars), gpio_xfer (Monster Bash), backbox_io (Medieval Madness): the cabinet's switches
   - sam_fram_load, _write, _powerup and _update: the FRAM
   What else the program writes to the registers goes to plain memory and is lost: the outputs on the cabinet's bus,
   which nothing here shows.

   The driver takes the outputs from the emulator's own state, `emuio`, a look a millisecond (cgcwpc.c). A host asks
   PinMAME for a frame's worth of milliseconds at once, so here a copy is taken with each packet, and the library
   hands them out one by one (cgc_native.cpp). */

#include "cgc_run.h"
#include "cgc_wpc.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

using std::string;

namespace {

enum : uint32_t { NR_PACKET = 0x400, NR_CABINET, NR_CABINET_PINS, NR_FRAM_READ, NR_FRAM_WRITE };

// The program file: a 32-bit ELF with its symbols, changed by address
class arm_program
{
public:
	explicit arm_program(std::vector<uint8_t> &file) : m(file)
	{
		if (m.size() < 52 || std::memcmp(m.data(), "\x7f" "ELF\x01\x01", 6) != 0) return;
		const uint32_t sections = u32(32), size = u16(46), count = u16(48);
		for (uint32_t i = 0; i < count && uint64_t(sections) + (i + 1) * size <= m.size(); i++) {
			const uint32_t s = sections + i * size;
			if (u32(s + 4) != 2) continue;     // the symbol table
			const uint32_t at = u32(s + 16), bytes = u32(s + 20), link = sections + u32(s + 24) * size;
			if (uint64_t(link) + 40 > m.size() || uint64_t(at) + bytes > m.size()) return;
			const uint32_t names = u32(link + 16), names_size = u32(link + 20);
			if (uint64_t(names) + names_size > m.size()) return;
			for (uint32_t k = at; k + 16 <= at + bytes; k += 16) {
				const uint32_t name = u32(k);
				if (name && name < names_size && u32(k + 4)) {
					const char *const n = reinterpret_cast<const char *>(&m[names + name]);
					m_symbols[string(n, strnlen(n, names_size - name))] = { u32(k + 4) & ~1u, u32(k + 8) };
				}
			}
		}
	}
	uint32_t address(const string &name, uint32_t *size = nullptr) const
	{
		const auto i = m_symbols.find(name);
		if (i == m_symbols.end()) return 0;
		if (size) *size = i->second.size;
		return i->second.address;
	}
	// In function `name`, `size` bytes long, the halfwords at `at` are `old` (WILD: any; a call's target differs from
	// build to build) and become `now`, then no-operations. false: it is another program
	static constexpr int WILD = -1;
	bool change(const string &name, uint32_t size, uint32_t at, const std::vector<int> &old, std::vector<uint16_t> now)
	{
		uint32_t is = 0;
		const uint32_t start = address(name, &is), end = at + 2 * uint32_t(old.size());
		const size_t file = start && is == size && end <= size ? offset(start + at, end - at) : 0;
		if (!file || now.size() > old.size()) return false;
		for (size_t i = 0; i < old.size(); i++) if (old[i] != WILD && u16(file + 2 * i) != old[i]) return false;
		if (now.size() + 1 < old.size()) now.push_back(uint16_t(0xe000 | (((end - (at + 2 * uint32_t(now.size()) + 4)) / 2) & 0x7ff))); // b, to the end
		while (now.size() < old.size()) now.push_back(0xbf00);
		std::memcpy(&m[file], now.data(), end - at);
		return true;
	}

private:
	struct symbol { uint32_t address, size; };
	std::vector<uint8_t> &m;
	std::map<string, symbol> m_symbols;
	uint32_t u32(size_t at) const { uint32_t v; std::memcpy(&v, &m[at], 4); return v; }
	uint16_t u16(size_t at) const { uint16_t v; std::memcpy(&v, &m[at], 2); return v; }
	size_t offset(uint32_t address, uint32_t size) const
	{
		const uint32_t segments = u32(28), each = u16(42), count = u16(44);
		for (uint32_t i = 0; i < count && uint64_t(segments) + (i + 1) * each <= m.size(); i++) {
			const uint32_t p = segments + i * each, at = u32(p + 4), virt = u32(p + 8), bytes = u32(p + 16);
			if (u32(p) == 1 && address >= virt && uint64_t(address) + size <= uint64_t(virt) + bytes && uint64_t(at) + bytes <= m.size()) return at + (address - virt);
		}
		return 0;
	}
};

// mov ip,r7; movw r7,#nr; svc 0; mov r7,ip
std::vector<uint16_t> svc(uint32_t nr) { return { 0x46bc, 0xf240, uint16_t(0x0700 | (nr >> 8 & 7) << 12 | (nr & 255)), 0xdf00, 0x4667 }; }
std::vector<uint16_t> code(std::vector<uint16_t> before, uint32_t nr, const std::vector<uint16_t> &after)
{
	const std::vector<uint16_t> call = svc(nr);
	before.insert(before.end(), call.begin(), call.end());
	before.insert(before.end(), after.begin(), after.end());
	return before;
}

class wpc_remake : public cgc_game
{
public:
	explicit wpc_remake(const std::vector<string> &options)
	{
		for (const string &o : options) {
			const string key = o.substr(0, o.find('=')), value = o.find('=') == string::npos ? "" : o.substr(o.find('=') + 1);
			if (key == "program") m_path = value;
			else if (key == "matrix") {            // at rest, without a library: the eight columns, then the two system banks, in hex
				unsigned v = 0;
				for (int i = 0; i < 10 && std::sscanf(value.c_str() + std::min(value.size(), size_t(2 * i)), "%2x", &v) == 1; i++) (i < 8 ? m_matrix[i] : m_system[i - 8]) = uint8_t(v);
				m_own_switches = true;
			} else if (key == "build") {           // the fields of cgc_wpc_build in their order (cgc_native.cpp)
				unsigned v[12] = {};
				if (std::sscanf(value.c_str(), "%x,%x,%x,%x,%x,%x,%x,%x,%x,%x,%x,%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11]) != 12) continue;
				m_build.format = v[0] ? cgc_wpc_build::MAP_SAM : cgc_wpc_build::MAP_INT;
				m_build.pic_data = int(v[1]);
				m_build.pic_switch_first = int(v[2]);
				m_build.pic_first = uint8_t(v[3]);
				m_build.pic_map = v[4];
				m_build.pic_map_count = v[5];
				m_build.map_pointers = v[6];
				m_build.cabinet_map = v[7];
				m_build.system_map = v[8];
				m_build.system_map_count = v[9];
				m_build.entry_size = v[10] ? v[10] : 8;
				m_build.cp_key = v[11];
			}
		}
	}
	const char *program() const override { return m_path.c_str(); }
	const char *title() const override { return "a WPC remake"; }
	// service.sh: cd /home/debian/emumm, LD_LIBRARY_PATH=./lib. SDL's sound goes to OSS (/dev/dsp), as with VPMU
	std::vector<string> environment() const override { return { "HOME=/root", "LD_LIBRARY_PATH=./lib:", "SDL_AUDIODRIVER=dsp" }; }
	uint32_t fram_size() const override { return cgc_wpc::FRAM_SIZE; }
	std::vector<uint32_t> calls() const override { return { NR_PACKET, NR_CABINET, NR_CABINET_PINS, NR_FRAM_READ, NR_FRAM_WRITE }; }
	bool data_folders() const override { return true; } // hundreds of samples

	bool change(std::vector<uint8_t> &file, string &error) override
	{
		constexpr int X = arm_program::WILD;
		arm_program p(file);
		error = "the program's board functions are not the ones looked for";
		// SPIDataTxRx(n, tx, rx): r7, r4 and r8 have them; r4 and r8 are left past the end, as its loop leaves them
		if (!p.change("SPIDataTxRx", 0x54, 0x12, { X, X, 0x2000, X, X, 0x2f00, 0xdd0e, 0x19e6, 0x4645, X, X, 0xf814, 0x0b01, X, X, 0xf805, 0x0b01, X, X, 0x42b4, 0xd1f3, 0x44b8, X, X },
			code({ 0x4638, 0x4621, 0x4642 }, NR_PACKET, { 0x443c, 0x44b8 }))) return false; // mov r0,r7; mov r1,r4; mov r2,r8; ...; add r4,r7; add r8,r7
		// sam_fram_load(buffer, size), sam_fram_write(high, low, value)
		if (!p.change("sam_fram_load", 0x4e, 0, { 0xb538, 0x4604, 0x2001, 0x460d, X, X, 0xf44f, 0x50d8 }, code({}, NR_FRAM_READ, { 0x4770 }))
			|| !p.change("sam_fram_write", 0x50, 0, { 0xb570, 0x4604, 0x2001, 0x460d, 0x4616, X, X, 0xf44f, 0x50d8 }, code({}, NR_FRAM_WRITE, { 0x4770 }))) return false;
		// sam_fram_powerup reads r4 to r5 from address 0; sam_fram_update writes r9 to address r6
		if (!p.change("sam_fram_powerup", 0x6c, 0x16, { X, X, 0xf44f, 0x50d8, 0xf2c0, 0x00b7, X, X, X, X, 0x2003, X, X, 0x2000, X, X, 0x2000, X, X, 0x2000, X, X, 0xf804, 0x0b01, 0x42ac, 0xd1f8, X, X, X, X },
			code({ 0x4620, 0x1b29 }, NR_FRAM_READ, { 0x462c }))) return false; // mov r0,r4; subs r1,r5,r4; ...; mov r4,r5
		if (!p.change("sam_fram_update", 0x128, 0x9e, { X, X, 0xf44f, 0x50d8, 0xf2c0, 0x00b7, X, X, X, X, 0x2006, X, X, X, X, X, X, 0x2002, X, X, 0x0a30, X, X, 0xb2f0, X, X, 0x4648, X, X, X, X, X, X },
			code({ 0x0a30, 0xb2f1, 0x464a }, NR_FRAM_WRITE, {}))) return false; // lsrs r0,r6,#8; uxtb r1,r6; mov r2,r9
		// the cabinet: (in, out), two bytes each; or Medieval Madness' sixteen pins, into its locals and the last in r0
		const bool cabinet = p.change("backbox_io", 0x858, 0x16, { 0x200c, X, X, 0x9000, 0x2006, X, X, 0x9001, 0x2007, X, X, 0x9002, 0x200a, X, X, 0x9003, 0x2005, X, X, 0x9004, 0x2004, X, X, 0x9005,
				0x2009, X, X, 0x9006, 0x2008, X, X, 0x2100, 0x9007, 0x2003, X, X, 0x2101, 0x2002, X, X, 0x200c, X, X, 0x9008, 0x2006, X, X, 0x9009, 0x2007, X, X, 0x900a, 0x200a, X, X, 0x900b, 0x2005, X, X, 0x900c,
				0x2004, X, X, 0x900d, 0x2009, X, X, 0x900e, 0x2008, X, X }, code({ 0x4668 }, NR_CABINET_PINS, {}))
			|| p.change("gpio_xfer", 0x604, 0, { 0x4bd2, 0xe92d, 0x0ff0, 0xb0a2, 0x781c, 0x4ad1, 0xf8d3, 0x7104 }, code({}, NR_CABINET, { 0x4770 }))
			|| p.change("sam_bbio_xfer", 0x250, 0, { 0xe92d, 0x41f0, 0x4605, 0x2000, 0xb090, 0x460c, 0x4601 }, code({}, NR_CABINET, { 0x4770 }));
		if (!cabinet) return false;
		m_emuio = p.address("emuio");
		if (!m_emuio) return false;
		error.clear();
		return true;
	}

	void start(cgc_run &run) override
	{
		m = &run;
		cgc_native_block &b = run.block;
		const uint32_t reset_done = 1;
		std::memcpy(physical(0x48030000) + 0x114, &reset_done, 4); // McSPI0's SYSSTATUS
		m_board = std::make_unique<cgc_wpc>(m_build, [](const string &line) { say("%s", line.c_str()); }, [this](uint32_t at, void *dst, uint32_t size) { return m->memory.read(at, dst, size); });
		m_board->mmio_mapped(0x48030000, SPI, 4096);
		for (uint32_t i = 0; i < 4; i++) m_board->mmio_mapped(GPIO_BANKS[i], GPIO + i * 4096, 4096);
		if (b.fram_valid) std::memcpy(m_board->fram().data(), b.fram, fram_size());
		b.watched = m_emuio;
	}
	const uint8_t *fram() override { return m_board->fram().data(); }
	string summary() const override { return m_board->summary() + "\nwpc: " + std::to_string(m_cabinet_reads) + " cabinet reads, FRAM: " + std::to_string(m_fram_reads) + " bytes read, " + std::to_string(m_fram_writes) + " written"; }

	bool call(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2, uint64_t now, int64_t &result, bool &packet, string &why) override
	{
		(void)why;
		result = 0;
		cgc_native_block &b = m->block;
		switch (nr) {
		case NR_PACKET: {
			uint8_t data[64];
			if (a0 > sizeof(data) || !m->memory.read(a1, data, a0)) { result = -14; break; }
			if (!m_own_switches) for (int i = 0; i < 8; i++) m_matrix[i] = b.matrix[i].load(std::memory_order_relaxed);
			if (!m_own_switches) for (int i = 0; i < 2; i++) m_system[i] = b.system[i].load(std::memory_order_relaxed);
			std::fill(std::begin(m_changed), std::end(m_changed), false);
			m->presses(now);
			m_board->set_switches(m_matrix, m_system);
			set(SPI + 0x134, 1);                   // the channel on: the PIC makes its answer
			for (uint32_t i = 0; i < a0; i++) { set(SPI + 0x138, data[i]); data[i] = uint8_t(get(SPI + 0x13c)); }
			set(SPI + 0x134, 0);
			m->memory.write(a2, data, a0);
			watch();
			if (b.status.load(std::memory_order_relaxed) == b.STARTING) { say("start: the program's first packet to its controller board"); b.status.store(b.RUNNING, std::memory_order_release); }
			packet = true;
			break;
		}
		case NR_CABINET: {
			const uint8_t in[2] = { cabinet(0), cabinet(1) };
			m->memory.write(a0, in, 2);
			break;
		}
		case NR_CABINET_PINS: {
			int32_t pins[16];
			const unsigned in = cabinet(0) | unsigned(cabinet(1)) << 8;
			for (int i = 0; i < 16; i++) pins[i] = in >> i & 1;
			m->memory.write(a0, pins, 15 * 4);
			result = pins[15];
			break;
		}
		case NR_FRAM_READ:
			if (a1 > fram_size() || !m->memory.write(a0, fram(), a1)) { result = -14; break; }
			m_fram_reads += a1;
			break;
		case NR_FRAM_WRITE:
			m_board->fram()[((a0 & 255) << 8 | (a1 & 255)) & (fram_size() - 1)] = uint8_t(a2);
			m_fram_writes++;
			break;
		}
		return true;
	}

	void after_ioctl(uint32_t req, uint32_t arg) override
	{
		uint32_t f[7] = {}, fb = 0;
		if (req == 0xc01c64ae && m->memory.read(arg, f, sizeof(f))) m_pictures[f[0]] = { f[6], f[1], f[2], f[3], f[4] }; // ADDFB
		else if (req == 0xc06864a2 && m->memory.read32(arg + 16, fb)) show(fb); // SETCRTC
		else if (req == 0xc01864b0 && m->memory.read32(arg + 4, fb)) show(fb);  // PAGE_FLIP
	}

	bool press(int no, bool closed) override       // a WPC switch: 11-88, 1-8 the coin door, 111-118 the flippers'
	{
		uint8_t *byte = no >= 111 && no <= 118 ? &m_system[1] : no >= 1 && no <= 8 ? &m_system[0] : no >= 11 && no <= 88 ? &m_matrix[no / 10 - 1] : nullptr;
		if (!byte || no % 10 < 1 || no % 10 > 8) return true;
		if (m_changed[no]) return false;
		m_changed[no] = true;
		const uint8_t bit = uint8_t(1 << (no % 10 - 1));
		*byte = uint8_t(closed ? *byte | bit : *byte & ~bit);
		return true;
	}

private:
	static constexpr uint32_t SPI = 0x10000000, GPIO = 0x10001000; // where the model is told its pages are
	static constexpr uint32_t GPIO_BANKS[4] = { 0x44e07000, 0x4804c000, 0x481ac000, 0x481ae000 };
	void set(uint32_t at, uint32_t v) { m_board->mmio(at, 4, true, v); }
	uint32_t get(uint32_t at) { uint32_t v = 0; m_board->mmio(at, 4, false, v); return v; }

	uint8_t cabinet(int n)                         // its input byte n: pin 69 or 68 low puts it on the bus, pins 22, 23, 26, 27, 44-47
	{
		m_cabinet_reads++;
		set(GPIO + 2 * 4096 + 0x13c, n ? 1u << 5 : 1u << 4);
		const uint32_t low = get(GPIO + 0x138), high = get(GPIO + 4096 + 0x138);
		return uint8_t((low >> 22 & 3) | (low >> 26 & 3) << 2 | (high >> 12 & 15) << 4);
	}
	void watch()
	{
		cgc_native_block &b = m->block;
		const uint32_t head = b.watch_head.load(std::memory_order_relaxed);
		if (m->memory.read(m_emuio, b.watch[head % b.WATCHES], b.WATCH_SIZE)) b.watch_head.store(head + 1, std::memory_order_release);
	}
	void show(uint32_t fb)
	{
		cgc_native_block &b = m->block;
		const auto i = m_pictures.find(fb);
		if (i == m_pictures.end()) return;
		const picture &p = i->second;
		b.picture_seq.fetch_add(1, std::memory_order_relaxed);
		std::atomic_thread_fence(std::memory_order_release);
		b.picture = { p.handle, p.width, p.height, p.pitch, p.bpp };
		b.picture_seq.fetch_add(1, std::memory_order_release);
		b.pictures.fetch_add(1, std::memory_order_release);
	}

	struct picture { uint32_t handle, width, height, pitch, bpp; };
	cgc_run *m = nullptr;
	string m_path = "/home/debian/emumm/emumm";
	cgc_wpc_build m_build;
	std::unique_ptr<cgc_wpc> m_board;
	uint32_t m_emuio = 0;
	std::map<uint32_t, picture> m_pictures;
	uint8_t m_matrix[8] = {}, m_system[2] = {};
	bool m_own_switches = false, m_changed[128] = {};
	uint64_t m_cabinet_reads = 0, m_fram_reads = 0, m_fram_writes = 0;
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_wpc_remake(const std::vector<string> &options) { return std::make_unique<wpc_remake>(options); }
