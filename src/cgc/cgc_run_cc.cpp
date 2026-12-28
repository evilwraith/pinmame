// license:BSD-3-Clause

/* cgc-run's Cactus Canyon: Chicago Gaming's engine Z5, `pin`, with VPMU's model of its board (cgc_cc.h) unedited.

   As with the WPC remakes (cgc_run_wpc.cpp), the program works its board by registers it maps from /dev/mem, in a
   few functions which are system calls in the copy that runs:
   - z5_spi_packet_xfer: 24 bytes to and from the controller board's PIC, once a millisecond
   - z5_gpio_xfer: the cabinet's two bytes of lamps and two of switches
   - z5_fram_powerup, z5_fram_write and z5_fram_load: the FRAM
   1.1.7 has no symbols: its functions are known by their addresses and their first instructions.
   The Saloon kit's board is a device it opens, /dev/hidraw0, which the model answers.

   What the driver makes of the outputs is a history of 32 packets, so each packet goes to the library with the
   cabinet's lamps and the J8 LED as they were with it, and a second board there keeps the histories. */

#include "cgc_cc_board.h"
#include "cgc_program.h"
#include "cgc_run.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

#include <fcntl.h>
#include <sys/mman.h>

using std::string;

namespace {

enum : uint32_t { NR_PACKET = 0x400, NR_CABINET, NR_FRAM_READ, NR_FRAM_WRITE };

// ARM code. mov ip,r7; movw r7,#nr; svc 0; mov r7,ip
std::vector<uint32_t> arm(std::vector<uint32_t> before, uint32_t nr, const std::vector<uint32_t> &after)
{
	for (const uint32_t w : { 0xe1a0c007u, 0xe3007000u | nr, 0xef000000u, 0xe1a0700cu }) before.push_back(w);
	before.insert(before.end(), after.begin(), after.end());
	return before;
}
constexpr uint32_t BX_LR = 0xe12fff1e;
// Thumb: the same
std::vector<uint16_t> thumb(std::vector<uint16_t> before, uint32_t nr, const std::vector<uint16_t> &after)
{
	for (const uint32_t w : { 0x46bcu, 0xf240u, 0x0700u | (nr >> 8 & 7) << 12 | (nr & 255), 0xdf00u, 0x4667u }) before.push_back(uint16_t(w));
	before.insert(before.end(), after.begin(), after.end());
	return before;
}

class cactus_canyon : public cgc_game
{
public:
	explicit cactus_canyon(const std::vector<string> &options)
	{
		for (const string &o : options) {
			const string key = o.substr(0, o.find('=')), value = o.find('=') == string::npos ? "" : o.substr(o.find('=') + 1);
			if (key == "program") m_path = value;
			else if (key == "block") m_alone = false;
		}
	}
	const char *program() const override { return m_path.c_str(); }
	const char *title() const override { return "Cactus Canyon"; }
	// as VPMU: cd to the program's folder, LD_LIBRARY_PATH=./lib. SDL's sound goes to OSS (/dev/dsp)
	std::vector<string> environment() const override { return { "HOME=/root", "LD_LIBRARY_PATH=./lib:", "SDL_AUDIODRIVER=dsp" }; }
	uint32_t fram_size() const override { return cgc_cc::FRAM_SIZE; }
	std::vector<uint32_t> calls() const override { return { NR_PACKET, NR_CABINET, NR_FRAM_READ, NR_FRAM_WRITE }; }
	bool data_folders() const override { return true; }

	bool change(std::vector<uint8_t> &file, string &error) override
	{
		arm_program p(file);
		error = "the program's board functions are not the ones looked for";
		if (!p.address("z5_spi_packet_xfer") ? !change_117(p) : !change_115(p)) return false;
		error.clear();
		return true;
	}

	void start(cgc_run &run) override
	{
		m = &run;
		cgc_native_block &b = run.block;
		const uint32_t reset_done = 1;
		std::memcpy(physical(0x48030000) + 0x114, &reset_done, 4); // McSPI0's SYSSTATUS
		m_board = std::make_unique<cgc_cc_board>([](const string &line) { say("%s", line.c_str()); },
			[this](uint32_t at, void *dst, uint32_t size) { return m->memory.read(at, dst, size); },
			[this](uint32_t at, const void *src, uint32_t size) { return m->memory.write(at, src, size); });
		m_board->power_up();
		if (b.fram_valid) std::memcpy(m_board->fram().data(), b.fram, fram_size());
		run.devices.set_title(m_board.get());
		if (m_alone) for (const int n : { 3, 32, 38, 53, 79 }) b.contacts[n] = 1; // the coin door shut, the trough full, the other optos' beams clear
		switches();
		m_null = open("/dev/null", O_RDWR | O_CLOEXEC);
		void *const at = mmap(nullptr, cgc_native_block::DUMB_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, run.dumb, 0);
		m_dumb = at == MAP_FAILED ? nullptr : static_cast<uint8_t *>(at);
	}
	int device(const string &, cgc_devices::kind kind) override { return kind == cgc_devices::kind::title ? m_null : -1; }
	const uint8_t *fram() override { return m_board->fram().data(); }
	string summary() const override
	{
		return m_board->summary() + "\ncc: FRAM: " + std::to_string(m_fram_reads) + " bytes read, " + std::to_string(m_fram_writes) + " written; "
			+ std::to_string(m_shows) + " pictures shown, " + std::to_string(m->block.pictures.load()) + " new";
	}

	bool call(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2, uint64_t now, int64_t &result, bool &packet, string &why) override
	{
		(void)why;
		result = 0;
		cgc_native_block &b = m->block;
		switch (nr) {
		case NR_PACKET: {
			uint8_t tx[cgc_cc::PIC_PACKET], rx[cgc_cc::PIC_PACKET], aux = 0;
			if (a0 != sizeof(tx) || !m->memory.read(a1, tx, a0)) { result = -14; break; }
			std::fill(std::begin(m_changed), std::end(m_changed), false);
			m->presses(now);
			switches();
			if (m_aux && m->memory.read(m_aux, &aux, 1)) m_board->aux(aux);
			m_board->packet(tx, rx, a0);
			m->memory.write(a2, rx, a0);
			publish(tx, aux);
			if (b.status.load(std::memory_order_relaxed) == b.STARTING) { say("start: the program's first packet to its controller board"); b.status.store(b.RUNNING, std::memory_order_release); }
			packet = true;
			break;
		}
		case NR_CABINET: {
			uint8_t in[2], out[2] = {};
			if (!m->memory.read(a1, out, 2)) { result = -14; break; }
			m_board->cabinet_out(out);
			m_board->cabinet_in(in);
			m->memory.write(a0, in, 2);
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

	bool press(int no, bool closed) override       // the program's own number, 0-91
	{
		if (no < 0 || no >= cgc_cc::SWITCHES) return true;
		if (m_changed[no]) return false;
		m_changed[no] = true;
		m->block.contacts[no] = closed ? 1 : 0;
		return true;
	}

private:
	/* 1.1.7, at its link addresses */
	bool change_117(arm_program &p)
	{
		m_aux = 0x2908a8;                      // what z5_gpio_set_aux_J8 was last given
		return p.replace(0x963e4, { 0xe92d4070, 0xe1a06000, 0xe24dd008, 0xe30e0360, 0xe3400016 }, arm({}, NR_PACKET, { BX_LR }))  // (n, tx, rx)
			&& p.replace(0x88118, { 0xe92d4ff0, 0xe24dd05c, 0xe59f228c, 0xe3a03000, 0xe58d0008 }, arm({}, NR_CABINET, { BX_LR })) // (in, out)
			&& p.replace(0x878f0, { 0xe92d4070, 0xe1a06000, 0xe3a00001, 0xe1a05001, 0xe1a04002 }, arm({}, NR_FRAM_WRITE, { BX_LR })) // (high, low, value)
			&& p.replace(0x87a90, { 0xe92d4070, 0xe1a04000, 0xe3a00001, 0xe1a05001, 0xeb0000c6 }, arm({}, NR_FRAM_READ, { BX_LR }))  // (buffer, size)
			// z5_fram_powerup reads r4 to r5 = r4 + 0x2000: mov r0,r4; mov r1,#0x2000; ...; mov r4,r5; b past the loop
			&& p.replace(0x87780, { 0xe3a00001, 0xeb00018d, 0xe3a00c1b, 0xe34000b7, 0xeb0038c9, 0xeb00395a, 0xe3a00003, 0xeb00397a },
				arm({ 0xe1a00004, 0xe3a01a02 }, NR_FRAM_READ, { 0xe1a04005, 0xea000000 | ((0x877cc - (0x8779c + 8)) / 4) }));
	}
	/* 1.15, by its symbols: Thumb code, and the FRAM's bytes are read and written inside two functions */
	bool change_115(arm_program &p)
	{
		constexpr int X = arm_program::WILD;
		m_aux = 0x245198;
		return p.change("z5_spi_packet_xfer", 0x40, 0, { 0xb570, 0x4606, 0xf24e, 0x3060, 0xf2c0, 0x0016 }, thumb({}, NR_PACKET, { 0x4770 }))   // (n, tx, rx)
			&& p.change("z5_gpio_xfer", 0x5dc, 0, { 0x4bd4, 0xe92d, 0x0ff0, 0xb0a4, 0x4cd3, 0x4ad4 }, thumb({}, NR_CABINET, { 0x4770 }))   // (in, out)
			// ldr r4,=the copy; mov r0,r4; mov r1,#0x2000; ...; add r4,#0x2000, where its loop leaves r4
			&& p.change("z5_fram_powerup", 0x84, 0x18, { 0x2001, X, X, 0xf44f, 0x50d8, 0xf2c0, 0x00b7, 0x4c15, X, X, X, X, 0x2003, X, X, 0x2000, X, X, 0x2000, X, X,
				0xf504, 0x5500, 0x2000, X, X, 0xf804, 0x0b01, 0x42ac, 0xd1f8, X, X, X, X },
				thumb({ 0x4c18, 0x4620, 0xf44f, 0x5100 }, NR_FRAM_READ, { 0xf504, 0x5400 }))
			// lsrs r0,r6,#8; uxtb r1,r6; mov r2,r9
			&& p.change("z5_fram_gameloop", 0x144, 0x9c, { X, X, 0xf44f, 0x50d8, 0xf2c0, 0x00b7, X, X, X, X, 0x2006, X, X, X, X, X, X, 0x2002, X, X, 0x0a30, X, X, 0xb2f0, X, X, 0x4648, X, X, X, X, X, X },
				thumb({ 0x0a30, 0xb2f1, 0x464a }, NR_FRAM_WRITE, {}));
	}

	void switches() { for (int n = 0; n < cgc_cc::SWITCHES; n++) m_board->set_switch(n, m->block.contacts[n].load(std::memory_order_relaxed) != 0); }
	void publish(const uint8_t *tx, uint8_t aux)
	{
		cgc_native_block &b = m->block;
		static_assert(cgc_cc::PIC_PACKET + 3 == cgc_native_block::WATCH_SIZE);
		const uint32_t head = b.watch_head.load(std::memory_order_relaxed);
		uint8_t *const to = b.watch[head % b.WATCHES];
		std::memcpy(to, tx, cgc_cc::PIC_PACKET);
		std::memcpy(to + cgc_cc::PIC_PACKET, m_board->cabinet_outputs(), 2);
		to[cgc_cc::PIC_PACKET + 2] = aux;
		b.watch_head.store(head + 1, std::memory_order_release);
		const cgc_cc::saloon_state &s = m_board->saloon();
		b.saloon[0] = s.present ? 1 : 0;
		b.saloon[1] = s.position;
		b.saloon[2] = s.status;
		b.saloon[3] = s.command;
		for (int i = 0; i < cgc_cc::SALOON_LAMPS; i++) b.saloon[4 + i] = s.lamps[i];
		if (tx[17] || tx[20]) for (int i = 0; i < cgc_cc::RGB_CHANNELS; i++) b.rgb[i].store(m_board->rgb(i), std::memory_order_relaxed);
		if (tx[15]) {
			b.command[tx[15]].store(int16_t(m_board->command_arg(tx[15]) + 1), std::memory_order_relaxed);
			for (int i = 0; i < 3; i++) b.j118[i] = m_board->j118(i);
		}
	}
	/* The program draws its next picture into the buffer on show, so the dots' rows are copied as it shows it, into
	   a buffer the program does not have, and only when they are not the ones before: the library finds it there as
	   it finds a remake's */
	void show(uint32_t fb)
	{
		constexpr uint32_t TOP = 150, ROWS = 320, FIRST = 60, COPIES = 3;
		cgc_native_block &b = m->block;
		const auto i = m_pictures.find(fb);
		if (i == m_pictures.end() || !m_dumb) return;
		const picture &p = i->second;
		const size_t from = size_t(p.pitch) * TOP, bytes = size_t(p.pitch) * ROWS;
		m_shows++;
		if (p.height < TOP + ROWS || p.handle >= FIRST || from + bytes > (1u << 24)) return;
		const uint8_t *const is = m_dumb + (size_t(p.handle) << 24) + from;
		if (m_shown && std::memcmp(m_dumb + (size_t(m_shown) << 24) + from, is, bytes) == 0) return;
		const uint32_t to = FIRST + b.pictures.load(std::memory_order_relaxed) % COPIES;
		std::memcpy(m_dumb + (size_t(to) << 24) + from, is, bytes);
		m_shown = to;
		b.picture_seq.fetch_add(1, std::memory_order_relaxed);
		std::atomic_thread_fence(std::memory_order_release);
		b.picture = { to, p.width, p.height, p.pitch, p.bpp };
		b.picture_seq.fetch_add(1, std::memory_order_release);
		b.pictures.fetch_add(1, std::memory_order_release);
	}

	struct picture { uint32_t handle, width, height, pitch, bpp; };
	cgc_run *m = nullptr;
	string m_path = "/home/debian/pin/pin";
	std::unique_ptr<cgc_cc_board> m_board;
	std::map<uint32_t, picture> m_pictures;
	uint8_t *m_dumb = nullptr;
	uint32_t m_shown = 0, m_aux = 0;
	int m_null = -1;
	bool m_alone = true, m_changed[cgc_cc::SWITCHES] = {};
	uint64_t m_fram_reads = 0, m_fram_writes = 0, m_shows = 0;
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_cactus_canyon(const std::vector<string> &options) { return std::make_unique<cactus_canyon>(options); }
