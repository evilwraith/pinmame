// license:BSD-3-Clause

/* cgc-run's Pulp Fiction. Its copy of `pin` gets two changes, because two things it does cannot be seen from
   outside:
   - it hands the PRU a transfer by setting a bit in shared memory and spins until the PRU clears it. The
     spin becomes one system call (a number ARM Linux does not use), which this process answers when the
     board model has done the transfer.
   - it reads the cabinet's 2x8 switch matrix by driving GPIO pins and reading others. The function becomes
     a read of the sixteen switches as this process keeps them in the GPIO page. */

#include "cgc_run.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <sys/mman.h>

using std::string;

namespace {

constexpr uint32_t NR_TRANSFER = 223;              // no ARM system call
constexpr uint32_t PRUSS_SIZE = 0x80000, MAILBOX = 0x2000;
constexpr uint32_t GPIO0 = 0x44e07000, CABINET = 0xf00;

// The one place a pattern is at, or npos
size_t find_once(const std::vector<uint8_t> &data, const std::vector<uint8_t> &what)
{
	const auto a = std::search(data.begin(), data.end(), what.begin(), what.end());
	if (a == data.end() || std::search(a + 1, data.end(), what.begin(), what.end()) != data.end()) return string::npos;
	return size_t(a - data.begin());
}

// The same for code that a release was compiled to in one of two ways: only a scratch register differs
size_t find_once(const std::vector<uint8_t> &data, const std::vector<uint8_t> &what, const std::vector<uint8_t> &or_what)
{
	const size_t a = find_once(data, what), b = find_once(data, or_what);
	return a == string::npos ? b : b == string::npos ? a : string::npos;
}

bool patch(std::vector<uint8_t> &pin, const pf_program &p, string &error)
{
	// str r2,[r4]; b; subs r3,#1; beq; ldr r1,[r4]; lsls r1,r1,#1 (1.04: r2,r1,#1); bpl: go, then wait for bit 30
	const size_t wait = find_once(pin, { 0x22,0x60, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x21,0x68, 0x49,0x00, 0xfa,0xd5 },
		{ 0x22,0x60, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x21,0x68, 0x4a,0x00, 0xfa,0xd5 });
	// movw/movt r3,#100000; mov r1,r0; b; subs; beq; ldr r4,[r1]; lsls; bpl: a packet's answer is collected (two routines
	// have it), which another routine has sent off
	const std::vector<uint8_t> collect = { 0x48,0xf2,0xa0,0x63, 0xc0,0xf2,0x01,0x03, 0x01,0x46, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x0c,0x68, 0x62,0x00, 0xfa,0xd5 };
	size_t collects = 0;
	// mov r1,r0; mov ip,r7; movs r7,#223; svc 0; mov r7,ip; six nops
	const uint8_t take[] = { 0x01,0x46, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf };
	static_assert(sizeof(take) == 22);
	for (auto i = pin.begin(); (i = std::search(i, pin.end(), collect.begin(), collect.end())) != pin.end(); collects++) i = std::copy(std::begin(take), std::end(take), i);
	// the matrix read's first instructions after its literal load
	const size_t matrix = find_once(pin, { 0x2d,0xe9,0xf0,0x0f, 0xa2,0xb0, 0x19,0x7c });
	// str r6,[r0] (1.04: r7, and the word is read through r4, which is r0); movw/movt r3,#100000; b; subs; beq; ldr;
	// lsls; bpl: the firmware version, asked once at power-up
	const size_t version = find_once(pin, { 0x06,0x60, 0x48,0xf2,0xa0,0x63, 0xc0,0xf2,0x01,0x03, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x02,0x68, 0x52,0x00, 0xfa,0xd5 },
		{ 0x07,0x60, 0x48,0xf2,0xa0,0x63, 0xc0,0xf2,0x01,0x03, 0x01,0xe0, 0x01,0x3b, 0x02,0xd0, 0x22,0x68, 0x50,0x00, 0xfa,0xd5 });
	if (wait == string::npos || version == string::npos || collects != 2 || matrix == string::npos || matrix < 2) { error = "the program's board transfer or cabinet switch code is not where it is looked for"; return false; }
	// str r2,[r4]; mov ip,r7; movs r7,#223; svc 0; mov r7,ip; nop; nop
	const uint8_t call[] = { 0x22,0x60, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x00,0xbf, 0x00,0xbf };
	std::copy(std::begin(call), std::end(call), pin.begin() + long(wait));
	// the same, with r0 kept: str r6 or r7,[r0], as it was; push {r0}; ...; pop {r0}
	const uint8_t ask[] = { pin[version],0x60, 0x01,0xb4, 0xbc,0x46, uint8_t(NR_TRANSFER),0x27, 0x00,0xdf, 0x67,0x46, 0x01,0xbc, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf, 0x00,0xbf };
	std::copy(std::begin(ask), std::end(ask), pin.begin() + long(version));
	// movw/movt ip,#gpio_banks; ldr.w ip,[ip]; ldrh.w ip,[ip,#CABINET]; strh.w ip,[r0]; bx lr
	const auto mov = [](bool top, uint32_t v) {
		const uint16_t a = uint16_t((top ? 0xf2c0 : 0xf240) | ((v >> 11 & 1) << 10) | (v >> 12 & 15)), b = uint16_t(((v >> 8 & 7) << 12) | (12 << 8) | (v & 255));
		return std::pair<uint16_t, uint16_t>(a, b);
	};
	const auto lo = mov(false, p.gpio_banks & 0xffff), hi = mov(true, p.gpio_banks >> 16);
	const uint16_t stub[] = { lo.first, lo.second, hi.first, hi.second, 0xf8dc, 0xc000, 0xf8bc, uint16_t(0xc000 | CABINET), 0xf8a0, 0xc000, 0x4770 };
	std::memcpy(pin.data() + matrix - 2, stub, sizeof(stub));
	return true;
}

// Where the program has the PRU's memory: the mapping of ours that `inside` is in
uint32_t mapping_of(pid_t pid, uint32_t inside)
{
	FILE *f = std::fopen(("/proc/" + std::to_string(pid) + "/maps").c_str(), "r");
	char line[512];
	uint32_t found = 0;
	while (f && !found && std::fgets(line, sizeof(line), f)) {
		unsigned long from = 0, to = 0, offset = 0;
		if (std::sscanf(line, "%lx-%lx %*s %lx", &from, &to, &offset) == 3 && inside >= from && inside < to && std::strstr(line, "memfd:pruss")) found = uint32_t(from - offset);
	}
	if (f) std::fclose(f);
	return found;
}

class pulp_fiction : public cgc_game
{
public:
	explicit pulp_fiction(const std::vector<string> &options)
	{
		for (const string &o : options) if (o == "models=all") m_all_models = true;
	}
	const char *program() const override { return "/home/ubuntu/pin/pin"; }
	std::vector<string> environment() const override { return { "HOME=/home/ubuntu", "SDL_AUDIODRIVER=dsp" }; }
	uint32_t fram_size() const override { return 8192; }
	std::vector<uint32_t> calls() const override { return { NR_TRANSFER }; }
	const char *title() const override { return m_title.c_str(); }
	bool change(std::vector<uint8_t> &pin, string &error) override
	{
		m_crc = pf_crc32(pin.data(), pin.size());
		m_program = pf_program_for(m_crc);
		if (!m_program) { error = "the game program is not a Pulp Fiction release this knows"; return false; }
		m_title = string("Pulp Fiction ") + m_program->version;
		return patch(pin, *m_program, error);
	}
	void stage(const std::function<void (const string &, const string &)> &put) const override
	{
		const string maps = "/sys/class/uio/uio0/maps/";
		put(maps + "map0/addr", "0x4a300000\n");
		put(maps + "map0/size", "0x80000\n");
		put(maps + "map1/addr", "0x9c940000\n");
		put(maps + "map1/size", "0x40000\n");
		put("/sys/class/uio/uio0/name", "pruss_evt0\n");
	}

	void start(cgc_run &run) override
	{
		m = &run;
		cgc_native_block &b = run.block;
		b.program_crc = m_crc;
		m_pruss_fd = memory_file("pruss", PRUSS_SIZE);
		m_pruss = static_cast<uint8_t *>(mmap(nullptr, PRUSS_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, m_pruss_fd, 0));
		m_gpio = physical(GPIO0);
		if (m_pruss == MAP_FAILED) { std::perror("mmap"); std::exit(1); }
		const uint32_t pruss_v2 = 0x4e82a900; // the interrupt controller's revision: an AM335x's PRUSS
		std::memcpy(m_pruss + 0x20000, &pruss_v2, 4);
		m_mailbox = m_pruss + MAILBOX;
		run.devices.pf_set_program(*m_program);
		run.devices.pf_set_models(true, m_all_models, m_all_models);
		if (b.fram_valid) std::memcpy(run.devices.pf_fram().data(), b.fram, fram_size());
		for (const int i : { 0, 5, 6, 7, 8, 9, 10, 28, 32, 33, 34, 35, 67 }) run.devices.pf_set_switch_index(i, true); // empty, the door shut (VPMU's pf_rest)
		if (m_all_models) run.devices.pf_set_trough(4);
		cabinet();
		publish(0);
	}
	int device(const string &, cgc_devices::kind kind) override { return kind == cgc_devices::kind::uio ? m_pruss_fd : -1; }
	const uint8_t *fram() override { return m->devices.pf_fram().data(); }
	string summary() const override { return m->devices.pf_summary(); }
	string switch_name(int index) const override { return m->devices.pf_switch_name(index); }

	bool call(uint32_t, uint32_t, uint32_t, uint32_t, uint64_t now, int64_t &result, bool &packet, string &why) override
	{
		cgc_native_block &b = m->block;
		uint32_t base = 0, word = 0;
		if (!m->memory.shared() && m->memory.read32(m_program->pru_base, base) && base) {
			const uint32_t map = mapping_of(m->game, base);
			say("start: the program's first transfer; the PRU's memory is at 0x%08x, the mailbox 0x%x into it", map, base + MAILBOX - map);
			if (!map) { why = "the PRU's memory is not where the program has it"; return false; }
			m->memory.share(map, m_pruss, PRUSS_SIZE);
			m_mailbox = m_pruss + (base + MAILBOX - map);
			b.status.store(b.RUNNING, std::memory_order_release);
		}
		std::memcpy(&word, m_mailbox, 4);
		packet = (word & 0xffff) == 41;
		if (packet) {
			// the host's switch changes, at most one a switch for a packet: the program sees both edges of a tap
			std::fill(std::begin(m_changed), std::end(m_changed), false);
			m_cabinet_changed = false;
			uint32_t tail = b.sw_tail.load(std::memory_order_relaxed);
			while (tail != b.sw_head.load(std::memory_order_acquire) && press(b.sw_ring[tail % b.SWITCH_RING] & 0xff, (b.sw_ring[tail % b.SWITCH_RING] >> 8) != 0)) tail++;
			b.sw_tail.store(tail, std::memory_order_release);
			m->presses(now);
			if (m_cabinet_changed) cabinet();
		}
		m->devices.pf_poll(now);
		m_now = now;
		m_packet = packet;
		result = 0;
		return true;
	}
	void after_call() override { if (m_packet) publish(m_now); }
	bool press(int index, bool closed) override
	{
		if (index < 0 || index >= 80) return true;
		if (m_changed[index]) return false;
		m_changed[index] = m->devices.pf_switch_index_closed(index) != closed;
		m->devices.pf_set_switch_index(index, closed);
		m_cabinet_changed |= index >= 64;
		return true;
	}

private:
	void cabinet()                            // as the matrix function leaves them: 0 is closed
	{
		uint16_t v = 0xffff;
		for (int i = 0; i < 16; i++) if (m->devices.pf_switch_index_closed(64 + i)) v = uint16_t(v & ~(1u << i));
		std::memcpy(m_gpio + CABINET, &v, 2);
	}
	void publish(uint64_t at)
	{
		cgc_native_block &b = m->block;
		const cgc_devices &devices = m->devices;
		uint8_t image[39];
		for (int n = 0; n < 39; n++) {
			const uint8_t is = devices.pf_outputs()[n];
			image[n] = is;
			for (int k = 0; k < 8; k++) {
				uint64_t &on = m_came_on[8 * n + k];
				if (is & ~m_raw[n] & (1 << k)) on = at + 1;
				else if (!(is & (1 << k)) && on && at < on + b.HOLD) image[n] |= uint8_t(1 << k);
			}
			m_raw[n] = is;
		}
		b.out_seq.fetch_add(1, std::memory_order_relaxed);
		std::atomic_thread_fence(std::memory_order_release);
		std::memcpy(b.image, image, 39);
		std::memcpy(b.bbox, devices.pf_bbox(), 3);
		for (int n = 0; n < 5; n++) std::memcpy(b.pwm + 16 * n, devices.pf_pwm(n), 16);
		for (uint32_t n = 0; n < b.LEVELS; n++) b.levels[n] = devices.pf_lamp_level(int(n));
		for (int d = 1; d <= 5; d++) std::memcpy(b.digits[d], devices.pf_digits(d), 28);
		for (int n = 0; n < 80; n++) b.closed[n] = devices.pf_switch_index_closed(n) ? 1 : 0;
		b.briefcase = devices.pf_briefcase_position();
		b.out_seq.fetch_add(1, std::memory_order_release);
	}

	cgc_run *m = nullptr;
	string m_title = "Pulp Fiction ?";
	const pf_program *m_program = nullptr;
	uint32_t m_crc = 0;
	bool m_all_models = false;
	int m_pruss_fd = -1;
	uint8_t *m_pruss = nullptr, *m_gpio = nullptr;
	const uint8_t *m_mailbox = nullptr;
	uint64_t m_came_on[39 * 8] = {}, m_now = 0;
	uint8_t m_raw[39] = {};
	bool m_changed[80] = {}, m_cabinet_changed = false, m_packet = false;
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_pulp_fiction(const std::vector<string> &options) { return std::make_unique<pulp_fiction>(options); }
