// license:BSD-3-Clause

/* cgc-run's Tales of the Arabian Nights: Pedretti's remake, `pp`, Chicago Gaming's engine Z5 on a Raspberry Pi 4.

   The program is a 64-bit one, so nothing in it is changed and no system call of it is stopped: its boards, its
   display and its sound are a library in its own process, which stands where SDL's would (cgc_totan_board.cpp)
   and shares the block with libpinmame by itself. Here is the stage it runs on, and its NVRAM: the files
   fram.bin (the Williams game's CMOS and the remake's settings) and BIOS.bin, which it writes by itself. */

#include "cgc_run.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>

using std::string;

// The library, as CMake built it beside this program. Global names, or link-time optimisation parts them from their users
asm(".section .rodata\n.globl cgc_totan_board_so, cgc_totan_board_so_end\n.balign 16\ncgc_totan_board_so:\n.incbin \"" CGC_TOTAN_BOARD_SO "\"\ncgc_totan_board_so_end:\n.byte 0\n.previous\n");
extern "C" const char cgc_totan_board_so[], cgc_totan_board_so_end[];

namespace {

const char *const HOME = "/home/pi/pp/", *const LIB = "/lib/aarch64-linux-gnu/";

class arabian_nights : public cgc_game
{
public:
	explicit arabian_nights(const std::vector<string> &options)
	{
		for (const string &o : options) if (o.rfind("block=", 0) == 0) m_alone = false;
	}
	const char *program() const override { return "/home/pi/pp/pp"; }
	const char *title() const override { return "Tales of the Arabian Nights"; }
	std::vector<string> environment() const override { return { "HOME=/home/pi", "LANG=C", "TZ=UTC0" }; }
	bool change(std::vector<uint8_t> &program, string &error) override
	{
		const bool ok = program.size() > 20 && std::memcmp(program.data(), "\177ELF\2", 5) == 0 && program[18] == 183; // AArch64
		if (!ok) error = "the game program is not a 64-bit ARM one";
		return ok;
	}
	uint32_t fram_size() const override { return cgc_native_block::TOTAN_NV; }
	std::vector<uint32_t> calls() const override { return {}; }
	bool own_devices() const override { return true; }
	void stage(const stage_file &put) const override
	{
		put(string(LIB) + "libSDL2-2.0.so.0", string(cgc_totan_board_so, cgc_totan_board_so_end));
		put(string(LIB) + "libscorbit_sdk.so.2", "->libSDL2-2.0.so.0");
		put(string(HOME) + "log/", "");
		put("/run/", "");
		put("/dev/shm/", "");
		if (!m_kept) return;
		const char *const fram = reinterpret_cast<const char *>(m_kept->fram);
		put(string(HOME) + "fram.bin", string(fram, cgc_native_block::TOTAN_FRAM));
		put(string(HOME) + "BIOS.bin", string(fram + cgc_native_block::TOTAN_FRAM, cgc_native_block::TOTAN_NV - cgc_native_block::TOTAN_FRAM));
	}
	void prepare(const cgc_native_block &block) override { if (block.fram_valid) m_kept = &block; }

	void start(cgc_run &run) override
	{
		m = &run;
		if (run.block.fram_valid) std::memcpy(m_nv, run.block.fram, sizeof(m_nv));
		if (m_alone) for (const int n : { 4, 24, 48, 54, 62, 79 }) run.block.fast_switch[n] = 1; // the coin door shut, the optos' beams clear but the trough's
	}
	/* The files as they are now. The program makes each anew when it writes it, so one is taken when it is whole
	   and the same at two looks, a tenth of a second apart */
	const uint8_t *fram() override
	{
		struct { const char *name; size_t at, size; } const files[] = { { "fram.bin", 0, cgc_native_block::TOTAN_FRAM }, { "BIOS.bin", cgc_native_block::TOTAN_FRAM, sizeof(m_nv) - cgc_native_block::TOTAN_FRAM } };
		for (const auto &f : files) {
			uint8_t now[sizeof(m_nv) + 1];
			FILE *const in = std::fopen(("/proc/" + std::to_string(m->game) + "/root" + HOME + f.name).c_str(), "rb");
			if (!in) continue;
			const size_t n = std::fread(now, 1, f.size + 1, in);
			std::fclose(in);
			if (n != f.size) continue;
			if (std::memcmp(now, m_look + f.at, n) == 0) std::memcpy(m_nv + f.at, now, n);
			std::memcpy(m_look + f.at, now, n);
		}
		return m_nv;
	}
	bool fram_ready() const override { return std::any_of(m_nv, m_nv + sizeof(m_nv), [](uint8_t v) { return v != 0; }); }
	bool call(uint32_t, uint32_t, uint32_t, uint32_t, uint64_t, int64_t &, bool &, string &) override { return true; }
	bool press(int no, bool closed) override       // the board's own number, 0-127
	{
		if (no < 0 || no >= int(cgc_native_block::FAST_SWITCHES)) return true;
		std::atomic<uint32_t> &s = m->block.fast_switch[no];
		const uint32_t was = s.load();
		if ((was & 1) != (closed ? 1u : 0u)) s.store((was + 2) ^ 1);
		return true;
	}
	string summary() const override { return "totan: " + std::to_string(m->block.packets.load()) + " packets to its controller board, " + std::to_string(m->block.pictures.load()) + " pictures"; }

private:
	cgc_run *m = nullptr;
	const cgc_native_block *m_kept = nullptr;
	bool m_alone = true;
	uint8_t m_nv[cgc_native_block::TOTAN_NV] = {}, m_look[cgc_native_block::TOTAN_NV] = {};
};

} // anonymous namespace

std::unique_ptr<cgc_game> make_arabian_nights(const std::vector<string> &options) { return std::make_unique<arabian_nights>(options); }
