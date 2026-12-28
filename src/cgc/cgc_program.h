// license:BSD-3-Clause

/* cgc-run - a game program as a file, whose board functions are changed for the run (cgc_run_wpc.cpp, cgc_run_cc.cpp) */

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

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
					m_symbols[std::string(n, strnlen(n, names_size - name))] = { u32(k + 4) & ~1u, u32(k + 8) };
				}
			}
		}
	}
	uint32_t address(const std::string &name, uint32_t *size = nullptr) const
	{
		const auto i = m_symbols.find(name);
		if (i == m_symbols.end()) return 0;
		if (size) *size = i->second.size;
		return i->second.address;
	}
	// In function `name`, `size` bytes long, the halfwords at `at` are `old` (WILD: any; a call's target differs from
	// build to build) and become `now`, then no-operations. false: it is another program
	static constexpr int WILD = -1;
	bool change(const std::string &name, uint32_t size, uint32_t at, const std::vector<int> &old, std::vector<uint16_t> now)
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
	// The same for ARM code, by address: the words at `start` are `old` and become `now`.
	bool replace(uint32_t start, const std::vector<uint32_t> &old, const std::vector<uint32_t> &now)
	{
		const size_t file = offset(start, 4 * uint32_t(std::max(old.size(), now.size())));
		if (!file) return false;
		for (size_t i = 0; i < old.size(); i++) if (u32(file + 4 * i) != old[i]) return false;
		std::memcpy(&m[file], now.data(), 4 * now.size());
		return true;
	}

private:
	struct symbol { uint32_t address, size; };
	std::vector<uint8_t> &m;
	std::map<std::string, symbol> m_symbols;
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
