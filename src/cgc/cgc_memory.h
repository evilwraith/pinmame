// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem, native form - the game's memory as the board model reads it
//
// The program runs as a process of its own (cgc_run.cpp), so this stands in for VPMU's guest address
// space: the class cgc_devices.cpp is written against, with the same members. A guest address is an
// address in that process. The PRU's memory is a descriptor both processes map, so host() gives a plain
// pointer into it; any other range is copied out (process_vm_readv) and, when it was asked for writing,
// copied back by flush(), which the caller runs before it lets the game's call return.

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <list>
#include <string>
#include <vector>

#include <sys/types.h>
#include <sys/uio.h>

class cgc_memory
{
public:
	void attach(pid_t pid) { m_pid = pid; }
	// [addr, addr + size) of the game is `base` here
	void share(uint32_t addr, uint8_t *base, uint32_t size) { m_shared_addr = addr; m_shared = base; m_shared_size = size; }
	bool shared() const { return m_shared != nullptr; }

	uint8_t *host(uint32_t addr, uint32_t len, bool for_write = true)
	{
		if (uint8_t *p = in_shared(addr, len)) return p;
		m_bounce.push_back({ addr, for_write, std::vector<uint8_t>(len) });
		if (peek(addr, m_bounce.back().data.data(), len)) return m_bounce.back().data.data();
		m_bounce.pop_back();
		return nullptr;
	}
	void flush()
	{
		for (const bounce &b : m_bounce) if (b.for_write) poke(b.addr, b.data.data(), uint32_t(b.data.size()));
		m_bounce.clear();
	}

	bool read(uint32_t addr, void *dst, uint32_t len)
	{
		if (const uint8_t *p = in_shared(addr, len)) { std::memcpy(dst, p, len); return true; }
		return peek(addr, dst, len);
	}
	bool write(uint32_t addr, const void *src, uint32_t len)
	{
		if (uint8_t *p = in_shared(addr, len)) { std::memcpy(p, src, len); return true; }
		return poke(addr, src, len);
	}
	bool read32(uint32_t addr, uint32_t &value) { return read(addr, &value, 4); }
	bool write32(uint32_t addr, uint32_t value) { return write(addr, &value, 4); }
	bool write64(uint32_t addr, uint64_t value) { return write(addr, &value, 8); }
	// A NUL-terminated string of at most `limit` bytes; it may end just before memory that is not there
	bool read_string(uint32_t addr, std::string &out, size_t limit = 4096)
	{
		out.clear();
		while (out.size() < limit) {
			char chunk[256];
			const uint32_t to_page = 4096 - (addr & 4095), n = to_page < sizeof(chunk) ? to_page : uint32_t(sizeof(chunk));
			if (!read(addr, chunk, n)) return false;
			for (uint32_t i = 0; i < n && out.size() < limit; i++) { if (!chunk[i]) return true; out.push_back(chunk[i]); }
			addr += n;
		}
		return true;
	}

private:
	struct bounce { uint32_t addr; bool for_write; std::vector<uint8_t> data; };
	std::list<bounce> m_bounce;
	pid_t m_pid = 0;
	uint32_t m_shared_addr = 0, m_shared_size = 0;
	uint8_t *m_shared = nullptr;

	uint8_t *in_shared(uint32_t addr, uint32_t len) const
	{
		return m_shared && addr >= m_shared_addr && uint64_t(addr) + len <= uint64_t(m_shared_addr) + m_shared_size ? m_shared + (addr - m_shared_addr) : nullptr;
	}
	bool peek(uint32_t addr, void *dst, uint32_t len) const
	{
		iovec l { dst, len }, r { reinterpret_cast<void *>(uintptr_t(addr)), len };
		return !len || process_vm_readv(m_pid, &l, 1, &r, 1, 0) == ssize_t(len);
	}
	bool poke(uint32_t addr, const void *src, uint32_t len) const
	{
		iovec l { const_cast<void *>(src), len }, r { reinterpret_cast<void *>(uintptr_t(addr)), len };
		return !len || process_vm_writev(m_pid, &l, 1, &r, 1, 0) == ssize_t(len);
	}
};
