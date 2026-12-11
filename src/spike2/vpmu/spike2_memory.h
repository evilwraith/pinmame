// license:BSD-3-Clause

/* PinMAME spike2 subsystem - the game's memory as VPMU's device model asks for it.

   NOT VPMU's file of this name (see UPSTREAM.md). VPMU emulates the CPU and holds the game's memory;
   here the game is a process of its own. The device model makes five calls on this class; they are
   answered from two places:
     - the program file's segments at their addresses (the "image"): the game's tables, which the model
       searches once at its start, before or while the game boots;
     - the game's process, while a call of the game's is being answered (task != 0): the call's buffers
       are read from the game and, when the model wrote into them, written back (commit()).
   Implemented in ../spike2_vpmu.cpp. */

#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

class spike2_memory
{
public:
	enum : uint8_t { PROT_READ = 1, PROT_WRITE = 2, PROT_EXEC = 4 };

	// what VPMU's device model calls
	uint8_t *host(uint32_t addr, uint32_t len, bool for_write = true);
	bool read(uint32_t addr, void *dst, uint32_t len);
	bool write(uint32_t addr, const void *src, uint32_t len);
	bool read32(uint32_t addr, uint32_t &value) { return read(addr, &value, 4); }
	bool write32(uint32_t addr, uint32_t value) { return write(addr, &value, 4); }
	bool read_string(uint32_t addr, std::string &out, size_t limit = 4096);
	template <typename F> void for_each_range(uint8_t prot, F f)
	{
		for (seg &s : image)
			if (s.flags & prot) f(s.va, uint32_t(s.bytes.size()), s.bytes.data());
	}

	// the adapter's own side
	struct seg { uint32_t va = 0; uint8_t flags = 0; std::vector<uint8_t> bytes; };
	std::vector<seg> image;       // the program file's loaded segments, their file bytes
	int task = 0;                 // the game thread whose call is being answered; 0: none
	struct lease { uint32_t addr = 0; bool for_write = false; std::vector<uint8_t> bytes; };
	std::deque<lease> leases;     // a call's buffers; a deque, so a pointer handed out stays good

	// The program file's segments. data and text: the ranges VPMU's model wants named
	bool load(const std::string &program, uint32_t &data_lo, uint32_t &data_hi, uint32_t &text_lo, uint32_t &text_hi, std::string &why);
	// After a call was answered: what the model wrote into the call's buffers goes to the game. false: a write failed
	bool commit();

private:
	uint8_t *in_image(uint32_t addr, uint32_t len);
};
