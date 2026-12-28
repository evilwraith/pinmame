// license:BSD-3-Clause

/* Cactus Canyon's board, VPMU's model of it (cgc_cc.h, unedited), driven a function at a time.

   VPMU's emulator hands the model each load and store the program makes on the board's registers. Here the program's
   board functions are system calls (cgc_run_cc.cpp), and these do to the model what the function would have done to
   the registers. The helper answers the program with one, and the library runs a second one through the same
   packets, for the outputs' histories (cgc_native.cpp). */

#pragma once

#include "cgc_cc.h"

#include <cstdint>

class cgc_cc_board : public cgc_cc
{
public:
	using cgc_cc::cgc_cc;

	void power_up()
	{
		mmio_mapped(0x48030000, SPI, 4096);
		for (uint32_t i = 0; i < 4; i++) mmio_mapped(BANKS[i], GPIO + i * 4096, 4096);
		pins(BUS_ENABLE, 2, 1);                // none of the cabinet's bytes on its bus; GPIO 7 is low: the PIC has the SPI bus
	}
	// A packet to the PIC and its answer, which may go to the same place
	void packet(const uint8_t *tx, uint8_t *rx, uint32_t size)
	{
		set(SPI + 0x134, 1);                   // the channel on: the PIC makes its answer
		for (uint32_t i = 0; i < size; i++) { set(SPI + 0x138, tx[i]); const uint8_t v = uint8_t(get(SPI + 0x13c)); if (rx) rx[i] = v; }
		set(SPI + 0x134, 0);
	}
	// The two bytes for the cabinet's lamps: a rising GPIO 66 or 67 latches each off its bus
	void cabinet_out(const uint8_t *out)
	{
		static constexpr int LATCH[2] = { 66, 67 }, BUS[8] = { 60, 50, 48, 51, 112, 115, 49, 20 };
		for (int n = 0; n < 2; n++) {
			pins(&LATCH[n], 1, 0);
			for (int i = 0; i < 8; i++) pins(&BUS[i], 1, out[n] >> i & 1);
			pins(&LATCH[n], 1, 1);
		}
	}
	// Its switches, two bytes, low where one is closed: GPIO 69 or 68 low puts each on the bus
	void cabinet_in(uint8_t *in)
	{
		for (int n = 0; n < 2; n++) {
			pins(&BUS_ENABLE[n], 1, 0);
			const uint32_t low = get(GPIO + 0x138), high = get(GPIO + 4096 + 0x138); // GPIO 22, 23, 26, 27, 44-47
			in[n] = uint8_t((low >> 22 & 3) | (low >> 26 & 3) << 2 | (high >> 12 & 15) << 4);
			pins(&BUS_ENABLE[n], 1, 1);
		}
	}
	// The connector J8: its LED's red, green and blue, and a fourth
	void aux(uint8_t bits)
	{
		static constexpr int J8[4] = { 65, 30, 31, 61 };
		for (int i = 0; i < 4; i++) pins(&J8[i], 1, bits >> i & 1);
	}

private:
	static constexpr uint32_t SPI = 0x10000000, GPIO = 0x10001000; // where the model is told its pages are
	static constexpr uint32_t BANKS[4] = { 0x44e07000, 0x4804c000, 0x481ac000, 0x481ae000 };
	static constexpr int BUS_ENABLE[2] = { 69, 68 };
	void set(uint32_t at, uint32_t v) { mmio(at, 4, true, v); }
	uint32_t get(uint32_t at) { uint32_t v = 0; mmio(at, 4, false, v); return v; }
	void pins(const int *gpio, int count, int level) { for (int i = 0; i < count; i++) set(GPIO + uint32_t(gpio[i] >> 5) * 4096 + (level ? 0x194 : 0x190), 1u << (gpio[i] & 31)); }
};
