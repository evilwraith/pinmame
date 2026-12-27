// license:BSD-3-Clause

/* PinMAME Chicago Gaming subsystem - Pulp Fiction's programs, and where each keeps what the
   subsystem reads

   The controller link, the coils, the displays' font, the cabinet matrix and the names all come
   from the game program's own memory, and each software release puts them somewhere else. A
   program is known by its file's CRC-32 (its ROM_LOAD in src/wpc/cgcpf.c), so an unknown one is
   refused rather than read at the wrong places.

   1.02's addresses were found by tracing it (src/cgc/README.md). 1.04's were mapped from them: the
   tables by their contents (the switch names, the coil and lamp tests, the message words, the font
   and the matrix's pin table are the same bytes), the variables by the code that uses them, which is
   the same code in both, and by running it. */

#pragma once

#include <cstddef>
#include <cstdint>

struct pf_program
{
	const char *version;   // as the program shows it
	uint32_t crc;          // the program file's CRC-32
	uint32_t pru_base;     // the word holding the PRU memory's base: its SPI mailbox is 0x2000 into it
	uint32_t outputs;      // the 42-byte output image: 0-38 go to the controller, 39-41 the GPIO coil latch
	uint32_t font;         // the displays' font: 128 u32 by ASCII code (0x20-0x7e used)
	uint32_t switch_names; // a string pointer per switch index 0-79
	uint32_t switch_state; // a state byte per switch index 0-79; the type bytes 2000 after them
	uint32_t matrix_pins;  // the cabinet matrix's pin table: 8-byte entries {GPIO bank index, -, -, -, mask}
	uint32_t gpio_banks;   // the GPIO banks' pointers, by bank index
	uint32_t procs;        // the cooperative procs: 0x200 entries of 0x388 bytes
	uint32_t state;        // the state word: 0 starting, 1 attract mode, 2 a game, 3 the service menu,
	                       // 4 a ball search; the byte 0x28 after it is 1 while the coin door is shut
	uint32_t game_block;   // the pointer to the block a game keeps its ball, player up and score in
	uint32_t game_score;   // where in that block the player up's score is
	uint32_t players;      // the players in the game (the last game's once it is over)
	uint32_t player_score; // the first player's record's score; one record a player
	uint32_t player_size;  // a player's record's size
	uint32_t words;        // the message words, 8 bytes each
	uint32_t coil_test;    // the coil test's 31 records: {output, coil, word, word}
	uint32_t lamp_test;    // the lamp test's 197 records: {word, word, output, manual number, type, bank}
};

inline constexpr pf_program pf_programs[] = {
	// 1.02 (RV1_0_2, Aug 18 2024)
	{ "1.02", 0xe7471b43, 0x0ed580, 0x457bb8, 0x07e358, 0x0ea584, 0x456714, 0x0bcef0, 0x0ed51c, 0x466420,
	  0x4503b4, 0x4503b8, 0x1c3c, 0x456c24, 0x451c28, 0x17f8, 0x0eb9a0, 0x0a1668, 0x0a185c },
	// 1.04 (Nov 28 2026): 1.02 and Scorbit
	{ "1.04", 0xf0906d2c, 0x0f7c50, 0x4612c0, 0x085bb0, 0x0f4bd0, 0x46131c, 0x0c752c, 0x0f7bec, 0x470be8,
	  0x45ab18, 0x45ab1c, 0x1c3c, 0x46182c, 0x45c39c, 0x1808, 0x0f5fec, 0x0ab94c, 0x0abb40 },
};

// The CRC-32 (zlib's) of a file's bytes
inline uint32_t pf_crc32(const unsigned char *p, size_t n)
{
	uint32_t c = 0xffffffffu;
	while (n--) {
		c ^= *p++;
		for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u)));
	}
	return ~c;
}

// The program a file is, or nullptr
inline const pf_program *pf_program_for(uint32_t crc)
{
	for (const pf_program &p : pf_programs)
		if (p.crc == crc) return &p;
	return nullptr;
}
