// license:BSD-3-Clause

/* PinMAME spike2 subsystem - the game program's own device tables (spike2_setup.cpp reads them).

   A SPIKE 2 game of the 2018 SDK and on carries a table of its devices: every switch, coil and LED with
   its name ("TOPPER CLOSED"), the board it is on and its place there, and the factory manual's number.
   The device model finds a mechanism's switches by these names, as VPMU's does. */

#pragma once

#include <cstdint>
#include <string>
#include <vector>

struct spike2_devtab_entry {
	std::string name;    // as the game has it, upper case in every title seen
	std::string board;   // the board's name ("Topper 1")
	uint8_t node = 0;    // the board's node address
	uint16_t place = 0;  // the input, driver or LED channel on the board
	char kind = 0;       // 's' switch, 'c' coil, 'l' LED
	uint16_t id = 0;     // the device's index in its kind's table: a switch's id
	uint16_t number = 0; // the factory manual's number; 0: none
};

// The devices of the game program at `game`. false with the reason when its tables are not found (a title
// older than this table form)
bool spike2_read_devtab(const std::string &game, std::vector<spike2_devtab_entry> &out, std::string &why);
