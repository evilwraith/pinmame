// license:BSD-3-Clause
// A title's node boards, read from the title itself: the game binary declares them, and the firmware
// files beside it say what each one runs.
//
// Two tables in the game's data, found and decoded by PAD (nbdir.py, MIT), whose search this follows
// step for step so its lists can be compared with the result (spike2_replay boards):
//
//   the node directory, 16-byte records  [flags][handler, code][name cell, data][w3]
//       w3: bits 16-23 the node, bits 0-15 the board model's code
//   the board models, 20-byte records    [part number, text][part number x 100][type name][name cell][flags]
//       indexed by the code minus 2; a record is found by its type name ("pinnode", "ws2812node", ...)
//
// A board answers GetVersion with its processor's ID, its firmware's version and a variant byte, and
// the game grades all three against ./<type>-<processor class>-<version>.hex. The version is the
// file's name. The variant is byte 14 of the file's first record (a type 06 record of 16 bytes): PAD
// reads it there for the Mag Sensor and carries values measured on live games for eight other types;
// all eight are that byte, on the 17 files of each of the eight titles looked at (firmware 1.33.0,
// 1.36.0 and 1.42.0), so it is read from the file for every type here.
//
// The processor ID of a class is one of several the game accepts (its own table lists 28 processors
// in classes 0-7: 28-byte records [ID][name][class][flash][RAM][clock][page] in the older binaries).
// The ones below are the IDs PAD's shim answered with, one per class; a class without one gets no
// identity, as with PAD.
#pragma once

#include "spike2_devices.h"

#include <string>
#include <vector>

struct spike2_board_list
{
	struct row {
		spike2_devices::board board;
		unsigned code = 0;     // the board model's code in the game's directory
		unsigned cls = 0;      // the processor class of the firmware file chosen
		unsigned group = 0;    // the board's place in the directory, from 1: the "group" of the title's device rows
		std::string file;      // the firmware file the version and the variant are from
	};
	std::vector<row> boards;              // by node
	std::vector<std::string> left_out;    // what the directory names and this list does not carry, and why
};

// game: the title's game binary (an ELF32); hexdir: the folder with its *.hex files
bool spike2_read_boards(const std::string &game, const std::string &hexdir, spike2_board_list &out, std::string &error);

// A panel the game sets the timing of at its start: the size in the record its display setup passes to
// FB_SetTiming with the device's path ("/dev/fb0" the LCD, "/dev/fb2" the board's other display: Star Wars'
// playfield LCD 480x272, The Mandalorian's topper 1280x800). Found as PAD's display2.py finds it: the
// movw/movt pair that builds the path's address into r0, and the nearest pair into r1 beside it, which is
// the record (44 bytes: XRES at 16, YRES at 32). False for a title whose program does not name the device.
// This is the PANEL, not the size the game renders that display at (it renders it at the LCD's size).
bool spike2_read_panel(const std::string &game, const char *device, unsigned &width, unsigned &height);
