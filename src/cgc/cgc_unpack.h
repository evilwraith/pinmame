// license:BSD-3-Clause

/* A set that is on the ROM path as a zip: its files, unpacked into the folder of its name beside it */

#pragma once

#include <cstdint>
#include <functional>
#include <string>

// Makes the folder `folder` of the zip's files. It is made as <folder>.part and has its name once it is whole, so
// one that was interrupted is made again. false, with the reason: nothing is left of it
bool cgc_unpack(const std::string &zip, const std::string &folder, const std::function<void (uint64_t done, uint64_t total)> &progress, std::string &error);
