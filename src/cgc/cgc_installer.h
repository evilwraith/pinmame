// license:BSD-3-Clause

/* A set out of the maker's own installer, the file an owner downloads: a disk image in one LZMA2 stream, gone through once
   from its start. No copy of the image is made */

#pragma once

#include <cstdint>
#include <functional>
#include <string>

// Whether the installer of this set is known
bool cgc_has_installer(const std::string &set);

// The installer of this set in the folder, whatever its name is; empty: there is none. unknown: the name of a file that looks
// like one and is another release
std::string cgc_find_installer(const std::string &roms, const std::string &set, std::string &unknown);

// Makes the folder `folder` of the set's files, as cgc_unpack does of a zip's. done and total are bytes of the installer
bool cgc_unpack_installer(const std::string &installer, const std::string &set, const std::string &folder, const std::function<bool (uint64_t done, uint64_t total)> &progress, std::string &error);
