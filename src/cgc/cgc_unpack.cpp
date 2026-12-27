// license:BSD-3-Clause

#include "cgc_unpack.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <vector>

#include <sys/statvfs.h>
#include <zlib.h>

using std::string;
namespace fs = std::filesystem;

namespace {

struct entry { string name; uint32_t crc, packed, size, header; uint16_t method; };
using file = std::unique_ptr<FILE, int (*)(FILE *)>;

uint32_t u32(const uint8_t *p) { return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint16_t u16(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }

bool read_at(FILE *f, uint64_t at, void *to, size_t size) { return fseeko(f, off_t(at), SEEK_SET) == 0 && fread(to, 1, size, f) == size; }

// a path below the folder, and nothing else
bool plain(const string &name)
{
	if (name.empty() || name[0] == '/' || name.find('\\') != string::npos || name.find('\0') != string::npos) return false;
	for (const fs::path &part : fs::path(name)) if (part == ".." || part == ".") return false;
	return true;
}

bool directory(FILE *f, std::vector<entry> &entries)
{
	if (fseeko(f, 0, SEEK_END) != 0) return false;
	const uint64_t size = uint64_t(ftello(f)), tail = std::min<uint64_t>(size, 65535 + 22);
	std::vector<uint8_t> t(tail);
	if (tail < 22 || !read_at(f, size - tail, t.data(), tail)) return false;
	size_t end = tail - 22;
	while (u32(&t[end]) != 0x06054b50) if (end-- == 0) return false;
	const uint32_t count = u16(&t[end + 10]), bytes = u32(&t[end + 12]), at = u32(&t[end + 16]);
	if (count == 0xffff || at == 0xffffffff || uint64_t(at) + bytes > size) return false; // more than 4 GB: no set is
	std::vector<uint8_t> d(bytes);
	if (!read_at(f, at, d.data(), bytes)) return false;
	size_t p = 0;
	for (uint32_t i = 0; i < count; i++) {
		if (p + 46 > bytes || u32(&d[p]) != 0x02014b50) return false;
		const size_t name = u16(&d[p + 28]), next = p + 46 + name + u16(&d[p + 30]) + u16(&d[p + 32]);
		if (next > bytes) return false;
		if (u16(&d[p + 8]) & 1) return false; // encrypted
		entries.push_back({ string(reinterpret_cast<const char *>(&d[p + 46]), name), u32(&d[p + 16]), u32(&d[p + 20]), u32(&d[p + 24]), u32(&d[p + 42]), u16(&d[p + 10]) });
		p = next;
	}
	return !entries.empty();
}

} // anonymous namespace

bool cgc_unpack(const string &zip, const string &folder, const std::function<void (uint64_t done, uint64_t total)> &progress, string &error)
{
	const string part = folder + ".part", name = fs::path(zip).filename().string();
	std::error_code ec;
	const auto fail = [&](const string &why) { error = why; fs::remove_all(part, ec); return false; };
	const file in(fopen(zip.c_str(), "rb"), fclose);
	std::vector<entry> entries;
	if (!in) return fail(name + " cannot be opened: " + strerror(errno));
	if (!directory(in.get(), entries)) return fail(name + " is not a whole zip file");
	uint64_t total = 0, done = 0;
	for (const entry &e : entries) {
		if (!plain(e.name)) return fail(name + " holds a file with a path that is not allowed: " + e.name);
		if (e.method != 0 && e.method != 8) return fail(name + " is packed in a way this cannot read: make it again as an ordinary zip");
		total += e.size;
	}
	fs::remove_all(part, ec);
	struct statvfs v;
	if (statvfs(fs::path(folder).parent_path().c_str(), &v) == 0 && uint64_t(v.f_bavail) * v.f_frsize < total + (16u << 20))
		return fail("there is no room to unpack " + name + ": it needs " + std::to_string((total >> 20) + 17) + " MB");
	fs::create_directories(part, ec);
	if (ec) return fail("the folder for " + name + " cannot be made: " + ec.message());

	std::vector<uint8_t> packed(1 << 20), plain_bytes(1 << 20);
	progress(0, total);
	for (const entry &e : entries) {
		const string to = part + "/" + e.name;
		if (e.name.back() == '/') { fs::create_directories(to, ec); continue; }
		fs::create_directories(fs::path(to).parent_path(), ec);
		uint8_t h[30];
		if (!read_at(in.get(), e.header, h, sizeof(h)) || u32(h) != 0x04034b50 || fseeko(in.get(), u16(h + 26) + u16(h + 28), SEEK_CUR) != 0) return fail(name + " is damaged at " + e.name);
		file out(fopen(to.c_str(), "wb"), fclose);
		if (!out) return fail(e.name + " cannot be written: " + strerror(errno));
		uint32_t left = e.packed, crc = 0;
		uint64_t written = 0;
		const auto put = [&](const uint8_t *data, size_t size) {
			crc = uint32_t(crc32(crc, data, uInt(size)));
			written += size;
			done += size;
			if (written > e.size || fwrite(data, 1, size, out.get()) != size) return false;
			progress(std::min(done, total), total);
			return true;
		};
		z_stream z = {};
		const bool deflated = e.method == 8;
		if (deflated && inflateInit2(&z, -MAX_WBITS) != Z_OK) return fail("no memory to unpack " + name);
		const std::unique_ptr<z_stream, void (*)(z_stream *)> over(deflated ? &z : nullptr, [](z_stream *s) { inflateEnd(s); });
		int state = Z_OK;
		while (left) {
			const size_t n = std::min<size_t>(left, packed.size());
			if (fread(packed.data(), 1, n, in.get()) != n) return fail(name + " is damaged at " + e.name);
			left -= uint32_t(n);
			if (!deflated) { if (!put(packed.data(), n)) return fail(e.name + " cannot be written: " + strerror(errno)); continue; }
			z.next_in = packed.data();
			z.avail_in = uInt(n);
			do {
				z.next_out = plain_bytes.data();
				z.avail_out = uInt(plain_bytes.size());
				state = inflate(&z, Z_NO_FLUSH);
				if (state != Z_OK && state != Z_STREAM_END && state != Z_BUF_ERROR) return fail(name + " is damaged at " + e.name);
				if (!put(plain_bytes.data(), plain_bytes.size() - z.avail_out)) return fail(e.name + " cannot be written: " + strerror(errno));
			} while (state != Z_STREAM_END && z.avail_out == 0);
			if (state == Z_STREAM_END) break;
		}
		if (written != e.size || crc != e.crc) return fail(name + " is damaged at " + e.name);
		if (fclose(out.release()) != 0) return fail(e.name + " cannot be written: " + strerror(errno));
	}
	fs::rename(part, folder, ec);
	if (ec) return fail("the unpacked folder cannot have its name: " + ec.message());
	return true;
}
