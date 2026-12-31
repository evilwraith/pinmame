// license:BSD-3-Clause

/* The installer is a 7z with one member, the image of the card that sets a machine up: 16 GB, packed as one LZMA2 stream that can
   only be read from its start. In its third partition lies the machine's own disk as a file, in that one's second partition the
   game. Both are ext4, and both are the same for everyone who downloads the release, so where each file's pieces are
   is known beforehand (the GameHost plugin's tools/cgc/installer_map.py). Every file is checked against its CRC-32 */

#include "cgc_installer.h"

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <strings.h>
#include <sys/statvfs.h>
#include <unistd.h>
#include <zlib.h>

#include "Lzma2Dec.h"

using std::string;
namespace fs = std::filesystem;

namespace {

struct piece { uint64_t at; uint32_t size; };
struct member { const char *name; uint32_t size, crc; std::vector<piece> pieces; };

struct installer {
	const char *set, *looks;     // the start and the end of the name it is downloaded with
	uint64_t packed;             // the 7z's one packed stream, from byte 32
	uint32_t header_size, header_crc;
	uint8_t property;            // LZMA2's, the dictionary's size
	uint64_t needed;             // of the packed stream, up to the last piece
	std::vector<member> members;
};

const std::vector<installer> &installers()
{
	static const std::vector<installer> all = {
		// Pulp Fiction 1.02, PFPInstall102.7z
		{ "pulpf_102", "PFPInstall", 2535819424u, 130, 0xab9fff11, 24, 2378055128u, {
#include "cgc_installer_pf102.inc"
		} },
	};
	return all;
}

const installer *installer_of(const string &set)
{
	for (const installer &i : installers()) if (set == i.set) return &i;
	return nullptr;
}

uint32_t u32(const uint8_t *p) { return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint64_t u64(const uint8_t *p) { return u32(p) | uint64_t(u32(p + 4)) << 32; }

struct descriptor {
	explicit descriptor(int f) : fd(f) { }
	~descriptor() { if (fd >= 0) ::close(fd); }
	descriptor(const descriptor &) = delete;
	descriptor &operator=(const descriptor &) = delete;
	const int fd;
};

// The packed stream, read ahead on a thread of its own: the drive and the decoder each take about as long
class reader {
public:
	reader(int fd, uint64_t at, uint64_t size) : m_thread([=, this] { run(fd, at, size); }) { }
	~reader()
	{
		{ const std::lock_guard lock(m_mutex); m_over = true; }
		m_changed.notify_all();
		m_thread.join();
	}
	// the next part; empty: the file ended, or could not be read
	std::vector<uint8_t> next()
	{
		std::unique_lock lock(m_mutex);
		m_changed.wait(lock, [&] { return !m_parts.empty() || m_ended; });
		if (m_parts.empty()) return {};
		std::vector<uint8_t> part = std::move(m_parts.front());
		m_parts.pop_front();
		lock.unlock();
		m_changed.notify_all();
		return part;
	}

private:
	static constexpr size_t PART = 2 << 20, AHEAD = 8;
	void run(int fd, uint64_t at, uint64_t size)
	{
		while (size) {
			std::vector<uint8_t> part(std::min<uint64_t>(size, PART));
			size_t have = 0;
			while (have < part.size()) {
				const ssize_t n = pread(fd, part.data() + have, part.size() - have, off_t(at + have));
				if (n < 0 && errno == EINTR) continue;
				if (n <= 0) break;
				have += size_t(n);
			}
			const bool whole = have == part.size();
			at += have;
			size -= have;
			part.resize(have);
			std::unique_lock lock(m_mutex);
			m_changed.wait(lock, [&] { return m_parts.size() < AHEAD || m_over; });
			if (m_over) return;
			if (have) m_parts.push_back(std::move(part));
			if (!whole) break;
			lock.unlock();
			m_changed.notify_all();
		}
		{ const std::lock_guard lock(m_mutex); m_ended = true; }
		m_changed.notify_all();
	}
	std::mutex m_mutex;
	std::condition_variable m_changed;
	std::deque<std::vector<uint8_t>> m_parts;
	bool m_over = false, m_ended = false;
	std::thread m_thread; // the last member: it starts when the others are there
};

struct target { // a piece on its way
	uint64_t at;
	uint32_t size, member, offset;
	uint32_t crc = 0;
};

} // anonymous namespace

bool cgc_has_installer(const string &set) { return installer_of(set) != nullptr; }

string cgc_find_installer(const string &roms, const string &set, string &unknown)
{
	unknown.clear();
	const installer *const i = installer_of(set);
	std::error_code ec;
	if (i == nullptr) return "";
	for (fs::directory_iterator it(roms, ec), end; !ec && it != end; it.increment(ec)) {
		const string name = it->path().filename().string();
		if (name.size() < 4 || strcasecmp(name.c_str() + name.size() - 3, ".7z") != 0) continue;
		const descriptor in(open(it->path().c_str(), O_RDONLY | O_CLOEXEC));
		uint8_t h[32];
		const bool read = in.fd >= 0 && pread(in.fd, h, sizeof(h), 0) == ssize_t(sizeof(h));
		if (read && memcmp(h, "7z\xbc\xaf\x27\x1c", 6) == 0 && u64(h + 12) == i->packed && u64(h + 20) == i->header_size && u32(h + 28) == i->header_crc)
			return it->path().string();
		if (strncasecmp(name.c_str(), i->looks, strlen(i->looks)) == 0) unknown = name;
	}
	return "";
}

bool cgc_unpack_installer(const string &path, const string &set, const string &folder, const std::function<bool (uint64_t done, uint64_t total)> &progress, string &error)
{
	const string part = folder + ".part", name = fs::path(path).filename().string();
	std::error_code ec;
	const auto fail = [&](const string &why) { error = why; fs::remove_all(part, ec); return false; };
	const installer *const i = installer_of(set);
	const descriptor in(open(path.c_str(), O_RDONLY | O_CLOEXEC));
	if (i == nullptr || in.fd < 0) return fail(name + " cannot be opened: " + strerror(errno));
	const off_t size = lseek(in.fd, 0, SEEK_END);
	if (size < off_t(32 + i->packed + i->header_size)) return fail(name + " is not whole (a download or a copy that stopped early?)");

	uint64_t total = 0;
	for (const member &m : i->members) total += m.size;
	fs::remove_all(part, ec);
	struct statvfs v;
	if (statvfs(fs::path(folder).parent_path().c_str(), &v) == 0 && uint64_t(v.f_bavail) * v.f_frsize < total + (16u << 20))
		return fail("there is no room to unpack " + name + ": it needs " + std::to_string((total >> 20) + 17) + " MB");

	std::vector<std::unique_ptr<descriptor>> files;
	std::vector<target> targets;
	for (size_t n = 0; n < i->members.size(); n++) {
		const member &m = i->members[n];
		const fs::path to = fs::path(part) / "root" / m.name;
		fs::create_directories(to.parent_path(), ec);
		files.push_back(std::make_unique<descriptor>(open(to.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644)));
		if (files.back()->fd < 0) return fail(string(m.name) + " cannot be written: " + strerror(errno));
		uint32_t offset = 0;
		for (const piece &p : m.pieces) {
			targets.push_back({ p.at, p.size, uint32_t(n), offset });
			offset += p.size;
		}
	}
	std::sort(targets.begin(), targets.end(), [](const target &a, const target &b) { return a.at < b.at; });

	static const ISzAlloc alloc = { [](ISzAllocPtr, size_t n) { return malloc(n); }, [](ISzAllocPtr, void *p) { free(p); } };
	CLzma2Dec decoder;
	Lzma2Dec_CONSTRUCT(&decoder)
	if (Lzma2Dec_Allocate(&decoder, i->property, &alloc) != SZ_OK) return fail("no memory to unpack " + name);
	const std::unique_ptr<CLzma2Dec, void (*)(CLzma2Dec *)> over(&decoder, [](CLzma2Dec *d) { Lzma2Dec_Free(d, &alloc); });
	Lzma2Dec_Init(&decoder);

	reader packed(in.fd, 32, i->packed);
	std::vector<uint8_t> bytes;
	size_t used = 0;
	uint64_t taken = 0, at = 0;  // of the packed stream, of the image
	auto next = targets.begin();
	while (next != targets.end()) {
		if (used == bytes.size()) {
			taken += used;
			used = 0;
			if (!progress(std::min(taken, i->needed), i->needed)) return fail("stopped");
			bytes = packed.next();
			if (bytes.empty()) return fail(name + " cannot be read to its end");
		}
		if (decoder.decoder.dicPos == decoder.decoder.dicBufSize) decoder.decoder.dicPos = 0;
		const SizeT from = decoder.decoder.dicPos;
		SizeT n = bytes.size() - used;
		ELzmaStatus status;
		const SRes r = Lzma2Dec_DecodeToDic(&decoder, decoder.decoder.dicBufSize, bytes.data() + used, &n, LZMA_FINISH_ANY, &status);
		used += n;
		const uint64_t end = at + (decoder.decoder.dicPos - from);
		if (r != SZ_OK || (n == 0 && end == at)) return fail(name + " is damaged");
		while (next != targets.end() && next->at < end) { // what of the image came by now, a piece may come in several goes
			const uint64_t start = std::max(at, next->at), stop = std::min(end, next->at + next->size);
			const uint8_t *data = decoder.decoder.dic + from + (start - at);
			const size_t count = size_t(stop - start);
			next->crc = uint32_t(crc32(next->crc, data, uInt(count)));
			for (size_t done = 0; done < count;) {
				const ssize_t w = pwrite(files[next->member]->fd, data + done, count - done, off_t(next->offset + (start - next->at) + done));
				if (w < 0 && errno == EINTR) continue;
				if (w <= 0) return fail(string(i->members[next->member].name) + " cannot be written: " + strerror(errno));
				done += size_t(w);
			}
			if (stop < next->at + next->size) break;
			++next;
		}
		at = end;
	}

	std::sort(targets.begin(), targets.end(), [](const target &a, const target &b) { return a.member != b.member ? a.member < b.member : a.offset < b.offset; });
	std::vector<uint32_t> crc(i->members.size(), 0);
	for (const target &t : targets) crc[t.member] = uint32_t(crc32_combine(crc[t.member], t.crc, z_off_t(t.size)));
	for (size_t n = 0; n < crc.size(); n++) if (crc[n] != i->members[n].crc) return fail(name + " is damaged at " + i->members[n].name);
	for (const auto &f : files) if (fsync(f->fd) != 0) return fail(string("the set cannot be written: ") + strerror(errno));
	files.clear();
	fs::rename(part, folder, ec);
	if (ec) return fail("the unpacked folder cannot have its name: " + ec.message());
	return true;
}
