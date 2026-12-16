// license:BSD-3-Clause

// PinMAME Spike 1 subsystem - a set's folder made from Stern's SD-card image
//
// Stern publishes a Spike 1 code version as an SD-card image, <title>-<version>.iso.zip (a few
// titles only so: Transformers The Pin, and the first versions of others). A set's ROMs are the
// files of the title's game folder on that card, so an image in a roms directory can stand in for
// the set as a .spk package can (spike1_spk.cpp): the ROM loader asks for the set's folder to be
// made from it when the set is not there (src/common.c, rom_load). See spike1_public.h.
//
// The image, as scripts/spike1/Build-Spike1RomSet.ps1 reads it: an MBR, with an extended
// partition, and ext2/ext3 file systems. The game folder is the directory in a partition's root
// that holds "game" and "image.bin" (a title's LCD clips sit in its video directory, and a set
// holds them under their own names); a title on Stern's ELG framework keeps its folder on the
// root file system, /usr/local/games/<name>-elg, with its sounds in a sounds directory, whose
// files a set holds under their own names too.
//
// What is read: the image itself (.iso, .img, or a card's raw dump, .bin), or a zip whose
// largest entry is one, stored or deflated. A deflated image is never unpacked to disk and cannot
// be read backwards, so it is read as a stream, in forward passes: what the file system's own
// records ask for - a partition table, a superblock, an inode, a directory's block, an indirect
// block, a file's blocks - waits in a list, each pass takes what lies ahead of it in image order,
// and what a record asks for behind the stream's place waits for the next pass. A card written in
// order needs one pass or two: an inode table is read a window at a time, so a directory's files
// are known when its block passes, and a file's blocks follow its indirect blocks. A folder is
// the set's when it holds every file of the set at the set's size; its files are then written
// into <set>.partial beside the image as their blocks pass, their CRCs taken on the way (per
// run of blocks, combined at the end), and the folder takes the set's name only once every file
// is in and right: an interrupted run leaves no set that looks whole.

#include "spike1_public.h"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <system_error>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

namespace {

uint16_t u16(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }
uint32_t u32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint64_t u64(const uint8_t *p) { return uint64_t(u32(p)) | uint64_t(u32(p + 4)) << 32; }

std::string lower(std::string s)
{
	for (auto &c : s) c = char(std::tolower(uint8_t(c)));
	return s;
}

bool is_image_name(const std::string &name)
{
	const std::string ext = lower(fs::u8path(name).extension().string());
	return ext == ".iso" || ext == ".img" || ext == ".bin";
}

// ---------------------------------------------------------------- the image's bytes
// A file, or the largest entry of a zip. Read forward from a restart; an image that is not
// deflated can be read from anywhere
class image_source
{
public:
	~image_source() { if (m_z_open) inflateEnd(&m_z); }

	// false when the file is not one this reads; why says so where the file's name promised an image
	bool open(const fs::path &path, std::string &why)
	{
		std::error_code ec;
		const uint64_t file_size = fs::file_size(path, ec);
		m_in.open(path, std::ios::binary);
		if (ec || !m_in) return false;
		const std::string name = path.filename().u8string();
		entry = name;
		if (lower(path.extension().string()) != ".zip") { length = file_size; return true; }

		// a zip: the end record, the ZIP64 one where its fields are full, then the directory's largest entry
		const bool promised = is_image_name(path.stem().u8string());
		const size_t tail_len = size_t(std::min<uint64_t>(file_size, 22 + 65535));
		std::vector<uint8_t> tail(tail_len);
		if (!read_at(file_size - tail_len, tail.data(), tail_len)) return false;
		long at = -1;
		for (long i = long(tail_len) - 22; i >= 0 && at < 0; i--) if (u32(&tail[i]) == 0x06054b50u) at = i;
		if (at < 0) {
			if (promised) why = name + " is not a complete zip file (a download or a copy that stopped early?)";
			return false;
		}
		uint64_t count = u16(&tail[at + 10]), dir_size = u32(&tail[at + 12]), dir_at = u32(&tail[at + 16]);
		if (at >= 20 && u32(&tail[at - 20]) == 0x07064b50u) {
			uint8_t rec[56];
			if (!read_at(u64(&tail[at - 20 + 8]), rec, sizeof(rec)) || u32(rec) != 0x06064b50u) return false;
			count = u64(rec + 32);
			dir_size = u64(rec + 40);
			dir_at = u64(rec + 48);
		}
		if (dir_size > (64u << 20) || dir_at + dir_size > file_size) return false;
		std::vector<uint8_t> dir(static_cast<size_t>(dir_size));
		if (!read_at(dir_at, dir.data(), dir.size())) return false;
		uint64_t best_size = 0, best_packed = 0, best_header = 0;
		int best_method = -1;
		size_t o = 0;
		for (uint64_t i = 0; i < count && o + 46 <= dir.size() && u32(&dir[o]) == 0x02014b50u; i++) {
			const unsigned method = u16(&dir[o + 10]), name_len = u16(&dir[o + 28]), extra_len = u16(&dir[o + 30]), comment_len = u16(&dir[o + 32]);
			uint64_t packed = u32(&dir[o + 20]), size = u32(&dir[o + 24]), header = u32(&dir[o + 42]);
			if (o + 46 + name_len + extra_len > dir.size()) break;
			for (size_t x = o + 46 + name_len, end = x + extra_len; x + 4 <= end; x += 4 + u16(&dir[x + 2])) {
				if (u16(&dir[x]) != 1) continue; // ZIP64: the full fields, in this order, for those the header marks
				size_t f = x + 4;
				if (size == 0xffffffffu && f + 8 <= end) { size = u64(&dir[f]); f += 8; }
				if (packed == 0xffffffffu && f + 8 <= end) { packed = u64(&dir[f]); f += 8; }
				if (header == 0xffffffffu && f + 8 <= end) header = u64(&dir[f]);
			}
			if (best_method < 0 || size > best_size) {
				best_size = size;
				best_packed = packed;
				best_header = header;
				best_method = int(method);
				entry.assign(reinterpret_cast<const char *>(&dir[o + 46]), name_len);
			}
			o += 46 + name_len + extra_len + comment_len;
		}
		if (best_method < 0 || !is_image_name(entry)) return false; // a ROM set's zip, or any other
		if (best_method != 0 && best_method != 8) {
			why = entry + " in " + name + " is compressed in a way this does not read (method " + std::to_string(best_method) + ")";
			return false;
		}
		uint8_t local[30];
		if (!read_at(best_header, local, sizeof(local)) || u32(local) != 0x04034b50u) return false;
		m_method = best_method;
		m_data_at = best_header + 30 + u16(local + 26) + u16(local + 28);
		m_packed = best_packed;
		length = best_size;
		return true;
	}

	bool seekable() const { return m_method == 0; }

	bool restart()
	{
		pos = 0;
		if (m_method != 8) return true;
		if (m_z_open) inflateEnd(&m_z);
		std::memset(&m_z, 0, sizeof(m_z));
		m_z_open = inflateInit2(&m_z, -MAX_WBITS) == Z_OK;
		m_packed_left = m_packed;
		m_file_pos = m_data_at;
		if (m_inbuf.empty()) m_inbuf.resize(1 << 20);
		return m_z_open;
	}

	// The n bytes at the stream's place; false when the image ends before them or does not unpack
	bool read(uint8_t *dst, size_t n)
	{
		if (pos + n > length) return false;
		if (m_method != 8) {
			if (!read_at(m_data_at + pos, dst, n)) return false;
			pos += n;
			return true;
		}
		m_z.next_out = dst;
		m_z.avail_out = uInt(n);
		while (m_z.avail_out) {
			if (m_z.avail_in == 0) {
				const size_t want = size_t(std::min<uint64_t>(m_inbuf.size(), m_packed_left));
				if (!want || !read_at(m_file_pos, m_inbuf.data(), want)) return false;
				m_file_pos += want;
				m_packed_left -= want;
				m_z.next_in = m_inbuf.data();
				m_z.avail_in = uInt(want);
			}
			const int rc = inflate(&m_z, Z_NO_FLUSH);
			if (rc == Z_STREAM_END) { if (m_z.avail_out) return false; break; }
			if (rc != Z_OK) return false;
		}
		pos += n;
		return true;
	}

	bool skip_to(uint64_t to)
	{
		if (m_method != 8) { pos = to; return to <= length; }
		if (to < pos) return false;
		if (m_scratch.empty()) m_scratch.resize(1 << 20);
		while (pos < to)
			if (!read(m_scratch.data(), size_t(std::min<uint64_t>(m_scratch.size(), to - pos)))) return false;
		return true;
	}

	uint64_t length = 0, pos = 0;
	std::string entry; // the image's own name: the file's, or the entry's in the zip

private:
	bool read_at(uint64_t at, uint8_t *dst, size_t n)
	{
		m_in.clear();
		m_in.seekg(std::streamoff(at));
		return bool(m_in.read(reinterpret_cast<char *>(dst), std::streamsize(n)));
	}

	std::ifstream m_in;
	int m_method = 0; // 0: the bytes as they are (a file, a stored entry); 8: deflated
	uint64_t m_data_at = 0, m_packed = 0, m_packed_left = 0, m_file_pos = 0;
	z_stream m_z {};
	bool m_z_open = false;
	std::vector<uint8_t> m_inbuf, m_scratch;
};

// ---------------------------------------------------------------- the card
class card
{
public:
	card(image_source &image, const spike1_set_file *files, unsigned count, const fs::path &out_dir, std::function<void(const std::string &)> say)
		: m_image(image), m_set(files), m_count(count), m_out_dir(out_dir), m_say(std::move(say)) { }

	// Reads the card. found() says whether a folder of it holds the set; false with error set
	// when one does and the set could not be made from it (or the card could not be read)
	bool run()
	{
		want(0, 512, true, [this](const uint8_t *mbr) { read_mbr(mbr); });
		if (!passes()) return false;
		return !m_folder || finish();
	}

	bool found() const { return m_folder != nullptr; }
	std::string folder() const { return m_folder ? m_folder->name : std::string(); }
	std::string error;

private:
	static constexpr uint64_t SECTOR = 512;
	static constexpr uint64_t INODE_WINDOW = 256 << 10; // an inode is read with its neighbours: a directory's files lie side by side in the table

	struct partition
	{
		uint64_t start = 0;
		uint32_t block_size = 0, first_data_block = 0, inodes_per_group = 0, blocks_per_group = 0, groups = 0, inode_size = 0;
		bool file_type = false;
		std::vector<uint8_t> gdt;
	};
	struct dir_entry { std::string name; uint32_t inode; uint8_t type; }; // type 1 a file, 2 a directory, 0 not recorded
	struct node { std::string name; uint64_t size; std::vector<uint8_t> inode; };
	struct game_folder
	{
		partition *part = nullptr;
		std::string name;
		std::deque<node> files; // its regular files, and those of its video or sounds directory
		int outstanding = 0;    // records of it still to come
	};
	struct segment { uint64_t at, length; uint32_t crc; };
	struct out_file { uint64_t size = 0, written = 0; std::vector<segment> segments; bool announced = false; };
	struct request
	{
		uint64_t offset = 0, length = 0;
		bool scan = true;                           // part of the search for the folder: dropped once it is found
		bool window = false;                        // read with the inode window around it
		std::function<void(const uint8_t *)> done;  // a record: its bytes
		int file = -1;                              // or a run of a set file's blocks, for the file at file_at
		uint64_t file_at = 0;
	};

	bool fail(const std::string &why) { if (error.empty()) error = why; return false; }

	void want(uint64_t offset, uint64_t length, bool scan, std::function<void(const uint8_t *)> done, bool window = false)
	{
		if (scan && m_folder) return;
		if (offset + length > m_image.length) return; // a record that names a place past the image's end: nothing there to read
		request q;
		q.offset = offset;
		q.length = length;
		q.scan = scan;
		q.window = window;
		q.done = std::move(done);
		m_pending.push_back(std::move(q));
	}

	// ------------------------------------------------------------ the sectors already read
	bool have(uint64_t sector) const { return m_sectors.count(sector) != 0; }
	// How many of the bytes from offset (a sector's start) on are held, up to length
	uint64_t held(uint64_t offset, uint64_t length) const
	{
		uint64_t n = 0;
		for (uint64_t s = offset / SECTOR; n < length && have(s); s++) n += SECTOR;
		return std::min(n, length);
	}
	bool held_all(uint64_t offset, uint64_t length) const
	{
		for (uint64_t s = offset / SECTOR, last = (offset + length - 1) / SECTOR; s <= last; s++) if (!have(s)) return false;
		return true;
	}
	void copy(uint64_t offset, uint64_t length, uint8_t *dst) const
	{
		for (uint64_t done = 0; done < length; ) {
			const uint64_t at = offset + done, from = at % SECTOR, n = std::min(length - done, SECTOR - from);
			std::memcpy(dst + done, m_sectors.at(at / SECTOR).data() + from, size_t(n));
			done += n;
		}
	}
	// The first sector of a record that is not held and can still be read in this pass; ~0 when none
	uint64_t next_sector(const request &q) const
	{
		uint64_t first = q.offset / SECTOR, last = (q.offset + q.length - 1) / SECTOR;
		if (q.window) {
			first = q.offset / INODE_WINDOW * INODE_WINDOW / SECTOR;
			last = std::max(last, std::min((first * SECTOR + INODE_WINDOW), m_image.length) / SECTOR - 1);
		}
		for (uint64_t s = first; s <= last; s++)
			if (!have(s) && (m_image.seekable() || s * SECTOR >= m_image.pos)) return s;
		return ~uint64_t(0);
	}

	// ------------------------------------------------------------ the passes
	bool passes()
	{
		std::vector<uint8_t> buffer;
		for (int pass = 1; !m_pending.empty(); pass++) {
			if (pass > 12) return fail("the file system of " + m_image.entry + " needs too many passes to read");
			if (!m_image.restart()) return fail("cannot read " + m_image.entry);
			if (pass > 1) m_say("reading " + m_image.entry + " (pass " + std::to_string(pass) + ")");
			for (;;) {
				// what the sectors held answer: records, and file blocks that were read with a record's window
				for (bool served = true; served; ) {
					served = false;
					for (size_t i = 0; i < m_pending.size(); ) {
						request &p = m_pending[i];
						if (p.scan && m_folder) { m_pending.erase(m_pending.begin() + i); continue; }
						if (p.file >= 0) {
							const uint64_t n = held(p.offset, p.length);
							if (n && (n == p.length || !m_image.seekable())) {
								buffer.resize(size_t(n));
								copy(p.offset, n, buffer.data());
								if (!store(p.file, p.file_at, buffer.data(), n)) return false;
								if (n == p.length) { m_pending.erase(m_pending.begin() + i); continue; }
								p.offset += n; p.file_at += n; p.length -= n;
							}
							i++;
							continue;
						}
						if (!held_all(p.offset, p.length)) { i++; continue; }
						request q = std::move(p);
						m_pending.erase(m_pending.begin() + i);
						buffer.resize(size_t(q.length));
						copy(q.offset, q.length, buffer.data());
						q.done(buffer.data());
						if (!error.empty()) return false;
						served = true;
						i = 0;
					}
				}
				// the nearest thing ahead
				size_t best = m_pending.size();
				uint64_t best_at = ~uint64_t(0);
				for (size_t i = 0; i < m_pending.size(); i++) {
					const request &p = m_pending[i];
					uint64_t at;
					if (p.file >= 0) at = (m_image.seekable() || p.offset >= m_image.pos) ? p.offset : ~uint64_t(0);
					else { at = next_sector(p); if (at != ~uint64_t(0)) at *= SECTOR; }
					if (at < best_at) { best_at = at; best = i; }
				}
				if (best == m_pending.size()) break; // the rest lies behind: the next pass
				if (m_pending[best].file >= 0) {
					const request q = std::move(m_pending[best]);
					m_pending.erase(m_pending.begin() + best);
					if (!m_image.skip_to(q.offset)) return fail(m_image.entry + " ends early, or does not unpack");
					buffer.resize(1 << 20);
					for (uint64_t done = 0; done < q.length; ) {
						const uint64_t n = std::min<uint64_t>(buffer.size(), q.length - done);
						if (!m_image.read(buffer.data(), size_t(n))) return fail(m_image.entry + " ends early, or does not unpack");
						if (!store(q.file, q.file_at + done, buffer.data(), n)) return false;
						done += n;
					}
				} else {
					// the record's sectors, and its window's: the request stays, and is answered above
					const request &p = m_pending[best];
					uint64_t last = (p.offset + p.length - 1) / SECTOR;
					if (p.window) last = std::max(last, std::min(p.offset / INODE_WINDOW * INODE_WINDOW + INODE_WINDOW, m_image.length) / SECTOR - 1);
					for (uint64_t s = best_at / SECTOR; s <= last; ) {
						if (have(s)) { s++; continue; }
						uint64_t n = 1;
						while (s + n <= last && !have(s + n) && n < 2048) n++;
						buffer.resize(size_t(n * SECTOR));
						if (!m_image.skip_to(s * SECTOR) || !m_image.read(buffer.data(), buffer.size())) return fail(m_image.entry + " ends early, or does not unpack");
						for (uint64_t k = 0; k < n; k++) {
							std::array<uint8_t, SECTOR> sector;
							std::memcpy(sector.data(), buffer.data() + k * SECTOR, SECTOR);
							m_sectors.emplace(s + k, sector);
						}
						s += n;
					}
				}
			}
		}
		return true;
	}

	// ------------------------------------------------------------ partitions
	void read_mbr(const uint8_t *mbr)
	{
		if (mbr[510] != 0x55 || mbr[511] != 0xaa) return; // not a card's image
		bool said = false;
		for (int i = 0; i < 4; i++) {
			const uint8_t type = mbr[446 + 16 * i + 4];
			if ((type == 0x83 || type == 0x05 || type == 0x0f) && !said) { said = true; m_say("reading " + m_image.entry); }
			const uint8_t *e = mbr + 446 + 16 * i;
			const uint64_t lba = u32(e + 8);
			if (e[4] == 0x83) add_linux(lba);
			else if (e[4] == 0x05 || e[4] == 0x0f) read_ebr(lba, lba);
		}
	}

	void read_ebr(uint64_t extended, uint64_t ebr)
	{
		if (++m_ebrs > 64) return; // a chain that does not end
		want(ebr * 512, 512, true, [this, extended, ebr](const uint8_t *d) {
			if (d[510] != 0x55 || d[511] != 0xaa) return;
			if (d[446 + 4] == 0x83) add_linux(ebr + u32(d + 446 + 8));
			if (d[462 + 4] == 0x05 || d[462 + 4] == 0x0f) read_ebr(extended, extended + u32(d + 462 + 8));
		});
	}

	void add_linux(uint64_t lba)
	{
		const uint64_t start = lba * 512;
		want(start + 1024, 1024, true, [this, start](const uint8_t *sb) {
			if (u16(sb + 56) != 0xef53) return;
			const uint32_t incompat = u32(sb + 96);
			if (incompat & ~0x6u) return; // ext4's extents, 64-bit or flexible groups: not a Spike 1 card's
			partition p;
			p.start = start;
			p.block_size = 1024u << std::min<uint32_t>(u32(sb + 24), 6);
			p.first_data_block = u32(sb + 20);
			p.blocks_per_group = u32(sb + 32);
			p.inodes_per_group = u32(sb + 40);
			p.inode_size = u32(sb + 76) >= 1 ? u16(sb + 88) : 128;
			p.file_type = (incompat & 0x2) != 0;
			if (!p.blocks_per_group || !p.inodes_per_group || p.inode_size < 128 || p.inode_size > p.block_size || u32(sb + 4) <= p.first_data_block) return;
			p.groups = (u32(sb + 4) - p.first_data_block + p.blocks_per_group - 1) / p.blocks_per_group;
			m_partitions.push_back(std::move(p));
			partition *const part = &m_partitions.back();
			const uint64_t gdt_bytes = (uint64_t(part->groups) * 32 + part->block_size - 1) / part->block_size * part->block_size;
			want(start + uint64_t(part->first_data_block + 1) * part->block_size, gdt_bytes, true, [this, part, gdt_bytes](const uint8_t *gdt) {
				part->gdt.assign(gdt, gdt + gdt_bytes);
				read_inode(part, 2, [this, part](const uint8_t *root) {
					read_dir(part, root, [this, part](const std::vector<dir_entry> &entries) { root_listed(part, entries); });
				});
			});
		});
	}

	// ------------------------------------------------------------ ext2/ext3
	void read_inode(partition *p, uint32_t n, std::function<void(const uint8_t *)> done)
	{
		const uint32_t group = (n - 1) / p->inodes_per_group, index = (n - 1) % p->inodes_per_group;
		if (!n || group >= p->groups) return;
		const uint64_t table = u32(&p->gdt[size_t(group) * 32 + 8]);
		want(p->start + table * p->block_size + uint64_t(index) * p->inode_size, p->inode_size, true, std::move(done), true);
	}

	static bool is_dir(const uint8_t *inode) { return (u16(inode) & 0xf000) == 0x4000; }
	static bool is_file(const uint8_t *inode) { return (u16(inode) & 0xf000) == 0x8000; }
	static uint64_t size_of(const uint8_t *inode) { return u32(inode + 4) | (is_file(inode) ? uint64_t(u32(inode + 108)) << 32 : 0); }

	// A file's or a directory's blocks, as runs in the order its block map gives them: run(first block
	// of the file, first block on the partition or 0 for a hole, how many); end() after the last
	struct block_map
	{
		partition *part;
		bool scan;
		uint64_t count;  // the file's blocks
		uint32_t per;    // pointers in a block of the map
		int outstanding = 1;
		std::function<void(uint64_t, uint32_t, uint64_t)> run;
		std::function<void()> end;
	};

	// The pointers of one block of the map (or the inode's own twelve): runs of blocks that follow each other
	static void map_direct(block_map &m, const uint8_t *pointers, uint32_t n, uint64_t first)
	{
		for (uint32_t k = 0; k < n && first + k < m.count; ) {
			const uint32_t b = u32(pointers + 4 * k);
			uint32_t len = 1;
			while (k + len < n && first + k + len < m.count && u32(pointers + 4 * (k + len)) == (b ? b + len : 0)) len++;
			m.run(first + k, b, len);
			k += len;
		}
	}

	static void map_done(block_map &m) { if (--m.outstanding == 0 && m.end) m.end(); }

	void map_indirect(const std::shared_ptr<block_map> &m, uint32_t block, uint64_t first, int depth)
	{
		if (first >= m->count) return;
		uint64_t span = 1;
		for (int k = 1; k < depth; k++) span *= m->per;
		if (!block) { m->run(first, 0, std::min<uint64_t>(span * m->per, m->count - first)); return; } // a hole
		m->outstanding++;
		want(m->part->start + uint64_t(block) * m->part->block_size, m->part->block_size, m->scan, [this, m, first, depth, span](const uint8_t *d) {
			if (depth == 1) map_direct(*m, d, m->per, first);
			else for (uint32_t k = 0; k < m->per && first + k * span < m->count; k++) map_indirect(m, u32(d + 4 * k), first + k * span, depth - 1);
			map_done(*m);
		});
	}

	void map_blocks(partition *p, const uint8_t *inode, bool scan, std::function<void(uint64_t, uint32_t, uint64_t)> run, std::function<void()> end)
	{
		auto m = std::make_shared<block_map>();
		m->part = p;
		m->scan = scan;
		m->count = (size_of(inode) + p->block_size - 1) / p->block_size;
		m->per = p->block_size / 4;
		m->run = std::move(run);
		m->end = std::move(end);
		map_direct(*m, inode + 40, 12, 0);
		map_indirect(m, u32(inode + 40 + 48), 12, 1);
		map_indirect(m, u32(inode + 40 + 52), 12 + uint64_t(m->per), 2);
		map_indirect(m, u32(inode + 40 + 56), 12 + uint64_t(m->per) + uint64_t(m->per) * m->per, 3);
		map_done(*m);
	}

	void read_dir(partition *p, const uint8_t *inode, std::function<void(const std::vector<dir_entry> &)> done)
	{
		if (size_of(inode) > (16u << 20)) return; // no directory of a card is that long
		struct state { std::vector<uint32_t> blocks; std::vector<std::vector<uint8_t>> parts; size_t left = 0; };
		auto st = std::make_shared<state>();
		map_blocks(p, inode, true,
			[st](uint64_t first, uint32_t block, uint64_t n) {
				if (st->blocks.size() < first + n) st->blocks.resize(size_t(first + n), 0);
				for (uint64_t k = 0; block && k < n; k++) st->blocks[size_t(first + k)] = block + uint32_t(k);
			},
			[this, p, st, done]() {
				auto parse = [p, st, done]() {
					std::vector<dir_entry> entries;
					for (const auto &block : st->parts)
						for (size_t o = 0; o + 8 <= block.size(); ) {
							const uint32_t child = u32(&block[o]);
							const unsigned rec = u16(&block[o + 4]), name_len = p->file_type ? block[o + 6] : u16(&block[o + 6]);
							if (rec < 8) break;
							if (child && name_len && o + 8 + name_len <= block.size())
								entries.push_back({ std::string(reinterpret_cast<const char *>(&block[o + 8]), name_len), child, uint8_t(p->file_type ? block[o + 7] : 0) });
							o += rec;
						}
					done(entries);
				};
				st->parts.resize(st->blocks.size());
				st->left = st->blocks.size();
				if (!st->left) { parse(); return; }
				for (size_t b = 0; b < st->blocks.size(); b++) {
					if (!st->blocks[b]) { if (--st->left == 0) parse(); continue; }
					want(p->start + uint64_t(st->blocks[b]) * p->block_size, p->block_size, true, [p, st, b, parse](const uint8_t *d) {
						st->parts[b].assign(d, d + p->block_size);
						if (--st->left == 0) parse();
					});
				}
			});
	}

	// The entry so named in a directory, by its inode
	void lookup(partition *p, uint32_t dir, const std::string &name, std::function<void(uint32_t)> found)
	{
		read_inode(p, dir, [this, p, name, found](const uint8_t *inode) {
			if (!is_dir(inode)) return;
			read_dir(p, inode, [name, found](const std::vector<dir_entry> &entries) {
				for (const auto &e : entries) if (e.name == name) { found(e.inode); return; }
			});
		});
	}

	// ------------------------------------------------------------ the game folder
	static bool may_be(const dir_entry &e, uint8_t type) { return e.name != "." && e.name != ".." && (e.type == 0 || e.type == type); }

	void add_file(game_folder *f, const dir_entry &e)
	{
		f->outstanding++;
		partition *const p = f->part;
		read_inode(p, e.inode, [this, f, p, name = e.name](const uint8_t *inode) {
			if (is_file(inode)) f->files.push_back({ name, size_of(inode), std::vector<uint8_t>(inode, inode + p->inode_size) });
			settled(f);
		});
	}

	// The files of a directory of the folder, which a set holds under their own names
	void add_files_of(game_folder *f, uint32_t dir)
	{
		f->outstanding++;
		read_inode(f->part, dir, [this, f](const uint8_t *inode) {
			if (!is_dir(inode)) { settled(f); return; }
			read_dir(f->part, inode, [this, f](const std::vector<dir_entry> &entries) {
				for (const auto &e : entries) if (may_be(e, 1)) add_file(f, e);
				settled(f);
			});
		});
	}

	game_folder *add_folder(partition *p, const std::string &name)
	{
		m_folders.emplace_back();
		m_folders.back().part = p;
		m_folders.back().name = name;
		return &m_folders.back();
	}

	void root_listed(partition *p, const std::vector<dir_entry> &entries)
	{
		for (const auto &entry : entries) {
			if (!may_be(entry, 2) || entry.name == "lost+found") continue;
			if (entry.name == "usr")
				lookup(p, entry.inode, "local", [this, p](uint32_t local) { lookup(p, local, "games", [this, p](uint32_t games) { elg_games(p, games); }); });
			read_inode(p, entry.inode, [this, p, name = entry.name](const uint8_t *inode) {
				if (!is_dir(inode)) return;
				read_dir(p, inode, [this, p, name](const std::vector<dir_entry> &files) {
					bool game = false, image = false;
					for (const auto &f : files) { game |= f.name == "game"; image |= f.name == "image.bin"; }
					if (!game || !image) return;
					game_folder *const folder = add_folder(p, "/" + name);
					folder->outstanding++;
					for (const auto &f : files) {
						if (f.name == "video" && may_be(f, 2)) add_files_of(folder, f.inode); // WWE's LCD clips
						else if (may_be(f, 1)) add_file(folder, f);
					}
					settled(folder);
				});
			});
		}
	}

	// An ELG title's game folder (Transformers, Avengers The Pin): /usr/local/games/<name>-elg on the
	// root file system, holding the programs and a sounds directory
	void elg_games(partition *p, uint32_t games)
	{
		read_inode(p, games, [this, p](const uint8_t *inode) {
			if (!is_dir(inode)) return;
			read_dir(p, inode, [this, p](const std::vector<dir_entry> &folders) {
				for (const auto &entry : folders) {
					if (!may_be(entry, 2) || entry.name.size() < 4 || entry.name.compare(entry.name.size() - 4, 4, "-elg") != 0) continue;
					read_inode(p, entry.inode, [this, p, name = entry.name](const uint8_t *fi) {
						if (!is_dir(fi)) return;
						read_dir(p, fi, [this, p, name](const std::vector<dir_entry> &files) {
							const auto sounds = std::find_if(files.begin(), files.end(), [](const dir_entry &f) { return f.name == "sounds"; });
							if (sounds == files.end()) return;
							game_folder *const folder = add_folder(p, "/usr/local/games/" + name);
							folder->outstanding++;
							for (const auto &f : files) if (&f != &*sounds && may_be(f, 1)) add_file(folder, f);
							add_files_of(folder, sounds->inode);
							settled(folder);
						});
					});
				}
			});
		});
	}

	// One more record of the folder is in. With the last, the folder is the set's if it holds every
	// file of the set at the set's size: its files are then asked for, and the search ends
	void settled(game_folder *f)
	{
		if (--f->outstanding || m_folder) return;
		std::vector<const node *> chosen(m_count, nullptr);
		for (unsigned i = 0; i < m_count; i++) {
			for (const node &n : f->files) if (n.name == m_set[i].name) { chosen[i] = &n; break; }
			if (!chosen[i] || chosen[i]->size != m_set[i].size) return;
		}
		m_folder = f;
		m_say("making the set from " + m_image.entry + " (" + f->name + ")");
		m_files.assign(m_count, out_file());
		partition *const p = f->part;
		std::error_code ec;
		fs::remove_all(m_out_dir, ec); // what a run that did not end left
		if (!fs::create_directories(m_out_dir, ec)) { fail("cannot create " + m_out_dir.u8string() + ": " + ec.message()); return; }
		for (unsigned i = 0; i < m_count; i++) {
			m_files[i].size = m_set[i].size;
			if (!std::ofstream(m_out_dir / fs::u8path(m_set[i].name), std::ios::binary | std::ios::trunc)) { fail("cannot write " + std::string(m_set[i].name) + " into " + m_out_dir.u8string()); return; }
			map_blocks(p, chosen[i]->inode.data(), false, [this, p, i](uint64_t first, uint32_t block, uint64_t n) {
				const uint64_t at = first * p->block_size, length = std::min<uint64_t>(n * p->block_size, m_files[i].size - at);
				if (!block) { // a hole: zeroes
					const std::vector<uint8_t> zeroes(size_t(std::min<uint64_t>(length, 1 << 20)));
					for (uint64_t done = 0; done < length; done += zeroes.size())
						if (!store(int(i), at + done, zeroes.data(), std::min<uint64_t>(zeroes.size(), length - done))) return;
					return;
				}
				request q;
				q.offset = p->start + uint64_t(block) * p->block_size;
				q.length = (length + SECTOR - 1) / SECTOR * SECTOR;
				if (q.offset + q.length > m_image.length) { fail(m_image.entry + " does not hold all of " + m_set[i].name); return; }
				q.scan = false;
				q.file = int(i);
				q.file_at = at;
				m_pending.push_back(std::move(q));
			}, nullptr);
		}
	}

	// ------------------------------------------------------------ the set's files
	// Bytes of a set file, at their place in it (the last block's tail past the file's end is dropped)
	bool store(int file, uint64_t at, const uint8_t *data, uint64_t length)
	{
		out_file &f = m_files[size_t(file)];
		if (at >= f.size) return true;
		length = std::min(length, f.size - at);
		if (!f.announced) { f.announced = true; m_say(std::string("extracting ") + m_set[file].name); }
		if (m_open != file) {
			m_out.close();
			m_out.clear();
			m_out.open(m_out_dir / fs::u8path(m_set[file].name), std::ios::binary | std::ios::in | std::ios::out);
			m_open = file;
		}
		m_out.seekp(std::streamoff(at));
		if (!m_out.write(reinterpret_cast<const char *>(data), std::streamsize(length)))
			return fail(std::string("cannot write ") + m_set[file].name + " into " + m_out_dir.u8string());
		// the CRC of the run this continues, or of a new one
		uint32_t crc = 0;
		if (!f.segments.empty() && f.segments.back().at + f.segments.back().length == at && f.segments.back().length < (1u << 30)) crc = f.segments.back().crc;
		else f.segments.push_back({ at, 0, 0 });
		for (uint64_t done = 0; done < length; ) {
			const uInt n = uInt(std::min<uint64_t>(length - done, 1u << 30));
			crc = uint32_t(crc32(crc, data + done, n));
			done += n;
		}
		f.segments.back().crc = crc;
		f.segments.back().length += length;
		f.written += length;
		return true;
	}

	// Every file whole, and with the set's CRC
	bool finish()
	{
		m_out.close();
		if (m_out.fail()) return fail("cannot write the set's files into " + m_out_dir.u8string());
		for (unsigned i = 0; i < m_count; i++) {
			out_file &f = m_files[i];
			std::sort(f.segments.begin(), f.segments.end(), [](const segment &a, const segment &b) { return a.at < b.at; });
			uint64_t at = 0;
			uint32_t crc = 0;
			for (const segment &s : f.segments) {
				if (s.at != at) break;
				crc = at ? uint32_t(crc32_combine(crc, s.crc, z_off_t(s.length))) : s.crc;
				at += s.length;
			}
			if (at != f.size || f.written != f.size) return fail(m_image.entry + " does not hold all of " + m_set[i].name + " (a damaged image?)");
			if (crc != m_set[i].crc) {
				char why[200];
				std::snprintf(why, sizeof(why), "%s in %s has CRC %08x, the set wants %08x", m_set[i].name, m_image.entry.c_str(), crc, m_set[i].crc);
				return fail(why);
			}
		}
		return true;
	}

	image_source &m_image;
	const spike1_set_file *const m_set;
	const unsigned m_count;
	const fs::path m_out_dir;
	const std::function<void(const std::string &)> m_say;

	std::vector<request> m_pending;
	std::unordered_map<uint64_t, std::array<uint8_t, SECTOR>> m_sectors;
	std::deque<partition> m_partitions;
	std::deque<game_folder> m_folders;
	int m_ebrs = 0;
	game_folder *m_folder = nullptr; // the set's
	std::vector<out_file> m_files;
	std::fstream m_out;
	int m_open = -1;
};

} // namespace

extern "C" int spike1_image_make_set(const char *roms_dir, const char *set, const spike1_set_file *files, unsigned count,
                                     void (*progress)(const char *message, void *context), void *context, char *error, unsigned error_size)
{
	auto say = [&](const std::string &what) { if (progress) progress(what.c_str(), context); };
	if (error && error_size) *error = 0;
	if (!roms_dir || !set || !files || !count) return 0;
	for (unsigned i = 0; i < count; i++) if (!files[i].name) return 0;

	// the images of the directory: by their names, and a zip by its size first (a ROM set's zip is opened
	// only if it is as large as a card's image)
	std::error_code ec;
	const fs::path dir = fs::u8path(roms_dir);
	std::vector<fs::path> images;
	for (const auto &e : fs::directory_iterator(dir, ec)) {
		if (!e.is_regular_file(ec)) continue;
		const std::string ext = lower(e.path().extension().string());
		if (is_image_name(e.path().filename().u8string()) || (ext == ".zip" && e.file_size(ec) >= (16u << 20))) images.push_back(e.path());
	}
	std::sort(images.begin(), images.end());

	std::string why;
	const fs::path partial = dir / (std::string(set) + ".partial"), final_dir = dir / set;
	for (const fs::path &path : images) {
		image_source image;
		std::string reason;
		if (!image.open(path, reason)) {
			if (!reason.empty()) why = reason;
			continue;
		}
		card c(image, files, count, partial, say);
		const bool ok = c.run();
		if (!ok || !c.found()) {
			fs::remove_all(partial, ec);
			if (!ok) why = c.error;
			continue; // not a card's image, another title's or version's, or one the set could not be made from
		}
		fs::rename(partial, final_dir, ec);
		if (ec) {
			why = "cannot rename the set's folder into place: " + ec.message();
			fs::remove_all(partial, ec);
			break;
		}
		say("made " + final_dir.u8string());
		return 1;
	}
	if (error && error_size && !why.empty()) std::snprintf(error, error_size, "%s", why.c_str());
	return 0;
}
