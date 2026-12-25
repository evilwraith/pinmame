// license:BSD-3-Clause
// spike2-run setup <roms dir> [keep [<card image>]]: a Stern SPIKE 2 SD card image lying in a table's pinmame/roms folder
// becomes the set that table runs, with nothing patched and nothing fetched:
//
//   <roms>/<set>/          the game folder of the card's partition 3 (game, image.bin, assets ...), named
//                          after the set its ROMs are (spike2_sets.inc: VPMU's names, by size and CRC-32)
//   <roms>/<set>.os.tar    the card's own partition 2, the machine's root file system, as it is:
//                          directories, files, symbolic links, permission bits
//   <roms>/<set>.padmap    the map with the factory manual's numbers ("face manual"), read from the game
//                          program's own device tables, when the folder has no map for the set
//   <roms>/<set>.conf      the LCD's size
//   <roms>/../spike2-log/setup.log
//
// and the card image is removed when all of that is there ("keep": it stays).
//
// The card (Stern's <title>-<version>.Release.<n>G.sdcard.raw.zip: ZIP64, deflate; or the raw image) is
// inflated as a stream and never written out. Both file systems are read from that stream in forward
// passes: the group descriptors name the inode tables, an inode names its blocks, a directory's blocks
// give the names. A block still to come when it is learned of is taken as it passes; one that had passed
// waits for the next pass, which ends at the last block wanted. Files are written under their inode
// numbers while the stream runs and renamed into the tree at the end. A file's CRC-32 is taken while it
// is written, the runs' values combined (zlib's crc32_combine).
//
// This is backport/tools/spike2-probe/s2card2.py and sets/s2devtab.py in C++, step for step: their
// results on the same cards are what this was checked against (plan section 19).

#include "spike2_boards.h"
#include "spike2_devtab.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <strings.h>
#include <ctime>
#include <functional>
#include <map>
#include <queue>
#include <set>
#include <string>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <zlib.h>

namespace {

using std::string;
using std::vector;

struct Failure { string what; };

[[noreturn]] void Fail(const char* format, ...) __attribute__((format(printf, 1, 2)));
[[noreturn]] void Fail(const char* format, ...)
{
   char text[1024];
   va_list arg;
   va_start(arg, format);
   vsnprintf(text, sizeof(text), format, arg);
   va_end(arg);
   throw Failure { text };
}

FILE* s_log = nullptr;
timespec s_t0;
string s_progressPath; // <log dir>/setup.progress: "<fraction 0..1> <one line for a person>", what a host shows while it waits
double s_progressAt = -10;

double Elapsed();

void Progress(double fraction, const char* format, ...) __attribute__((format(printf, 2, 3)));
void Progress(double fraction, const char* format, ...)
{
   if (s_progressPath.empty())
      return;
   char text[200];
   va_list arg;
   va_start(arg, format);
   vsnprintf(text, sizeof(text), format, arg);
   va_end(arg);
   // never back: the game's size is only known once every inode table has passed, so an early figure can be high
   static double shown = 0;
   fraction = shown = std::max(shown, fraction);
   const string tmp = s_progressPath + ".tmp";
   if (FILE* const f = fopen(tmp.c_str(), "w")) {
      fprintf(f, "%.4f %s\n", fraction < 0 ? 0.0 : fraction > 1 ? 1.0 : fraction, text);
      fclose(f);
      rename(tmp.c_str(), s_progressPath.c_str());
   }
   s_progressAt = Elapsed();
}

double Elapsed()
{
   timespec now;
   clock_gettime(CLOCK_MONOTONIC, &now);
   return double(now.tv_sec - s_t0.tv_sec) + double(now.tv_nsec - s_t0.tv_nsec) / 1e9;
}

void Say(const char* format, ...) __attribute__((format(printf, 1, 2)));
void Say(const char* format, ...)
{
   char text[2048];
   va_list arg;
   va_start(arg, format);
   vsnprintf(text, sizeof(text), format, arg);
   va_end(arg);
   printf("%7.1f %s\n", Elapsed(), text);
   fflush(stdout);
   if (s_log) {
      fprintf(s_log, "%7.1f %s\n", Elapsed(), text);
      fflush(s_log);
   }
}

uint16_t U16(const uint8_t* p) { uint16_t v; memcpy(&v, p, 2); return v; }
uint32_t U32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
uint64_t U64(const uint8_t* p) { uint64_t v; memcpy(&v, p, 8); return v; }

bool EndsWith(const string& s, const char* tail)
{
   const size_t n = strlen(tail);
   return s.size() >= n && s.compare(s.size() - n, n, tail) == 0;
}

void MakeDir(const string& path)
{
   if (mkdir(path.c_str(), 0755) != 0 && errno != EEXIST)
      Fail("cannot make %s: %s", path.c_str(), strerror(errno));
}

// Everything under a directory of this run's own making, and the directory
void RemoveTree(const string& path)
{
   if (DIR* const d = opendir(path.c_str())) {
      while (const dirent* const e = readdir(d)) {
         const string name = e->d_name;
         if (name == "." || name == "..")
            continue;
         const string child = path + '/' + name;
         struct stat st;
         if (lstat(child.c_str(), &st) == 0 && S_ISDIR(st.st_mode))
            RemoveTree(child);
         else
            unlink(child.c_str());
      }
      closedir(d);
   }
   rmdir(path.c_str());
}

// ---- the card as a forward-only stream that can be started again ---------------------------------

class Card {
public:
   explicit Card(const string& path) : m_path(path)
   {
      m_fd = open(path.c_str(), O_RDONLY);
      if (m_fd < 0)
         Fail("cannot open %s: %s", path.c_str(), strerror(errno));
      struct stat st;
      fstat(m_fd, &st);
      const uint64_t fileSize = (uint64_t)st.st_size;
      name = path.substr(path.rfind('/') + 1);
      size = fileSize;
      // a zip: the end record, the ZIP64 one when the sizes do not fit, the central directory's largest entry
      const size_t tailLen = (size_t)std::min<uint64_t>(fileSize, 65557);
      vector<uint8_t> tail(tailLen);
      if (pread(m_fd, tail.data(), tailLen, (off_t)(fileSize - tailLen)) != (ssize_t)tailLen)
         Fail("cannot read the end of %s", path.c_str());
      long at = -1;
      for (long i = (long)tailLen - 22; i >= 0; i--)
         if (U32(&tail[i]) == 0x06054b50u) {
            at = i;
            break;
         }
      if (at < 0) {
         // no end record: the raw image itself, unless its name says zip (a download or a copy that stopped early)
         if (name.size() > 4 && strcasecmp(name.c_str() + name.size() - 4, ".zip") == 0)
            Fail("%s is not a complete zip file (a download or a copy that stopped early?)", name.c_str());
         return;
      }
      uint64_t entries = U16(&tail[at + 10]), cdSize = U32(&tail[at + 12]), cdOff = U32(&tail[at + 16]);
      if (at >= 20 && U32(&tail[at - 20]) == 0x07064b50u) {
         uint8_t rec[56];
         const uint64_t recOff = U64(&tail[at - 20 + 8]);
         if (pread(m_fd, rec, sizeof(rec), (off_t)recOff) != (ssize_t)sizeof(rec) || U32(rec) != 0x06064b50u)
            Fail("%s: no ZIP64 end record where its locator points", name.c_str());
         entries = U64(rec + 32);
         cdSize = U64(rec + 40);
         cdOff = U64(rec + 48);
      }
      if (cdSize > (64u << 20) || cdOff + cdSize > fileSize)
         Fail("%s: its central directory is not inside the file", name.c_str());
      vector<uint8_t> cd((size_t)cdSize);
      if (pread(m_fd, cd.data(), cd.size(), (off_t)cdOff) != (ssize_t)cd.size())
         Fail("cannot read the central directory of %s", name.c_str());
      uint64_t bestSize = 0, bestComp = 0, bestLocal = 0;
      int bestMethod = -1;
      string bestName;
      size_t o = 0;
      for (uint64_t i = 0; i < entries && o + 46 <= cd.size() && U32(&cd[o]) == 0x02014b50u; i++) {
         const unsigned method = U16(&cd[o + 10]), nlen = U16(&cd[o + 28]), elen = U16(&cd[o + 30]), clen = U16(&cd[o + 32]);
         uint64_t csize = U32(&cd[o + 20]), usize = U32(&cd[o + 24]), local = U32(&cd[o + 42]);
         if (o + 46 + nlen + elen > cd.size())
            break;
         size_t x = o + 46 + nlen;
         const size_t xEnd = x + elen;
         while (x + 4 <= xEnd) {
            const unsigned id = U16(&cd[x]), len = U16(&cd[x + 2]);
            if (id == 1) { // ZIP64: the fields that did not fit, in this order
               size_t f = x + 4;
               if (usize == 0xffffffffu && f + 8 <= xEnd) { usize = U64(&cd[f]); f += 8; }
               if (csize == 0xffffffffu && f + 8 <= xEnd) { csize = U64(&cd[f]); f += 8; }
               if (local == 0xffffffffu && f + 8 <= xEnd) { local = U64(&cd[f]); f += 8; }
            }
            x += 4 + len;
         }
         if (usize > bestSize) {
            bestSize = usize;
            bestComp = csize;
            bestLocal = local;
            bestMethod = (int)method;
            bestName.assign((const char*)&cd[o + 46], nlen);
         }
         o += 46 + nlen + elen + clen;
      }
      if (bestMethod != 0 && bestMethod != 8)
         Fail("%s: no entry this reads (stored or deflated)", name.c_str());
      uint8_t lh[30];
      if (pread(m_fd, lh, sizeof(lh), (off_t)bestLocal) != (ssize_t)sizeof(lh) || U32(lh) != 0x04034b50u)
         Fail("%s: no local header for %s", name.c_str(), bestName.c_str());
      m_zip = true;
      m_method = bestMethod;
      m_dataOff = bestLocal + 30 + U16(lh + 26) + U16(lh + 28);
      m_compSize = bestComp;
      size = bestSize;
      name = bestName;
      m_in.resize(1 << 20);
   }
   ~Card()
   {
      if (m_zOpen)
         inflateEnd(&m_z);
      if (m_fd >= 0)
         close(m_fd);
   }

   void Restart()
   {
      pos = 0;
      m_filePos = m_dataOff;
      m_compLeft = m_compSize;
      if (m_zip && m_method == 8) {
         if (m_zOpen)
            inflateEnd(&m_z);
         memset(&m_z, 0, sizeof(m_z));
         if (inflateInit2(&m_z, -MAX_WBITS) != Z_OK)
            Fail("inflate does not start");
         m_zOpen = true;
         m_zEnd = false;
      }
   }

   size_t Read(uint8_t* dst, size_t n)
   {
      size_t got = 0;
      if (!m_zip || m_method == 0) {
         const uint64_t left = size - pos;
         n = (size_t)std::min<uint64_t>(n, left);
         while (got < n) {
            const ssize_t r = pread(m_fd, dst + got, n - got, (off_t)(m_filePos + pos + got));
            if (r <= 0)
               break;
            got += (size_t)r;
         }
      }
      else {
         m_z.next_out = dst;
         m_z.avail_out = (uInt)n;
         while (m_z.avail_out && !m_zEnd) {
            if (m_z.avail_in == 0 && m_compLeft) {
               const size_t want = (size_t)std::min<uint64_t>(m_in.size(), m_compLeft);
               const ssize_t r = pread(m_fd, m_in.data(), want, (off_t)m_filePos);
               if (r <= 0)
                  Fail("%s: the file ends inside the image's data", m_path.c_str());
               m_filePos += (uint64_t)r;
               m_compLeft -= (uint64_t)r;
               m_z.next_in = m_in.data();
               m_z.avail_in = (uInt)r;
            }
            const int rc = inflate(&m_z, Z_NO_FLUSH);
            if (rc == Z_STREAM_END)
               m_zEnd = true;
            else if (rc != Z_OK && rc != Z_BUF_ERROR)
               Fail("%s: the image's data does not inflate (%d)", m_path.c_str(), rc);
            else if (rc == Z_BUF_ERROR && m_z.avail_in == 0 && !m_compLeft)
               break;
         }
         got = n - m_z.avail_out;
      }
      pos += got;
      total += got;
      return got;
   }

   void SkipTo(uint64_t to)
   {
      if (!m_zip || m_method == 0) {
         if (to > pos)
            total += 0; // a seek, nothing read
         pos = to;
         return;
      }
      if (m_scratch.empty())
         m_scratch.resize(1 << 20);
      while (pos < to) {
         const size_t n = (size_t)std::min<uint64_t>(m_scratch.size(), to - pos);
         if (Read(m_scratch.data(), n) == 0)
            Fail("the image ends at %llu, before %llu", (unsigned long long)pos, (unsigned long long)to);
      }
   }

   uint64_t pos = 0, size = 0, total = 0;
   string name;

private:
   string m_path;
   int m_fd = -1;
   bool m_zip = false, m_zOpen = false, m_zEnd = false;
   int m_method = 0;
   uint64_t m_dataOff = 0, m_compSize = 0, m_compLeft = 0, m_filePos = 0;
   z_stream m_z {};
   vector<uint8_t> m_in, m_scratch;
};

// ---- one ext2/3/4 file system of the stream ---------------------------------------------------------

struct Inode {
   uint32_t ino = 0;
   uint16_t mode = 0;
   uint64_t size = 0;
   uint32_t flags = 0, mtime = 0;
   uint8_t iblock[60] = {};
   int64_t want = 0;     // blocks named and not yet taken from the stream
   uint64_t written = 0;
   bool sparse = false;  // has holes or never-written extents
   struct Run { uint64_t start, end; uint32_t crc; };
   vector<Run> runs;     // each run of bytes written in file order
   vector<std::pair<uint32_t, string>> entries; // a directory's
};

class Ext {
public:
   Ext(Card& card, uint64_t start, const string& tmp, std::set<string> skip)
      : m_card(card), m_start(start), m_tmp(tmp), m_skip(std::move(skip))
   {
   }
   ~Ext() { CloseFiles(); }

   std::map<uint32_t, Inode> inodes;
   std::set<uint32_t> excluded;
   uint64_t dataBytes = 0, skippedBytes = 0, fileBytes = 0; // fileBytes: the sizes of the regular files met so far
   int passes = 0;
   std::function<void()> tick;
   const std::set<string>& Skip() const { return m_skip; }

   void Open()
   {
      m_card.Restart();
      m_card.SkipTo(m_start + 1024);
      uint8_t sb[1024];
      if (m_card.Read(sb, sizeof(sb)) != sizeof(sb) || U16(sb + 56) != 0xEF53)
         Fail("no ext file system at byte %llu", (unsigned long long)m_start);
      m_icount = U32(sb);
      m_bcount = U32(sb + 4);
      m_first = U32(sb + 20);
      m_bs = 1024u << U32(sb + 24);
      m_bpg = U32(sb + 32);
      m_ipg = U32(sb + 40);
      const uint32_t rev = U32(sb + 76);
      m_isz = rev ? U16(sb + 88) : 128;
      m_firstIno = rev ? U32(sb + 84) : 11;
      const uint32_t compat = U32(sb + 92), incompat = U32(sb + 96), ro = U32(sb + 100);
      static const struct { uint32_t bit; const char* name; } refused[] = { { 0x80, "64bit" }, { 0x10, "meta_bg" }, { 0x8000, "inline_data" }, { 0x10000, "encrypt" }, { 0x1, "compression" } };
      for (const auto& r : refused)
         if (incompat & r.bit)
            Fail("the file system has %s, which this does not read", r.name);
      m_gdtCsum = (ro & 0x10) || (ro & 0x400);
      m_groups = (m_bcount - m_first + m_bpg - 1) / m_bpg;
      Say("ext file system: %u blocks of %u, %u groups, %u inodes of %u bytes, features %x/%x/%x", m_bcount, m_bs, m_groups, m_icount, m_isz, compat, incompat, ro);
      const uint64_t gdtBlock = m_first + 1;
      m_card.SkipTo(m_start + gdtBlock * m_bs);
      vector<uint8_t> gdt((size_t)(((uint64_t)m_groups * 32 + m_bs - 1) / m_bs) * m_bs);
      if (m_card.Read(gdt.data(), gdt.size()) < (size_t)m_groups * 32)
         Fail("the image ends inside the group descriptors");
      m_c0 = gdtBlock + gdt.size() / m_bs;
      const uint32_t perBlock = m_bs / m_isz;
      uint64_t tables = 0;
      for (uint32_t g = 0; g < m_groups; g++) {
         const uint32_t itable = U32(&gdt[g * 32 + 8]);
         const uint16_t flags = U16(&gdt[g * 32 + 18]), unused = U16(&gdt[g * 32 + 28]);
         if (m_gdtCsum && (flags & 1))
            continue; // INODE_UNINIT: no inode of this group is in use
         const uint32_t used = m_ipg - (m_gdtCsum ? unused : 0);
         const uint32_t n = (used + perBlock - 1) / perBlock;
         if (n > 0) {
            Want(itable, n, ITABLE, nullptr, g, itable);
            tables += n;
         }
      }
      Say("inode tables to read: %llu blocks (%.1f MB)", (unsigned long long)tables, (double)tables * m_bs / 1e6);
   }

   // After Open(): takes every wanted block; returns the number of passes over the stream
   int Run(int maxPasses = 8)
   {
      for (;;) {
         passes++;
         OnePass();
         if (m_late.empty())
            return passes;
         if (passes >= maxPasses)
            Fail("%zu block runs still wanted after %d passes", m_late.size(), passes);
         Say("pass %d done at block %llu; %zu block runs had passed before they were named: another pass", passes, (unsigned long long)m_c0, m_late.size());
         vector<Wanted> late;
         late.swap(m_late);
         m_c0 = 0;
         for (const Wanted& w : late)
            Push(w.block, w.n, w.kind, w.ino, w.a0, w.a1);
         m_card.Restart();
      }
   }

   void CloseFiles()
   {
      for (const auto& f : m_fds)
         close(f.second);
      m_fds.clear();
      m_fdOrder.clear();
   }

   // (relative path, inode or nullptr) for everything under a directory inode, a directory before what it holds
   void Walk(uint32_t dirIno, const string& rel, vector<std::pair<string, Inode*>>& out)
   {
      const auto it = inodes.find(dirIno);
      if (it == inodes.end() || !S_ISDIR(it->second.mode))
         return;
      Inode& d = it->second;
      if (d.want)
         Fail("directory %s (inode %u): %lld of its blocks were not read", rel.empty() ? "/" : rel.c_str(), dirIno, (long long)d.want);
      vector<std::pair<uint32_t, string>> sorted = d.entries;
      std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
      for (const auto& e : sorted) {
         const string path = rel.empty() ? e.second : rel + '/' + e.second;
         const auto c = inodes.find(e.first);
         Inode* const child = c == inodes.end() ? nullptr : &c->second;
         out.emplace_back(path, child);
         if (child && S_ISDIR(child->mode))
            Walk(e.first, path, out);
      }
   }

   uint32_t BlockSize() const { return m_bs; }

private:
   enum Kind { ITABLE, INDIRECT, EXTNODE, DIRBLOCK, DATA };
   struct Wanted {
      uint64_t block, seq, n;
      Kind kind;
      Inode* ino;
      int64_t a0, a1;
      bool operator>(const Wanted& o) const { return block != o.block ? block > o.block : seq > o.seq; }
   };

   void Want(uint64_t block, uint64_t n, Kind kind, Inode* ino, int64_t a0, int64_t a1)
   {
      if (block + n > m_bcount || block < 1)
         Fail("inode %u names blocks %llu+%llu outside the file system", ino ? ino->ino : 0, (unsigned long long)block, (unsigned long long)n);
      if (ino)
         ino->want += (int64_t)n;
      Push(block, n, kind, ino, a0, a1);
   }

   void Push(uint64_t block, uint64_t n, Kind kind, Inode* ino, int64_t a0, int64_t a1)
   {
      if (block < m_c0) {
         const uint64_t behind = std::min<uint64_t>(n, m_c0 - block);
         m_late.push_back({ block, ++m_seq, behind, kind, ino, a0, a1 });
         if (behind == n)
            return;
         block += behind;
         n -= behind;
         if (kind == DATA)
            a0 += (int64_t)behind;
      }
      m_heap.push({ block, ++m_seq, n, kind, ino, a0, a1 });
   }

   void OnITable(uint64_t block, const uint8_t* data, int64_t g, int64_t itable)
   {
      bool any = false;
      for (uint32_t i = 0; i < m_bs && !any; i++)
         any = data[i] != 0;
      if (!any)
         return;
      const uint32_t perBlock = m_bs / m_isz;
      const uint32_t base = (uint32_t)g * m_ipg + (uint32_t)(block - (uint64_t)itable) * perBlock + 1;
      for (uint32_t i = 0; i < perBlock; i++) {
         const uint8_t* const o = data + i * m_isz;
         const uint16_t mode = U16(o);
         const uint32_t number = base + i;
         if (!mode || (number < m_firstIno && number != 2))
            continue; // not in use, or one of the file system's own (journal, resize inode)
         const uint32_t dtime = U32(o + 20);
         const uint16_t links = U16(o + 26);
         const unsigned kind = mode & S_IFMT;
         if (dtime || !links || (kind != S_IFDIR && kind != S_IFREG && kind != S_IFLNK))
            continue;
         Inode& ino = inodes[number];
         ino.ino = number;
         ino.mode = mode;
         ino.size = U32(o + 4);
         if (kind == S_IFREG) {
            ino.size |= (uint64_t)U32(o + 108) << 32;
            fileBytes += ino.size;
         }
         ino.mtime = U32(o + 16);
         ino.flags = U32(o + 32);
         memcpy(ino.iblock, o + 40, 60);
         // a symbolic link of under 60 bytes is in the inode itself; a longer one is a block of data
         if (kind != S_IFLNK || ino.size >= 60)
            MapInode(ino);
      }
   }

   void MapInode(Inode& ino)
   {
      if (ino.flags & 0x10000000u)
         Fail("inode %u has inline data", ino.ino);
      if (ino.flags & 0x80000u) {
         OnExtentNode(ino.iblock, ino);
         return;
      }
      const uint64_t nblocks = (ino.size + m_bs - 1) / m_bs;
      uint32_t ptr[15];
      memcpy(ptr, ino.iblock, 60);
      bool have = false;
      uint64_t runBlock = 0, runLogical = 0, runCount = 0;
      for (uint64_t i = 0; i < std::min<uint64_t>(12, nblocks); i++) {
         if (!ptr[i])
            ino.sparse = true;
         else if (have && ptr[i] == runBlock + runCount && i == runLogical + runCount)
            runCount++;
         else {
            if (have)
               Leaf(ino, runLogical, runBlock, runCount);
            have = true;
            runBlock = ptr[i];
            runLogical = i;
            runCount = 1;
         }
      }
      if (have)
         Leaf(ino, runLogical, runBlock, runCount);
      const uint64_t per = m_bs / 4;
      uint64_t base = 12, span = per;
      for (int level = 1; level <= 3; level++) {
         if (nblocks > base) {
            if (ptr[11 + level])
               Want(ptr[11 + level], 1, INDIRECT, &ino, level, (int64_t)base);
            else
               ino.sparse = true;
         }
         base += span;
         span *= per;
      }
   }

   void OnIndirect(const uint8_t* data, Inode& ino, int64_t level, int64_t base)
   {
      const uint64_t per = m_bs / 4, nblocks = (ino.size + m_bs - 1) / m_bs;
      uint64_t span = 1;
      for (int i = 1; i < level; i++)
         span *= per;
      bool have = false;
      uint64_t runBlock = 0, runLogical = 0, runCount = 0;
      for (uint64_t i = 0; i < per; i++) {
         const uint64_t logical = (uint64_t)base + i * span;
         if (logical >= nblocks)
            break;
         const uint32_t p = U32(data + i * 4);
         if (!p)
            ino.sparse = true;
         else if (level > 1)
            Want(p, 1, INDIRECT, &ino, level - 1, (int64_t)logical);
         else if (have && p == runBlock + runCount && logical == runLogical + runCount)
            runCount++;
         else {
            if (have)
               Leaf(ino, runLogical, runBlock, runCount);
            have = true;
            runBlock = p;
            runLogical = logical;
            runCount = 1;
         }
      }
      if (have)
         Leaf(ino, runLogical, runBlock, runCount);
   }

   void OnExtentNode(const uint8_t* data, Inode& ino)
   {
      if (U16(data) != 0xF30A)
         Fail("inode %u: no extent header", ino.ino);
      const unsigned entries = U16(data + 2), depth = U16(data + 6);
      for (unsigned i = 0; i < entries; i++) {
         const uint8_t* const o = data + 12 + 12 * i;
         if (depth)
            Want((uint64_t)U32(o + 4) | (uint64_t)U16(o + 8) << 32, 1, EXTNODE, &ino, 0, 0);
         else {
            const uint32_t lblk = U32(o);
            const unsigned n = U16(o + 4);
            const uint64_t block = (uint64_t)U32(o + 8) | (uint64_t)U16(o + 6) << 32;
            if (n > 32768)
               ino.sparse = true; // allocated, never written: reads as zeros
            else if (n)
               Leaf(ino, lblk, block, n);
         }
      }
   }

   void Leaf(Inode& ino, uint64_t logical, uint64_t block, uint64_t n)
   {
      if (S_ISDIR(ino.mode))
         Want(block, n, DIRBLOCK, &ino, 0, 0);
      else
         Want(block, n, DATA, &ino, (int64_t)logical, 0);
   }

   void OnDir(const uint8_t* data, Inode& ino)
   {
      const bool out = excluded.count(ino.ino) != 0;
      uint32_t o = 0;
      while (o + 8 <= m_bs) {
         const uint32_t child = U32(data + o);
         const unsigned rec = U16(data + o + 4), nlen = data[o + 6];
         if (rec < 8)
            break;
         if (child && nlen && o + 8 + nlen <= m_bs) {
            const string name((const char*)data + o + 8, nlen);
            if (name != "." && name != "..") {
               ino.entries.emplace_back(child, name);
               if (out || (ino.ino == 2 && m_skip.count(name)))
                  excluded.insert(child);
            }
         }
         o += rec;
      }
   }

   int Fd(const Inode& ino)
   {
      const auto it = m_fds.find(ino.ino);
      if (it != m_fds.end())
         return it->second;
      if (m_fds.size() >= 48) {
         const uint32_t oldest = m_fdOrder.front();
         m_fdOrder.erase(m_fdOrder.begin());
         close(m_fds[oldest]);
         m_fds.erase(oldest);
      }
      const string path = m_tmp + '/' + std::to_string(ino.ino);
      const int fd = open(path.c_str(), O_WRONLY | O_CREAT, 0644);
      if (fd < 0)
         Fail("cannot write %s: %s", path.c_str(), strerror(errno));
      m_fds[ino.ino] = fd;
      m_fdOrder.push_back(ino.ino);
      return fd;
   }

   void OnData(const uint8_t* data, size_t len, Inode& ino, uint64_t logical)
   {
      const uint64_t off = logical * m_bs;
      if (off >= ino.size)
         return;
      if (off + len > ino.size)
         len = (size_t)(ino.size - off);
      if (excluded.count(ino.ino)) {
         skippedBytes += len;
         return;
      }
      const int fd = Fd(ino);
      size_t done = 0;
      while (done < len) {
         const ssize_t w = pwrite(fd, data + done, len - done, (off_t)(off + done));
         if (w <= 0)
            Fail("writing inode %u: %s", ino.ino, strerror(errno));
         done += (size_t)w;
      }
      if (!ino.runs.empty() && ino.runs.back().end == off) {
         ino.runs.back().end = off + len;
         ino.runs.back().crc = (uint32_t)crc32(ino.runs.back().crc, data, (uInt)len);
      }
      else
         ino.runs.push_back({ off, off + len, (uint32_t)crc32(0, data, (uInt)len) });
      ino.written += len;
      dataBytes += len;
   }

   void OnePass()
   {
      constexpr size_t kChunk = 8u << 20;
      if (m_buf.empty())
         m_buf.resize(kChunk);
      while (!m_heap.empty()) {
         if (m_heap.top().block > m_c0)
            m_c0 = m_heap.top().block;
         if (m_card.pos != m_start + m_c0 * m_bs)
            m_card.SkipTo(m_start + m_c0 * m_bs);
         const size_t wantBytes = (size_t)std::min<uint64_t>(kChunk, (m_bcount - m_c0) * (uint64_t)m_bs);
         const size_t got = m_card.Read(m_buf.data(), wantBytes);
         const uint64_t nb = got / m_bs;
         if (!nb)
            Fail("the image ends inside the file system (block %llu)", (unsigned long long)m_c0);
         const uint64_t c0 = m_c0, end = m_c0 + nb;
         while (!m_heap.empty() && m_heap.top().block < end) {
            const Wanted w = m_heap.top();
            m_heap.pop();
            const uint64_t take = std::min<uint64_t>(w.n, end - w.block);
            if (w.ino)
               w.ino->want -= (int64_t)take;
            const uint8_t* const part = m_buf.data() + (w.block - c0) * m_bs;
            if (w.kind == DATA) {
               OnData(part, (size_t)(take * m_bs), *w.ino, (uint64_t)w.a0);
               if (take < w.n)
                  m_heap.push({ w.block + take, w.seq, w.n - take, w.kind, w.ino, w.a0 + (int64_t)take, w.a1 });
            }
            else {
               if (take < w.n)
                  m_heap.push({ w.block + take, w.seq, w.n - take, w.kind, w.ino, w.a0, w.a1 });
               for (uint64_t i = 0; i < take; i++) {
                  // a copy: a handler names more blocks, and the heap may grow while it reads this one
                  memcpy(m_block, part + i * m_bs, m_bs);
                  switch (w.kind) {
                  case ITABLE: OnITable(w.block + i, m_block, w.a0, w.a1); break;
                  case INDIRECT: OnIndirect(m_block, *w.ino, w.a0, w.a1); break;
                  case EXTNODE: OnExtentNode(m_block, *w.ino); break;
                  case DIRBLOCK: OnDir(m_block, *w.ino); break;
                  default: break;
                  }
               }
            }
         }
         m_c0 = end;
         if (tick)
            tick();
      }
   }

   Card& m_card;
   uint64_t m_start;
   string m_tmp;
   std::set<string> m_skip;
   uint32_t m_icount = 0, m_bcount = 0, m_first = 0, m_bs = 1024, m_bpg = 0, m_ipg = 0, m_isz = 128, m_firstIno = 11, m_groups = 0;
   bool m_gdtCsum = false;
   uint64_t m_c0 = 0, m_seq = 0;
   std::priority_queue<Wanted, vector<Wanted>, std::greater<Wanted>> m_heap;
   vector<Wanted> m_late;
   std::map<uint32_t, int> m_fds;
   vector<uint32_t> m_fdOrder;
   vector<uint8_t> m_buf;
   uint8_t m_block[4096] = {};
};

// The file's CRC-32 from its runs; false when they do not cover the file end to end
bool CrcOfRuns(Inode& ino, uint32_t& out)
{
   std::sort(ino.runs.begin(), ino.runs.end(), [](const Inode::Run& a, const Inode::Run& b) { return a.start < b.start; });
   uint32_t crc = 0;
   uint64_t at = 0;
   for (const Inode::Run& r : ino.runs) {
      if (r.start != at)
         return false;
      crc = at ? (uint32_t)crc32_combine(crc, r.crc, (z_off_t)(r.end - r.start)) : r.crc;
      at = r.end;
   }
   out = crc;
   return at == ino.size;
}

uint32_t CrcOfFile(const string& path)
{
   uint32_t crc = 0;
   const int fd = open(path.c_str(), O_RDONLY);
   if (fd < 0)
      Fail("cannot read %s back: %s", path.c_str(), strerror(errno));
   vector<uint8_t> buf(4 << 20);
   for (;;) {
      const ssize_t r = read(fd, buf.data(), buf.size());
      if (r <= 0)
         break;
      crc = (uint32_t)crc32(crc, buf.data(), (uInt)r);
   }
   close(fd);
   return crc;
}

void CopyFile(const string& from, const string& to)
{
   const int a = open(from.c_str(), O_RDONLY), b = open(to.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
   if (a < 0 || b < 0)
      Fail("cannot copy %s to %s: %s", from.c_str(), to.c_str(), strerror(errno));
   vector<uint8_t> buf(4 << 20);
   for (;;) {
      const ssize_t r = read(a, buf.data(), buf.size());
      if (r <= 0)
         break;
      for (ssize_t done = 0; done < r;) {
         const ssize_t w = write(b, buf.data() + done, (size_t)(r - done));
         if (w <= 0)
            Fail("writing %s: %s", to.c_str(), strerror(errno));
         done += w;
      }
   }
   close(a);
   close(b);
}

// ---- the sets (generated from VPMU's builder table: backport/tools/spike2-probe/sets/sets2inc.py) -----

struct SetRom { const char* name; uint32_t size, crc; };
struct SetRow { const char* set; const char* folder; const char* title; const SetRom* roms; unsigned count; };
#include "spike2_sets.inc"

// The coils' numbers by name, of the titles that have an older program without them (spike2_coilnames.inc)
struct CoilName { const char* name; unsigned number; };
struct CoilNames { const char* set; const CoilName* coils; unsigned count; };
#include "spike2_coilnames.inc"

// by the card's folder: the version that has the numbers and the older one are the same title
const CoilNames* FindCoilNames(const string& folder)
{
   for (const CoilNames& c : kCoilNames)
      for (const SetRow& s : kSets)
         if (!strcmp(s.set, c.set) && folder == s.folder)
            return &c;
   return nullptr;
}

struct FileSum { uint64_t size; uint32_t crc; };

// The set a game folder is: every game-folder ROM of the set there, with its size and CRC-32
const SetRow* FindSet(const string& folder, const std::map<string, FileSum>& files, string& text)
{
   const SetRow* nearest = nullptr;
   unsigned nearestBad = 0;
   string nearestWhy;
   bool any = false;
   for (const SetRow& s : kSets) {
      if (folder != s.folder)
         continue;
      any = true;
      unsigned bad = 0;
      string why;
      for (unsigned i = 0; i < s.count; i++) {
         const SetRom& r = s.roms[i];
         const auto it = files.find(r.name);
         char one[300] = {};
         if (it == files.end())
            snprintf(one, sizeof(one), "%s missing", r.name);
         else if (it->second.size != r.size)
            snprintf(one, sizeof(one), "%s size %llu, the set has %u", r.name, (unsigned long long)it->second.size, r.size);
         else if (it->second.crc != r.crc)
            snprintf(one, sizeof(one), "%s crc %08x, the set has %08x", r.name, it->second.crc, r.crc);
         if (one[0]) {
            if (bad < 4)
               why += (why.empty() ? "" : "; ") + string(one);
            bad++;
         }
      }
      if (!bad) {
         char line[300];
         snprintf(line, sizeof(line), "%s (%s): all %u game-folder ROMs equal by size and CRC-32", s.set, s.title, s.count);
         text = line;
         return &s;
      }
      if (!nearest || bad < nearestBad) {
         nearest = &s;
         nearestBad = bad;
         nearestWhy = why;
      }
   }
   if (!any)
      text = "no set is made from a folder \"" + folder + "\"";
   else {
      char line[1400];
      snprintf(line, sizeof(line), "NO SET MATCHES; nearest %s (%s): %u of %u differ: %s", nearest->set, nearest->title, nearestBad, nearest->count, nearestWhy.c_str());
      text = line;
   }
   return nullptr;
}

// ---- the OS partition as a tar ---------------------------------------------------------------------

class Tar {
public:
   explicit Tar(const string& path) : m_path(path)
   {
      m_f = fopen(path.c_str(), "wb");
      if (!m_f)
         Fail("cannot write %s: %s", path.c_str(), strerror(errno));
   }
   ~Tar()
   {
      if (m_f)
         fclose(m_f);
   }
   void Entry(const string& name, char type, unsigned mode, uint64_t size, uint32_t mtime, const string& link)
   {
      if (name.size() > 100)
         Long('L', name);
      if (link.size() > 100)
         Long('K', link);
      Header(name, type, mode, size, mtime, link);
   }
   void Data(const string& file, uint64_t size)
   {
      const int fd = open(file.c_str(), O_RDONLY);
      if (fd < 0)
         Fail("cannot read %s: %s", file.c_str(), strerror(errno));
      vector<uint8_t> buf(1 << 20);
      uint64_t left = size;
      while (left) {
         const ssize_t r = read(fd, buf.data(), (size_t)std::min<uint64_t>(buf.size(), left));
         if (r <= 0)
            Fail("%s is shorter than its inode says", file.c_str());
         Write(buf.data(), (size_t)r);
         left -= (uint64_t)r;
      }
      close(fd);
      Pad(size);
   }
   void Close()
   {
      const uint8_t zero[1024] = {};
      Write(zero, sizeof(zero));
      if (fclose(m_f) != 0) {
         m_f = nullptr;
         Fail("writing %s: %s", m_path.c_str(), strerror(errno));
      }
      m_f = nullptr;
   }

private:
   void Write(const void* p, size_t n)
   {
      if (fwrite(p, 1, n, m_f) != n)
         Fail("writing %s: %s", m_path.c_str(), strerror(errno));
   }
   void Pad(uint64_t size)
   {
      const uint8_t zero[512] = {};
      if (size % 512)
         Write(zero, (size_t)(512 - size % 512));
   }
   void Long(char type, const string& text) // GNU: the name (or the link's target) as an entry of its own before the header
   {
      Header("././@LongLink", type, 0, text.size() + 1, 0, "");
      Write(text.c_str(), text.size() + 1);
      Pad(text.size() + 1);
   }
   void Header(const string& name, char type, unsigned mode, uint64_t size, uint32_t mtime, const string& link)
   {
      char h[512] = {};
      snprintf(h, 101, "%s", name.c_str()); // cut at 100: a longer one was given in full before
      snprintf(h + 100, 8, "%07o", mode & 0777);
      snprintf(h + 108, 8, "%07o", 0);
      snprintf(h + 116, 8, "%07o", 0);
      snprintf(h + 124, 12, "%011llo", (unsigned long long)size);
      snprintf(h + 136, 12, "%011o", mtime);
      memset(h + 148, ' ', 8);
      h[156] = type;
      snprintf(h + 157, 101, "%s", link.c_str());
      memcpy(h + 257, "ustar  ", 8); // GNU's magic and version
      snprintf(h + 265, 32, "root");
      snprintf(h + 297, 32, "root");
      unsigned sum = 0;
      for (int i = 0; i < 512; i++)
         sum += (unsigned char)h[i];
      snprintf(h + 148, 8, "%06o", sum);
      h[155] = ' ';
      Write(h, 512);
   }
   string m_path;
   FILE* m_f = nullptr;
};

void WriteOsTar(Ext& fs, const string& files, const string& out)
{
   vector<std::pair<string, Inode*>> all;
   fs.Walk(2, "", all);
   unsigned dirs = 0, regs = 0, links = 0, same = 0;
   uint64_t bytes = 0;
   std::map<uint32_t, string> first;
   Tar tar(out);
   for (const auto& e : all) {
      const string& rel = e.first;
      Inode* const ino = e.second;
      if (!ino || fs.Skip().count(rel.substr(0, rel.find('/'))))
         continue;
      // the permission bits only: the stage is unpacked and run by an ordinary user
      const unsigned mode = ino->mode & 0777;
      if (S_ISDIR(ino->mode)) {
         tar.Entry("./" + rel + '/', '5', mode, 0, ino->mtime, "");
         dirs++;
      }
      else if (S_ISLNK(ino->mode)) {
         string target;
         if (ino->size < 60)
            target.assign((const char*)ino->iblock, (size_t)ino->size);
         else {
            const string part = files + '/' + std::to_string(ino->ino);
            const int fd = open(part.c_str(), O_RDONLY);
            target.resize((size_t)ino->size);
            if (fd < 0 || read(fd, &target[0], target.size()) != (ssize_t)target.size())
               Fail("the symbolic link %s was not read", rel.c_str());
            close(fd);
         }
         tar.Entry("./" + rel, '2', mode, 0, ino->mtime, target);
         links++;
      }
      else if (first.count(ino->ino)) {
         tar.Entry("./" + rel, '1', mode, 0, ino->mtime, "./" + first[ino->ino]);
         same++;
      }
      else {
         if (ino->want || (ino->written != ino->size && !ino->sparse))
            Fail("%s of the OS partition was not read whole", rel.c_str());
         const string part = files + '/' + std::to_string(ino->ino);
         struct stat st;
         if (stat(part.c_str(), &st) != 0)
            close(open(part.c_str(), O_WRONLY | O_CREAT, 0644));
         if (stat(part.c_str(), &st) != 0 || (uint64_t)st.st_size != ino->size)
            if (truncate(part.c_str(), (off_t)ino->size) != 0)
               Fail("cannot size %s: %s", part.c_str(), strerror(errno));
         tar.Entry("./" + rel, '0', mode, ino->size, ino->mtime, "");
         tar.Data(part, ino->size);
         first[ino->ino] = rel;
         regs++;
         bytes += ino->size;
      }
   }
   tar.Close();
   Say("OS stage %s: %u directories, %u files (%.0f MB), %u symbolic links, %u second names", out.c_str(), dirs, regs, (double)bytes / 1e6, links, same);
}

// ---- the game program's device tables, and the map with the factory numbers ---------------------------

struct Elf32 {
   vector<uint8_t> b;
   struct Seg { uint32_t va, off, size, flags; };
   vector<Seg> seg;
   bool Load(const string& path)
   {
      FILE* const f = fopen(path.c_str(), "rb");
      if (!f)
         return false;
      fseek(f, 0, SEEK_END);
      const long n = ftell(f);
      fseek(f, 0, SEEK_SET);
      b.resize(n > 0 ? (size_t)n : 0);
      const bool ok = n > 52 && fread(b.data(), 1, b.size(), f) == b.size();
      fclose(f);
      if (!ok || memcmp(b.data(), "\177ELF", 4) != 0 || b[4] != 1 || b[5] != 1)
         return false;
      const uint32_t phoff = U32(&b[28]);
      const unsigned phentsize = U16(&b[42]), phnum = U16(&b[44]);
      for (unsigned i = 0; i < phnum; i++) {
         const size_t o = phoff + (size_t)i * phentsize;
         if (o + 32 > b.size())
            return false;
         if (U32(&b[o]) == 1)
            seg.push_back({ U32(&b[o + 8]), U32(&b[o + 4]), U32(&b[o + 16]), U32(&b[o + 24]) });
      }
      return true;
   }
   // the file offset of n bytes at an address, or -1
   long Off(uint32_t va, uint32_t n = 1) const
   {
      for (const Seg& s : seg)
         if (s.va <= va && (uint64_t)va + n <= (uint64_t)s.va + s.size)
            return (long)(s.off + (va - s.va));
      return -1;
   }
   bool Str(uint32_t va, string& out, size_t limit = 96) const
   {
      const long o = Off(va);
      if (o < 0)
         return false;
      size_t e = (size_t)o;
      while (e < b.size() && e < (size_t)o + limit && b[e])
         e++;
      if (e == (size_t)o || e >= b.size() || b[e])
         return false;
      for (size_t i = (size_t)o; i < e; i++)
         if (b[i] < 32 || b[i] >= 127)
            return false;
      out.assign((const char*)&b[(size_t)o], e - (size_t)o);
      return true;
   }
};

struct Desc { uint32_t p, c, s; };
struct Device { string name; unsigned slot, place, kind; };

string Upper(string s)
{
   for (char& ch : s)
      ch = (char)toupper((unsigned char)ch);
   return s;
}

// The game program's own device tables (the 2018 "Deadpool" SDK and on): every switch, coil and LED with its
// name, its board and its place on the board, and the factory manual's number for it. Read from the program
// file; nothing runs
struct Numbers { Desc d; unsigned devOff = 0; bool ok = false; };
struct DevTab {
   Elf32 e;
   Desc dd {};
   vector<Device> devs;
   vector<unsigned> nodes;      // the node address of a device's slot
   vector<string> boardNames;
   std::map<unsigned, Numbers> numbers;
   unsigned coilKind = 0, swKind = 0, ledKind = 0;
   bool coilNumbers = true;     // false: an older program, without a table of the coils' numbers
   bool Read(const string& game, string& error);
};

bool DevTab::Read(const string& game, string& error)
{
   if (!e.Load(game)) {
      error = "not a 32-bit little-endian ELF: " + game;
      return false;
   }
   // every {entries, count, size} triple in the writable segment whose table lies inside it
   vector<Desc> desc;
   for (const Elf32::Seg& s : e.seg) {
      if (!(s.flags & 2))
         continue;
      for (uint32_t at = s.off; at + 12 <= s.off + s.size; at += 4) {
         const uint32_t p = U32(&e.b[at]), c = U32(&e.b[at + 4]), sz = U32(&e.b[at + 8]);
         if (s.va <= p && c >= 2 && c <= 4096 && sz >= 8 && sz <= 256 && sz % 4 == 0 && (uint64_t)p + (uint64_t)c * sz <= (uint64_t)s.va + s.size)
            desc.push_back({ p, c, sz });
      }
   }
   // the devices: a name pointer at one offset and a small kind code at another, for (nearly) every entry
   bool found = false;
   unsigned nameOff = 0, slotOff = 0, kindOff = 0;
   std::map<unsigned, unsigned> kinds;
   for (const Desc& d : desc) {
      if (d.c < 60 || d.s < 20 || (found && d.c <= dd.c))
         continue;
      const long o = e.Off(d.p, d.c * d.s);
      if (o < 0)
         continue;
      bool taken = false;
      for (unsigned no = 0; no + 4 <= d.s && !taken; no += 4) {
         unsigned named = 0;
         string tmp;
         for (uint32_t k = 1; k < d.c; k++)
            named += e.Str(U32(&e.b[(size_t)o + k * d.s + no]), tmp) ? 1 : 0;
         if ((double)named < (double)(d.c - 1) * 0.98)
            continue;
         for (unsigned ko = 0; ko + 2 <= d.s && !taken; ko += 2) {
            if (ko >= no && ko < no + 4)
               continue;
            std::map<unsigned, unsigned> count;
            unsigned top = 0;
            for (uint32_t k = 1; k < d.c; k++) {
               const unsigned v = U16(&e.b[(size_t)o + k * d.s + ko]);
               count[v]++;
               top = std::max(top, v);
            }
            if (count.size() < 3 || count.size() > 6 || top > 16 || (count.count(0) && count[0] > 2))
               continue;
            vector<unsigned> by;
            for (const auto& kv : count)
               by.push_back(kv.second);
            std::sort(by.rbegin(), by.rend());
            if (by[2] < 8 || ko < 4)
               continue;
            const unsigned so = ko - 4;
            std::set<unsigned> slots;
            unsigned maxSlot = 0;
            for (uint32_t k = 1; k < d.c; k++) {
               const unsigned v = U16(&e.b[(size_t)o + k * d.s + so]);
               slots.insert(v);
               maxSlot = std::max(maxSlot, v);
            }
            if (maxSlot > 20 || slots.size() < 3)
               continue;
            found = taken = true;
            dd = d;
            nameOff = no;
            slotOff = so;
            kindOff = ko;
            kinds = count;
         }
      }
   }
   if (!found) {
      error = "no device table in the game program";
      return false;
   }
   const long devAt = e.Off(dd.p, dd.c * dd.s);
   devs.assign(dd.c, Device());
   unsigned nslots = 0;
   for (uint32_t k = 0; k < dd.c; k++) {
      const uint8_t* const r = &e.b[(size_t)devAt + k * dd.s];
      e.Str(U32(r + nameOff), devs[k].name);
      devs[k].slot = U16(r + slotOff);
      devs[k].place = U16(r + slotOff + 2);
      devs[k].kind = U16(r + kindOff);
      nslots = std::max(nslots, devs[k].slot + 1);
   }
   // the boards: 16-byte entries, the node address the low byte of one word, different for every slot in use
   for (const Desc& d : desc) {
      if (d.s != 16 || d.c < nslots || d.c > nslots + 4)
         continue;
      const long bo = e.Off(d.p, d.c * d.s);
      if (bo < 0)
         continue;
      static const unsigned offsets[] = { 14, 12, 10, 8 };
      for (const unsigned no : offsets) {
         vector<unsigned> n(d.c);
         for (uint32_t k = 0; k < d.c; k++)
            n[k] = U16(&e.b[(size_t)bo + k * 16 + no]) & 0xff;
         std::set<unsigned> slotsUsed, used;
         bool ok = true;
         for (uint32_t k = 1; k < dd.c; k++)
            slotsUsed.insert(devs[k].slot);
         for (const unsigned sl : slotsUsed) {
            if (n[sl] >= 16 || used.count(n[sl]))
               ok = false;
            used.insert(n[sl]);
         }
         if (ok) {
            nodes = n;
            boardNames.assign(d.c, "");
            for (uint32_t k = 0; k < d.c; k++) {
               const long q = e.Off(U32(&e.b[(size_t)bo + k * 16 + 8]), 4);
               if (q >= 0)
                  e.Str(U32(&e.b[(size_t)q]), boardNames[k]);
            }
            break;
         }
      }
      if (!nodes.empty())
         break;
   }
   if (nodes.empty()) {
      error = "the game program's devices were found, its board table was not";
      return false;
   }
   // a number table per kind: a (number, device) pair of words where the device is one of that kind in every entry, each once
   for (const auto& kv : kinds) {
      const unsigned kind = kv.first;
      if (!kind)
         continue;
      unsigned want = 0;
      for (const Device& dv : devs)
         want += dv.kind == kind ? 1 : 0;
      for (const Desc& t : desc) {
         if ((t.p == dd.p && t.c == dd.c && t.s == dd.s) || t.c < want || t.c > want + 2)
            continue;
         const long to = e.Off(t.p, t.c * t.s);
         if (to < 0)
            continue;
         for (unsigned off = 2; off + 2 <= t.s; off += 2) {
            std::set<unsigned> seen;
            bool ok = true;
            for (uint32_t k = 1; k < t.c && ok; k++) {
               const unsigned i = U16(&e.b[(size_t)to + k * t.s + off]);
               ok = i < dd.c && devs[i].kind == kind && seen.insert(i).second;
            }
            if (ok) {
               numbers[kind] = { t, off, true };
               break;
            }
         }
         if (numbers[kind].ok)
            break;
      }
      if (!numbers[kind].ok)
         numbers.erase(kind);
   }
   // An older version's program (Stranger Things LE 1.12, Batman 66 1.13, Iron Maiden 1.16, Jurassic Park LE 1.15)
   // has the tables of the switches and the LEDs and none of the coils. Their kind is 2 in every SDK seen
   if (numbers.size() == 2 && kinds.count(2) && !numbers.count(2)) {
      coilNumbers = false;
      coilKind = 2;
   }
   else if (numbers.size() < 3) {
      error = "the game program's devices and boards were found, a number table for each of three kinds was not";
      return false;
   }
   // which kind is which: the coils are the fewest, the switches have a flipper button among them
   uint32_t fewest = 0xffffffffu;
   for (const auto& kv : numbers)
      if (coilNumbers && kv.second.d.c < fewest) {
         fewest = kv.second.d.c;
         coilKind = kv.first;
      }
   for (const auto& kv : numbers) {
      const long to = e.Off(kv.second.d.p, kv.second.d.c * kv.second.d.s);
      for (uint32_t k = 1; k < kv.second.d.c && !swKind; k++)
         if (devs[U16(&e.b[(size_t)to + k * kv.second.d.s + kv.second.devOff])].name.find("FLIPPER BUTTON") != string::npos)
            swKind = kv.first;
   }
   for (const auto& kv : numbers)
      if (kv.first != coilKind && kv.first != swKind)
         ledKind = kv.first;
   if (!swKind || !ledKind || swKind == coilKind) {
      error = "the game program's three kinds of device could not be told apart";
      return false;
   }
   return true;
}

// The map as sets/s2devtab.py --padmap writes it; false with the reason when a table is not found
bool ManualMap(const string& game, const string& hexdir, const string& set, const string& folder, string& out, string& error)
{
   DevTab tab;
   if (!tab.Read(game, error))
      return false;
   Elf32& e = tab.e;
   vector<Device>& devs = tab.devs;
   vector<unsigned>& nodes = tab.nodes;
   vector<string>& boardNames = tab.boardNames;
   std::map<unsigned, Numbers>& numbers = tab.numbers;
   const unsigned coilKind = tab.coilKind, swKind = tab.swKind, ledKind = tab.ledKind;
   const auto rows = [&](unsigned kind, const std::function<void(uint32_t k, unsigned number, const Device& dv)>& each) {
      const Numbers& n = numbers[kind];
      const long to = e.Off(n.d.p, n.d.c * n.d.s);
      for (uint32_t k = 1; k < n.d.c; k++) {
         const uint8_t* const r = &e.b[(size_t)to + k * n.d.s + n.devOff];
         each(k, U16(r - 2), devs[U16(r)]);
      }
   };
   // the coils, in the order of the program's table of their numbers; without one, by the numbers the title's newer
   // version has for the same names (any case), the others after them without a number
   vector<std::pair<unsigned, Device>> coils;
   if (tab.coilNumbers)
      rows(coilKind, [&](uint32_t, unsigned number, const Device& dv) { coils.emplace_back(number, dv); });
   else {
      const CoilNames* const known = FindCoilNames(folder);
      if (!known) {
         error = "the game program has no table of the coils' numbers, and no newer version of the title is known to take them from";
         return false;
      }
      unsigned byName = 0;
      vector<bool> taken(known->count, false);
      for (size_t k = 1; k < devs.size(); k++) {
         if (devs[k].kind != coilKind)
            continue;
         unsigned number = 0;
         for (unsigned n = 0; n < known->count && !number; n++)
            if (!taken[n] && Upper(known->coils[n].name) == Upper(devs[k].name)) {
               taken[n] = true;
               number = known->coils[n].number;
               byName++;
            }
         coils.emplace_back(number, devs[k]);
      }
      std::stable_sort(coils.begin(), coils.end(), [](const auto& a, const auto& b) { return a.first - 1 < b.first - 1; }); // 0 goes last
      Say("the game program has no table of the coils' numbers: %u of its %u coils have %s's, by their names", byName, (unsigned)coils.size(), known->set);
   }
   const auto topper = [&](unsigned slot) { return Upper(boardNames[slot]).compare(0, 6, "TOPPER") == 0; };
   char line[400];
   out = "# " + set + " (" + folder + "): the factory manual's numbers, from the game's own tables (spike2-run setup)\n";
   out += "game " + folder + "\nface manual\n";
   // switches: the CPU board's inputs are their number's last three digits + 100, or + 1000 when a switch of
   // the title's own is numbered past 100; a switch on a board named "Topper..." is its number + 120 (VPMU's rules)
   bool high = false;
   unsigned door = 0;
   rows(swKind, [&](uint32_t k, unsigned number, const Device& dv) {
      if (nodes[dv.slot] != 0 && number > 100 && !topper(dv.slot))
         high = true;
      if (dv.name == "COIN DOOR INTERLOCK")
         door = k;
   });
   std::map<unsigned, uint32_t> seen;
   string swids;
   rows(swKind, [&](uint32_t k, unsigned number, const Device& dv) {
      const unsigned node = nodes[dv.slot];
      snprintf(line, sizeof(line), "swid %u %u %u\n", node, dv.place, k);
      swids += line;
      if (!number)
         return;
      const unsigned n = node == 0 ? number % 1000 + (high ? 1000 : 100) : topper(dv.slot) ? number + 120 : number;
      if (seen.count(n)) {
         snprintf(line, sizeof(line), "# switch number %u also on id %u (node %u input %u): the first one, id %u, has the number\n", n, k, node, dv.place, seen[n]);
         out += line;
         return;
      }
      seen[n] = k;
      snprintf(line, sizeof(line), "swrw %u %u\n", n, k);
      out += line;
   });
   if (door) {
      snprintf(line, sizeof(line), "cab coin_door_interlock %u\n", 1000 + door);
      out += line;
   }
   // coils: Driver Reference 1 to 32; any other 51 and up in the table's order; the lower flippers also 48 and 46
   struct Sol { unsigned n, node, idx; };
   vector<Sol> sols;
   unsigned extra = 51, solMax = 68;
   bool haveL = false, haveR = false;
   Sol left {}, right {};
   for (const auto& coil : coils) {
      unsigned number = coil.first;
      const Device& dv = coil.second;
      if (number < 1 || number > 32)
         number = extra++;
      sols.push_back({ number, nodes[dv.slot], dv.place });
      if (dv.name == "LEFT FLIPPER") {
         haveL = true;
         left = { 48, nodes[dv.slot], dv.place };
      }
      if (dv.name == "RIGHT FLIPPER") {
         haveR = true;
         right = { 46, nodes[dv.slot], dv.place };
      }
   }
   if (haveL)
      sols.push_back(left);
   if (haveR)
      sols.push_back(right);
   for (const Sol& s : sols)
      solMax = std::max(solMax, s.n);
   std::sort(sols.begin(), sols.end(), [](const Sol& a, const Sol& b) { return a.n != b.n ? a.n < b.n : a.node != b.node ? a.node < b.node : a.idx < b.idx; });
   snprintf(line, sizeof(line), "solmax %u\n", solMax);
   out += line;
   for (const Sol& s : sols) {
      snprintf(line, sizeof(line), "sol %u %u %u\n", s.n, s.node, s.idx);
      out += line;
   }
   if (haveL && haveR) {
      snprintf(line, sizeof(line), "gameon 33 %u %u %u %u\n", left.node, left.idx, right.node, right.idx);
      out += line;
   }
   // lights: every LED channel under its Light Reference number; a number several channels carry is the
   // playfield boards' (nodes 8 to 11) when there are any, else the brightest of them
   std::map<unsigned, vector<std::pair<unsigned, unsigned>>> lamps;
   rows(ledKind, [&](uint32_t, unsigned number, const Device& dv) {
      if (number)
         lamps[number].emplace_back(nodes[dv.slot], dv.place);
   });
   for (auto& kv : lamps) {
      vector<std::pair<unsigned, unsigned>> pf;
      for (const auto& c : kv.second)
         if (c.first >= 8 && c.first <= 11)
            pf.push_back(c);
      if (!pf.empty() && pf.size() < kv.second.size()) {
         string leftOut;
         for (const auto& c : kv.second)
            if (std::find(pf.begin(), pf.end(), c) == pf.end()) {
               snprintf(line, sizeof(line), "%snode %u LED %u", leftOut.empty() ? "" : ", ", c.first, c.second);
               leftOut += line;
            }
         out += "# light number " + std::to_string(kv.first) + " also on " + leftOut + ": left out\n";
         kv.second = pf;
      }
      out += "rawlamp " + std::to_string(kv.first);
      for (const auto& c : kv.second)
         out += ' ' + std::to_string(c.first) + ' ' + std::to_string(c.second);
      out += '\n';
   }
   // mechs: the stepper boards' two steppers each, in board order (VPMU numbers a title's motors and
   // steppers in board order; a board with plain motors before a stepper board is not counted here)
   spike2_board_list boards;
   string why;
   if (spike2_read_boards(game, hexdir, boards, why)) {
      unsigned mech = 0;
      for (const auto& r : boards.boards)
         if (r.board.type == "tmc5041node")
            for (unsigned m = 0; m < 2; m++) {
               snprintf(line, sizeof(line), "mech %u stepper %u %u\n", mech++, (unsigned)r.board.node, m);
               out += line;
            }
      // Dungeons & Dragons' topper chest (from 1.10), the lid the helper's device model moves: channel 2 of
      // the topper board, node 12; 0 at the teeth, 500 shut, 1000 at the gold. VPMU's mech 2
      if (set.compare(0, 4, "dnd_") == 0 && set.compare(0, 7, "dnd_101") != 0 && mech == 2)
         out += "# the topper chest's lid: 0 teeth, 500 shut, 1000 gold\nmech 2 stepper 12 2\n";
   }
   out += swids;
   return true;
}

void WriteText(const string& path, const string& text)
{
   FILE* const f = fopen(path.c_str(), "w");
   if (!f || fwrite(text.data(), 1, text.size(), f) != text.size())
      Fail("cannot write %s: %s", path.c_str(), strerror(errno));
   fclose(f);
}

bool Exists(const string& path)
{
   struct stat st;
   return lstat(path.c_str(), &st) == 0;
}

void Setup(const string& dir, bool keep, const string& elsewhere)
{
   // the card: the one *.sdcard.raw.zip (or the raw image) in the folder
   vector<string> cards;
   if (!elsewhere.empty())
      cards.push_back(elsewhere);
   else if (DIR* const d = opendir(dir.c_str())) {
      while (const dirent* const e = readdir(d)) {
         const string name = e->d_name;
         if (EndsWith(name, ".sdcard.raw.zip") || EndsWith(name, ".sdcard.raw"))
            cards.push_back(name);
      }
      closedir(d);
   }
   if (cards.size() != 1)
      Fail("%s holds %zu card images (*.sdcard.raw.zip): one is wanted", dir.c_str(), cards.size());
   const string cardPath = elsewhere.empty() ? dir + '/' + cards[0] : elsewhere;
   const string tmp = dir + "/.s2card.tmp";
   if (Exists(tmp)) {
      Say("%s was left by a run that did not end: removed", tmp.c_str());
      RemoveTree(tmp);
   }
   Card card(cardPath);
   Say("start %s (%s, %llu bytes) -> %s", cardPath.c_str(), card.name.c_str(), (unsigned long long)card.size, dir.c_str());
   card.Restart();
   uint8_t mbr[512];
   if (card.Read(mbr, sizeof(mbr)) != sizeof(mbr) || mbr[510] != 0x55 || mbr[511] != 0xaa)
      Fail("%s is not a Stern card image (no partition table in it)", card.name.c_str());
   uint64_t lba[4];
   for (int i = 0; i < 4; i++)
      lba[i] = U32(mbr + 446 + 16 * i + 8);
   Say("partitions at sectors %llu, %llu, %llu, %llu", (unsigned long long)lba[0], (unsigned long long)lba[1], (unsigned long long)lba[2], (unsigned long long)lba[3]);
   MakeDir(tmp);
   MakeDir(tmp + "/o");
   MakeDir(tmp + "/f");
   // what a waiting host shows: the machine's system files are the first twentieth, the game nearly all the rest
   Progress(0.0, "Reading the game card");

   // partition 2, the machine's root file system, lies before the games': it is read first
   Ext os(card, lba[1] * 512, tmp + "/o", { "lost+found" });
   os.Open();
   os.Run();
   os.CloseFiles();
   Progress(0.03, "Unpacking the machine's system files");
   WriteOsTar(os, tmp + "/o", tmp + "/os.tar");
   RemoveTree(tmp + "/o");
   Progress(0.05, "Reading the game card");

   Ext fs(card, lba[2] * 512, tmp + "/f", { "lost+found", "spk" });
   uint64_t mark = 0;
   fs.tick = [&] {
      // The first pass is measured by how much of the image has gone by: the game's size is only known when
      // every inode table has passed (D&D's 16G card: 2.4 GB known at first, 7.8 at the end, and a fraction of
      // bytes written stood at 77 % for a minute and a half). A second pass, with the size known, is the rest.
      if (Elapsed() - s_progressAt >= 1.0) {
         if (fs.passes <= 1)
            Progress(0.05 + 0.70 * (double)card.pos / (double)std::max<uint64_t>(card.size, 1), "Unpacking the game (%.1f GB so far)", (double)fs.dataBytes / 1e9);
         else
            Progress(0.75 + 0.22 * (double)(fs.dataBytes + fs.skippedBytes) / (double)std::max<uint64_t>(fs.fileBytes, 1), "Unpacking the game (%.1f of %.1f GB)",
               (double)fs.dataBytes / 1e9, (double)fs.fileBytes / 1e9);
      }
      if (card.total - mark >= (2ull << 30)) {
         mark = card.total;
         Say("  pass %d at %.1f of %.1f GiB, %.2f GB of files written, %.0f MB/s inflated", fs.passes, (double)card.pos / 1073741824.0, (double)card.size / 1073741824.0,
            (double)fs.dataBytes / 1e9, (double)card.total / 1e6 / std::max(Elapsed(), 0.1));
      }
   };
   fs.Open();
   const int passes = fs.Run();
   fs.CloseFiles();
   Say("read in %d pass(es): %.2f GB inflated in all, %.2f GB of files written, %.1f MB outside a game folder skipped", passes, (double)card.total / 1e9, (double)fs.dataBytes / 1e9,
      (double)fs.skippedBytes / 1e6);
   const auto root = fs.inodes.find(2);
   if (root == fs.inodes.end() || root->second.want)
      Fail("the root directory was not read");
   vector<std::pair<uint32_t, string>> titles;
   for (const auto& e : root->second.entries) {
      const auto it = fs.inodes.find(e.first);
      if (!fs.Skip().count(e.second) && it != fs.inodes.end() && S_ISDIR(it->second.mode))
         titles.push_back(e);
   }
   if (titles.size() != 1)
      Fail("partition 3 holds %zu game folders: one is wanted", titles.size());
   const string title = titles[0].second;
   Say("the card's game folder: %s", title.c_str());
   Progress(0.97, "Checking the game's files");

   const string tree = tmp + "/tree";
   MakeDir(tree);
   std::map<string, FileSum> sums;
   std::map<uint32_t, string> first;
   unsigned nfiles = 0, pieces = 0, reread = 0, links = 0;
   uint64_t total = 0;
   vector<std::pair<string, Inode*>> all;
   fs.Walk(titles[0].first, "", all);
   for (const auto& e : all) {
      const string& rel = e.first;
      Inode* const ino = e.second;
      const string out = tree + '/' + rel;
      if (!ino)
         Fail("%s: its inode is not in use", rel.c_str());
      if (S_ISDIR(ino->mode))
         MakeDir(out);
      else if (S_ISLNK(ino->mode))
         links++; // the drive is exFAT: listed, not made (no title so far has one inside its folder)
      else {
         if (ino->want)
            Fail("%s: %lld of its blocks were not read", rel.c_str(), (long long)ino->want);
         if (ino->written != ino->size && !ino->sparse)
            Fail("%s: %llu bytes written of %llu", rel.c_str(), (unsigned long long)ino->written, (unsigned long long)ino->size);
         const string part = tmp + "/f/" + std::to_string(ino->ino);
         if (first.count(ino->ino)) { // a second name of the same file
            CopyFile(tree + '/' + first[ino->ino], out);
            sums[rel] = sums[first[ino->ino]];
         }
         else {
            struct stat st;
            if (stat(part.c_str(), &st) != 0)
               close(open(part.c_str(), O_WRONLY | O_CREAT, 0644));
            if (stat(part.c_str(), &st) != 0 || (uint64_t)st.st_size != ino->size)
               if (truncate(part.c_str(), (off_t)ino->size) != 0)
                  Fail("cannot size %s: %s", part.c_str(), strerror(errno));
            if (rename(part.c_str(), out.c_str()) != 0)
               Fail("cannot name %s: %s", out.c_str(), strerror(errno));
            first[ino->ino] = rel;
            uint32_t crc = 0;
            if (!CrcOfRuns(*ino, crc)) {
               crc = CrcOfFile(out);
               reread++;
            }
            sums[rel] = { ino->size, crc };
            pieces += ino->runs.size() > 1 ? 1 : 0;
         }
         nfiles++;
         total += ino->size;
      }
   }
   Say("%s: %u files, %.2f GB; %u arrived in more than one run; %u read back for their CRC; %u symbolic links not made", title.c_str(), nfiles, (double)total / 1e9, pieces, reread, links);
   RemoveTree(tmp + "/f");

   string text;
   const SetRow* const set = FindSet(title, sums, text);
   Say("set: %s", text.c_str());
   const string name = set ? set->set : title;
   if (!set)
      Say("the folder is named after the card's own: %s", title.c_str());
   const string target = dir + '/' + name;
   if (Exists(target))
      Fail("%s is already there: nothing is replaced (what was read is in %s)", target.c_str(), tmp.c_str());
   if (Exists(target + ".os.tar"))
      Fail("%s.os.tar is already there: nothing is replaced (what was read is in %s)", target.c_str(), tmp.c_str());

   // the map, from the game program in the tree that was just written
   string map, why;
   const bool haveMap = Exists(target + ".padmap");
   if (!haveMap && !ManualMap(tree + "/game", tree, name, title, map, why))
      Fail("no map could be made: %s", why.c_str());

   if (rename(tree.c_str(), target.c_str()) != 0)
      Fail("cannot name %s: %s", target.c_str(), strerror(errno));
   if (rename((tmp + "/os.tar").c_str(), (target + ".os.tar").c_str()) != 0)
      Fail("cannot name %s.os.tar: %s", target.c_str(), strerror(errno));
   if (!haveMap) {
      WriteText(target + ".padmap", map);
      Say("map %s.padmap: the factory manual's numbers, from the game program", name.c_str());
   }
   else
      Say("map %s.padmap was there already and is kept", name.c_str());
   if (!Exists(target + ".conf"))
      WriteText(target + ".conf", "GL_W=1360\nGL_H=768\n");
   RemoveTree(tmp);
   Progress(1.0, "The game is set up");
   Say("-> %s, %s.os.tar", target.c_str(), name.c_str());
   if (keep)
      Say("the card image stays (keep)");
   else if (unlink(cardPath.c_str()) == 0)
      Say("the card image %s is removed", cards[0].c_str());
   else
      Say("the card image %s could not be removed: %s", cards[0].c_str(), strerror(errno));
}

} // namespace

bool spike2_read_devtab(const std::string& game, std::vector<spike2_devtab_entry>& out, std::string& why)
{
   out.clear();
   DevTab tab;
   if (!tab.Read(game, why))
      return false;
   if (!tab.coilNumbers) {
      why = "the game program has no table of the coils' numbers";
      return false;
   }
   const struct { unsigned kind; char tag; } kinds[] = { { tab.swKind, 's' }, { tab.coilKind, 'c' }, { tab.ledKind, 'l' } };
   for (const auto& k : kinds) {
      const Numbers& n = tab.numbers[k.kind];
      const long to = tab.e.Off(n.d.p, n.d.c * n.d.s);
      if (to < 0)
         continue;
      for (uint32_t i = 1; i < n.d.c; i++) {
         const uint8_t* const r = &tab.e.b[(size_t)to + i * n.d.s + n.devOff];
         const Device& dv = tab.devs[U16(r)];
         spike2_devtab_entry en;
         en.name = dv.name;
         en.board = dv.slot < tab.boardNames.size() ? tab.boardNames[dv.slot] : string();
         en.node = (uint8_t)(dv.slot < tab.nodes.size() ? tab.nodes[dv.slot] : 0);
         en.place = (uint16_t)dv.place;
         en.kind = k.tag;
         en.id = (uint16_t)i;
         en.number = U16(r - 2);
         out.push_back(en);
      }
   }
   return true;
}

// spike2-run setup <roms dir> [keep [<card image>]]. 0: the set is there; 1: it is not, and the log says why.
// The third form reads a card image that lies somewhere else and keeps it: for trying a card without moving it.
int spike2_setup_main(int argc, char** argv)
{
   // spike2-run devtab <game program>: the table as text, a line a device (a check of the reader)
   if (argc >= 3 && !strcmp(argv[1], "devtab")) {
      std::vector<spike2_devtab_entry> list;
      string why;
      if (!spike2_read_devtab(argv[2], list, why)) {
         printf("%s\n", why.c_str());
         return 1;
      }
      for (const spike2_devtab_entry& en : list)
         printf("%s %u %u %u %u %s\n", en.kind == 's' ? "switch" : en.kind == 'c' ? "coil" : "led", (unsigned)en.number, (unsigned)en.node, (unsigned)en.place, (unsigned)en.id, en.name.c_str());
      return 0;
   }
   // spike2-run padmap <game program> <folder of the boards' .hex files> <set> <card folder>: the map a set-up would write
   if (argc >= 6 && !strcmp(argv[1], "padmap")) {
      string map, why;
      if (!ManualMap(argv[2], argv[3], argv[4], argv[5], map, why)) {
         printf("%s\n", why.c_str());
         return 1;
      }
      fputs(map.c_str(), stdout);
      return 0;
   }
   if (argc < 3) {
      fprintf(stderr, "usage: spike2-run setup <roms dir> [keep [<card image>]]\n");
      return 2;
   }
   string dir = argv[2];
   while (dir.size() > 1 && dir.back() == '/')
      dir.pop_back();
   const bool keep = argc > 3 && !strcmp(argv[3], "keep");
   clock_gettime(CLOCK_MONOTONIC, &s_t0);
   const size_t cut = dir.rfind('/');
   const string logDir = (cut == string::npos ? string(".") : dir.substr(0, cut)) + "/spike2-log";
   mkdir(logDir.c_str(), 0755);
   s_log = fopen((logDir + "/setup.log").c_str(), "a");
   s_progressPath = logDir + "/setup.progress";
   int rc = 0;
   try {
      Setup(dir, keep, keep && argc > 4 ? argv[4] : "");
      Say("done");
   }
   catch (const Failure& f) {
      Say("FAILED: %s", f.what.c_str());
      rc = 1;
   }
   unlink(s_progressPath.c_str()); // no setup runs any more: what it came to is the log's last line
   if (s_log)
      fclose(s_log);
   return rc;
}
