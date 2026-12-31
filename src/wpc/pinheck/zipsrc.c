// license:BSD-3-Clause

#include "zipsrc.h"
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>
#ifndef _WIN32
#include <unistd.h>
#endif

/* The SD card's files, read from the romset zip with unzip.c: stored entries are read in place, deflated ones
   are decompressed whole on first use and kept in a cache of cache_bytes, the least recently used evicted */

static const char *zs_name(void *ctx, int i) { return ((zipsrc *)ctx)->e[i].name; }
static uint32_t zs_size(void *ctx, int i) { return ((zipsrc *)ctx)->e[i].ent.uncompressed_size; }

static void evict(zipsrc *z, uint32_t need, int keep)
{
	while (z->cache_used && z->cache_used + need > z->cache_bytes) {
		int k, old = -1;
		for (k = 0; k < z->count; k++)
			if (k != keep && z->e[k].data && (old < 0 || z->e[k].stamp < z->e[old].stamp)) old = k;
		if (old < 0) return;
		free(z->e[old].data);
		z->e[old].data = NULL;
		z->cache_used -= z->e[old].ent.uncompressed_size;
	}
}

static int inflate_entry(zipsrc *z, int i)
{
	zipsrc_entry *e = &z->e[i];
	const uint32_t size = e->ent.uncompressed_size;

	evict(z, size, i);
	e->data = (uint8_t *)malloc(size ? size : 1);
	if (!e->data) return -1;
	if (readuncompresszip(z->zip, &e->ent, (char *)e->data)) {
		free(e->data);
		e->data = NULL;
		return -1;
	}
	z->cache_used += size;
	return 0;
}

static int zs_read(void *ctx, int i, uint32_t off, uint8_t *buf, uint32_t len)
{
	zipsrc *z = (zipsrc *)ctx;
	zipsrc_entry *e;

	if (i < 0 || i >= z->count) return -1;
	e = &z->e[i];
	if (e->failed || off > e->ent.uncompressed_size || len > e->ent.uncompressed_size - off) return -1;
	if (e->ent.compression_method == 0) {
		if (!e->data_off && (e->data_off = offsetcompresszip(z->zip, &e->ent)) <= 0) { e->data_off = 0; e->failed = 1; return -1; }
		if (readzipat(z->zip, e->data_off + off, (char *)buf, len)) { e->failed = 1; return -1; }
		return 0;
	}
	if (e->ent.compression_method != 8 || (!e->data && inflate_entry(z, i))) { e->failed = 1; return -1; }
	e->stamp = ++z->clock;
	memcpy(buf, e->data + off, len);
	return 0;
}

static int is_media_dir(const char *n, size_t len)
{
	return len == 3 && ((toupper((unsigned char)n[0]) == 'D' && toupper((unsigned char)n[1]) == 'M' && toupper((unsigned char)n[2]) == 'D') ||
	                    (toupper((unsigned char)n[0]) == 'S' && toupper((unsigned char)n[1]) == 'F' && toupper((unsigned char)n[2]) == 'X'));
}

/* a zip made from a folder keeps everything under one top-level folder; present its contents at the root */
static void strip_common_folder(zipsrc *z)
{
	const char *slash;
	size_t len;
	int i, k;
	if (z->count < 1 || (slash = strchr(z->e[0].name, '/')) == NULL) return;
	len = (size_t)(slash - z->e[0].name) + 1;
	if (is_media_dir(z->e[0].name, len - 1)) return;
	for (i = 0; i < z->count; i++)
		if (strncmp(z->e[i].name, z->e[0].name, len)) return;
	for (i = 0, k = 0; i < z->count; i++) {
		memmove(z->e[i].name, z->e[i].name + len, strlen(z->e[i].name + len) + 1);
		if (!z->e[i].name[0]) { free(z->e[i].name); continue; }
		z->e[k++] = z->e[i];
	}
	z->count = k;
}

int zipsrc_open(zipsrc *z, int pathtype, int pathindex, const char *zip_name, uint32_t cache_bytes)
{
	struct zipent *ent;
	int max;

	memset(z, 0, sizeof(*z));
	z->cache_bytes = cache_bytes;
	z->zip = openzip(pathtype, pathindex, zip_name);
	if (!z->zip) return -1;
	max = z->zip->total_entries_cent_dir;
	z->e = (zipsrc_entry *)calloc((size_t)max + 1, sizeof(zipsrc_entry));
	if (!z->e) goto fail;
	while (z->count < max && (ent = readzip(z->zip)) != NULL) {
		zipsrc_entry *e = &z->e[z->count];
		char *c;
		if (!ent->filename_length) continue;
		e->name = (char *)malloc((size_t)ent->filename_length + 1);
		if (!e->name) goto fail;
		memcpy(e->name, ent->name, (size_t)ent->filename_length + 1);
		for (c = e->name; *c; c++) if (*c == '\\') *c = '/';
		e->ent = *ent;
		e->ent.name = NULL;
		z->count++;
	}
	/* readzip stops early on a broken directory */
	if (z->zip->cd_pos < z->zip->size_of_cent_dir && z->count < max) goto fail;
	strip_common_folder(z);
	z->src.ctx = z;
	z->src.count = z->count;
	z->src.name = zs_name;
	z->src.size = zs_size;
	z->src.read = zs_read;
	return 0;
fail:
	zipsrc_close(z);
	return -1;
}

void zipsrc_close(zipsrc *z)
{
	int k;
	if (z->e) {
		for (k = 0; k < z->count; k++) { free(z->e[k].name); free(z->e[k].data); }
		free(z->e);
	}
	if (z->zip) closezip(z->zip);
	memset(z, 0, sizeof(*z));
}

const vfat_source *zipsrc_source(zipsrc *z) { return &z->src; }

int zipsrc_has_media(const zipsrc *z)
{
	int i, dmd = 0, sfx = 0;
	for (i = 0; i < z->count; i++) {
		const char * const n = z->e[i].name;
		if (n[0] && n[1] && n[2] && n[3] == '/' && is_media_dir(n, 3)) { if (toupper((unsigned char)n[0]) == 'D') dmd = 1; else sfx = 1; }
	}
	return dmd && sfx;
}

/* ---- a romset zip out of two ---- */

static uint8_t *p16(uint8_t *p, const unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *p32(uint8_t *p, const uint32_t v) { return p16(p16(p, v & 0xFFFF), v >> 16); }

static int same_name(const char *a, const char *b)
{
	for (; *a && toupper((unsigned char)*a) == toupper((unsigned char)*b); a++, b++) {}
	return !*a && !*b;
}

int zipsrc_has_file(const zipsrc *z, const char *name)
{
	int i;
	for (i = 0; i < z->count; i++) if (same_name(z->e[i].name, name)) return 1;
	return 0;
}

/* what a computer adds to a card or a zip by itself */
static int is_clutter(const char *n) { return !strncmp(n, "System Volume Information/", 26) || !strncmp(n, "__MACOSX/", 9); }

/* the fields a local and a central header share: version needed to the extra field's length */
static uint8_t *put_common(uint8_t *p, const zipsrc_entry *e)
{
	p = p16(p, 10);
	p = p16(p, e->ent.general_purpose_bit_flag & 0x0800); /* the name's encoding, nothing else */
	p = p16(p, 0); /* stored */
	p = p16(p, e->ent.last_mod_file_time);
	p = p16(p, e->ent.last_mod_file_date);
	p = p32(p, e->ent.crc32);
	p = p32(p, e->ent.uncompressed_size);
	p = p32(p, e->ent.uncompressed_size);
	p = p16(p, (unsigned)strlen(e->name));
	return p16(p, 0);
}

int zipsrc_make_set(zipsrc *set, zipsrc *card, const char *out_path, void (*progress)(void *ctx, uint64_t done, uint64_t total), void *ctx, char *error, unsigned error_size)
{
	zipsrc * const from[2] = { set, card };
	const int max = (set ? set->count : 0) + card->count;
	const zipsrc_entry **out = (const zipsrc_entry **)calloc((size_t)max + 1, sizeof(*out));
	uint32_t *at = (uint32_t *)calloc((size_t)max + 1, sizeof(*at));
	uint64_t total = 0, done = 0, pos = 0, cd;
	uint8_t h[46], *p;
	FILE *f = NULL;
	int n = 0, i, k, j;

	if (error_size) *error = 0;
	if (!out || !at) { snprintf(error, error_size, "out of memory"); goto fail; }
	for (k = 0; k < 2; k++)
		for (i = 0; from[k] && i < from[k]->count; i++) total += from[k]->e[i].ent.uncompressed_size;
	f = fopen(out_path, "wb");
	if (!f) { snprintf(error, error_size, "cannot write %s: %s", out_path, strerror(errno)); goto fail; }
	for (k = 0; k < 2; k++)
		for (i = 0; from[k] && i < from[k]->count; i++) {
			zipsrc_entry * const e = &from[k]->e[i];
			const size_t len = strlen(e->name);
			const uint32_t size = e->ent.uncompressed_size;
			uint8_t *data;
			if (!len || e->name[len - 1] == '/') continue;
			if (is_clutter(e->name)) { total -= size; continue; }
			for (j = 0; j < n && !same_name(out[j]->name, e->name); j++) {}
			if (j < n) { total -= size; continue; } /* the set's own file goes first */
			if (n == 0xFFFE || pos + size + len + 30 > 0xF0000000u) { snprintf(error, error_size, "too much for one zip"); goto fail; }
			data = (uint8_t *)malloc(size ? size : 1);
			if (!data) { snprintf(error, error_size, "out of memory for %s (%u bytes)", e->name, (unsigned)size); goto fail; }
			if (readuncompresszip(from[k]->zip, &e->ent, (char *)data) || (uint32_t)crc32(0, data, size) != e->ent.crc32) {
				snprintf(error, error_size, "%s in %s is damaged", e->name, from[k]->zip->zip);
				free(data);
				goto fail;
			}
			at[n] = (uint32_t)pos;
			out[n++] = e;
			p = put_common(p32(h, 0x04034b50), e);
			if (fwrite(h, 1, (size_t)(p - h), f) != (size_t)(p - h) || fwrite(e->name, 1, len, f) != len || fwrite(data, 1, size, f) != size) { free(data); goto unwritten; }
			free(data);
			pos += (uint64_t)(p - h) + len + size;
			done += size;
			if (progress) progress(ctx, done, total);
		}
	cd = pos;
	for (i = 0; i < n; i++) {
		const size_t len = strlen(out[i]->name);
		p = put_common(p16(p32(h, 0x02014b50), 10), out[i]);
		p = p32(p32(p16(p16(p16(p, 0), 0), 0), 0), at[i]); /* no comment, disk 0, no attributes, the local header */
		if (fwrite(h, 1, (size_t)(p - h), f) != (size_t)(p - h) || fwrite(out[i]->name, 1, len, f) != len) goto unwritten;
		pos += (uint64_t)(p - h) + len;
	}
	p = p16(p16(p32(h, 0x06054b50), 0), 0);
	p = p16(p32(p32(p16(p16(p, (unsigned)n), (unsigned)n), (uint32_t)(pos - cd)), (uint32_t)cd), 0);
	if (fwrite(h, 1, (size_t)(p - h), f) != (size_t)(p - h) || fflush(f)) goto unwritten;
#ifndef _WIN32
	if (fsync(fileno(f))) goto unwritten; /* on the drive, not only on its way: the two it was made from go next */
#endif
	k = fclose(f);
	f = NULL;
	if (k) goto unwritten;

	/* read it back */
	f = fopen(out_path, "rb");
	for (i = 0; f && i < n; i++) {
		static uint8_t buf[1 << 16];
		const size_t head = 30 + strlen(out[i]->name);
		uint32_t left = out[i]->ent.uncompressed_size, crc = 0;
		if (fread(buf, 1, head, f) != head) break;
		while (left) {
			const uint32_t m = left < sizeof(buf) ? left : (uint32_t)sizeof(buf);
			if (fread(buf, 1, m, f) != m) break;
			crc = (uint32_t)crc32(crc, buf, m);
			left -= m;
		}
		if (left || crc != out[i]->ent.crc32) break;
	}
	if (!f || i < n) { snprintf(error, error_size, "%s does not read back as it was written", out_path); goto fail; }
	fclose(f);
	free((void *)out);
	free(at);
	return 0;

unwritten:
	snprintf(error, error_size, "cannot write %s: %s", out_path, strerror(errno));
fail:
	if (f) fclose(f);
	remove(out_path);
	free((void *)out);
	free(at);
	return -1;
}
