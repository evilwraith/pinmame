// license:BSD-3-Clause

#pragma once

#include <stdint.h>
#include "unzip.h"
#include "vfat.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct zipsrc_entry {
	char *name;
	struct zipent ent; /* its name is NULL, the entry owns name */
	INT64 data_off;    /* stored entries: data offset in the zip, 0 until known */
	uint8_t *data;     /* deflated entries: the decompressed data while cached */
	uint32_t stamp;
	int failed;        /* do not retry (and report) a broken entry */
} zipsrc_entry;

typedef struct zipsrc {
	ZIP *zip;
	int count;
	zipsrc_entry *e;
	uint32_t cache_bytes, cache_used, clock;
	vfat_source src;
} zipsrc;

int zipsrc_open(zipsrc *z, int pathtype, int pathindex, const char *zip_name, uint32_t cache_bytes);
void zipsrc_close(zipsrc *z);
const vfat_source *zipsrc_source(zipsrc *z);

/* One romset zip out of a set's zip (its ROM files; NULL: none) and the maker's SD card zip, every file stored, so the
   machine reads its clips and sounds in place: out_path is written, every file's CRC checked on the way, and read back.
   progress is given the bytes done and all there are, now and then. 0, or -1 with why in error and no file left */
int zipsrc_make_set(zipsrc *set, zipsrc *card, const char *out_path, void (*progress)(void *ctx, uint64_t done, uint64_t total), void *ctx, char *error, unsigned error_size);
/* 1 if it holds both of the card's media folders, DMD/ and SFX/ */
int zipsrc_has_media(const zipsrc *z);
/* 1 if it holds a file of that name, upper or lower case, at its root */
int zipsrc_has_file(const zipsrc *z, const char *name);

#ifdef __cplusplus
}
#endif
