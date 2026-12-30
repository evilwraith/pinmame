// license:BSD-3-Clause

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sd_blockdev {
	void *ctx;
	uint32_t sectors;
	int (*read)(void *ctx, uint32_t lba, uint8_t *buf512);
} sd_blockdev;

typedef struct sd_card {
	sd_blockdev dev;
	int cs, sclk, dout;
	int idle, v2, hc, acmd, multi, wstate;
	uint32_t next_lba, wcount, writes, reads;
	uint8_t cmd[6];
	int ncmd;
	uint8_t in, inbits, risen;
	uint8_t out[640];
	int olen, opos, obit;
} sd_card;

void sd_init(sd_card *s, const sd_blockdev *dev);
int sd_update(sd_card *s, int cs, int sclk, int mosi);
/* n clock edges in a row with chip select and MOSI as they are: MISO after the last, as n sd_update calls give it */
int sd_clock(sd_card *s, int cs, int mosi, unsigned n);
/* MISO after n further edges without clocking the card; -1 if that takes the end of a byte */
int sd_peek(const sd_card *s, unsigned n);
/* the next bytes read with MOSI high, at most n, without clocking the card: how many are known; 0 if it is not between two bytes */
int sd_peek_bytes(const sd_card *s, uint8_t *v, int n);

#ifdef __cplusplus
}
#endif
