// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - an Ogg Vorbis stream in memory, decoded as it plays (cgc_fh2_ogg.c)

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cgc_ogg cgc_ogg;

/* NULL when it is not Ogg Vorbis; the data must outlive the stream */
cgc_ogg *cgc_ogg_open(const unsigned char *data, int len, int *channels, int *rate);
/* Up to `frames` stereo 16-bit frames (a mono stream on both channels): the frames decoded, 0 at its end */
int cgc_ogg_read(cgc_ogg *o, short *stereo, int frames);
int cgc_ogg_rewind(cgc_ogg *o);
void cgc_ogg_close(cgc_ogg *o);

#ifdef __cplusplus
}
#endif
