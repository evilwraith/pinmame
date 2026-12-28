// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - Ogg Vorbis for FunHouse 2.0's sound packs: stb_vorbis (public
// domain, already in the tree with miniaudio), compiled static in this one C file, as altsound does
// (src/wpc/altsound/miniaudio_private.c). See cgc_fh2_sound.h

#include <miniaudio/extras/stb_vorbis_static.c>

#include "cgc_fh2_ogg.h"

struct cgc_ogg { stb_vorbis *v; int channels; };

cgc_ogg *cgc_ogg_open(const unsigned char *data, int len, int *channels, int *rate)
{
	int error = 0;
	stb_vorbis *v = stb_vorbis_open_memory(data, len, &error, NULL);
	cgc_ogg *o;
	stb_vorbis_info info;
	if (!v) return NULL;
	info = stb_vorbis_get_info(v);
	if (info.channels < 1) { stb_vorbis_close(v); return NULL; }
	o = (cgc_ogg *)malloc(sizeof(*o));
	if (!o) { stb_vorbis_close(v); return NULL; }
	o->v = v;
	o->channels = info.channels;
	if (channels) *channels = info.channels;
	if (rate) *rate = (int)info.sample_rate;
	return o;
}

int cgc_ogg_read(cgc_ogg *o, short *stereo, int frames)
{
	/* the first two channels, a mono stream on both */
	short tmp[2048];
	int done = 0;
	while (done < frames) {
		const int want = frames - done < 1024 ? frames - done : 1024;
		int got, i;
		if (o->channels == 1) {
			got = stb_vorbis_get_samples_short_interleaved(o->v, 1, tmp, want);
			for (i = 0; i < got; i++) stereo[2 * (done + i)] = stereo[2 * (done + i) + 1] = tmp[i];
		} else {
			got = stb_vorbis_get_samples_short_interleaved(o->v, 2, stereo + 2 * done, want * 2);
		}
		if (got <= 0) break;
		done += got;
	}
	return done;
}

int cgc_ogg_rewind(cgc_ogg *o) { return stb_vorbis_seek_start(o->v); }

void cgc_ogg_close(cgc_ogg *o)
{
	if (!o) return;
	stb_vorbis_close(o->v);
	free(o);
}
