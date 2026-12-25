// license:BSD-3-Clause
/* spike2_sndctl.c - the mixers of a SPIKE 2 machine's two sound codecs, for the game's own alsa-lib.
 *
 * Not part of libpinmame: an ALSA control plug-in for the alsa-lib of the game's card image (1.0.28, 32-bit
 * ARM), loaded inside the game by the configuration spike2-run writes for "sound=card":
 *     ctl.backbox { type spike2 name "backbox" }     ctl.cabinet { type spike2 name "cabinet" }
 * The game attaches a mixer to each and looks up the simple elements "PCM", "Headphone" and "Line Out Mute";
 * without them it aborts (snd_mixer_selem_get_playback_volume_range on a null element). Every value it
 * writes is appended to /dump/ctl-<name>.log, where spike2-run reads the backbox PCM volume from.
 *
 * Build, with the card image's own headers and libraries (-DPIC: without it alsa-lib does not find the
 * plug-in's version symbol):
 *   arm-linux-gnueabihf-gcc -O2 -marm -DPIC -shared -fPIC -nostdlib -I<alsa headers> -o libasound_module_ctl_spike2.so \
 *       spike2_sndctl.c spike2_align.c -L<os>/usr/lib -l:libasound.so.2 -L<os>/lib -l:libc.so.6
 * (spike2_align.c has nothing to do with sound: it is in here because every game loads this file.)
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <alsa/asoundlib.h>
#include <alsa/control_external.h>

#define N 3
static const char *const ctl_name[N] = { "PCM Playback Volume", "Headphone Playback Volume", "Line Out Mute Playback Switch" };
static const int ctl_bool[N] = { 0, 0, 1 };

struct s2ctl {
    snd_ctl_ext_t ext;
    char name[32];
    long val[N][2];
};

static void note(struct s2ctl *c, const char *what, int i, long l, long r)
{
    char path[80];
    FILE *f;
    snprintf(path, sizeof path, "/dump/ctl-%s.log", c->name);
    f = fopen(path, "a");
    if (!f) return;
    fprintf(f, "%s %s = %ld %ld\n", what, i >= 0 ? ctl_name[i] : "-", l, r);
    fclose(f);
}

static void s2_close(snd_ctl_ext_t *ext) { free(ext->private_data); }
static int s2_elem_count(snd_ctl_ext_t *ext) { (void)ext; return N; }

static int s2_elem_list(snd_ctl_ext_t *ext, unsigned int offset, snd_ctl_elem_id_t *id)
{
    (void)ext;
    if (offset >= N) return -EINVAL;
    snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_MIXER);
    snd_ctl_elem_id_set_name(id, ctl_name[offset]);
    return 0;
}

static snd_ctl_ext_key_t s2_find_elem(snd_ctl_ext_t *ext, const snd_ctl_elem_id_t *id)
{
    const char *n = snd_ctl_elem_id_get_name(id);
    unsigned int numid = snd_ctl_elem_id_get_numid(id);
    int i;
    (void)ext;
    if (numid >= 1 && numid <= N) return numid - 1;
    for (i = 0; i < N; i++)
        if (!strcmp(n, ctl_name[i])) return i;
    return SND_CTL_EXT_KEY_NOT_FOUND;
}

static int s2_get_attribute(snd_ctl_ext_t *ext, snd_ctl_ext_key_t key, int *type, unsigned int *acc, unsigned int *count)
{
    (void)ext;
    if (key >= N) return -EINVAL;
    *type = ctl_bool[key] ? SND_CTL_ELEM_TYPE_BOOLEAN : SND_CTL_ELEM_TYPE_INTEGER;
    *acc = SND_CTL_EXT_ACCESS_READWRITE;
    *count = 2;
    return 0;
}

static int s2_get_integer_info(snd_ctl_ext_t *ext, snd_ctl_ext_key_t key, long *imin, long *imax, long *istep)
{
    (void)ext;
    *imin = 0;
    *imax = ctl_bool[key] ? 1 : 192;
    *istep = 1;
    return 0;
}

static int s2_read_integer(snd_ctl_ext_t *ext, snd_ctl_ext_key_t key, long *value)
{
    struct s2ctl *c = ext->private_data;
    value[0] = c->val[key][0];
    value[1] = c->val[key][1];
    return 0;
}

static int s2_write_integer(snd_ctl_ext_t *ext, snd_ctl_ext_key_t key, long *value)
{
    struct s2ctl *c = ext->private_data;
    int changed = c->val[key][0] != value[0] || c->val[key][1] != value[1];
    c->val[key][0] = value[0];
    c->val[key][1] = value[1];
    note(c, "write", (int)key, value[0], value[1]);
    return changed;
}

static int s2_read_event(snd_ctl_ext_t *ext, snd_ctl_elem_id_t *id, unsigned int *mask)
{
    (void)ext; (void)id; (void)mask;
    return -EAGAIN;
}

static const snd_ctl_ext_callback_t s2_callback = {
    .close = s2_close,
    .elem_count = s2_elem_count,
    .elem_list = s2_elem_list,
    .find_elem = s2_find_elem,
    .get_attribute = s2_get_attribute,
    .get_integer_info = s2_get_integer_info,
    .read_integer = s2_read_integer,
    .write_integer = s2_write_integer,
    .read_event = s2_read_event,
};

SND_CTL_PLUGIN_DEFINE_FUNC(spike2)
{
    snd_config_iterator_t i, next;
    const char *nm = "card";
    struct s2ctl *c;
    int err;
    (void)root;
    snd_config_for_each(i, next, conf) {
        snd_config_t *n = snd_config_iterator_entry(i);
        const char *id;
        if (snd_config_get_id(n, &id) < 0) continue;
        if (!strcmp(id, "name")) snd_config_get_string(n, &nm);
    }
    c = calloc(1, sizeof *c);
    if (!c) return -ENOMEM;
    snprintf(c->name, sizeof c->name, "%s", nm);
    c->ext.version = SND_CTL_EXT_VERSION;
    c->ext.card_idx = 0;
    strncpy(c->ext.id, "spike2", sizeof c->ext.id - 1);
    strncpy(c->ext.driver, "spike2", sizeof c->ext.driver - 1);
    strncpy(c->ext.name, nm, sizeof c->ext.name - 1);
    strncpy(c->ext.longname, nm, sizeof c->ext.longname - 1);
    strncpy(c->ext.mixername, nm, sizeof c->ext.mixername - 1);
    c->ext.poll_fd = -1;
    c->ext.callback = &s2_callback;
    c->ext.private_data = c;
    err = snd_ctl_ext_create(&c->ext, name, mode);
    if (err < 0) { free(c); return err; }
    note(c, "open", -1, 0, 0);
    *handlep = c->ext.handle;
    return 0;
}
SND_CTL_PLUGIN_SYMBOL(spike2);
