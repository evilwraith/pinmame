// license:BSD-3-Clause
/* spike2_vpudec.c - an element named "vpudec" for the GStreamer 0.10 of a SPIKE 2 machine's card image.
 *
 * Not part of libpinmame: a GStreamer 0.10 plug-in (32-bit ARM), loaded inside the game. The game builds
 *     filesrc ! qtdemux ! queue ! vpudec ! fakesink
 * for every clip and takes its frames in the sink's "handoff". Of the card's 175 plug-ins the only H.264
 * decoder is libmfw_vpu.so, the i.MX6 hardware element, which cannot work off the machine; everything
 * else in that pipeline runs as it is. This file is the one element that has to be ours.
 *
 * The decoding is done outside the game, by a process the helper (spike2-run) starts for each run of
 * units between two seeks. The element and that process meet in the folder /dump of the game's root:
 *
 *   vpudec.ctl            a pipe the helper reads. One line per run:  start <id> <width> <height>
 *   vpu-<id>.in           made here: the run's H.264 as a byte stream (Annex B: the parameter sets of
 *                         the caps' codec_data first, then every access unit behind a delimiter)
 *   vpu-<id>.out          made here: the decoder's frames, I420, width x height x 3/2 bytes each, in
 *                         presentation order
 *
 * A decoder gives one frame per unit and gives them in presentation order, so a frame's time stamp is the
 * smallest one of the units still waiting for theirs. Frames are pushed from a thread of the run. A
 * flushing seek ends the run (its remaining frames are read and dropped) and the next unit starts a new
 * one; the end of the stream closes the run's input, and the end-of-stream event goes on downstream
 * behind the decoder's last frame.
 *
 * Without the helper's pipe (no reader on vpudec.ctl) the element decodes nothing and pushes one grey
 * frame with a moving bar per unit: the first step of this work, kept as the fallback and for a look at
 * the pipeline alone.
 *
 * What it is given and what it does is appended to vpudec.log in the same folder. SPIKE2_VPUDEC_DIR names
 * another folder than /dump (the bench: the card's gst-launch under qemu).
 *
 * Properties: the game sets "output-format" and "frame-plus" on the i.MX element; both exist here as
 * integers and are logged.
 *
 * Build, with GStreamer 0.10.36 and GLib 2.42 headers for 32-bit ARM and the card image's libraries:
 *   arm-linux-gnueabihf-gcc -O2 -shared -fPIC -nostdlib -DGST_DISABLE_DEPRECATED -I<gstreamer-0.10> \
 *       -I<glib-2.0> -I<glibconfig> -o libgstspike2vpudec.so spike2_vpudec.c -L<os>/usr/lib \
 *       -l:libgstreamer-0.10.so.0 -l:libgobject-2.0.so.0 -l:libglib-2.0.so.0 -L<os>/lib -l:libpthread.so.0 \
 *       -l:libc.so.6 -lgcc
 * spike2-run puts it into the stage's usr/lib/gstreamer-0.10 and takes libmfw_vpu.so out ("video=card").
 */
#define PACKAGE "spike2vpudec"
#include <gst/gst.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

typedef struct _Spike2VpuDec Spike2VpuDec;

typedef struct
{
   GstClockTime time, duration;
} Stamp;

// one run of units through one decoder process: from the first unit after a start or a seek to the next
// seek or the stream's end
typedef struct
{
   volatile gint refs;      // the element's and the reader thread's
   Spike2VpuDec* dec;       // only used while drop is 0
   char id[64];
   gint width, height;
   int in;                  // the element's end of vpu-<id>.in, -1 once closed
   volatile gint drop;      // the run was flushed: its frames are read and not pushed
   volatile gint eos;       // the stream ended: the event follows the decoder's last frame
   GMutex* lock;
   GArray* waiting;         // Stamp: the time and duration of every unit whose frame has not come yet
   guint64 units, frames;
} Run;

struct _Spike2VpuDec
{
   GstElement element;
   GstPad* sinkpad;
   GstPad* srcpad;
   gint width, height, fps_n, fps_d;
   gint output_format, frame_plus;
   GstBuffer* codecData;    // the stream's parameter sets, as the caps carry them (avcC)
   guint nalLength;         // bytes of a unit's length fields
   Run* run;
   gint host;               // -1 not tried yet, 0 no helper: test frames, 1 the helper decodes
   guint runs;
   guint64 units, bytes, frames;   // since the last line about them
   guint64 total;
   int id;
};

typedef struct
{
   GstElementClass parent_class;
} Spike2VpuDecClass;

enum { PROP_0, PROP_OUTPUT_FORMAT, PROP_FRAME_PLUS };

static GstStaticPadTemplate s_sinkTemplate = GST_STATIC_PAD_TEMPLATE("sink", GST_PAD_SINK, GST_PAD_ALWAYS,
   GST_STATIC_CAPS("video/x-h264"));
static GstStaticPadTemplate s_srcTemplate = GST_STATIC_PAD_TEMPLATE("src", GST_PAD_SRC, GST_PAD_ALWAYS,
   GST_STATIC_CAPS("video/x-raw-yuv, format=(fourcc)I420, width=(int)[ 16, 4096 ], height=(int)[ 16, 4096 ], framerate=(fraction)[ 0/1, 2147483647/1 ]"));

GST_BOILERPLATE(Spike2VpuDec, spike2_vpudec, GstElement, GST_TYPE_ELEMENT);

static int s_count;

static const char* Dir(void)
{
   const char* dir = getenv("SPIKE2_VPUDEC_DIR");
   return dir && *dir ? dir : "/dump";
}

static void Say(const Spike2VpuDec* dec, const char* fmt, ...)
{
   char path[256];
   snprintf(path, sizeof(path), "%s/vpudec.log", Dir());
   FILE* f = fopen(path, "a");
   if (!f)
      return;
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   fprintf(f, "%9.3f dec%d ", ts.tv_sec % 100000 + ts.tv_nsec / 1e9, dec ? dec->id : 0);
   va_list ap;
   va_start(ap, fmt);
   vfprintf(f, fmt, ap);
   va_end(ap);
   fputc('\n', f);
   fclose(f);
}

// one line for the units since the last one: at an event, a state change and every 150 units
static void SayUnits(Spike2VpuDec* dec, const char* at)
{
   if (!dec->units)
      return;
   // the game is a 32-bit process: its size is the budget every frame that is not freed comes out of
   unsigned long size = 0, resident = 0;
   FILE* f = fopen("/proc/self/statm", "r");
   if (f) {
      if (fscanf(f, "%lu %lu", &size, &resident) != 2)
         size = resident = 0;
      fclose(f);
   }
   Say(dec, "%s: %llu units (%llu bytes) in, %llu frames out, %llu units in all; the process %lu MB mapped, %lu MB resident", at,
      (unsigned long long)dec->units, (unsigned long long)dec->bytes, (unsigned long long)dec->frames, (unsigned long long)dec->total,
      size / 256, resident / 256);
   dec->units = dec->bytes = dec->frames = 0;
}

// ---- a run ----------------------------------------------------------------------------------------------

static void RunUnref(Run* run)
{
   if (!g_atomic_int_dec_and_test(&run->refs))
      return;
   if (run->in >= 0)
      close(run->in);
   g_mutex_free(run->lock);
   g_array_free(run->waiting, TRUE);
   g_free(run);
}

// all of it, or less at the end of the pipe
static gsize ReadAll(int fd, guint8* p, gsize size)
{
   gsize got = 0;
   while (got < size) {
      const ssize_t n = read(fd, p + got, size - got);
      if (n > 0)
         got += (gsize)n;
      else if (n == 0 || errno != EINTR)
         break;
   }
   return got;
}

// a write into a pipe whose reader may be gone must not take the game with it
static gboolean WriteAll(int fd, const guint8* p, gsize size)
{
   sigset_t pipe, old;
   sigemptyset(&pipe);
   sigaddset(&pipe, SIGPIPE);
   pthread_sigmask(SIG_BLOCK, &pipe, &old);
   gboolean ok = TRUE;
   while (size) {
      const ssize_t n = write(fd, p, size);
      if (n > 0) {
         p += n;
         size -= (gsize)n;
      }
      else if (errno != EINTR) {
         ok = FALSE;
         if (errno == EPIPE) {
            const struct timespec none = { 0, 0 };
            sigtimedwait(&pipe, NULL, &none);
         }
         break;
      }
   }
   pthread_sigmask(SIG_SETMASK, &old, NULL);
   return ok;
}

// the run's thread: the decoder's frames, each with the smallest time stamp still waiting, pushed downstream
static gpointer Reader(gpointer data)
{
   Run* const run = (Run*)data;
   char path[256];
   snprintf(path, sizeof(path), "%s/vpu-%s.out", Dir(), run->id);
   const int out = open(path, O_RDONLY); // waits for the decoder to open its end
   const gsize size = (gsize)run->width * run->height + 2 * (gsize)(run->width / 2) * (run->height / 2);
   guint8* scrap = NULL;
   while (out >= 0) {
      GstBuffer* buf = g_atomic_int_get(&run->drop) ? NULL : gst_buffer_try_new_and_alloc(size);
      if (!buf && !scrap)
         scrap = (guint8*)g_malloc(size);
      if (ReadAll(out, buf ? GST_BUFFER_DATA(buf) : scrap, size) != size) {
         if (buf)
            gst_buffer_unref(buf);
         break;
      }
      g_mutex_lock(run->lock);
      guint best = 0;
      for (guint i = 1; i < run->waiting->len; i++)
         if (g_array_index(run->waiting, Stamp, i).time < g_array_index(run->waiting, Stamp, best).time)
            best = i;
      GstClockTime time = GST_CLOCK_TIME_NONE, duration = GST_CLOCK_TIME_NONE;
      if (run->waiting->len) {
         time = g_array_index(run->waiting, Stamp, best).time;
         duration = g_array_index(run->waiting, Stamp, best).duration;
         g_array_remove_index_fast(run->waiting, best);
      }
      const guint64 number = run->frames++;
      g_mutex_unlock(run->lock);
      if (!buf)
         continue;
      if (g_atomic_int_get(&run->drop)) {
         gst_buffer_unref(buf);
         continue;
      }
      Spike2VpuDec* const dec = run->dec;
      GST_BUFFER_TIMESTAMP(buf) = time;
      GST_BUFFER_DURATION(buf) = duration;
      GST_BUFFER_OFFSET(buf) = number;
      gst_buffer_set_caps(buf, GST_PAD_CAPS(dec->srcpad));
      if (gst_pad_push(dec->srcpad, buf) == GST_FLOW_OK)
         dec->frames++; // a count for the log; the streaming thread reads it
   }
   if (out >= 0)
      close(out);
   g_free(scrap);
   if (g_atomic_int_get(&run->eos) && !g_atomic_int_get(&run->drop)) {
      Say(run->dec, "run %s: the decoder's last frame is out (%llu frames for %llu units), end of stream goes on", run->id,
         (unsigned long long)run->frames, (unsigned long long)run->units);
      gst_pad_push_event(run->dec->srcpad, gst_event_new_eos());
   }
   // the pipes are this run's: nobody opens them again
   unlink(path);
   snprintf(path, sizeof(path), "%s/vpu-%s.in", Dir(), run->id);
   unlink(path);
   RunUnref(run);
   return NULL;
}

// The run gets no more units: its input is closed, so the decoder ends when it has read it all, and the
// reader thread finishes by itself. At the end of the stream (drop false) the element keeps the run, to
// be able to stop its last frames should a seek or a stop come before they are out.
static void EndRun(Spike2VpuDec* dec, gboolean drop, const char* why)
{
   Run* const run = dec->run;
   if (!run)
      return;
   if (drop)
      g_atomic_int_set(&run->drop, 1);
   else
      g_atomic_int_set(&run->eos, 1);
   if (run->in >= 0) {
      Say(dec, "run %s ends (%s): %llu units in, %llu frames read so far", run->id, why, (unsigned long long)run->units,
         (unsigned long long)run->frames);
      close(run->in);
      run->in = -1;
   }
   if (drop) {
      dec->run = NULL;
      RunUnref(run);
   }
}

static void Put(GByteArray* a, const guint8* p, guint n)
{
   static const guint8 start[4] = { 0, 0, 0, 1 };
   g_byte_array_append(a, start, 4);
   g_byte_array_append(a, p, n);
}

// the parameter sets of an avcC record as a byte stream; false when the record is not one
static gboolean ParameterSets(const guint8* c, guint size, GByteArray* a, guint* nalLength)
{
   if (size < 7 || c[0] != 1)
      return FALSE;
   *nalLength = (c[4] & 3u) + 1;
   guint at = 5;
   for (int kind = 0; kind < 2; kind++) {
      if (at >= size)
         return FALSE;
      guint count = c[at++] & (kind == 0 ? 0x1fu : 0xffu);
      while (count--) {
         if (at + 2 > size)
            return FALSE;
         const guint n = ((guint)c[at] << 8) | c[at + 1];
         at += 2;
         if (at + n > size)
            return FALSE;
         Put(a, c + at, n);
         at += n;
      }
   }
   return TRUE;
}

// tell the helper, make the pipes, start the thread, open the input and write the parameter sets
static gboolean StartRun(Spike2VpuDec* dec)
{
   if (!dec->codecData) {
      Say(dec, "no codec data in the caps: nothing to tell a decoder, test frames");
      return FALSE;
   }
   GByteArray* sets = g_byte_array_new();
   if (!ParameterSets(GST_BUFFER_DATA(dec->codecData), GST_BUFFER_SIZE(dec->codecData), sets, &dec->nalLength)) {
      Say(dec, "the caps' codec data is not an avcC record: test frames");
      g_byte_array_free(sets, TRUE);
      return FALSE;
   }
   char path[256], in[256], out[256], line[160];
   snprintf(path, sizeof(path), "%s/vpudec.ctl", Dir());
   const int ctl = open(path, O_WRONLY | O_NONBLOCK);
   if (ctl < 0) {
      Say(dec, "no helper on %s (%s): test frames", path, strerror(errno));
      g_byte_array_free(sets, TRUE);
      return FALSE;
   }
   Run* run = g_new0(Run, 1);
   run->refs = 2;
   run->dec = dec;
   run->in = -1;
   run->width = dec->width;
   run->height = dec->height;
   run->lock = g_mutex_new();
   run->waiting = g_array_new(FALSE, FALSE, sizeof(Stamp));
   snprintf(run->id, sizeof(run->id), "%d-%d-%u", (int)getpid(), dec->id, ++dec->runs);
   snprintf(in, sizeof(in), "%s/vpu-%s.in", Dir(), run->id);
   snprintf(out, sizeof(out), "%s/vpu-%s.out", Dir(), run->id);
   const int n = snprintf(line, sizeof(line), "start %s %d %d\n", run->id, run->width, run->height);
   gboolean ok = mkfifo(in, 0666) == 0 && mkfifo(out, 0666) == 0 && write(ctl, line, (size_t)n) == n;
   close(ctl);
   if (ok) {
      // the decoder opens the input first: wait for it, but not for ever
      for (int tries = 0; tries < 400 && run->in < 0; tries++) {
         run->in = open(in, O_WRONLY | O_NONBLOCK);
         if (run->in < 0)
            g_usleep(5000);
      }
      ok = run->in >= 0;
      if (ok)
         fcntl(run->in, F_SETFL, fcntl(run->in, F_GETFL) & ~O_NONBLOCK);
   }
   if (!ok) {
      Say(dec, "run %s: the pipes or the decoder did not come (%s): test frames from here on", run->id, strerror(errno));
      unlink(in);
      unlink(out);
      g_byte_array_free(sets, TRUE);
      run->refs = 1;
      RunUnref(run);
      return FALSE;
   }
   GError* error = NULL;
   if (!g_thread_create(Reader, run, FALSE, &error)) {
      Say(dec, "run %s: no thread (%s)", run->id, error ? error->message : "?");
      g_clear_error(&error);
      g_byte_array_free(sets, TRUE);
      run->refs = 1;
      RunUnref(run);
      return FALSE;
   }
   WriteAll(run->in, sets->data, sets->len);
   g_byte_array_free(sets, TRUE);
   dec->run = run;
   Say(dec, "run %s: %dx%d, units with %u-byte lengths", run->id, run->width, run->height, dec->nalLength);
   return TRUE;
}

// one access unit into the run: a delimiter, then its NAL units behind start codes
static gboolean Feed(Spike2VpuDec* dec, GstBuffer* in)
{
   Run* const run = dec->run;
   static const guint8 delimiter[2] = { 0x09, 0xf0 };
   const guint8* p = GST_BUFFER_DATA(in);
   const guint size = GST_BUFFER_SIZE(in), w = dec->nalLength;
   GByteArray* a = g_byte_array_sized_new(size + 64);
   Put(a, delimiter, 2);
   guint at = 0;
   while (at + w <= size) {
      guint n = 0;
      for (guint i = 0; i < w; i++)
         n = (n << 8) | p[at + i];
      at += w;
      if (n > size - at)
         break;
      if (n && (p[at] & 0x1f) != 9) // the stream's own delimiters would make empty units of ours
         Put(a, p + at, n);
      at += n;
   }
   g_mutex_lock(run->lock);
   // as many wait as the decoder and the two pipes hold: a few with the game's units, a hundred with small ones
   const Stamp stamp = { GST_BUFFER_TIMESTAMP(in), GST_BUFFER_DURATION(in) };
   g_array_append_val(run->waiting, stamp);
   run->units++;
   g_mutex_unlock(run->lock);
   const gboolean ok = WriteAll(run->in, a->data, a->len);
   g_byte_array_free(a, TRUE);
   return ok;
}

// ---- the element ----------------------------------------------------------------------------------------

static gboolean SinkSetCaps(GstPad* pad, GstCaps* caps)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)gst_pad_get_parent(pad);
   const GstStructure* s = gst_caps_get_structure(caps, 0);
   gchar* text = gst_caps_to_string(caps);
   gint w = 0, h = 0, n = 0, d = 1;
   gst_structure_get_int(s, "width", &w);
   gst_structure_get_int(s, "height", &h);
   if (!gst_structure_get_fraction(s, "framerate", &n, &d) || d <= 0) {
      n = 0;
      d = 1;
   }
   // the codec data is the stream's parameter sets; its bytes are not worth a log line
   if (text && strlen(text) > 200)
      text[200] = 0;
   Say(dec, "caps in: %s", text ? text : "(none)");
   g_free(text);
   EndRun(dec, TRUE, "new caps");
   if (dec->codecData) {
      gst_buffer_unref(dec->codecData);
      dec->codecData = NULL;
   }
   const GValue* codec = gst_structure_get_value(s, "codec_data");
   if (codec && GST_VALUE_HOLDS_BUFFER(codec))
      dec->codecData = gst_buffer_ref(gst_value_get_buffer(codec));
   gboolean ok = FALSE;
   if (w >= 16 && h >= 16) {
      dec->width = w;
      dec->height = h;
      dec->fps_n = n;
      dec->fps_d = d;
      GstCaps* out = gst_caps_new_simple("video/x-raw-yuv", "format", GST_TYPE_FOURCC, GST_MAKE_FOURCC('I', '4', '2', '0'),
         "width", G_TYPE_INT, w, "height", G_TYPE_INT, h, "framerate", GST_TYPE_FRACTION, n, d, NULL);
      ok = gst_pad_set_caps(dec->srcpad, out);
      Say(dec, "caps out: I420 %dx%d at %d/%d: %s", w, h, n, d, ok ? "taken" : "REFUSED downstream");
      gst_caps_unref(out);
   }
   else
      Say(dec, "caps in carry no size: refused");
   gst_object_unref(dec);
   return ok;
}

// no decoder: a grey field with a bar that moves with the unit count
static GstFlowReturn TestFrame(Spike2VpuDec* dec, GstBuffer* in)
{
   const gint w = dec->width, h = dec->height;
   const guint ysize = (guint)w * h, csize = (guint)(w / 2) * (h / 2);
   GstBuffer* out = gst_buffer_try_new_and_alloc(ysize + 2 * csize);
   if (!out)
      return GST_FLOW_ERROR;
   guint8* p = GST_BUFFER_DATA(out);
   memset(p, 96, ysize);
   const gint bar = (gint)((guint)dec->total * 8u % (guint)w), wide = w / 16;
   for (gint y = 0; y < h; y++)
      memset(p + (gsize)y * w + bar, 235, bar + wide <= w ? wide : w - bar);
   memset(p + ysize, 128, 2 * csize);
   GST_BUFFER_TIMESTAMP(out) = GST_BUFFER_TIMESTAMP(in);
   GST_BUFFER_DURATION(out) = GST_BUFFER_DURATION(in);
   GST_BUFFER_OFFSET(out) = dec->total;
   gst_buffer_set_caps(out, GST_PAD_CAPS(dec->srcpad));
   const GstFlowReturn r = gst_pad_push(dec->srcpad, out);
   if (r == GST_FLOW_OK)
      dec->frames++;
   return r;
}

static GstFlowReturn SinkChain(GstPad* pad, GstBuffer* in)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)GST_OBJECT_PARENT(pad);
   if (dec->width < 16 || dec->height < 16) {
      gst_buffer_unref(in);
      return GST_FLOW_NOT_NEGOTIATED;
   }
   if (!dec->total)
      Say(dec, "first unit: %u bytes, time %" GST_TIME_FORMAT ", duration %" GST_TIME_FORMAT, GST_BUFFER_SIZE(in),
         GST_TIME_ARGS(GST_BUFFER_TIMESTAMP(in)), GST_TIME_ARGS(GST_BUFFER_DURATION(in)));
   dec->units++;
   dec->bytes += GST_BUFFER_SIZE(in);
   dec->total++;
   GstFlowReturn r = GST_FLOW_OK;
   if (dec->run && dec->run->in < 0) { // units behind an end of stream without a seek: that run finishes by itself
      Run* const ended = dec->run;
      dec->run = NULL;
      RunUnref(ended);
   }
   if (dec->host && !dec->run)
      dec->host = StartRun(dec) ? 1 : 0;
   if (dec->run) {
      if (!Feed(dec, in)) {
         Say(dec, "run %s: its decoder is gone", dec->run->id);
         EndRun(dec, TRUE, "the decoder is gone");
      }
   }
   else
      r = TestFrame(dec, in);
   gst_buffer_unref(in);
   if (r != GST_FLOW_OK) {
      SayUnits(dec, "before a push that failed");
      Say(dec, "push: %s", gst_flow_get_name(r));
   }
   if (dec->units >= 150)
      SayUnits(dec, "running");
   return r;
}

static gboolean SinkEvent(GstPad* pad, GstEvent* event)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)gst_pad_get_parent(pad);
   gboolean r = TRUE;
   SayUnits(dec, "before an event");
   switch (GST_EVENT_TYPE(event)) {
   case GST_EVENT_NEWSEGMENT: {
      gboolean update = FALSE;
      gdouble rate = 1;
      GstFormat format = GST_FORMAT_UNDEFINED;
      gint64 start = 0, stop = 0, position = 0;
      gst_event_parse_new_segment(event, &update, &rate, &format, &start, &stop, &position);
      Say(dec, "event in: newsegment %s %" GST_TIME_FORMAT " to %" GST_TIME_FORMAT ", position %" GST_TIME_FORMAT "%s",
         gst_format_get_name(format), GST_TIME_ARGS(start), GST_TIME_ARGS(stop), GST_TIME_ARGS(position), update ? " (update)" : "");
      r = gst_pad_push_event(dec->srcpad, event);
      break;
   }
   case GST_EVENT_FLUSH_START:
      // downstream first: a push of the run's thread that waits in the sink comes back
      Say(dec, "event in: flush-start");
      if (dec->run)
         g_atomic_int_set(&dec->run->drop, 1);
      r = gst_pad_push_event(dec->srcpad, event);
      break;
   case GST_EVENT_FLUSH_STOP:
      Say(dec, "event in: flush-stop");
      EndRun(dec, TRUE, "flush");
      r = gst_pad_push_event(dec->srcpad, event);
      break;
   case GST_EVENT_EOS:
      Say(dec, "event in: eos");
      if (dec->run && dec->run->in >= 0) { // the run's thread sends it on, behind the decoder's last frame
         EndRun(dec, FALSE, "end of stream");
         gst_event_unref(event);
      }
      else
         r = gst_pad_push_event(dec->srcpad, event);
      break;
   default:
      Say(dec, "event in: %s", GST_EVENT_TYPE_NAME(event));
      r = gst_pad_push_event(dec->srcpad, event);
      break;
   }
   gst_object_unref(dec);
   return r;
}

static gboolean SrcEvent(GstPad* pad, GstEvent* event)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)gst_pad_get_parent(pad);
   if (GST_EVENT_TYPE(event) == GST_EVENT_SEEK) {
      gdouble rate = 1;
      GstFormat format = GST_FORMAT_UNDEFINED;
      GstSeekFlags flags = GST_SEEK_FLAG_NONE;
      GstSeekType startType = GST_SEEK_TYPE_NONE, stopType = GST_SEEK_TYPE_NONE;
      gint64 start = 0, stop = 0;
      gst_event_parse_seek(event, &rate, &format, &flags, &startType, &start, &stopType, &stop);
      Say(dec, "event up: seek %s to %" GST_TIME_FORMAT ", flags %x", gst_format_get_name(format), GST_TIME_ARGS(start), (unsigned)flags);
   }
   else if (GST_EVENT_TYPE(event) != GST_EVENT_QOS)
      Say(dec, "event up: %s", GST_EVENT_TYPE_NAME(event));
   const gboolean r = gst_pad_push_event(dec->sinkpad, event);
   gst_object_unref(dec);
   return r;
}

static GstStateChangeReturn ChangeState(GstElement* element, GstStateChange transition)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)element;
   SayUnits(dec, "before a state change");
   Say(dec, "state: %s to %s", gst_element_state_get_name(GST_STATE_TRANSITION_CURRENT(transition)),
      gst_element_state_get_name(GST_STATE_TRANSITION_NEXT(transition)));
   const GstStateChangeReturn r = GST_ELEMENT_CLASS(parent_class)->change_state(element, transition);
   if (transition == GST_STATE_CHANGE_PAUSED_TO_READY) {
      // the pads are no longer streaming here: no chain call races this
      EndRun(dec, TRUE, "the element stops");
      dec->width = dec->height = 0;
      if (dec->codecData) {
         gst_buffer_unref(dec->codecData);
         dec->codecData = NULL;
      }
   }
   return r;
}

static void SetProperty(GObject* object, guint id, const GValue* value, GParamSpec* pspec)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)object;
   switch (id) {
   case PROP_OUTPUT_FORMAT: dec->output_format = g_value_get_int(value); break;
   case PROP_FRAME_PLUS: dec->frame_plus = g_value_get_int(value); break;
   default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, pspec); return;
   }
   Say(dec, "property %s = %d", g_param_spec_get_name(pspec), g_value_get_int(value));
}

static void GetProperty(GObject* object, guint id, GValue* value, GParamSpec* pspec)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)object;
   switch (id) {
   case PROP_OUTPUT_FORMAT: g_value_set_int(value, dec->output_format); break;
   case PROP_FRAME_PLUS: g_value_set_int(value, dec->frame_plus); break;
   default: G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, pspec); break;
   }
}

static void spike2_vpudec_base_init(gpointer klass)
{
   GstElementClass* element_class = GST_ELEMENT_CLASS(klass);
   gst_element_class_add_pad_template(element_class, gst_static_pad_template_get(&s_sinkTemplate));
   gst_element_class_add_pad_template(element_class, gst_static_pad_template_get(&s_srcTemplate));
   gst_element_class_set_details_simple(element_class, "SPIKE 2 video decoder", "Codec/Decoder/Video",
      "Stands where the i.MX6 VPU element stands in a SPIKE 2 game's pipeline", "PinMAME (cabinet fork)");
}

static void spike2_vpudec_class_init(Spike2VpuDecClass* klass)
{
   GObjectClass* object_class = G_OBJECT_CLASS(klass);
   object_class->set_property = SetProperty;
   object_class->get_property = GetProperty;
   g_object_class_install_property(object_class, PROP_OUTPUT_FORMAT,
      g_param_spec_int("output-format", "output format", "as the i.MX element's; kept and logged", G_MININT, G_MAXINT, 0, G_PARAM_READWRITE));
   g_object_class_install_property(object_class, PROP_FRAME_PLUS,
      g_param_spec_int("frame-plus", "frame plus", "as the i.MX element's; kept and logged", G_MININT, G_MAXINT, 0, G_PARAM_READWRITE));
   GST_ELEMENT_CLASS(klass)->change_state = ChangeState;
}

static void spike2_vpudec_init(Spike2VpuDec* dec, Spike2VpuDecClass* klass)
{
   (void)klass;
   dec->id = ++s_count;
   dec->host = -1;
   dec->nalLength = 4;
   dec->sinkpad = gst_pad_new_from_static_template(&s_sinkTemplate, "sink");
   gst_pad_set_setcaps_function(dec->sinkpad, SinkSetCaps);
   gst_pad_set_chain_function(dec->sinkpad, SinkChain);
   gst_pad_set_event_function(dec->sinkpad, SinkEvent);
   gst_element_add_pad(GST_ELEMENT(dec), dec->sinkpad);
   dec->srcpad = gst_pad_new_from_static_template(&s_srcTemplate, "src");
   gst_pad_set_event_function(dec->srcpad, SrcEvent);
   gst_pad_use_fixed_caps(dec->srcpad);
   gst_element_add_pad(GST_ELEMENT(dec), dec->srcpad);
   Say(dec, "made");
}

static gboolean PluginInit(GstPlugin* plugin)
{
   return gst_element_register(plugin, "vpudec", GST_RANK_PRIMARY + 1, spike2_vpudec_get_type());
}

GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, "spike2vpudec", "SPIKE 2 video decoder element (PinMAME cabinet fork)",
   PluginInit, "1", "BSD", "pinmame", "PinMAME cabinet fork")
