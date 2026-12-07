// license:BSD-3-Clause
/* spike2_vpudec.c - an element named "vpudec" for the GStreamer 0.10 of a SPIKE 2 machine's card image.
 *
 * Not part of libpinmame: a GStreamer 0.10 plug-in (32-bit ARM), loaded inside the game. The game builds
 *     filesrc ! qtdemux ! queue ! vpudec ! fakesink
 * for every clip and takes its frames in the sink's "handoff". Of the card's 175 plug-ins the only H.264
 * decoder is libmfw_vpu.so, the i.MX6 hardware element, which cannot work off the machine; everything
 * else in that pipeline runs as it is. This file is the one element that has to be ours.
 *
 * Step 1 (this file as it stands): the element takes the place of the i.MX one and decodes nothing. For
 * every access unit it is given it pushes one I420 frame of the stream's size, a grey field with a bar
 * that moves with the frame count, carrying the unit's time stamp. That answers the question the plan
 * left open (spike2-pinmame-driver-plan.md, 0d): does the game's own pipeline run to PLAYING, negotiate
 * and hand frames over in the card's real GStreamer when the decoder is an element of ours. What it is
 * given and what it does is appended to /dump/vpudec.log.
 *
 * Properties: the game sets "output-format" and "frame-plus" on the i.MX element; both exist here as
 * integers and are logged.
 *
 * Build, with GStreamer 0.10.36 and GLib 2.42 headers for 32-bit ARM and the card image's libraries:
 *   arm-linux-gnueabihf-gcc -O2 -shared -fPIC -nostdlib -I<gstreamer-0.10> -I<glib-2.0> -I<glibconfig> \
 *       -o libgstspike2vpudec.so spike2_vpudec.c -L<os>/usr/lib -l:libgstreamer-0.10.so.0 \
 *       -l:libgobject-2.0.so.0 -l:libglib-2.0.so.0 -L<os>/lib -l:libc.so.6
 * spike2-run puts it into the stage's usr/lib/gstreamer-0.10 and takes libmfw_vpu.so out ("video=card").
 */
#define PACKAGE "spike2vpudec"
#include <gst/gst.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

typedef struct
{
   GstElement element;
   GstPad* sinkpad;
   GstPad* srcpad;
   gint width, height, fps_n, fps_d;
   gint output_format, frame_plus;
   guint64 units, bytes, frames;   // since the last line about them
   guint64 total;
   // who keeps a frame after the sink has had it: each pushed buffer is held here for HELD more frames with
   // a reference of ours, and its count is read before ours is dropped (1 = nobody else holds it)
   GstBuffer* held[16];
   guint heldKept, heldFreed, heldMost;
   int id;
} Spike2VpuDec;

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

static void Say(const Spike2VpuDec* dec, const char* fmt, ...)
{
   FILE* f = fopen("/dump/vpudec.log", "a");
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
   Say(dec, "%s: %llu units (%llu bytes) in, %llu frames out, %llu in all", at, (unsigned long long)dec->units,
      (unsigned long long)dec->bytes, (unsigned long long)dec->frames, (unsigned long long)dec->total);
   dec->units = dec->bytes = dec->frames = 0;
   {
      // the game is a 32-bit process: its size is the budget every frame that is not freed comes out of
      unsigned long size = 0, resident = 0;
      FILE* f = fopen("/proc/self/statm", "r");
      if (f) {
         if (fscanf(f, "%lu %lu", &size, &resident) == 2)
            Say(dec, "  the process: %lu MB mapped, %lu MB resident", size / 256, resident / 256);
         fclose(f);
      }
   }
   if (dec->heldKept + dec->heldFreed) {
      Say(dec, "  %u frames back: %u were referenced by nobody else, %u still were (at most %u references besides ours)",
         (unsigned)G_N_ELEMENTS(dec->held), dec->heldFreed, dec->heldKept, dec->heldMost);
      dec->heldKept = dec->heldFreed = dec->heldMost = 0;
   }
}

static void Hold(Spike2VpuDec* dec, GstBuffer* buf)
{
   GstBuffer** slot = &dec->held[dec->total % G_N_ELEMENTS(dec->held)];
   if (*slot) {
      const guint others = (guint)GST_MINI_OBJECT_REFCOUNT_VALUE(*slot) - 1;
      if (others) {
         dec->heldKept++;
         if (others > dec->heldMost)
            dec->heldMost = others;
      }
      else
         dec->heldFreed++;
      gst_buffer_unref(*slot);
   }
   *slot = buf ? gst_buffer_ref(buf) : NULL;
}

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

static GstFlowReturn SinkChain(GstPad* pad, GstBuffer* in)
{
   Spike2VpuDec* dec = (Spike2VpuDec*)GST_OBJECT_PARENT(pad);
   const gint w = dec->width, h = dec->height;
   if (w < 16 || h < 16) {
      gst_buffer_unref(in);
      return GST_FLOW_NOT_NEGOTIATED;
   }
   if (!dec->total)
      Say(dec, "first unit: %u bytes, time %" GST_TIME_FORMAT ", duration %" GST_TIME_FORMAT, GST_BUFFER_SIZE(in),
         GST_TIME_ARGS(GST_BUFFER_TIMESTAMP(in)), GST_TIME_ARGS(GST_BUFFER_DURATION(in)));
   dec->units++;
   dec->bytes += GST_BUFFER_SIZE(in);
   const guint ysize = (guint)w * h, csize = (guint)(w / 2) * (h / 2);
   GstBuffer* out = gst_buffer_new_and_alloc(ysize + 2 * csize);
   if (!out) {
      gst_buffer_unref(in);
      return GST_FLOW_ERROR;
   }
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
   gst_buffer_unref(in);
   Hold(dec, out);
   dec->total++;
   const GstFlowReturn r = gst_pad_push(dec->srcpad, out);
   if (r == GST_FLOW_OK)
      dec->frames++;
   else {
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
   SayUnits(dec, "before an event");
   if (GST_EVENT_TYPE(event) == GST_EVENT_NEWSEGMENT) {
      gboolean update = FALSE;
      gdouble rate = 1;
      GstFormat format = GST_FORMAT_UNDEFINED;
      gint64 start = 0, stop = 0, position = 0;
      gst_event_parse_new_segment(event, &update, &rate, &format, &start, &stop, &position);
      Say(dec, "event in: newsegment %s %" GST_TIME_FORMAT " to %" GST_TIME_FORMAT ", position %" GST_TIME_FORMAT "%s",
         gst_format_get_name(format), GST_TIME_ARGS(start), GST_TIME_ARGS(stop), GST_TIME_ARGS(position), update ? " (update)" : "");
   }
   else
      Say(dec, "event in: %s", GST_EVENT_TYPE_NAME(event));
   const gboolean r = gst_pad_push_event(dec->srcpad, event);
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
      dec->width = dec->height = 0;
      for (guint i = 0; i < G_N_ELEMENTS(dec->held); i++)
         if (dec->held[i]) {
            gst_buffer_unref(dec->held[i]);
            dec->held[i] = NULL;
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
