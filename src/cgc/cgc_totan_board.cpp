// license:BSD-3-Clause

/* The machine around Tales of the Arabian Nights' program (Pedretti's remake), inside the program's own process.

   The program is a 64-bit ARM Linux one, so it runs here unchanged and what it calls can be answered where it
   calls: this library stands in the stage as libSDL2-2.0.so.0 (and, by a link, as libscorbit_sdk.so.2), which
   the program names before the C library, so its open, read, write, ioctl and the rest are the ones below.
   They are its boards (FAST's Neuron controller and LED boards on serial ports, answered as VPMU's
   cgc_totan.cpp does), its display (a DRM card with one panel, as VPMU's cgc_a64_drm.cpp) and its sound
   (SDL's callback, once a buffer's time is up). Scorbit's online service is not there: its calls give 0.

   What the host sees goes into the block shared with libpinmame, by way of cgc-run (cgc_native.h). Only the C
   library of the set is behind this one, so no C++ library may be used. */

#include "cgc_native.h"

#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <dlfcn.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define API extern "C" __attribute__((visibility("default")))
#define REAL(name) (__extension__({ static decltype(&::name) f; if (!f) f = reinterpret_cast<decltype(&::name)>(dlsym(RTLD_NEXT, #name)); f; }))

namespace {

enum { NONE, NET, EXP_NEURON, EXP_BOARDS, AUDIO, CARD };
constexpr int FDS = 1024;
constexpr uint32_t PANEL_W = 1920, PANEL_H = 445, PANEL_HZ = 60; // the backbox's bar panel

cgc_native_block *b;
uint8_t *g_dumb;                  // the pictures' memory
const uint8_t *g_sys;             // the Williams system's own variables in the program
uint8_t g_device[FDS];            // what each descriptor is

uint64_t mono()
{
	timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec);
}
void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
void say(const char *format, ...)
{
	va_list a;
	va_start(a, format);
	fprintf(stderr, "board: ");
	vfprintf(stderr, format, a);
	fputc('\n', stderr);
	va_end(a);
}
int device_of(int fd) { return fd >= 0 && fd < FDS ? g_device[fd] : int(NONE); }
int device_for(const char *path)
{
	return !strcmp(path, "/dev/ttyAMA2") ? NET : !strcmp(path, "/dev/ttyAMA3") ? EXP_NEURON : !strcmp(path, "/dev/ttyAMA4") ? EXP_BOARDS
		: !strcmp(path, "/dev/ttyACM0") ? AUDIO : !strcmp(path, "/dev/dri/card1") ? CARD : NONE;
}

__attribute__((constructor)) void begin()
{
	const char *const block = getenv("CGC_BLOCK"), *const dumb = getenv("CGC_DUMB");
	void *at = MAP_FAILED, *pixels = MAP_FAILED;
	if (block && dumb) {
		at = REAL(mmap)(nullptr, sizeof(cgc_native_block), PROT_READ | PROT_WRITE, MAP_SHARED, atoi(block), 0);
		pixels = REAL(mmap)(nullptr, cgc_native_block::DUMB_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, atoi(dumb), 0);
		REAL(close)(atoi(block));
		REAL(close)(atoi(dumb));
	}
	b = static_cast<cgc_native_block *>(at);
	g_dumb = static_cast<uint8_t *>(pixels);
	if (at == MAP_FAILED || pixels == MAP_FAILED || b->magic != b->MAGIC || b->size != sizeof(*b)) { say("no memory shared with cgc-run"); _exit(112); }
	g_sys = static_cast<const uint8_t *>(dlsym(RTLD_DEFAULT, "sys"));
	Dl_info info;
	if (g_sys && dladdr(g_sys, &info)) b->program_at.store(uint64_t(uintptr_t(info.dli_fbase)));
}

// ---------------------------------------------------------------- the boards on the serial ports

struct line { uint8_t in[8192], out[4096]; uint32_t waiting, answers; char address[8]; } g_line[AUDIO + 1];
pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

/* The switches as the board reports them with a packet, one a millisecond. The host counts each change, so one
   that is over before the board looks is held for a few packets: the game's debounce sees it */
struct { uint32_t seen; uint8_t closed, held; } g_switch[cgc_native_block::FAST_SWITCHES];
void answer_switches(line &l)
{
	constexpr uint8_t HOLD_PACKETS = 12;
	uint8_t bits[cgc_native_block::FAST_SWITCHES / 8] = {};
	for (uint32_t i = 0; i < cgc_native_block::FAST_SWITCHES; i++) {
		auto &s = g_switch[i];
		const uint32_t now = b->fast_switch[i].load(std::memory_order_acquire);
		if (now != s.seen) {
			const bool back = (now & 1) == s.closed; // changed, and changed back
			s.held = back ? HOLD_PACKETS : 0;
			s.closed = uint8_t(back ? !(now & 1) : now & 1);
			s.seen = now;
		} else if (s.held && --s.held == 0) s.closed = now & 1;
		if (s.closed) bits[i / 8] |= uint8_t(1u << (i % 8));
	}
	if (l.answers > 256) l.answers = 0; // a program that is not reading finds the latest only
	memcpy(l.out + l.answers, "SD:", 3);
	memcpy(l.out + l.answers + 3, bits, sizeof(bits));
	l.answers += 3 + uint32_t(sizeof(bits));
}

void drivers(const uint8_t *on)
{
	static uint64_t last;
	const uint64_t now = mono();
	for (uint32_t n = 0; n < cgc_native_block::FAST_DRIVERS; n++)
		b->driver[n].store(b->driver[n].load(std::memory_order_relaxed) << 1 | (on[n / 8] >> (n % 8) & 1u), std::memory_order_relaxed);
	b->flippers.store(g_sys ? g_sys[0x6a] : 0, std::memory_order_relaxed); // sys_flippers_on() and _off() write it
	b->packet_ns.store(now, std::memory_order_release);
	b->packets.fetch_add(1, std::memory_order_relaxed);
	if (last && now - last > b->longest_gap.load(std::memory_order_relaxed)) b->longest_gap.store(uint32_t(now - last < ~0u ? now - last : ~0u), std::memory_order_relaxed);
	last = now;
	if (b->status.load(std::memory_order_relaxed) == b->STARTING) b->status.store(b->RUNNING, std::memory_order_release);
}

// "RD:": index, red, green, blue for each. The address picks 128 LEDs of a board
void leds(const line &l, int port, const uint8_t *entries, unsigned count)
{
	const int bank = port == EXP_NEURON ? 4 : !strcmp(l.address, "840") ? 0 : !strcmp(l.address, "841") ? 1 : !strcmp(l.address, "860") ? 2 : !strcmp(l.address, "861") ? 3 : -1;
	if (bank < 0) return;
	for (; count; count--, entries += 4)
		if (entries[0] < 128) b->led[bank * 128 + entries[0]].store(uint32_t(entries[1]) << 16 | uint32_t(entries[2]) << 8 | entries[3], std::memory_order_relaxed);
}

void reply(line &l, const char *text)
{
	const size_t n = strlen(text);
	if (l.answers + n + 1 > sizeof(l.out)) l.answers = 0;
	memcpy(l.out + l.answers, text, n);
	l.answers += uint32_t(n);
	l.out[l.answers++] = '\r';
}

// A text line: two letters, an optional @address, a colon, the operands. "XX:P" is a board's "done"
void command(line &l, int port, const char *text)
{
	const char *const colon = strchr(text, ':'), *const args = colon ? colon + 1 : text + strlen(text);
	char verb[16], out[300];
	size_t n = colon ? size_t(colon - text) : strlen(text);
	if (n >= sizeof(verb)) n = sizeof(verb) - 1;
	for (size_t i = 0; i < n; i++) verb[i] = char(text[i] >= 'a' && text[i] <= 'z' ? text[i] - 32 : text[i]);
	verb[n] = 0;
	const auto is = [&](const char *v) { return !strcmp(verb, v); };
	if (is("ID")) reply(l, port == NET ? "ID:NET FP-CPU-2000  02.28" : port == EXP_NEURON ? "ID:EXP FP-EXP-2000  00.48" : port == AUDIO ? "ID:AUD FP-AUD-0001  00.10"
		: !strncmp(l.address, "30", 2) ? "ID:EXP FP-EXP-1313  00.10" : "ID:EXP FP-EXP-0081  00.48");
	else if (is("SD")) answer_switches(l);
	else if (is("EA")) snprintf(l.address, sizeof(l.address), "%s", args); // no answer, nor to the next two
	else if (is("RF")) {}                                                  // the LEDs' fade time
	else if (!strncmp(verb, "MF", 2)) {                                    // mf@30:<motor>,<ms>,<speed>: the shaker
		const char *const comma = strrchr(args, ',');
		b->shaker.store(comma ? uint32_t(strtoul(comma + 1, nullptr, 16) & 0xff) : 0, std::memory_order_relaxed);
	}
	else if (port == AUDIO) { snprintf(out, sizeof(out), "%s:%s", verb, args); reply(l, out); }
	else { snprintf(out, sizeof(out), "%.2s:P", verb); reply(l, out); }
}

void received(int port, const uint8_t *data, size_t size)
{
	line &l = g_line[port];
	pthread_mutex_lock(&g_lock);
	while (size) {
		if (l.waiting == sizeof(l.in)) l.waiting = 0; // no message is that long
		const size_t n = size < sizeof(l.in) - l.waiting ? size : sizeof(l.in) - l.waiting;
		memcpy(l.in + l.waiting, data, n);
		l.waiting += uint32_t(n);
		data += n;
		size -= n;
		uint32_t at = 0;
		while (l.waiting - at >= 3) {
			uint8_t *const m = l.in + at;
			const uint32_t left = l.waiting - at;
			if (port == NET && !memcmp(m, "DD:", 3)) {
				if (left < 9) break;
				drivers(m + 3);
				answer_switches(l);
				at += 9;
			} else if (port != NET && !memcmp(m, "RD:", 3)) {
				if (left < 4 || left < 4 + 4u * m[3]) break;
				leds(l, port, m + 4, m[3]);
				at += 4 + 4u * m[3];
			} else {
				uint8_t *const end = static_cast<uint8_t *>(memchr(m, '\r', left));
				if (!end) break;
				*end = 0;
				if (end != m) command(l, port, reinterpret_cast<const char *>(m));
				at += uint32_t(end - m) + 1;
			}
		}
		memmove(l.in, l.in + at, l.waiting - at);
		l.waiting -= at;
	}
	pthread_mutex_unlock(&g_lock);
}

// ---------------------------------------------------------------- the display

constexpr uint32_t CRTC = 50, ENCODER = 40, CONNECTOR = 33, BUFFERS = 32; // object ids; the program makes two buffers
constexpr uint32_t COPIES = 3;                                            // where the host finds a picture: slots of g_dumb
struct { uint32_t width, height, bpp, pitch; uint64_t size; uint8_t *at; } g_buffer[BUFFERS];
uint32_t g_buffers = 1, g_fb[256], g_fbs = 100, g_on_screen;

template <typename T> T get(const void *p) { T v; memcpy(&v, p, sizeof(v)); return v; }
template <typename T> void put(void *p, T v) { memcpy(p, &v, sizeof(v)); }
// the caller's list, when it gives room for one: this one object
void list(uint8_t *s, int pointer, int count, uint32_t id)
{
	if (get<uint64_t>(s + pointer) && get<uint32_t>(s + count) >= 1) put<uint32_t>(reinterpret_cast<void *>(get<uint64_t>(s + pointer)), id);
	put<uint32_t>(s + count, 1);
}
void mode(uint8_t *o) // struct drm_mode_modeinfo
{
	const uint32_t across = PANEL_W + 160, down = PANEL_H + 30;
	const uint16_t times[] = { PANEL_W, PANEL_W + 48, PANEL_W + 80, uint16_t(across), 0, PANEL_H, PANEL_H + 3, PANEL_H + 13, uint16_t(down) };
	memset(o, 0, 68);
	put<uint32_t>(o, across * down / 1000 * PANEL_HZ);
	memcpy(o + 4, times, sizeof(times));
	put<uint32_t>(o + 24, PANEL_HZ);
	put<uint32_t>(o + 32, 0x48); // preferred, from the driver
	snprintf(reinterpret_cast<char *>(o + 36), 32, "%ux%u", PANEL_W, PANEL_H);
}

// A picture goes to the host when it is not the one before
void show(uint32_t handle)
{
	static uint32_t last = ~0u;
	if (!handle || handle >= g_buffers) return;
	const auto &p = g_buffer[handle];
	const size_t bytes = size_t(p.pitch) * p.height;
	if (bytes > (1u << 24)) return;
	const uint32_t n = b->pictures.load(std::memory_order_relaxed), to = n % COPIES;
	if (last != ~0u && b->picture.pitch == p.pitch && b->picture.height == p.height && !memcmp(g_dumb + (size_t(last) << 24), p.at, bytes)) return;
	memcpy(g_dumb + (size_t(to) << 24), p.at, bytes);
	last = to;
	b->picture_seq.fetch_add(1, std::memory_order_relaxed);
	std::atomic_thread_fence(std::memory_order_release);
	b->picture = { to, p.width, p.height, p.pitch, p.bpp };
	b->picture_seq.fetch_add(1, std::memory_order_release);
	b->pictures.store(n + 1, std::memory_order_release);
}

int card(unsigned long request, void *arg)
{
	uint8_t *const s = static_cast<uint8_t *>(arg);
	const auto fail = [](int why) { errno = why; return -1; };
	if ((request >> 8 & 0xff) != 'd') return fail(ENOTTY);
	switch (request & 0xff) {
	case 0x0c: put<uint64_t>(s + 8, get<uint64_t>(s) == 1); return 0;      // GET_CAP: dumb buffers, and nothing more
	case 0xa0:                                                             // GETRESOURCES
		put<uint32_t>(s + 32, 0);
		list(s, 8, 36, CRTC); list(s, 16, 40, CONNECTOR); list(s, 24, 44, ENCODER);
		put<uint32_t>(s + 48, 0); put<uint32_t>(s + 52, 7680); put<uint32_t>(s + 56, 0); put<uint32_t>(s + 60, 7680);
		return 0;
	case 0xa1:                                                             // GETCRTC
		put<uint32_t>(s + 16, g_on_screen); put<uint32_t>(s + 20, 0); put<uint32_t>(s + 24, 0); put<uint32_t>(s + 28, 256); put<uint32_t>(s + 32, 1);
		mode(s + 36);
		return 0;
	case 0xa2:                                                             // SETCRTC: how the program shows each picture
		g_on_screen = get<uint32_t>(s + 16);
		if (g_on_screen) show(g_fb[g_on_screen % 256]);
		return 0;
	case 0xa6:                                                             // GETENCODER
		put<uint32_t>(s + 4, 2); put<uint32_t>(s + 8, CRTC); put<uint32_t>(s + 12, 1); put<uint32_t>(s + 16, 0);
		return 0;
	case 0xa7:                                                             // GETCONNECTOR: HDMI-A-1, connected
		if (get<uint64_t>(s + 8) && get<uint32_t>(s + 32) >= 1) mode(reinterpret_cast<uint8_t *>(get<uint64_t>(s + 8)));
		put<uint32_t>(s + 32, 1); put<uint32_t>(s + 36, 0);
		list(s, 0, 40, ENCODER);
		put<uint32_t>(s + 44, ENCODER); put<uint32_t>(s + 52, 11); put<uint32_t>(s + 56, 1); put<uint32_t>(s + 60, 1);
		put<uint32_t>(s + 64, 480); put<uint32_t>(s + 68, 111); put<uint32_t>(s + 72, 1);
		return 0;
	case 0xae:                                                             // ADDFB
		if (!get<uint32_t>(s + 24) || get<uint32_t>(s + 24) >= g_buffers) return fail(ENOENT);
		g_fb[g_fbs % 256] = get<uint32_t>(s + 24);
		put<uint32_t>(s, g_fbs++);
		return 0;
	case 0xaf: return 0;                                                   // RMFB
	case 0xb2: {                                                           // CREATE_DUMB
		if (g_buffers == BUFFERS) return fail(ENOMEM);
		auto &p = g_buffer[g_buffers];
		p.height = get<uint32_t>(s); p.width = get<uint32_t>(s + 4); p.bpp = get<uint32_t>(s + 8);
		if (!p.width || !p.height || p.width > 7680 || p.height > 7680 || (p.bpp != 16 && p.bpp != 32)) return fail(EINVAL);
		p.pitch = (p.width * p.bpp / 8 + 63) & ~63u;
		p.size = (uint64_t(p.pitch) * p.height + 65535) & ~uint64_t(65535);
		void *const at = REAL(mmap)(nullptr, p.size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		if (at == MAP_FAILED) return fail(ENOMEM);
		p.at = static_cast<uint8_t *>(at);
		say("display buffer %u: %u x %u, %u bits", g_buffers, p.width, p.height, p.bpp);
		put<uint32_t>(s + 16, g_buffers++); put<uint32_t>(s + 20, p.pitch); put<uint64_t>(s + 24, p.size);
		return 0;
	}
	case 0xb3: put<uint64_t>(s + 8, uint64_t(get<uint32_t>(s)) << 28); return 0; // MAP_DUMB
	case 0xb4: return 0;                                                   // DESTROY_DUMB
	}
	return fail(ENOTTY);
}

// ---------------------------------------------------------------- the sound

struct audio_spec { int freq; uint16_t format; uint8_t channels, silence; uint16_t samples, pad; uint32_t size; void (*callback)(void *, uint8_t *, int); void *user; } g_spec;
std::atomic<bool> g_paused{ true };

void *audio_thread(void *)
{
	uint8_t *const buffer = static_cast<uint8_t *>(calloc(1, g_spec.size));
	const int16_t *const from = reinterpret_cast<const int16_t *>(buffer);
	const uint64_t period = uint64_t(g_spec.samples) * 1000000000ull / uint64_t(g_spec.freq);
	for (uint64_t due = mono(); buffer;) {
		const timespec until = { time_t(due / 1000000000ull), long(due % 1000000000ull) };
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &until, nullptr);
		due += period;
		if (mono() > due + 100000000) due = mono(); // far behind (a stall): from now on again
		if (g_paused) continue;
		memset(buffer, 0, g_spec.size);
		g_spec.callback(g_spec.user, buffer, int(g_spec.size));
		uint32_t head = b->audio_head.load(std::memory_order_relaxed);
		const uint32_t room = b->AUDIO_FRAMES - (head - b->audio_tail.load(std::memory_order_acquire));
		const uint32_t n = g_spec.samples < room ? g_spec.samples : room;
		for (uint32_t i = 0; i < n; i++, head++) {
			b->audio[2 * (head % b->AUDIO_FRAMES)] = from[i * g_spec.channels];
			b->audio[2 * (head % b->AUDIO_FRAMES) + 1] = from[i * g_spec.channels + g_spec.channels - 1u];
		}
		b->audio_head.store(head, std::memory_order_release);
	}
	return nullptr;
}

} // anonymous namespace

// ---------------------------------------------------------------- what the program calls

API int open(const char *path, int flags, ...)
{
	int mode = 0;
	if (flags & O_CREAT) { va_list a; va_start(a, flags); mode = va_arg(a, int); va_end(a); }
	const int device = device_for(path);
	const int fd = REAL(open)(device ? "/dev/null" : path, device ? O_RDWR : flags, mode);
	if (device && (fd < 0 || fd >= FDS)) { say("%s: no descriptor", path); return -1; }
	if (device) {
		pthread_mutex_lock(&g_lock);
		if (device != CARD) memset(&g_line[device], 0, sizeof(g_line[device]));
		g_device[fd] = uint8_t(device);
		pthread_mutex_unlock(&g_lock);
	}
	if (device || !strncmp(path, "/dev/", 5)) say("open %s: %d", path, fd);
	return fd;
}
API int access(const char *path, int how) { return device_for(path) ? 0 : REAL(access)(path, how); }
API int close(int fd)
{
	if (device_of(fd)) g_device[fd] = NONE;
	return REAL(close)(fd);
}
API ssize_t write(int fd, const void *data, size_t size)
{
	const int device = device_of(fd);
	if (device == NONE || device == CARD) return REAL(write)(fd, data, size);
	received(device, static_cast<const uint8_t *>(data), size);
	return ssize_t(size);
}
API ssize_t read(int fd, void *data, size_t size)
{
	const int device = device_of(fd);
	if (device == NONE || device == CARD) return REAL(read)(fd, data, size);
	line &l = g_line[device];
	pthread_mutex_lock(&g_lock);
	const size_t n = size < l.answers ? size : l.answers; // raw, with VMIN and VTIME 0: what is there, if anything
	memcpy(data, l.out, n);
	memmove(l.out, l.out + n, l.answers - n);
	l.answers -= uint32_t(n);
	pthread_mutex_unlock(&g_lock);
	return ssize_t(n);
}
API int ioctl(int fd, unsigned long request, ...) noexcept
{
	va_list a;
	va_start(a, request);
	void *const arg = va_arg(a, void *);
	va_end(a);
	const int device = device_of(fd);
	return device == CARD ? card(request, arg) : device ? 0 : REAL(ioctl)(fd, request, arg);
}
API void *mmap(void *at, size_t size, int protection, int flags, int fd, off_t offset) noexcept
{
	const uint32_t handle = uint32_t(offset >> 28);
	if (device_of(fd) == CARD) return handle && handle < g_buffers && size <= g_buffer[handle].size ? g_buffer[handle].at : MAP_FAILED;
	return REAL(mmap)(at, size, protection, flags, fd, offset);
}
API int tcgetattr(int fd, termios *t) noexcept { if (!device_of(fd)) return REAL(tcgetattr)(fd, t); memset(t, 0, sizeof(*t)); return 0; }
API int tcsetattr(int fd, int when, const termios *t) noexcept { return device_of(fd) ? 0 : REAL(tcsetattr)(fd, when, t); }
API int tcflush(int fd, int which) noexcept
{
	const int device = device_of(fd);
	if (device == NONE || device == CARD) return 0;
	pthread_mutex_lock(&g_lock);
	if (which != TCOFLUSH) g_line[device].answers = 0;
	if (which != TCIFLUSH) g_line[device].waiting = 0;
	pthread_mutex_unlock(&g_lock);
	return 0;
}

// Not this machine's to do: other programs, other disks, the whole system's caches
API int system(const char *what) { say("not run: %s", what ? what : ""); return 0; }
API FILE *popen(const char *what, const char *) { say("not run: %s", what); errno = ENOENT; return nullptr; }
API int mount(const char *, const char *where, const char *, unsigned long, const void *) noexcept { say("not mounted: %s", where ? where : ""); errno = EPERM; return -1; }
API int umount(const char *) noexcept { errno = EPERM; return -1; }
API int kill(pid_t who, int with) noexcept { say("not sent: signal %d to %d", with, int(who)); return 0; }
API void sync() noexcept {}

API int SDL_Init(uint32_t) { return 0; }
API void SDL_Quit() {}
API const char *SDL_GetError() { return ""; }
API uint32_t SDL_GetTicks() { return uint32_t(mono() / 1000000); }
API int SDL_GetNumAudioDrivers() { return 1; }
API const char *SDL_GetAudioDriver(int) { return "alsa"; }
API const char *SDL_GetCurrentAudioDriver() { return "alsa"; }
API const char *SDL_GetAudioDeviceName(int, int) { return "PinMAME"; }
API uint32_t SDL_OpenAudioDevice(const char *, int capture, const audio_spec *wanted, audio_spec *got, int)
{
	static bool opened;
	pthread_t thread;
	if (opened || capture || !wanted || wanted->format != 0x8010 || !wanted->channels || wanted->channels > 2 || !wanted->samples || wanted->freq < 8000 || !wanted->callback) return 0;
	g_spec = *wanted;
	g_spec.size = uint32_t(g_spec.samples) * g_spec.channels * 2;
	b->audio_rate.store(uint32_t(g_spec.freq));
	if (pthread_create(&thread, nullptr, audio_thread, nullptr) != 0) return 0;
	opened = true;
	say("sound: %d Hz, %d channels, %d samples a buffer", g_spec.freq, g_spec.channels, g_spec.samples);
	if (got) *got = g_spec;
	return 2;
}
API void SDL_CloseAudioDevice(uint32_t) { g_paused = true; }
API void SDL_PauseAudioDevice(uint32_t, int paused) { g_paused = paused != 0; }
API void SDL_PauseAudio(int) {}  // SDL_OpenAudio's device, which the game does not open
API void SDL_LockAudio() {}
API void SDL_UnlockAudio() {}

#define SCORBIT(name) API long name() { return 0; }
SCORBIT(sb_add_game_event) SCORBIT(sb_add_logger_callback) SCORBIT(sb_add_mode) SCORBIT(sb_commit) SCORBIT(sb_config_create)
SCORBIT(sb_config_destroy) SCORBIT(sb_config_set_auto_download_player_pics) SCORBIT(sb_config_set_encrypted_key)
SCORBIT(sb_config_set_event_callback) SCORBIT(sb_config_set_game_code_version) SCORBIT(sb_config_set_load_key_callback)
SCORBIT(sb_config_set_machine_id) SCORBIT(sb_config_set_provider) SCORBIT(sb_config_set_save_key_callback) SCORBIT(sb_create_game_state)
SCORBIT(sb_destroy_game_state) SCORBIT(sb_event_config_received) SCORBIT(sb_event_credits_add_requested)
SCORBIT(sb_event_pricing_payments_enabled) SCORBIT(sb_event_type) SCORBIT(sb_get_pair_deeplink) SCORBIT(sb_get_status) SCORBIT(sb_remove_mode)
SCORBIT(sb_request_pair_code) SCORBIT(sb_request_unpair) SCORBIT(sb_set_active_player) SCORBIT(sb_set_capabilities)
SCORBIT(sb_set_credits_dropped) SCORBIT(sb_set_credits_status) SCORBIT(sb_set_current_ball) SCORBIT(sb_set_game_finished)
SCORBIT(sb_set_game_started) SCORBIT(sb_set_score)
