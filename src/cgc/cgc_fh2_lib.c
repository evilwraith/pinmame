/* license:BSD-3-Clause */

/* cgc_fh2_lib.c - the few calls of FunHouse 2.0's and Whirlwind: Total Chaos' program that the cabinet's surroundings cannot answer.
 *
 * Loaded into the program (LD_PRELOAD) by cgc-run. The program and its libraries are otherwise untouched: SDL draws
 * with its own software renderer on its dummy video driver, the boards' lines are pseudo-terminals (cgc_run_fh2.cpp).
 *
 *   SDL_CreateWindow     without OpenGL and full screen, which the dummy driver has not
 *   SDL_CreateRenderer   the software one, without a wait for a panel
 *   SDL_RenderPresent    the picture goes to the memory shared with cgc-run (cgc_fh2_shared.h)
 *   SDL_Delay            a notice left over the 1990 game's display is taken down
 *   write, read          the program asks the FAST board something, sleeps 550 us and takes what is there. The board is
 *                        always done by then; a helper process on a busy machine need not be, so a read after a question
 *                        waits for the answer
 *   connect, send        the sound board's daemon has answered when they are over
 *   tcflush              what is on its way to the board stays: on the line it has been sent by then. So does an answer
 *                        that is owed: Whirlwind's flushes both ways right after each write, before a board could answer
 *   system               the machine's shell scripts are not here. The one that starts the program again does that
 *
 * make_arm32.sh makes cgc_fh2_lib_so.h of it. It links against nothing: what it calls is in the program's C library.
 */

#include "cgc_fh2_shared.h"

typedef struct { long s, ns; } timespec32;
typedef struct { int fd; short events, revents; } pollfd32;

extern void *dlsym(void *, const char *);
extern long syscall(long, ...);
extern char *getenv(const char *);
extern int atoi(const char *);
extern char *strstr(const char *, const char *);
extern void *mmap(void *, unsigned, int, int, int, long);
extern int poll(pollfd32 *, unsigned long, int);
extern int ioctl(int, unsigned long, ...);
extern int close(int);
extern int execve(const char *, char *const *, char *const *);
extern char **environ;
extern int SDL_GetRendererOutputSize(void *, int *, int *);
extern int SDL_RenderReadPixels(void *, const void *, unsigned, void *, int);

#define NEXT ((void *)-1L)
#define NR_READ 3
#define NR_WRITE 4
#define NR_CLOCK_GETTIME 263
#define NR_CLOCK_NANOSLEEP 265
#define NR_CONNECT 283
#define NR_SEND 289
#define ARGB8888 0x16362004u
#define FRAME_NS 16666667L
#define ANSWER_MS 2000
#define NOTICE_S 3

static struct cgc_fh2_shared *shared(void)
{
	static struct cgc_fh2_shared *s;
	if (!s) {
		const char *const fd = getenv("CGC_DUMB");
		void *const at = fd ? mmap(0, FH2_SHARED_SIZE, 3, 1, atoi(fd), 0) : (void *)-1L;
		if (at != (void *)-1L) s = at;
	}
	return s;
}

void *SDL_CreateWindow(const char *title, int x, int y, int w, int h, unsigned flags)
{
	void *(*const real)(const char *, int, int, int, int, unsigned) = dlsym(NEXT, "SDL_CreateWindow");
	(void)x; (void)y;
	return real(title, 0, 0, w, h, flags & ~(0x1u | 0x2u | 0x1000u | 0x10000000u)); /* FULLSCREEN, OPENGL, FULLSCREEN_DESKTOP, VULKAN */
}

void *SDL_CreateRenderer(void *window, int index, unsigned flags)
{
	void *(*const real)(void *, int, unsigned) = dlsym(NEXT, "SDL_CreateRenderer");
	(void)index;
	return real(window, -1, 1u | (flags & 8u)); /* SOFTWARE, and TARGETTEXTURE when it was asked for */
}

static void wait_for_panel(int d)
{
	static timespec32 next[FH2_LCDS];
	timespec32 now, *const n = &next[d];
	syscall(NR_CLOCK_GETTIME, 1L, &now);
	n->ns += FRAME_NS;
	if (n->ns >= 1000000000L) { n->ns -= 1000000000L; n->s++; }
	if (n->s < now.s || (n->s == now.s && n->ns <= now.ns)) *n = now; /* it is late: from here on */
	else syscall(NR_CLOCK_NANOSLEEP, 1L, 1L, n, 0L);
}

void SDL_RenderPresent(void *renderer)
{
	static void (*real)(void *);
	struct cgc_fh2_shared *const s = shared();
	int w = 0, h = 0;
	if (!real) real = dlsym(NEXT, "SDL_RenderPresent");
	if (s && SDL_GetRendererOutputSize(renderer, &w, &h) == 0 && w > 0 && h > 0 && w <= 4096 && h <= 1024) {
		const int d = w > h ? 0 : 1;
		const unsigned frames = s->lcd[d].frames, handle = 1 + d * FH2_BUFFERS + frames % FH2_BUFFERS;
		if (SDL_RenderReadPixels(renderer, 0, ARGB8888, (char *)s + (handle << 24), w * 4) == 0) {
			s->lcd[d].width = (unsigned)w;
			s->lcd[d].height = (unsigned)h;
			__atomic_store_n(&s->lcd[d].handle, handle, __ATOMIC_RELEASE);
			__atomic_store_n(&s->lcd[d].frames, frames + 1, __ATOMIC_RELEASE);
		}
		if (__atomic_load_n(&s->pace, __ATOMIC_RELAXED)) wait_for_panel(d);
	}
	real(renderer);
}

/* pinterface's display thread, while it only shows the 1990 game's display, pauses for a millisecond a picture and no
   longer counts how long a notice has been up: "Money in", of a coin just before START, would stay over that game until
   the end. It is taken down here, on that thread, with the program's own function */
void SDL_Delay(unsigned ms)
{
	static void (*real)(unsigned);
	if (!real) real = dlsym(NEXT, "SDL_Delay");
	if (ms == 1) {
		static long since, last;
		static int done;
		timespec32 now;
		syscall(NR_CLOCK_GETTIME, 1L, &now);
		if (now.s - last > 1) { since = now.s; done = 0; }
		last = now.s;
		if (!done && now.s - since >= NOTICE_S) {
			void (*const clear)(void *) = dlsym(0, "_ZN2av10av_manager9ClearInfoEv");
			void *const manager = dlsym(0, "AV_manager");
			if (clear && manager) clear(manager);
			done = 1;
		}
	}
	real(ms);
}

static int asked = -1; /* the FAST board's descriptor, while it owes an answer */

int write(int fd, const void *data, unsigned size)
{
	const char *const b = data;
	const int n = (int)syscall(NR_WRITE, (long)fd, data, size);
	if (n >= 3 && b[2] == ':' && ((b[0] == 'S' && b[1] == 'A') || (b[0] == 'I' && b[1] == 'D') || (b[0] == 'D' && b[1] == 'R'))) asked = fd;
	return n;
}

int read(int fd, void *data, unsigned size)
{
	if (fd == asked) {
		pollfd32 p = { fd, 1, 0 };
		asked = -1;
		if (poll(&p, 1, 0) == 0) {
			struct cgc_fh2_shared *const s = shared();
			const int got = poll(&p, 1, ANSWER_MS);
			if (s) __atomic_fetch_add(got > 0 ? &s->late : &s->given_up, 1, __ATOMIC_RELAXED);
		}
	}
	return (int)syscall(NR_READ, (long)fd, data, size);
}

/* The sound board's daemon. The program looks for its greeting only a few times, a moment apart, and cuts the version
   from it unseen: with none there yet it ends itself. So the greeting is there when connect() is over, and the answer
   to #GETVERSION when send() is */
int connect(int fd, const void *address, unsigned length)
{
	pollfd32 p = { fd, 1, 0 };
	const int r = (int)syscall(NR_CONNECT, (long)fd, address, length);
	if (r == 0) poll(&p, 1, ANSWER_MS);
	return r;
}

int send(int fd, const void *data, unsigned size, int flags)
{
	static const char question[] = "#GETVERSION";
	const char *const b = data;
	pollfd32 p = { fd, 1, 0 };
	unsigned i = 0;
	const int n = (int)syscall(NR_SEND, (long)fd, data, size, (long)flags);
	while (i < sizeof(question) - 1 && i < size && b[i] == question[i]) i++;
	if (n > 0 && i == sizeof(question) - 1) poll(&p, 1, ANSWER_MS);
	return n;
}

int tcflush(int fd, int queue)
{
	return queue == 1 || fd == asked ? 0 : ioctl(fd, 0x540b, 0); /* TCFLSH: what came in */
}

int system(const char *command)
{
	struct cgc_fh2_shared *const s = shared();
	char *const argv[] = { "/opt/pinterface", 0 };
	int fd;
	if (!command || !strstr(command, "S90pinball restart")) return 0;
	if (s) __atomic_fetch_add(&s->restarts, 1, __ATOMIC_RELEASE);
	for (fd = 3; fd < 1024; fd++)
		if (fd != atoi(getenv("CGC_DUMB")) && fd != atoi(getenv("CGC_BLOCK"))) close(fd);
	execve(argv[0], argv, environ);
	return -1;
}
