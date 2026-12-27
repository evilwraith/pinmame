// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - the machine's devices, as the game reaches them through /dev
//
// Pulp Fiction runs on a BeagleBone Black (an AM335x). Each device answers the Linux driver
// interface the game uses, so the game's own driver code runs unchanged above it:
// - /dev/spidev* and /dev/uio0: the PRU, which talks to the controller board (the playfield's
//   switches, lamps, coils and displays) and the 8 KB FRAM; the program and the PRU share a
//   mailbox in the PRU's memory, answered between CPU slices (pf_poll)
// - /dev/mem: the GPIO banks, memory-mapped I/O - the cabinet's 2x8 switch matrix and the
//   backbox lamps' latch
// - /dev/dsp: OSS sound output; /dev/dri/card0: a display with CPU-drawn buffers; /dev/rtc0
//
// Bring-up stage: devices are modelled as the game's traffic shows they are needed, and what they
// do not model yet is logged once.

#pragma once

#include "cgc_memory.h"
#include "cgc_pf_program.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

// A title's own devices, beside the BeagleBone's: Cactus Canyon's Z5 board (cgc_cc.cpp), FunHouse
// 2.0's FAST boards and its PinSound daemon (cgc_fh2.cpp). A path it claims - a /dev node, or an
// endpoint "tcp:<address>:<port>" the program connect()s to - opens as kind::title, and the traffic
// comes here. read() returns the bytes, 0 when there are none yet (a blocking read waits for them),
// cgc_devices::EMPTY when the read is over with none (a tty in raw mode), or -errno; ioctl() gets the
// guest address of its argument. /dev/mem pages it wants (by physical address) are memory-mapped
// I/O: their loads and stores come to mmio()
class cgc_title_devices
{
public:
	virtual ~cgc_title_devices() = default;
	virtual bool claims(const std::string &path) const { (void)path; return false; }
	// a /dev node the machine does not have: opening it fails (ENOENT)
	virtual bool absent(const std::string &path) const { (void)path; return false; }
	virtual void opened(const std::string &path) { (void)path; }
	virtual int32_t read(const std::string &path, uint8_t *dst, uint32_t len, uint64_t now_ns) { (void)path; (void)dst; (void)len; (void)now_ns; return -19; }
	virtual int32_t write(const std::string &path, const uint8_t *src, uint32_t len, uint64_t now_ns) { (void)path; (void)src; (void)len; (void)now_ns; return -19; }
	virtual int32_t ioctl(const std::string &path, uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note) { (void)path; (void)req; (void)arg; (void)now_ns; (void)note; return -25; }
	virtual bool readable(const std::string &path) const { (void)path; return false; }
	// /dev/mem: the physical page at `phys` is registers the title answers; mapped() says where the
	// program mapped it
	virtual bool wants_mmio(uint64_t phys) const { (void)phys; return false; }
	virtual void mmio_mapped(uint64_t phys, uint32_t addr, uint32_t len) { (void)phys; (void)addr; (void)len; }
	virtual bool mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value) { (void)addr; (void)size; (void)write; (void)value; return false; }
};

class cgc_devices
{
public:
	enum class kind { none, rtc, other, drm, pf_spi, uio, oss_dsp, title };

	// A read/write/ioctl result that means "block until wait_ns, then call again"
	static constexpr int32_t WAIT = INT32_MIN;
	// A read result that means "no bytes, and the read is over"
	static constexpr int32_t EMPTY = INT32_MIN + 1;

	struct config
	{
		bool trace = false;   // log every transfer, not only new kinds of traffic
		std::function<void (const std::string &)> log;
		uint64_t wall_base_ns = 0;   // host wall clock at start, for the RTC
	};

	explicit cgc_devices(cgc_memory &mem) : m_mem(mem) {}

	void start(const config &cfg);

	kind kind_for_path(const std::string &path) const;

	// Per open file state the devices keep, owned by the caller's file table
	struct handle
	{
		kind type = kind::none;
		std::string path;
		uint32_t spi_speed_hz = 0; // an SPI device's clock (SPI_IOC_WR_MAX_SPEED_HZ)
		// /dev/dsp's format, and when the samples written so far have played
		uint32_t dsp_rate = 44100, dsp_channels = 2, dsp_bytes_per_sample = 2;
		uint64_t dsp_busy_until_ns = 0;
	};
	void mapped(const handle &h, uint32_t addr, uint32_t len, uint64_t offset = 0); // offset: which /dev/mem region

	// Results follow the system-call convention - a byte count or value, or -errno - or WAIT (try
	// again at wait_ns). An ioctl that takes time (an SPI transfer on the wire) gives its result with
	// wait_ns set: the caller gets it then
	int32_t read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	bool readable(const handle &h, uint64_t now_ns) const
	{
		if (h.type == kind::drm) return !m_pf_flips.empty() && m_pf_flips.front().due_ns <= now_ns; // a page flip's completion
		return h.type == kind::title && m_title && m_title->readable(h.path);
	}

	// The title's devices (none for Pulp Fiction): they outlive the machine's run
	void set_title(cgc_title_devices *title) { m_title = title; }
	bool absent(const std::string &path) const { return m_title && m_title->absent(path); }
	// A /dev/mem mapping at `offset` that is registers, not memory (the title's, else Pulp Fiction's
	// GPIO banks), and the loads and stores on such pages
	bool wants_mmio(const handle &h, uint64_t offset) const;
	bool mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value);
	// A handle kind_for_path() made: a title device learns it is open
	void opened(const handle &h) { if (h.type == kind::title && m_title) m_title->opened(h.path); }
	// A socket's connect(): true when the title models the endpoint, which the handle now reaches
	bool connect(handle &h, const std::string &endpoint);

	// The picture on the display (the framebuffer the last SETCRTC showed), as b,g,r,x bytes (little endian
	// 0x00RRGGBB words, the fourth byte unused); false when the game has not shown one yet
	bool pf_drm_frame(std::vector<uint8_t> &bgra, uint32_t &w, uint32_t &h);
	uint64_t pf_drm_shown() const { return m_pf_setcrtc + m_pf_page_flips; } // the pictures shown so far (SETCRTCs, page flips)
	// Counts for the end-of-run summary
	std::string pf_summary() const;
	// The PRU's side of the program's SPI mailbox, answered between CPU slices
	void pf_poll(uint64_t now_ns);
	// The controller board's 64 switch inputs (bit n of the 8 bytes it reports; active low - 0 is
	// closed, as the program's I/O screen shows), the 39-byte output image the program last sent
	// it, and the 8 KB SPI FRAM on the same PRU SPI bus
	void pf_set_switch(unsigned bit, bool closed) { if (bit < 64) { if (closed) m_pf_switches[bit >> 3] &= uint8_t(~(1u << (bit & 7))); else m_pf_switches[bit >> 3] |= uint8_t(1u << (bit & 7)); } }
	void pf_set_switch_bytes(const uint8_t *raw) { std::memcpy(m_pf_switches, raw, 8); }
	// The outputs as the program drives them, decoded: lamp bytes, coil latch bytes, PWM levels, the
	// five displays' segments; text for logs and frame dumps
	std::string pf_outputs_text() const;
	std::string pf_display_text(int display) const;
	const std::string &pf_shown_outputs_text() const { return m_pf_shown_text; } // as the shown picture went up
	// Switches by the program's own index (0-79): 0-63 the controller board's inputs (bit i of its
	// 8 bytes, active low), 64-79 the cabinet's 2x8 matrix on the BeagleBone's GPIO
	void pf_set_switch_index(int index, bool closed);
	bool pf_switch_index_closed(int index) const;
	std::string pf_closed_switches() const;
	// The program's own switch names (its table: a string pointer per index; 29-31, 55
	// and 65 have none), and an index by name (case-insensitive; -1 when there is none)
	std::string pf_switch_name(int index) const;
	int pf_switch_index_by_name(const std::string &name) const;
	// The GPIO banks are memory-mapped I/O (the cabinet matrix's columns follow the row the program
	// selects); cgc_linux routes their pages here
	bool pf_wants_mmio(const handle &h, uint64_t offset) const;
	bool pf_mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value);
	uint32_t pf_mmio_pc = 0; // the guest PC of the access pf_mmio is handling (set by cgc_linux)
	const uint8_t *pf_outputs() const { return m_pf_out; }
	// The balls: the trough holds `trough` balls from Trough 1 (the eject end, index 1) up; coil 12
	// (SOL 11) kicks one into the shooter lane (index 22), coil 11 (SOL 10) launches it past Shooter
	// Upper (26) onto the playfield; pf_drain puts a playfield ball back
	void pf_set_trough(int balls) { m_pf_trough = std::clamp(balls, 0, 4); pf_trough_switches(); }
	bool pf_drain();
	bool pf_plunge(); // the player's plunger: the shooter lane's ball leaves as a launch would send it
	// Which of the mechanics the devices model themselves (all for a test run). Under PinMAME the
	// table moves the balls and the drop targets; the briefcase stays here, its position a mech
	void pf_set_models(bool briefcase, bool balls, bool targets) { m_pf_model_briefcase = briefcase; m_pf_model_balls = balls; m_pf_model_targets = targets; }
	int pf_briefcase_position() const { return m_pf_bcase_quadrant; } // 0-3, -1 before the first look
	std::vector<uint8_t> &pf_fram() { return m_pf_fram; }
	// Which program runs (cgc_pf_program.h), for where it keeps what is read from it; 1.02 until set
	void pf_set_program(const pf_program &p) { m_pf = &p; }
	const pf_program &pf_program_running() const { return *m_pf; }
	// For PinMAME - the BBOX lamps latched on the GPIO (24), the PWM pages (5 x 16 levels), a
	// display's seven digits as the program last sent them (17 segment bits each; digit 0 is the
	// rightmost; display 1-5), the sound it wrote to /dev/dsp as 16-bit stereo, taken
	const uint8_t *pf_bbox() const { return m_pf_coils; }
	const uint8_t *pf_pwm(int page) const { return page >= 0 && page < 5 ? m_pf_pwm[page] : nullptr; }
	// The on/off lamps as levels, 0-255, their on-time over the last 32 packets: n 0-119 the PFLD lamps,
	// 120-143 the BBOX lamps, 144-145 the topper's two flashers (pf_track_lamps)
	static constexpr int PF_LAMP_LEVELS = 146;
	uint8_t pf_lamp_level(int n) const;
	const uint32_t *pf_digits(int display) const { return display >= 1 && display <= 5 ? m_pf_digits[display] : nullptr; }
	size_t pf_audio_take(int16_t *dst, size_t frames);
	uint32_t pf_audio_rate() const { return m_pf_audio_rate; }

private:
	cgc_memory &m_mem;
	config m_cfg;
	const pf_program *m_pf = &pf_programs[0];
	cgc_title_devices *m_title = nullptr;

	struct pf_dumb { uint32_t width = 0, height = 0, bpp = 0, pitch = 0, size = 0, addr = 0; };
	std::map<uint32_t, pf_dumb> m_pf_dumb;          // dumb buffers by handle
	std::map<uint32_t, uint32_t> m_pf_fb;           // framebuffer id -> dumb handle
	// The shown picture as it went up: a copy of its buffer taken at the SETCRTC, once a reader has
	// asked for pictures (pf_drm_frame). Cactus Canyon's Z5 draws its next picture into the buffer on
	// screen (drm_flip's rotation), a sixteenth a pass; the live buffer is then half old, half new
	std::vector<uint8_t> m_pf_shown_copy;
	pf_dumb m_pf_shown_dumb;
	bool m_pf_copy_frames = false;
	void pf_copy_shown();
	uint32_t m_pf_next_handle = 1, m_pf_next_fb = 100, m_pf_shown_fb = 0, m_pf_mapping = 0;
	uint64_t m_pf_setcrtc = 0, m_pf_spi_transfers = 0, m_pf_spi_bytes = 0, m_pf_dsp_bytes = 0;
	// PAGE_FLIP (CGC OS's libdrm, Cactus Canyon 1.1.6 on): the flip shows its framebuffer at once,
	// and one that asks for an event gets DRM_EVENT_FLIP_COMPLETE at the next 60 Hz vblank
	struct pf_flip { uint64_t due_ns = 0, user_data = 0; uint32_t crtc = 0; };
	std::deque<pf_flip> m_pf_flips;
	uint64_t m_pf_page_flips = 0;
	uint64_t m_pf_pru_commands = 0, m_pf_pru_bytes = 0;
	uint8_t m_pf_switches[8] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }; // all open
	uint8_t m_pf_out[39] = {};
	std::vector<uint8_t> m_pf_fram = std::vector<uint8_t>(8192, 0);
	bool m_pf_fram_wel = false;
	uint64_t m_pf_node_packets = 0, m_pf_node_bad = 0, m_pf_out_changes = 0, m_pf_fram_reads = 0, m_pf_fram_writes = 0;
	uint8_t m_pf_pwm[5][16] = {};      // PWM pages 0-4 (block header 0x20|page)
	uint32_t m_pf_digits[6][7] = {};   // displays 1-5 (block header 0x30|display): 17 segment bits per digit
	uint8_t m_pf_coils[3] = {};        // the three coil latch bytes (output image +0x27..0x29, on GPIO)
	uint32_t m_pf_lamp_history[PF_LAMP_LEVELS] = {}; // each on/off lamp's last 32 bits, the newest in bit 0
	static constexpr size_t PF_AUDIO_FRAMES = 48000;
	std::vector<int16_t> m_pf_audio = std::vector<int16_t>(2 * PF_AUDIO_FRAMES, 0); // ring, stereo frames
	size_t m_pf_audio_head = 0, m_pf_audio_count = 0;
	uint32_t m_pf_audio_rate = 48000;
	uint64_t m_pf_coil_on_ns[24] = {}, m_pf_coil_pulses[24] = {};
	uint64_t m_pf_blocks[256] = {};    // blocks seen by header
	uint64_t m_pf_cmd_logged = 0, m_pf_now_ns = 0;
	std::map<int, uint64_t> m_pf_activations; // (image byte << 5 | bit) -> turn-ons
	std::map<int, uint64_t> m_pf_last_off_ns;  // ... and when each last turned off
	struct pf_gpio_bank { uint32_t phys = 0, addr = 0, dataout = 0; uint8_t regs[4096] = {}; };
	std::vector<pf_gpio_bank> m_pf_gpio;
	uint16_t m_pf_cab = 0;  // cabinet switches 65-80 closed (bit n-65)
	struct pf_pin { int bank = -1; uint32_t mask = 0; };
	pf_pin m_pf_row[2], m_pf_col[8]; // row A (switches 73-80), row B (65-72); columns 0-7
	bool m_pf_matrix_ok = false;
	uint64_t m_pf_matrix_reads = 0;
	bool pf_resolve_matrix();
	int64_t m_pf_bcase_angle = 0;   // the briefcase: 4096 per quarter turn
	int m_pf_bcase_quadrant = -1;
	uint64_t m_pf_bcase_last_ns = 0, m_pf_bcase_moves = 0;
	void pf_briefcase(uint64_t now_ns);
	bool m_pf_model_briefcase = true, m_pf_model_balls = true, m_pf_model_targets = true;
	int m_pf_trough = 4, m_pf_playfield = 0;  // balls in the trough, on the playfield
	bool m_pf_shooter = false, m_pf_balls_init = false; // a ball in the shooter lane; the trough read from the power-on switches
	struct pf_ball_event { uint64_t at; int what; }; // what: 0 Trough 1 empties, 1 trough settles, 2 ball at the shooter, 3 shooter clears, 4/5 Shooter Upper on/off, 6 drained ball settles
	std::vector<pf_ball_event> m_pf_ball_events;
	uint8_t m_pf_ball_sol = 0;                // SOL 8-15 as last seen (the kick and launch edges)
	uint64_t m_pf_ball_log = 0;
	void pf_balls(uint64_t now_ns);
	void pf_trough_switches();
	uint8_t m_pf_target_seen[22] = {}; // the output image as pf_targets last saw it (its coil edges)
	void pf_targets();
	uint32_t pf_gpio_datain(size_t bank);
	std::string m_pf_shown_text; // pf_outputs_text() as of the last SETCRTC
	std::string m_pf_display_line; // the five displays' text, last logged
	uint8_t m_pf_swlog[80] = {};   // PF_SWLOG: the program's switch states, last seen
	uint64_t m_pf_swlog_lines = 0;
	uint64_t m_pf_display_lines = 0;
	void pf_node_packet(const uint8_t *tx, uint8_t *rx, uint32_t len);
	void pf_decode_block(const uint8_t *b);
	void pf_poll_coils(uint64_t now_ns);
	void pf_track_lamps();
	void pf_fram_transfer(const uint8_t *tx, uint8_t *rx, uint32_t len);
	int32_t pf_read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t pf_write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t pf_ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note);
	int32_t pf_drm_ioctl(uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note);
	void pf_mapped(const handle &h, uint32_t addr, uint32_t len, uint64_t offset);

	void log(const std::string &line) const { if (m_cfg.log) m_cfg.log(line); }
	bool first_time(const std::string &what) { return m_cfg.trace || m_unmodelled.insert(what).second; }
	std::set<std::string> m_unmodelled;
	bool guest_read(uint32_t addr, void *dst, uint32_t len) { return m_mem.read(addr, dst, len); }
};
