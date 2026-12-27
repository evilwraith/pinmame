// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - Pulp Fiction's BeagleBone devices. See cgc_devices.h
//
// Pulp Fiction (Chicago Gaming / Play Mechanix, `pin` RV1_0_2) runs on a BeagleBone Black. Beside
// the PRU's mailbox and the GPIO banks (further down), its devices are these:
// - /dev/dri/card0: a KMS device with one connected 1280x768 output, CPU-drawn ("dumb") buffers,
//   AddFB and SetCrtc - what the program's modeset code asks for. The buffers are plain guest
//   memory, so the picture the last SetCrtc showed can be read back (pf_drm_frame).
// - /dev/spidev*: takes the mode, word size and clock, and answers every transfer with zeros at the
//   wire's pace. The first transfers' bytes are logged: what the program sends its boards.
// - /dev/uio*: the PRU subsystem's interrupt device. A read (waiting for a PRU event) never gets
//   one; writes and ioctls are accepted. The PRU's memory is whatever mmap gives (plain memory).
// - /dev/dsp: OSS output, where SDL 1.2 falls back to with no ALSA card. Takes the format and
//   blocks writes at the sample rate, so the audio thread sleeps as on the board.

#include "cgc_devices.h"
#include "cgc_memory.h"
#include "../wpc/core_rgb_cxx.h"

#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cctype>
#include <ctime>

namespace {

enum : int32_t { E_FAULT = 14, E_INVAL = 22, E_NOENT = 2 };

std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof(b), "0x%x", v); return b; }

std::string bytes_hex(const uint8_t *p, uint32_t n, uint32_t limit = 32)
{
	std::string s;
	char b[4];
	for (uint32_t i = 0; i < std::min(n, limit); i++) { std::snprintf(b, sizeof(b), "%02x", p[i]); s += b; if (i + 1 < n) s += ' '; }
	if (n > limit) s += "...";
	return s;
}

// The one output: 1280x768 at 60 Hz (CVT timing), as drm_mode_modeinfo lays it out (68 bytes)
constexpr uint32_t PF_CRTC = 31, PF_CONNECTOR = 32, PF_ENCODER = 33;
constexpr uint16_t PF_W = 1280, PF_H = 768;

void put_mode(uint8_t *m)
{
	std::memset(m, 0, 68);
	auto u16 = [&](int at, uint16_t v) { std::memcpy(m + at, &v, 2); };
	auto u32 = [&](int at, uint32_t v) { std::memcpy(m + at, &v, 4); };
	u32(0, 79500);                                    // clock, kHz
	u16(4, PF_W); u16(6, 1344); u16(8, 1472); u16(10, 1664); u16(12, 0); // h display, sync start/end, total, skew
	u16(14, PF_H); u16(16, 771); u16(18, 778); u16(20, 798); u16(22, 0); // v display, sync start/end, total, scan
	u32(24, 60);                                      // vrefresh
	u32(28, 0x6);                                     // flags: -hsync +vsync
	u32(32, 0x48);                                    // type: preferred | driver
	std::memcpy(m + 36, "1280x768", 8);
}

} // anonymous namespace

// ---------------------------------------------------------------- files

cgc_devices::kind cgc_devices::kind_for_path(const std::string &path) const
{
	if (m_title && m_title->claims(path)) return kind::title;
	if (path.rfind("/dev/dri/", 0) == 0) return kind::drm;
	if (path.rfind("/dev/spidev", 0) == 0) return kind::pf_spi;
	if (path.rfind("/dev/uio", 0) == 0) return kind::uio;
	if (path == "/dev/dsp") return kind::oss_dsp;
	if (path == "/dev/rtc" || path == "/dev/rtc0") return kind::rtc;
	return path.rfind("/dev/", 0) == 0 ? kind::other : kind::none;
}

void cgc_devices::start(const config &cfg)
{
	m_cfg = cfg;
	m_unmodelled.clear();
}

void cgc_devices::mapped(const handle &h, uint32_t addr, uint32_t len, uint64_t offset)
{
	if (h.path == "/dev/mem" && m_title && m_title->wants_mmio(offset)) m_title->mmio_mapped(offset, addr, len);
	else if (h.type >= kind::drm || h.path == "/dev/mem") pf_mapped(h, addr, len, offset);
	log("devices: " + h.path + " mapped at " + hex(addr) + " (" + std::to_string(len) + " bytes)");
}

bool cgc_devices::connect(handle &h, const std::string &endpoint)
{
	if (!m_title || !m_title->claims(endpoint)) return false;
	h.type = kind::title;
	h.path = endpoint;
	m_title->opened(endpoint);
	return true;
}

int32_t cgc_devices::read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	if (h.type == kind::title && m_title) {
		uint8_t *p = m_mem.host(buf, len);
		if (len && !p) return -E_FAULT;
		return m_title->read(h.path, p, len, now_ns);
	}
	return pf_read(h, buf, len, now_ns, wait_ns, note);
}

int32_t cgc_devices::write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	if (h.type == kind::title && m_title) {
		const uint8_t *p = len ? m_mem.host(buf, len, false) : nullptr;
		if (len && !p) return -E_FAULT;
		return m_title->write(h.path, p, len, now_ns);
	}
	return pf_write(h, buf, len, now_ns, wait_ns, note);
}

int32_t cgc_devices::ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	if (h.type == kind::title && m_title) return m_title->ioctl(h.path, req, arg, now_ns, note);
	if (h.type == kind::rtc && req == 0x80247009) { // RTC_RD_TIME: struct rtc_time from the host's clock
		const std::time_t t = std::time_t((m_cfg.wall_base_ns + now_ns) / 1000000000ull);
		std::tm tm{};
#if defined(_WIN32)
		gmtime_s(&tm, &t);
#else
		gmtime_r(&t, &tm);
#endif
		const int32_t v[9] = { tm.tm_sec, tm.tm_min, tm.tm_hour, tm.tm_mday, tm.tm_mon, tm.tm_year, tm.tm_wday, tm.tm_yday, 0 };
		return m_mem.write(arg, v, 36) ? 0 : -E_FAULT;
	}
	return pf_ioctl(h, req, arg, now_ns, wait_ns, note);
}

void cgc_devices::pf_mapped(const handle &h, uint32_t addr, uint32_t len, uint64_t offset)
{
	if (h.path == "/dev/mem") {
		// the AM335x's four GPIO banks, as memory-mapped I/O (pf_mmio): the program scans the
		// cabinet's 2x8 switch matrix on them (0x5667c) and latches the backbox lamps (0x5632c)
		if (pf_wants_mmio(h, offset)) {
			pf_gpio_bank b;
			b.phys = uint32_t(offset);
			b.addr = addr;
			m_pf_gpio.push_back(b);
			log("pf gpio: bank at " + hex(uint32_t(offset)) + " mapped at " + hex(addr) + " (memory-mapped I/O)");
		}
		return;
	}
	if (h.type == kind::uio && len >= 0x80000) {
		// the PRUSS map: TI's prussdrv tells the AM335x's PRUSS (v2) by its interrupt controller's
		// revision register, at 0x20000 into it; without v2 the shared data RAM cannot be mapped
		m_mem.write32(addr + 0x20000, 0x4e82a900);
		log("pf uio: PRUSS mapped at " + hex(addr) + ", INTC revision 0x4e82a900 (AM335x PRUSS v2)");
		return;
	}
	if (h.type != kind::drm || !m_pf_mapping) return;
	// the dumb buffer last given an mmap offset (MAP_DUMB) is the one the program maps next
	auto it = m_pf_dumb.find(m_pf_mapping);
	if (it != m_pf_dumb.end()) {
		it->second.addr = addr;
		log("pf drm: dumb buffer " + std::to_string(m_pf_mapping) + " (" + std::to_string(it->second.width) + "x" + std::to_string(it->second.height) +
			", " + std::to_string(it->second.bpp) + " bpp) mapped at " + hex(addr) + ", " + std::to_string(len) + " bytes");
	}
	m_pf_mapping = 0;
}

int32_t cgc_devices::pf_read(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	(void)buf; (void)now_ns; (void)wait_ns;
	if (h.type == kind::drm) {
		if (m_pf_flips.empty()) return 0; // no flip asked for an event: a blocking read waits
		if (m_pf_flips.front().due_ns > now_ns) { wait_ns = m_pf_flips.front().due_ns; return WAIT; }
		uint32_t n = 0;
		while (!m_pf_flips.empty() && m_pf_flips.front().due_ns <= now_ns && n + 32 <= len) {
			const pf_flip f = m_pf_flips.front();
			m_pf_flips.pop_front();
			uint8_t e[32] = {};
			const uint32_t type = 2, length = 32; // DRM_EVENT_FLIP_COMPLETE
			const uint32_t sec = uint32_t(f.due_ns / 1000000000ull), usec = uint32_t(f.due_ns % 1000000000ull / 1000);
			const uint32_t seq = uint32_t(f.due_ns / (1000000000ull / 60));
			std::memcpy(e, &type, 4); std::memcpy(e + 4, &length, 4); std::memcpy(e + 8, &f.user_data, 8);
			std::memcpy(e + 16, &sec, 4); std::memcpy(e + 20, &usec, 4); std::memcpy(e + 24, &seq, 4); std::memcpy(e + 28, &f.crtc, 4);
			if (!m_mem.write(buf + n, e, 32)) return n ? int32_t(n) : -E_FAULT;
			n += 32;
		}
		return n ? int32_t(n) : -E_INVAL; // a buffer too small for one event
	}
	if (h.type == kind::uio) {
		// waiting for a PRU event: none ever comes (a 0 result blocks the reader, as the driver would)
		if (first_time("read " + h.path)) note = "pf uio: " + h.path + " read " + std::to_string(len) + " waits for a PRU event (none is modelled)";
		return 0;
	}
	if (first_time("read " + h.path)) note = "pf: read " + std::to_string(len) + " from " + h.path + ": not modelled";
	return 0;
}

int32_t cgc_devices::pf_write(handle &h, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	const uint8_t *p = m_mem.host(buf, len, false);
	if (len && !p) return -E_FAULT;
	if (h.type == kind::oss_dsp) {
		// the samples play at the format's rate: keep at most 50 ms queued, as a driver's buffer would
		const uint64_t bps = uint64_t(h.dsp_rate) * h.dsp_channels * h.dsp_bytes_per_sample;
		constexpr uint64_t QUEUE_NS = 50000000;
		if (h.dsp_busy_until_ns > now_ns + QUEUE_NS) { wait_ns = h.dsp_busy_until_ns - QUEUE_NS; return WAIT; }
		h.dsp_busy_until_ns = std::max(h.dsp_busy_until_ns, now_ns) + (bps ? uint64_t(len) * 1000000000ull / bps : 0);
		m_pf_dsp_bytes += len;
		// the samples for PinMAME's sound stream, as 16-bit stereo: a ring of about a second, the
		// oldest dropped when nobody takes them
		m_pf_audio_rate = h.dsp_rate;
		const uint32_t bytes_per_frame = h.dsp_channels * h.dsp_bytes_per_sample;
		for (uint32_t at = 0; bytes_per_frame && at + bytes_per_frame <= len; at += bytes_per_frame) {
			int16_t lr[2];
			for (uint32_t c = 0; c < 2; c++) {
				const uint32_t ch = c < h.dsp_channels ? c : 0, o = at + ch * h.dsp_bytes_per_sample;
				lr[c] = h.dsp_bytes_per_sample == 1 ? int16_t((int(p[o]) - 128) << 8) : int16_t(uint16_t(p[o] | (p[o + 1] << 8)));
			}
			if (m_pf_audio_count == PF_AUDIO_FRAMES) { m_pf_audio_head = (m_pf_audio_head + 1) % PF_AUDIO_FRAMES; m_pf_audio_count--; }
			const size_t slot = (m_pf_audio_head + m_pf_audio_count) % PF_AUDIO_FRAMES;
			m_pf_audio[2 * slot] = lr[0];
			m_pf_audio[2 * slot + 1] = lr[1];
			m_pf_audio_count++;
		}
		if (first_time("write " + h.path)) note = "pf dsp: first " + std::to_string(len) + " bytes of sound (" + std::to_string(h.dsp_rate) + " Hz, " +
			std::to_string(h.dsp_channels) + " ch, " + std::to_string(8 * h.dsp_bytes_per_sample) + "-bit)";
		return int32_t(len);
	}
	if (first_time("write " + h.path + " " + std::to_string(len))) note = "pf: write " + std::to_string(len) + " to " + h.path + ": " + bytes_hex(p, len) + " (stub)";
	return int32_t(len);
}

size_t cgc_devices::pf_audio_take(int16_t *dst, size_t frames)
{
	size_t n = 0;
	for (; n < frames && m_pf_audio_count; n++) {
		dst[2 * n] = m_pf_audio[2 * m_pf_audio_head];
		dst[2 * n + 1] = m_pf_audio[2 * m_pf_audio_head + 1];
		m_pf_audio_head = (m_pf_audio_head + 1) % PF_AUDIO_FRAMES;
		m_pf_audio_count--;
	}
	return n;
}

int32_t cgc_devices::pf_ioctl(handle &h, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &wait_ns, std::string &note)
{
	switch (h.type) {
	case kind::drm:
		return pf_drm_ioctl(req, arg, now_ns, note);
	case kind::pf_spi: {
		const uint8_t mode = 0, bits = 8;
		switch (req) {
		case 0x80016b01: return m_mem.write(arg, &mode, 1) ? 0 : -E_FAULT;  // SPI_IOC_RD_MODE
		case 0x80016b03: return m_mem.write(arg, &bits, 1) ? 0 : -E_FAULT;  // SPI_IOC_RD_BITS_PER_WORD
		case 0x80046b04: return m_mem.write32(arg, h.spi_speed_hz ? h.spi_speed_hz : 1000000) ? 0 : -E_FAULT; // SPI_IOC_RD_MAX_SPEED_HZ
		case 0x40046b04: return guest_read(arg, &h.spi_speed_hz, 4) ? 0 : -E_FAULT; // SPI_IOC_WR_MAX_SPEED_HZ
		}
		if ((req & 0xc000ff00) == 0x40006b00 && ((req >> 16) & 0x3fff) >= 32) {
			// SPI_IOC_MESSAGE(n): n spi_ioc_transfer of 32 bytes - tx_buf, rx_buf (u64), len, speed_hz
			const uint32_t n = ((req >> 16) & 0x3fff) / 32;
			uint64_t total = 0, bits_on_wire = 0;
			for (uint32_t i = 0; i < n; i++) {
				uint8_t t[32];
				if (!guest_read(arg + 32 * i, t, 32)) return -E_FAULT;
				uint64_t tx, rx; uint32_t len, speed;
				std::memcpy(&tx, t, 8); std::memcpy(&rx, t + 8, 8); std::memcpy(&len, t + 16, 4); std::memcpy(&speed, t + 20, 4);
				if (rx) { uint8_t *p = m_mem.host(uint32_t(rx), len); if (len && !p) return -E_FAULT; if (p) std::memset(p, 0, len); }
				if (m_pf_spi_transfers < 24 && tx) {
					const uint8_t *p = m_mem.host(uint32_t(tx), len, false);
					if (p) log("pf spi: " + h.path + " transfer " + std::to_string(m_pf_spi_transfers) + ", " + std::to_string(len) + " bytes out: " + bytes_hex(p, len));
				}
				m_pf_spi_transfers++;
				m_pf_spi_bytes += len;
				total += len;
				const uint32_t hz = speed ? speed : h.spi_speed_hz ? h.spi_speed_hz : 1000000;
				bits_on_wire += uint64_t(len) * 8 * 1000000000ull / hz;
			}
			wait_ns = now_ns + bits_on_wire;
			return int32_t(total);
		}
		if ((req & 0xff00) == 0x6b00) return 0; // the other mode and word-size settings
		break;
	}
	case kind::uio:
		break;
	case kind::oss_dsp: {
		int32_t v = 0;
		switch (req) {
		case 0x5000: case 0x5001: case 0x500e: return 0; // RESET, SYNC, NONBLOCK
		case 0xc0045002: if (!guest_read(arg, &v, 4)) return -E_FAULT; if (v > 0) h.dsp_rate = uint32_t(v); return m_mem.write32(arg, h.dsp_rate) ? 0 : -E_FAULT; // SPEED
		case 0xc0045003: if (!guest_read(arg, &v, 4)) return -E_FAULT; h.dsp_channels = v ? 2 : 1; return 0; // STEREO
		case 0xc0045004: return m_mem.write32(arg, 4096) ? 0 : -E_FAULT; // GETBLKSIZE
		case 0xc0045005: // SETFMT: S16_LE or U8, echoed
			if (!guest_read(arg, &v, 4)) return -E_FAULT;
			if (v == 0x08) h.dsp_bytes_per_sample = 1; else { v = 0x10; h.dsp_bytes_per_sample = 2; }
			return m_mem.write32(arg, uint32_t(v)) ? 0 : -E_FAULT;
		case 0xc0045006: if (!guest_read(arg, &v, 4)) return -E_FAULT; if (v > 0) h.dsp_channels = uint32_t(v); return m_mem.write32(arg, h.dsp_channels) ? 0 : -E_FAULT; // CHANNELS
		case 0xc004500a: return 0; // SETFRAGMENT, as asked
		case 0x8004500b: return m_mem.write32(arg, 0x18) ? 0 : -E_FAULT; // GETFMTS: S16_LE | U8
		case 0x8010500c: { const uint32_t info[4] = { 4, 4, 4096, 16384 }; return m_mem.write(arg, info, 16) ? 0 : -E_FAULT; } // GETOSPACE
		case 0x8004500f: case 0x80045017: return m_mem.write32(arg, 0) ? 0 : -E_FAULT; // GETCAPS, GETODELAY
		}
		break;
	}
	default:
		break;
	}
	if (first_time("ioctl " + h.path + " " + hex(req))) note = "pf: ioctl " + h.path + " request " + hex(req) + " arg " + hex(arg) + ": stub, 0";
	return 0;
}

int32_t cgc_devices::pf_drm_ioctl(uint32_t req, uint32_t arg, uint64_t now_ns, std::string &note)
{
	auto rd = [&](uint32_t at, void *p, uint32_t n) { return guest_read(arg + at, p, n); };
	auto w32 = [&](uint32_t at, uint32_t v) { return m_mem.write32(arg + at, v); };
	auto w64 = [&](uint32_t at, uint64_t v) { return m_mem.write64(arg + at, v); };
	auto r32 = [&](uint32_t at) { uint32_t v = 0; rd(at, &v, 4); return v; };
	auto r64 = [&](uint32_t at) { uint64_t v = 0; rd(at, &v, 8); return v; };
	auto logged = [&](const std::string &what) { if (first_time("drm " + what)) note = "pf drm: " + what; };
	switch (req) {
	case 0xc010640c: { // GET_CAP {u64 capability, u64 value}
		const uint64_t cap = r64(0);
		w64(8, cap == 1 ? 1 : 0); // DRM_CAP_DUMB_BUFFER
		logged("GET_CAP " + std::to_string(cap));
		return 0;
	}
	case 0xc04064a0: { // MODE_GETRESOURCES {fb, crtc, connector, encoder id pointers; their counts; min/max size}
		const uint64_t crtcs = r64(8), conns = r64(16), encs = r64(24);
		if (crtcs && r32(36) >= 1) m_mem.write32(uint32_t(crtcs), PF_CRTC);
		if (conns && r32(40) >= 1) m_mem.write32(uint32_t(conns), PF_CONNECTOR);
		if (encs && r32(44) >= 1) m_mem.write32(uint32_t(encs), PF_ENCODER);
		w32(32, 0); w32(36, 1); w32(40, 1); w32(44, 1);
		w32(48, 0); w32(52, 4096); w32(56, 0); w32(60, 4096);
		logged("GETRESOURCES: one CRTC, connector and encoder");
		return 0;
	}
	case 0xc05064a7: { // MODE_GETCONNECTOR
		const uint64_t encs = r64(0), modes = r64(8);
		if (modes && r32(32) >= 1) { uint8_t m[68]; put_mode(m); m_mem.write(uint32_t(modes), m, 68); }
		if (encs && r32(40) >= 1) m_mem.write32(uint32_t(encs), PF_ENCODER);
		w32(32, 1); w32(36, 0); w32(40, 1);  // one mode, no properties, one encoder
		w32(44, PF_ENCODER); w32(48, PF_CONNECTOR); w32(52, 11); w32(56, 1); // HDMI-A-1
		w32(60, 1); w32(64, 300); w32(68, 180); w32(72, 1); // connected, size in mm, subpixel unknown
		logged("GETCONNECTOR: HDMI-A-1 connected, 1280x768");
		return 0;
	}
	case 0xc01464a6: // MODE_GETENCODER {id, type, crtc, possible crtcs, possible clones}
		w32(0, PF_ENCODER); w32(4, 2); w32(8, PF_CRTC); w32(12, 1); w32(16, 0);
		return 0;
	case 0xc06864a1: { // MODE_GETCRTC
		uint8_t m[68]; put_mode(m);
		w32(12, PF_CRTC); w32(16, m_pf_shown_fb); w32(20, 0); w32(24, 0); w32(28, 0); w32(32, 1);
		m_mem.write(arg + 36, m, 68);
		return 0;
	}
	case 0xc06864a2: { // MODE_SETCRTC: shows a framebuffer
		const uint32_t fb = r32(16);
		if (fb) m_pf_shown_fb = fb;
		if (m_pf_copy_frames) pf_copy_shown();
		m_pf_shown_text = pf_outputs_text(); // what the outputs were as this picture went up
		m_pf_setcrtc++;
		if (m_pf_setcrtc <= 3) log("pf drm: SETCRTC shows framebuffer " + std::to_string(fb) + " (call " + std::to_string(m_pf_setcrtc) + ")");
		return 0;
	}
	case 0xc01864b0: { // MODE_PAGE_FLIP {crtc_id, fb_id, flags, reserved, u64 user_data}
		const uint32_t crtc = r32(0), fb = r32(4), flags = r32(8);
		if (!m_pf_fb.count(fb)) return -E_INVAL;
		m_pf_shown_fb = fb;
		if (m_pf_copy_frames) pf_copy_shown();
		m_pf_shown_text = pf_outputs_text();
		m_pf_page_flips++;
		if (m_pf_page_flips <= 3) log("pf drm: PAGE_FLIP shows framebuffer " + std::to_string(fb) + " (call " + std::to_string(m_pf_page_flips) + ")");
		if (flags & 1) { // DRM_MODE_PAGE_FLIP_EVENT
			constexpr uint64_t VBLANK_NS = 1000000000ull / 60;
			pf_flip f;
			const uint64_t after = m_pf_flips.empty() ? now_ns : std::max(now_ns, m_pf_flips.back().due_ns);
			f.due_ns = (after / VBLANK_NS + 1) * VBLANK_NS;
			f.user_data = r64(16);
			f.crtc = crtc;
			m_pf_flips.push_back(f);
		}
		return 0;
	}
	case 0xc02064b2: { // MODE_CREATE_DUMB {height, width, bpp, flags, handle, pitch, u64 size}
		pf_dumb d;
		d.height = r32(0); d.width = r32(4); d.bpp = r32(8);
		d.pitch = d.width * ((d.bpp + 7) / 8);
		d.size = d.pitch * d.height;
		const uint32_t handle = m_pf_next_handle++;
		m_pf_dumb[handle] = d;
		w32(16, handle); w32(20, d.pitch); w64(24, d.size);
		log("pf drm: dumb buffer " + std::to_string(handle) + " created, " + std::to_string(d.width) + "x" + std::to_string(d.height) + " " + std::to_string(d.bpp) + " bpp");
		return 0;
	}
	case 0xc01064b3: { // MODE_MAP_DUMB {handle, pad, u64 offset}: the next mmap of the device maps it
		const uint32_t handle = r32(0);
		if (!m_pf_dumb.count(handle)) return -E_INVAL;
		m_pf_mapping = handle;
		w64(8, uint64_t(handle) << 24);
		return 0;
	}
	case 0xc00464b4: // MODE_DESTROY_DUMB
		m_pf_dumb.erase(r32(0));
		return 0;
	case 0xc01c64ae: { // MODE_ADDFB {fb_id, width, height, pitch, bpp, depth, handle}
		const uint32_t fb = m_pf_next_fb++;
		m_pf_fb[fb] = r32(24);
		w32(0, fb);
		return 0;
	}
	case 0xc00464af: // MODE_RMFB
		m_pf_fb.erase(r32(0));
		return 0;
	}
	logged("ioctl " + hex(req) + " (stub, 0)");
	return 0;
}

void cgc_devices::pf_copy_shown()
{
	m_pf_shown_copy.clear();
	auto fb = m_pf_fb.find(m_pf_shown_fb);
	if (fb == m_pf_fb.end()) return;
	auto d = m_pf_dumb.find(fb->second);
	if (d == m_pf_dumb.end() || !d->second.addr) return;
	const uint8_t *p = m_mem.host(d->second.addr, d->second.size, false);
	if (!p) return;
	m_pf_shown_dumb = d->second;
	m_pf_shown_copy.assign(p, p + d->second.size);
}

bool cgc_devices::pf_drm_frame(std::vector<uint8_t> &bgra, uint32_t &w, uint32_t &h)
{
	m_pf_copy_frames = true; // from the next SETCRTC on, pictures are copied as they go up
	const uint8_t *p = nullptr;
	pf_dumb b;
	if (!m_pf_shown_copy.empty()) {
		b = m_pf_shown_dumb;
		p = m_pf_shown_copy.data();
	} else {
		auto fb = m_pf_fb.find(m_pf_shown_fb);
		if (fb == m_pf_fb.end()) return false;
		auto d = m_pf_dumb.find(fb->second);
		if (d == m_pf_dumb.end() || !d->second.addr) return false;
		b = d->second;
		p = m_mem.host(b.addr, b.size, false);
	}
	if (!p) return false;
	w = b.width; h = b.height;
	if (b.bpp != 32 && b.bpp != 16) { bgra.assign(size_t(w) * h * 4, 255); return true; }
	bgra.resize(size_t(w) * h * 4);
	for (uint32_t y = 0; y < h; y++) {
		const uint8_t *s = p + size_t(y) * b.pitch;
		uint8_t *o = &bgra[size_t(y) * w * 4];
		if (b.bpp == 32) std::memcpy(o, s, size_t(w) * 4); // XRGB8888: b,g,r,x bytes already
		else // RGB565, each channel's top bits repeated in its low ones (SIMD)
			core_rgb565_to_xrgb(reinterpret_cast<UINT32 *>(o), reinterpret_cast<const UINT16 *>(s), int(w), 255);
	}
	return true;
}

// The PRU's SPI mailbox, as `pin` RV1_0_2 uses it (its transfer routine at 0x6fd7c): the program
// keeps the PRU memory's base in a word (1.02: 0xed580; pf_program::pru_base) and the mailbox is
// 0x2000 into it. Word 0:
// bits 0-15 the byte count, 16-19 the SPI clock divider, 29 "report your version", 30 done (the
// PRU's), 31 go (the program's). The bytes to send follow word 0; what came back is at word 0x51.
// The program polls done 100000 times (well under a millisecond), so this runs between short CPU
// slices. Two devices share the bus, told apart by the first byte sent:
// - the Pinball Controller board (its PIC), 41-byte packets: 0x13, 39 bytes of outputs, checksum
//   (sum of the 40 before it, plus 1) - built at 0x59b6c. Its answer, found by the program
//   anywhere in the first 31 bytes clocked back (0x58d04): 'C', a status byte (high nibble the
//   firmware's major version, low nibble four PIC error flags), 8 bytes of switches, a checksum
//   (sum of the 10 before it), then 0 and 8 bytes of firmware version and build date
// - an 8 KB SPI FRAM (the audits and adjustments): 06 WREN, 04 WRDI, 05 RDSR, 03 READ and
//   02 WRITE with a two-byte address
namespace {
constexpr uint32_t PF_MAILBOX = 0x2000, PF_RX = 0x51 * 4;
// the controller's firmware as the program will show it: REV 1.0A, built 18/8/24 12:00
constexpr uint8_t PF_CTRL_STATUS = 0x10;
constexpr uint8_t PF_CTRL_VERSION[8] = { 0, 24, 8, 18, 12, 0, 'A', 0 };
}

void cgc_devices::pf_node_packet(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	uint8_t sum = 0;
	for (uint32_t i = 0; i + 1 < len; i++) sum = uint8_t(sum + tx[i]);
	m_pf_node_packets++;
	if (uint8_t(sum + 1) != tx[len - 1]) {
		if (m_pf_node_bad++ < 4) log("pf node: bad checksum from the program: " + bytes_hex(tx, len, 48));
		return; // the board ignores it: no answer
	}
	if (std::memcmp(m_pf_out, tx + 1, 39) != 0) {
		// SOL 0-23 (bytes 19-21), MOTOR 0-7 (byte 15), FLIPPER 0-3 (byte 18): count each turn-on,
		// logging the first few of each output
		// PF_ACTLOG=1: every burst (an on-edge after 50 ms or more off), not only the first two
		static const bool actlog = std::getenv("PF_ACTLOG") != nullptr;
		// the coil test's names and numbers (table at 0xa1668: driver code, coil number, two words)
		auto coil = [](int at, int i) -> std::string {
			static const char *const sol[24] = {
				"coil 1 Left Sling", "coil 2 B-Case Popper", "coil 3 Inline B Reset", "coil 4 Inline C Reset",
				"coil 5 Inline T Reset", "coil 6 Subway Release", "coil 7 Knocker", "coil 8 Subway Popper",
				"coil 9 Roll Sc Saucer", "coil 10 Right Sling", "coil 11 Ball Launch", "coil 12 Ball Trough",
				"coil 13 B-Case Release", "coil 14 3 Bank Reset", "coil 15 Top Saucer", "coil 16 Roll Sc Reset",
				"coil 30 R Flip Hold", "coil 32 L Flip Hold", nullptr, "coil 34 Right Jet",
				nullptr, "coil 36 Left Jet", nullptr, "coil 44 Shaker Motor" };
			static const char *const flip[4] = { "coil 31 L Flip Power", "coil 29 R Flip Power", "coil 35 Center Jet", "coil 33 Gun Magnet" };
			const char *n = at == 19 ? sol[i] : at == 18 && i < 4 ? flip[i] : nullptr;
			return n ? std::string(" (") + n + ")" : std::string();
		};
		auto edges = [&](const char *what, int at, int bits) {
			for (int i = 0; i < bits; i++) {
				const bool was = (m_pf_out[at + (i >> 3)] >> (i & 7)) & 1, on = (tx[1 + at + (i >> 3)] >> (i & 7)) & 1;
				const int key = (at << 5) | i;
				if (!on && was) m_pf_last_off_ns[key] = m_pf_now_ns;
				if (!on || was) continue;
				const bool burst = m_pf_now_ns - m_pf_last_off_ns[key] >= 50000000ull || !m_pf_last_off_ns[key];
				if (m_pf_activations[key]++ < 2 || (actlog && burst))
					log("pf out: " + std::string(what) + " " + std::to_string(i) + coil(at, i) + " on at " + std::to_string(double(m_pf_now_ns) / 1e9).substr(0, 8) + " s");
			}
		};
		edges("SOL", 19, 24);
		edges("MOTOR", 15, 8);
		edges("FLIPPER", 18, 8);
		std::memcpy(m_pf_out, tx + 1, 39);
		m_pf_out_changes++;
	}
	pf_decode_block(tx + 1 + 22);
	pf_poll_coils(m_pf_now_ns); // the program latched the coil bytes just before it posted this packet (0x59b6c)
	pf_track_lamps();
	if (m_pf_model_briefcase) pf_briefcase(m_pf_now_ns);
	if (m_pf_model_balls) pf_balls(m_pf_now_ns);
	if (m_pf_model_targets) pf_targets();
	uint8_t r[20];
	r[0] = 'C';
	r[1] = PF_CTRL_STATUS;
	std::memcpy(r + 2, m_pf_switches, 8);
	uint8_t c = 0;
	for (int i = 0; i < 10; i++) c = uint8_t(c + r[i]);
	r[10] = c;
	r[11] = 0; // the version block follows
	std::memcpy(r + 12, PF_CTRL_VERSION, 8);
	std::memcpy(rx + 1, r, std::min<uint32_t>(sizeof(r), len - 1)); // a byte of the shift register first
}

// The output image (1.02: built at 0x58190, 42 bytes at 0x457bb8; pf_program::outputs; bytes 0-38
// go to the controller):
//   0-14   120 lamp bits                     15, 18  8 flag bits each
//   16-17  a queued command and its value    19-21   24 more bits
//   22-38  a 17-byte block, alternating (0xc290) between
//          0x20|p   PWM page p (0-4): 16 levels
//          0x30|d   display d (1-5) whole: 7 digits x 16 segment bits (high byte first), then
//                   one byte with each digit's 17th segment (bit n = digit n)   (0xb458/0xafa0)
//          0x10|n   n queued 4-byte commands (0xc090); a display digit is
//                   [0x60|d, digit << 1 | 17th segment, segments high, segments low], digit 0 the
//                   rightmost as in the whole display's block. Text that scrolls moves by these
//                   alone, the whole display's block left as it was (0xb458). [d, value high,
//                   middle, low]: display d shows a 24-bit value as a number, which the display
//                   board formats (REPLAY AT's value; blinked by sending it and a blank display in
//                   turn). [0x88|d, c2 44 08]: at power-up, one per display - set-up, not drawn
//   39-41  24 coil bits - not sent: latched out on the BeagleBone's GPIO data bus (0x5632c)
void cgc_devices::pf_decode_block(const uint8_t *b)
{
	const uint8_t hdr = b[0];
	// PF_DISPLOG=1: every display block and queued command block the program sends, raw, on stderr
	// (the time in us of emulated time, then the 17 bytes)
	static const bool displog = std::getenv("PF_DISPLOG") != nullptr;
	if (displog && ((hdr & 0xf0) == 0x30 || (hdr & 0xf0) == 0x10))
		std::fprintf(stderr, "displog %llu %s\n", (unsigned long long)(m_pf_now_ns / 1000), bytes_hex(b, 17, 17).c_str());
	m_pf_blocks[hdr]++;
	if ((hdr & 0xf0) == 0x20 && (hdr & 0x0f) < 5) {
		std::memcpy(m_pf_pwm[hdr & 0x0f], b + 1, 16);
	} else if ((hdr & 0xf0) == 0x30 && (hdr & 0x0f) >= 1 && (hdr & 0x0f) <= 5) {
		for (int k = 0; k < 7; k++)
			m_pf_digits[hdr & 0x0f][k] = (uint32_t(b[1 + 2 * k]) << 8) | b[2 + 2 * k] | (uint32_t((b[15] >> k) & 1) << 16);
		// the five displays together, each time what they show changes (the first few hundred)
		std::string all;
		for (int d = 1; d <= 5; d++) all += "[" + pf_display_text(d) + "]";
		if (all != m_pf_display_line && m_pf_display_lines++ < 50000) {
			m_pf_display_line = all;
			log("pf displays " + std::to_string(double(m_pf_now_ns) / 1e9).substr(0, 7) + " s: " + all);
		}
	} else if ((hdr & 0xf0) == 0x10 && (hdr & 0x0f) >= 1 && (hdr & 0x0f) <= 4) {
		for (int j = 0; j < (hdr & 0x0f); j++) {
			const uint8_t *c = b + 1 + 4 * j;
			if (m_pf_cmd_logged++ < 24) log("pf node: queued command " + bytes_hex(c, 4));
			if ((c[0] & 0xf0) == 0x60 && (c[0] & 0x0f) >= 1 && (c[0] & 0x0f) <= 5) {
				const int k = c[1] >> 1;
				if (k < 7) m_pf_digits[c[0] & 0x0f][k] = (uint32_t(c[2]) << 8) | c[3] | (uint32_t(c[1] & 1) << 16);
			} else if (c[0] >= 1 && c[0] <= 5) {
				// a number, right-aligned in the program's own digits, a comma after every third digit
				uint32_t font[10] = {};
				if (!m_mem.read(m_pf->font + 4 * '0', font, sizeof(font))) continue;
				uint32_t v = (uint32_t(c[1]) << 16) | (uint32_t(c[2]) << 8) | c[3];
				uint32_t *digits = m_pf_digits[c[0]];
				for (int k = 0; k < 7; k++) digits[k] = 0;
				for (int k = 0; k < 7; k++) {
					digits[k] = (font[v % 10] & 0xffff) | (k > 0 && k % 3 == 0 ? 0x10000u : 0);
					v /= 10;
					if (!v) break;
				}
			}
		}
	}
}

// The coils: the program latches output image bytes 0x27-0x29 onto the GPIO data bus every loop,
// so they are read from its memory here (as exact as the latch) - with pulse counts and times
void cgc_devices::pf_poll_coils(uint64_t now_ns)
{
	uint8_t c[3];
	if (!m_mem.read(m_pf->outputs + 0x27, c, 3)) return;
	for (int i = 0; i < 24; i++) {
		const bool was = (m_pf_coils[i >> 3] >> (i & 7)) & 1, on = (c[i >> 3] >> (i & 7)) & 1;
		if (on && !was) m_pf_coil_on_ns[i] = now_ns;
		if (!on && was) m_pf_coil_pulses[i]++;
	}
	std::memcpy(m_pf_coils, c, 3);
}

// The on/off lamps (PFLD 0-119, BBOX 0-23) carry no level: the program dims them itself, every loop
// (0x57a8c), by ANDing a dither pattern of 100 steps (the lamp's duty, 0x576d8) with its turn-on or
// turn-off ramp (the Lamp Ramping adjustment: 112, 56 or 20 steps, 0x5776c). What a lamp shows is its
// share of the packets, so each one's last 32 bits are kept here, about 30 ms of them. The topper's
// two flashers (lamps 223 and 224) are on/off too: bits 6 and 7 of PWM page 0's last byte (0x58190).
void cgc_devices::pf_track_lamps()
{
	for (int i = 0; i < 120; i++)
		m_pf_lamp_history[i] = (m_pf_lamp_history[i] << 1) | ((m_pf_out[i >> 3] >> (i & 7)) & 1u);
	for (int i = 0; i < 24; i++)
		m_pf_lamp_history[120 + i] = (m_pf_lamp_history[120 + i] << 1) | ((m_pf_coils[i >> 3] >> (i & 7)) & 1u);
	for (int i = 0; i < 2; i++)
		m_pf_lamp_history[144 + i] = (m_pf_lamp_history[144 + i] << 1) | ((m_pf_pwm[0][15] >> (6 + i)) & 1u);
}

uint8_t cgc_devices::pf_lamp_level(int n) const
{
	return n >= 0 && n < PF_LAMP_LEVELS ? uint8_t(std::popcount(m_pf_lamp_history[n]) * 255 / 32) : 0;
}

// A display's text through the program's own font: 128 u32 (1.02: at 0x7e358; ASCII, 0x20-0x7e used),
// 16 segment bits, the 17th the comma after the digit. Digit 0 is the rightmost. 0/O and 5/S share
// a pattern: letters win when the display shows other letters
std::string cgc_devices::pf_display_text(int d) const
{
	uint32_t font[128] = {};
	if (!const_cast<cgc_memory &>(m_mem).read(m_pf->font, font, sizeof(font))) return "?";
	bool letters = false;
	for (int k = 0; k < 7; k++)
		for (int c = 'A'; c <= 'Z'; c++)
			if (c != 'O' && c != 'S' && c != 'I' && font[c] == (m_pf_digits[d][k] & 0xffff) && font[c]) letters = true;
	std::string out;
	for (int k = 6; k >= 0; k--) {
		const uint32_t seg = m_pf_digits[d][k] & 0xffff;
		char ch = '?';
		if (!seg) ch = ' ';
		else {
			for (int c = 0x21; c < 0x7f && ch == '?'; c++) {
				const bool letter = c >= 'A' && c <= 'Z';
				const bool digit = c >= '0' && c <= '9';
				if (font[c] == seg && (letters ? letter || (!digit && !letter) : !letter)) ch = char(c);
			}
			for (int c = 0x21; c < 0x7f && ch == '?'; c++) if (font[c] == seg) ch = char(c);
		}
		out += ch;
		if (m_pf_digits[d][k] & 0x10000) out += ',';
	}
	return out;
}

std::string cgc_devices::pf_outputs_text() const
{
	// the I/O screen's groups (its getters at 0x576c0/0x5786c/0x57928/0x5780c read the same entries)
	auto on_list = [](const uint8_t *bytes, int n) {
		std::string l;
		for (int i = 0; i < n; i++) if ((bytes[i >> 3] >> (i & 7)) & 1) l += " " + std::to_string(i);
		return l.empty() ? std::string(" -") : l;
	};
	std::string lamps;
	for (int i = 0; i < 168; i++) {
		const bool on = i < 120 ? ((m_pf_out[i >> 3] >> (i & 7)) & 1) : m_pf_pwm[2 + (i - 120) / 16][(i - 120) % 16] != 0;
		if (on) lamps += " " + std::to_string(i);
	}
	std::string s = "pf out: PFLD lamps on (0-167):" + (lamps.empty() ? std::string(" -") : lamps) + "\n";
	s += "pf out: PFLD banks 0-14 " + bytes_hex(m_pf_out, 15, 15) + " | BBOX banks 0-2 (GPIO latch) " + bytes_hex(m_pf_coils, 3) + "\n";
	s += "pf out: SOL on:" + on_list(m_pf_out + 19, 24) + " | MOTOR on:" + on_list(m_pf_out + 15, 8) + " | FLIPPER on:" + on_list(m_pf_out + 18, 4) +
		" (byte 18 bits 4-7 " + std::to_string(m_pf_out[18] >> 4) + ") | queued command " + bytes_hex(m_pf_out + 16, 2) + "\n";
	for (int p = 0; p < 5; p++) s += "pf out: pwm page " + std::to_string(p) + (p >= 2 ? " (PFLD lamps " + std::to_string(120 + 16 * (p - 2)) + "-" + std::to_string(135 + 16 * (p - 2)) + ")" : " (GI/RGB levels)") +
		": " + bytes_hex(m_pf_pwm[p], 16, 16) + "\n";
	for (int d = 1; d <= 5; d++) {
		char b[16];
		s += "pf out: display " + std::to_string(d) + ":";
		for (int k = 0; k < 7; k++) { std::snprintf(b, sizeof(b), " %05x", unsigned(m_pf_digits[d][k])); s += b; }
		s += "  \"" + pf_display_text(d) + "\"\n";
	}
	std::string blocks;
	for (int h = 0; h < 256; h++) if (m_pf_blocks[h]) { char b[32]; std::snprintf(b, sizeof(b), " %02x:%llu", h, (unsigned long long)m_pf_blocks[h]); blocks += b; }
	s += "pf out: blocks by header" + blocks;
	std::string pulses;
	for (int i = 0; i < 24; i++) if (m_pf_coil_pulses[i]) pulses += " " + std::to_string(i >> 3) + "." + std::to_string(i & 7) + ":" + std::to_string(m_pf_coil_pulses[i]);
	s += "\npf out: BBOX lamp flashes (bank.bit:count)" + (pulses.empty() ? std::string(" none") : pulses);
	std::string acts;
	for (const auto &a : m_pf_activations) {
		const int at = a.first >> 5, bit = a.first & 31;
		acts += std::string(" ") + (at == 19 ? "SOL" : at == 15 ? "MOTOR" : "FLIPPER") + std::to_string(bit) + ":" + std::to_string(a.second);
	}
	s += "\npf out: turn-ons" + (acts.empty() ? std::string(" none") : acts);
	return s;
}

void cgc_devices::pf_fram_transfer(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	const uint32_t addr = len >= 3 ? (uint32_t(tx[1]) << 8) | tx[2] : 0;
	switch (tx[0]) {
	case 0x06: m_pf_fram_wel = true; break;
	case 0x04: m_pf_fram_wel = false; break;
	case 0x05: if (len > 1) rx[1] = m_pf_fram_wel ? 0x02 : 0x00; break;
	case 0x01: break;
	case 0x03:
		for (uint32_t i = 3; i < len; i++) rx[i] = m_pf_fram[(addr + i - 3) & 0x1fff];
		m_pf_fram_reads++;
		break;
	case 0x02:
		if (m_pf_fram_wel) for (uint32_t i = 3; i < len; i++) m_pf_fram[(addr + i - 3) & 0x1fff] = tx[i];
		m_pf_fram_wel = false;
		m_pf_fram_writes++;
		break;
	case 0x9f: { const uint8_t id[4] = { 0x04, 0x7f, 0x03, 0x02 }; for (uint32_t i = 1; i < len && i < 5; i++) rx[i] = id[i - 1]; break; } // RDID
	default:
		if (first_time("pru op " + hex(tx[0]))) log("pf pru: unknown transfer " + bytes_hex(tx, len, 16));
		break;
	}
}

void cgc_devices::pf_poll(uint64_t now_ns)
{
	m_pf_now_ns = now_ns;
	static const bool swlog = std::getenv("PF_SWLOG") != nullptr;
	if (swlog) {
		// PF_SWLOG=1: every change of the program's switch state array (1.02: 0x456714, index 0-79)
		uint8_t st[80];
		if (m_mem.read(m_pf->switch_state, st, 80)) {
			for (int i = 0; i < 80; i++)
				if (st[i] != m_pf_swlog[i] && m_pf_swlog_lines++ < 20000)
					log("pf sw " + std::to_string(double(now_ns) / 1e9).substr(0, 8) + " s: index " + std::to_string(i) + " (" + pf_switch_name(i) + ") state " +
						std::to_string(m_pf_swlog[i]) + " -> " + std::to_string(st[i]));
			std::memcpy(m_pf_swlog, st, 80);
		}
	}
	// PF_POKE=addr=value[,addr=value...] (hex): guest words held at a value between slices, e.g.
	// 463ca0=2 raises the program's debug level so its trace (0x67890) reaches stdout
	static const std::vector<std::pair<uint32_t, uint32_t>> pokes = [] {
		std::vector<std::pair<uint32_t, uint32_t>> v;
		if (const char *e = std::getenv("PF_POKE")) {
			std::string s = e;
			for (size_t p = 0; p < s.size();) {
				size_t q = s.find(',', p);
				const std::string item = s.substr(p, q == std::string::npos ? std::string::npos : q - p);
				const size_t eq = item.find('=');
				if (eq != std::string::npos)
					v.emplace_back(uint32_t(std::strtoul(item.substr(0, eq).c_str(), nullptr, 16)), uint32_t(std::strtoul(item.substr(eq + 1).c_str(), nullptr, 16)));
				if (q == std::string::npos) break;
				p = q + 1;
			}
		}
		return v;
	}();
	for (const auto &pk : pokes) m_mem.write32(pk.first, pk.second);
	// PF_WATCH=addr[,addr...] (hex): log each change of these guest words (first 3000 changes)
	static std::vector<std::pair<uint32_t, uint32_t>> watches = [] {
		std::vector<std::pair<uint32_t, uint32_t>> v;
		if (const char *e = std::getenv("PF_WATCH")) {
			std::string s = e;
			for (size_t p = 0; p < s.size();) {
				size_t q = s.find(',', p);
				v.emplace_back(uint32_t(std::strtoul(s.substr(p, q == std::string::npos ? std::string::npos : q - p).c_str(), nullptr, 16)), 0xdeadbeefu);
				if (q == std::string::npos) break;
				p = q + 1;
			}
		}
		return v;
	}();
	static unsigned watch_lines = 0;
	static const uint64_t watch_from_ns = std::getenv("PF_WATCH_FROM") ? uint64_t(std::atof(std::getenv("PF_WATCH_FROM")) * 1e9) : 0; // PF_WATCH_FROM=<s>
	for (auto &wt : watches) {
		uint32_t v = 0;
		if (m_mem.read32(wt.first, v) && v != wt.second && watch_lines < 3000 && now_ns >= watch_from_ns) {
			watch_lines++;
			log("pf watch " + std::to_string(double(now_ns) / 1e9).substr(0, 8) + " s: " + hex(wt.first) + " = " + hex(v));
		}
		wt.second = v;
	}
	uint32_t base = 0, w = 0;
	if (!m_mem.read32(m_pf->pru_base, base) || !base) return;
	const uint32_t mb = base + PF_MAILBOX;
	if (!m_mem.read32(mb, w) || !(w & 0x80000000u) || (w & 0x40000000u)) return;
	const uint32_t len = std::min<uint32_t>(w & 0xffff, 0x140);
	if (w & 0x20000000u) {
		m_mem.write32(mb + PF_RX, 0x0100); // firmware 1.0
		if (m_pf_pru_commands < 4) log("pf pru: version asked (" + hex(w) + "), answered 1.0");
	} else {
		const uint8_t *tx = m_mem.host(mb + 4, len, false);
		uint8_t *rx = m_mem.host(mb + PF_RX, len);
		if (rx) std::memset(rx, 0, len);
		if (tx && rx && len) {
			if (len == 41 && tx[0] == 0x13) pf_node_packet(tx, rx, len);
			else pf_fram_transfer(tx, rx, len);
		}
		m_pf_pru_bytes += len;
	}
	m_pf_pru_commands++;
	m_mem.write32(mb, (w & ~0x80000000u) | 0x40000000u);
}

// The turning briefcase (manual motor 53, on the playfield MB board), as the program drives and
// reads it (AttractBriefcaseProc 0xd4a4, gameBCaseTestProc 0x2e480, position read 0x2d808):
// - position = (switch index 36 active ? 2 : 0) | (index 37 active ? 1 : 0)
// - it travels between two ends, 1 <-> 0 <-> 2 <-> 3 (a Gray code, one opto changes per step):
//   0x687a0(n) turns MOTOR n on, 0x687cc(n) off; "direction 1" is MOTOR 1 on / MOTOR 0 off and
//   moves it toward 1, MOTOR 0 alone toward 3; both on is the brake (the program's idle and
//   error state - seen as both MOTOR bits on at each error); reaching 1 while driving toward 1
//   for another target is "bad state left", 3 the other way "bad state right". RESET goes to 3
// - the program gives up ("motor ran too long with no state change") after 5000 passes of its
//   loop (some 9 s) without the position changing. A step's time is a guess: PF_BCASE_MS (700)
void cgc_devices::pf_briefcase(uint64_t now_ns)
{
	static const uint64_t STEP_NS = std::getenv("PF_BCASE_MS") ? uint64_t(std::atof(std::getenv("PF_BCASE_MS")) * 1e6) : 700000000ull;
	static const int order[4] = { 1, 0, 2, 3 }; // position along the travel, from the position 1 end
	const bool toward1 = (m_pf_out[15] >> 1) & 1, toward3 = m_pf_out[15] & 1; // MOTOR 1, MOTOR 0
	const uint64_t dt = m_pf_bcase_last_ns && now_ns > m_pf_bcase_last_ns ? now_ns - m_pf_bcase_last_ns : 0;
	m_pf_bcase_last_ns = now_ns;
	if (m_pf_bcase_quadrant < 0) m_pf_bcase_angle = 3 * 4096 + 2048; // at rest: position 3, RESET's
	if (toward1 != toward3) {
		const int64_t step = int64_t(dt) * 4096 / int64_t(STEP_NS);
		m_pf_bcase_angle = std::clamp<int64_t>(m_pf_bcase_angle + (toward3 ? step : -step), 0, 4 * 4096 - 1);
	}
	const int pos = order[m_pf_bcase_angle / 4096];
	if (pos != m_pf_bcase_quadrant) {
		if (m_pf_bcase_moves++ < 16)
			log("pf briefcase: position " + std::to_string(pos) + " at " + std::to_string(double(now_ns) / 1e9).substr(0, 7) + " s" +
				(toward1 != toward3 ? (toward1 ? " (MOTOR 1, toward 1)" : " (MOTOR 0, toward 3)") : ""));
		m_pf_bcase_quadrant = pos;
	}
	pf_set_switch(36, (pos & 2) != 0); // controller inputs 36/37 - closed (active) for the bit
	pf_set_switch(37, (pos & 1) != 0);
}

// The drop targets: a target's switch is closed while it is down (gameSingleDropTargetTestProc
// drops each at power-up and reports "switch is still off" otherwise). Reset coils raise them
// (open), the drop-down coils on PFLD lamp outputs (type 4 lamps, FUN_577b8) knock them down
void cgc_devices::pf_targets()
{
	struct link { int byte, bit; std::vector<int> switches; bool down; };
	static const link links[] = {
		{ 19, 2, { 61 }, false },          // SOL 2, coil 3 Inline B Reset
		{ 19, 3, { 62 }, false },          // SOL 3, coil 4 Inline C Reset
		{ 19, 4, { 63 }, false },          // SOL 4, coil 5 Inline T Reset
		{ 20, 5, { 11, 12, 13 }, false },  // SOL 13, coil 14 3 Bank Reset
		{ 20, 7, { 54 }, false },          // SOL 15, coil 16 Roll Sc Reset
		{ 9, 1, { 61 }, true },            // PFLD lamp 73, coil 54 Inline B Drop
		{ 9, 2, { 62 }, true },            // PFLD lamp 74, coil 55 Inline C Drop
		{ 9, 3, { 63 }, true },            // PFLD lamp 75, coil 56 Inline T Drop
		{ 11, 1, { 54 }, true },           // PFLD lamp 89, coil 57 Roll Sc Drop
	};
	for (const auto &l : links) {
		const bool on = (m_pf_out[l.byte] >> l.bit) & 1, was = (m_pf_target_seen[l.byte] >> l.bit) & 1;
		if (on && !was) for (int s : l.switches) pf_set_switch(unsigned(s), l.down);
	}
	std::memcpy(m_pf_target_seen, m_pf_out, sizeof(m_pf_target_seen));
}

// The trough's optos (indices 1-4, Trough 1 at the eject end) are closed when clear: a ball blocks
// its beam. The balls sit together from Trough 1 up (swTroughProc reports a gap as a switch error)
void cgc_devices::pf_trough_switches()
{
	for (int k = 1; k <= 4; k++) pf_set_switch(unsigned(k), k > m_pf_trough);
}

bool cgc_devices::pf_drain()
{
	if (m_pf_playfield <= 0 || m_pf_trough >= 4) return false;
	m_pf_playfield--;
	m_pf_ball_events.push_back({ m_pf_now_ns + 300000000ull, 6 }); // rolls down onto the stack
	return true;
}

bool cgc_devices::pf_plunge()
{
	for (const auto &e : m_pf_ball_events) if (e.what >= 3 && e.what <= 5) return false; // already leaving
	if (!m_pf_shooter) return false;
	m_pf_ball_events.push_back({ m_pf_now_ns + 10000000ull, 3 });
	m_pf_ball_events.push_back({ m_pf_now_ns + 150000000ull, 4 });
	m_pf_ball_events.push_back({ m_pf_now_ns + 180000000ull, 5 });
	return true;
}

// The ball path from the trough to the playfield: coil 12 (Ball Trough, SOL 11) kicks the ball on
// Trough 1 out - its opto clears, the stack rolls down a place, the ball reaches the shooter lane
// (Shooter, index 22, closed while it sits there); coil 11 (Ball Launch, SOL 10) fires it out of
// the lane over Shooter Upper (26). Times are rough guesses at the mechanics
void cgc_devices::pf_balls(uint64_t now_ns)
{
	if (!m_pf_balls_init) {
		// the trough as the power-on switches left it: the balls stacked from Trough 1 up
		m_pf_balls_init = true;
		m_pf_trough = 0;
		while (m_pf_trough < 4 && !pf_switch_index_closed(m_pf_trough + 1)) m_pf_trough++;
		m_pf_shooter = pf_switch_index_closed(22);
	}
	const uint8_t sol = m_pf_out[20]; // SOL 8-15
	const bool kick = (sol & 0x08) && !(m_pf_ball_sol & 0x08), launch = (sol & 0x04) && !(m_pf_ball_sol & 0x04);
	m_pf_ball_sol = sol;
	auto note = [&](const std::string &what) {
		if (m_pf_ball_log++ < 200)
			log("pf balls " + std::to_string(double(now_ns) / 1e9).substr(0, 8) + " s: " + what + " (trough " + std::to_string(m_pf_trough) +
				", shooter " + (m_pf_shooter ? "1" : "0") + ", playfield " + std::to_string(m_pf_playfield) + ")");
	};
	auto busy = [&](int lo, int hi) {
		for (const auto &e : m_pf_ball_events) if (e.what >= lo && e.what <= hi) return true;
		return false;
	};
	// a kick moves a ball only when one is on Trough 1 and the last kick's ball has left it; the
	// PWM inside one pulse shows as several on-edges, so a ball in flight absorbs them
	if (kick && m_pf_trough > 0 && !m_pf_shooter && !busy(0, 2)) {
		m_pf_ball_events.push_back({ now_ns + 15000000ull, 0 });
		m_pf_ball_events.push_back({ now_ns + 250000000ull, 1 });
		m_pf_ball_events.push_back({ now_ns + 500000000ull, 2 });
		note("coil 12 kicks a ball out of the trough");
	}
	if (launch && m_pf_shooter && !busy(3, 5)) {
		m_pf_ball_events.push_back({ now_ns + 10000000ull, 3 });
		m_pf_ball_events.push_back({ now_ns + 120000000ull, 4 });
		m_pf_ball_events.push_back({ now_ns + 150000000ull, 5 });
		note("coil 11 launches the ball");
	}
	for (size_t i = 0; i < m_pf_ball_events.size();) {
		const pf_ball_event e = m_pf_ball_events[i];
		if (e.at > now_ns) { i++; continue; }
		m_pf_ball_events.erase(m_pf_ball_events.begin() + long(i));
		switch (e.what) {
		case 0: pf_set_switch(1, true); break; // Trough 1 clear: the ball is on its way
		case 1: m_pf_trough--; pf_trough_switches(); note("the trough settles"); break;
		case 2: m_pf_shooter = true; pf_set_switch(22, true); note("ball in the shooter lane"); break;
		case 3: m_pf_shooter = false; pf_set_switch(22, false); break;
		case 4: pf_set_switch(26, true); break;
		case 5: pf_set_switch(26, false); m_pf_playfield++; note("ball over Shooter Upper, on the playfield"); break;
		case 6: m_pf_trough++; pf_trough_switches(); note("a drained ball joins the trough"); break;
		}
	}
}

// ---------------------------------------------------------------- switches and GPIO

bool cgc_devices::wants_mmio(const handle &h, uint64_t offset) const
{
	if (h.path == "/dev/mem" && m_title && m_title->wants_mmio(offset)) return true;
	return pf_wants_mmio(h, offset);
}

bool cgc_devices::mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value)
{
	if (m_title && m_title->mmio(addr, size, write, value)) return true;
	return pf_mmio(addr, size, write, value);
}

bool cgc_devices::pf_wants_mmio(const handle &h, uint64_t offset) const
{
	return h.path == "/dev/mem" && (offset == 0x44e07000 || offset == 0x4804c000 || offset == 0x481ac000 || offset == 0x481ae000);
}

// Switches by the program's own index (0-79, its state array; 1.02: at 0x456714): 0-63 are the
// controller board's inputs (bit i of its 8 bytes), 64-79 the cabinet matrix (bit i - 64). Names
// come from the program's table (pf_switch_name); the manual's numbers differ above 11 - the
// README has the whole map (e.g. Start is 64, the manual's 65; the briefcase lock 13-16 are 35-32)
void cgc_devices::pf_set_switch_index(int i, bool closed)
{
	if (i >= 0 && i < 64) pf_set_switch(unsigned(i), closed);
	else if (i >= 64 && i < 80) { if (closed) m_pf_cab |= uint16_t(1u << (i - 64)); else m_pf_cab &= uint16_t(~(1u << (i - 64))); }
}

bool cgc_devices::pf_switch_index_closed(int i) const
{
	if (i >= 0 && i < 64) return !((m_pf_switches[i >> 3] >> (i & 7)) & 1);
	if (i >= 64 && i < 80) return (m_pf_cab >> (i - 64)) & 1;
	return false;
}

std::string cgc_devices::pf_closed_switches() const
{
	std::string s;
	for (int i = 0; i < 80; i++) if (pf_switch_index_closed(i)) s += " " + std::to_string(i) + "(" + pf_switch_name(i) + ")";
	return s.empty() ? " none" : s;
}

std::string cgc_devices::pf_switch_name(int index) const
{
	auto &mem = const_cast<cgc_memory &>(m_mem);
	uint32_t p = 0;
	std::string s;
	if (index < 0 || index >= 80 || !mem.read32(m_pf->switch_names + 4 * uint32_t(index), p) || !p || !mem.read_string(p, s, 40)) return "";
	return s;
}

int cgc_devices::pf_switch_index_by_name(const std::string &name) const
{
	auto lower = [](std::string v) { for (auto &c : v) c = char(std::tolower(static_cast<unsigned char>(c))); return v; };
	const std::string want = lower(name);
	for (int i = 0; i < 80; i++) if (!want.empty() && lower(pf_switch_name(i)) == want) return i;
	return -1;
}

// The matrix's pins, from the program's own pin table (1.02: 0xbcef0; 8-byte entries {GPIO bank
// index, -, -, -, u32 mask}; the rows are entries 2 and 3, the columns' entry numbers are the words
// at +0xe0..+0xfc) and its GPIO bank pointers (1.02: 0xed51c + 4 * index)
bool cgc_devices::pf_resolve_matrix()
{
	if (m_pf_matrix_ok) return true;
	const uint32_t PINS = m_pf->matrix_pins, BANKS = m_pf->gpio_banks;
	auto pin_at = [&](uint32_t entry, pf_pin &out) {
		uint8_t idx = 0; uint32_t mask = 0, ptr = 0;
		if (!m_mem.read(entry, &idx, 1) || !m_mem.read32(entry + 4, mask) || !m_mem.read32(BANKS + 4 * idx, ptr) || !ptr) return false;
		for (size_t b = 0; b < m_pf_gpio.size(); b++) if (m_pf_gpio[b].addr == ptr) { out.bank = int(b); out.mask = mask; return true; }
		return false;
	};
	if (!pin_at(PINS + 2 * 8, m_pf_row[0]) || !pin_at(PINS + 3 * 8, m_pf_row[1])) return false;
	for (int c = 0; c < 8; c++) {
		uint32_t n = 0;
		if (!m_mem.read32(PINS + 0xe0 + 4 * c, n) || !pin_at(PINS + 8 * n, m_pf_col[c])) return false;
	}
	m_pf_matrix_ok = true;
	std::string s = "pf gpio: cabinet matrix rows";
	for (const auto &p : m_pf_row) s += " " + hex(m_pf_gpio[p.bank].phys) + "/" + hex(p.mask);
	s += ", columns";
	for (const auto &p : m_pf_col) s += " " + hex(m_pf_gpio[p.bank].phys) + "/" + hex(p.mask);
	log(s);
	return true;
}

// DATAIN: pulled up, except a column whose selected row has a closed switch on it. The program
// reads twice (0x5667c): first with row A low / B high (into its byte 1), then A high / B low
// (byte 0). The I/O screen shows the FIRST read as INPUTS bank 8 (switches 65-72): checked by
// closing switch 67, which must show at bank 8 bit 2 - so B high selects 65-72, A high 73-80
uint32_t cgc_devices::pf_gpio_datain(size_t bank)
{
	uint32_t v = 0xffffffffu;
	m_pf_matrix_reads++;
	if (!pf_resolve_matrix()) return v;
	const bool a_high = (m_pf_gpio[m_pf_row[0].bank].dataout & m_pf_row[0].mask) != 0;
	const bool b_high = (m_pf_gpio[m_pf_row[1].bank].dataout & m_pf_row[1].mask) != 0;
	for (int c = 0; c < 8; c++) {
		if (m_pf_col[c].bank != int(bank)) continue;
		const bool closed = (b_high && ((m_pf_cab >> c) & 1)) || (a_high && ((m_pf_cab >> (8 + c)) & 1));
		if (closed) v &= ~m_pf_col[c].mask;
	}
	return v;
}

bool cgc_devices::pf_mmio(uint32_t addr, uint32_t size, bool write, uint32_t &value)
{
	for (size_t i = 0; i < m_pf_gpio.size(); i++) {
		pf_gpio_bank &b = m_pf_gpio[i];
		if ((addr & ~0xfffu) != b.addr) continue;
		const uint32_t reg = addr & 0xfff;
		if (write) {
			if (size == 4 && reg == 0x194) b.dataout |= value;        // SETDATAOUT
			else if (size == 4 && reg == 0x190) b.dataout &= ~value;  // CLEARDATAOUT
			else if (size == 4 && reg == 0x13c) b.dataout = value;    // DATAOUT
			else std::memcpy(b.regs + reg, &value, std::min<uint32_t>(size, 4096 - reg));
			return true;
		}
		if (reg == 0x138 && size == 4) {
			value = pf_gpio_datain(i);
			if (first_time("gpio datain " + hex(b.phys) + " pc " + hex(pf_mmio_pc))) log("pf gpio: DATAIN of " + hex(b.phys) + " read at pc " + hex(pf_mmio_pc));
			return true;
		}
		if (reg == 0x13c && size == 4) { value = b.dataout; return true; }
		value = 0;
		std::memcpy(&value, b.regs + reg, std::min<uint32_t>(size, 4096 - reg));
		return true;
	}
	return false;
}

std::string cgc_devices::pf_summary() const
{
	char b[512];
	std::snprintf(b, sizeof(b), "pf: drm SETCRTC %llu, dumb buffers %zu, shown framebuffer %u; pru mailbox commands %llu (%llu bytes): controller packets %llu (%llu bad), "
		"output changes %llu, fram reads %llu writes %llu; spidev transfers %llu (%llu bytes); sound out %.1f s (48 kHz stereo 16-bit)\npf: outputs now %s",
		(unsigned long long)m_pf_setcrtc, m_pf_dumb.size(), m_pf_shown_fb, (unsigned long long)m_pf_pru_commands, (unsigned long long)m_pf_pru_bytes,
		(unsigned long long)m_pf_node_packets, (unsigned long long)m_pf_node_bad, (unsigned long long)m_pf_out_changes,
		(unsigned long long)m_pf_fram_reads, (unsigned long long)m_pf_fram_writes,
		(unsigned long long)m_pf_spi_transfers, (unsigned long long)m_pf_spi_bytes, double(m_pf_dsp_bytes) / (48000.0 * 4),
		bytes_hex(m_pf_out, 39, 39).c_str());
	// the program's own view (1.02: 0x72f50): per switch index i (0-79) a state byte at
	// switch_state + i and a type byte at switch_state + 2000 + i; active is state 1-2, or 2-3 for type 1
	std::string states, types, active;
	uint8_t st[80] = {}, ty[80] = {};
	auto &mem = const_cast<cgc_memory &>(m_mem);
	if (mem.read(m_pf->switch_state, st, 80) && mem.read(m_pf->switch_state + 2000, ty, 80))
		for (int i = 0; i < 80; i++) {
			states += char('0' + (st[i] % 10));
			types += char('0' + (ty[i] % 10));
			const unsigned v = ty[i] == 1 ? unsigned(st[i]) - 2 : unsigned(st[i]) - 1;
			if (v < 2) active += " " + std::to_string(i) + "(" + pf_switch_name(i) + ")";
		}
	// PF_DUMP=addr:len[,addr:len...] (hex): guest memory at the end of the run, 16 bytes a line
	std::string dump;
	if (const char *e = std::getenv("PF_DUMP")) {
		std::string s = e;
		for (size_t p = 0; p < s.size();) {
			size_t q = s.find(',', p);
			const std::string item = s.substr(p, q == std::string::npos ? std::string::npos : q - p);
			const size_t c = item.find(':');
			const uint32_t a = uint32_t(std::strtoul(item.substr(0, c).c_str(), nullptr, 16));
			const uint32_t n = c == std::string::npos ? 16 : uint32_t(std::strtoul(item.substr(c + 1).c_str(), nullptr, 16));
			for (uint32_t o = 0; o < n; o += 16) {
				uint8_t row[16] = {};
				const uint32_t k = std::min<uint32_t>(16, n - o);
				mem.read(a + o, row, k);
				dump += "\npf dump " + hex(a + o) + ": " + bytes_hex(row, k, 16);
			}
			if (q == std::string::npos) break;
			p = q + 1;
		}
	}
	// PF_PROCS=1: the program's cooperative procs (0x200 entries of 0x388 bytes; 1.02: at 0x466420; name at
	// +0, flags at +0x2c - 0x10 waiting frames, 0x40 waiting ms, 4 free - and the wait count at +0x50)
	if (std::getenv("PF_PROCS")) {
		for (uint32_t i = 0; i < 0x200; i++) {
			const uint32_t e = m_pf->procs + i * 0x388;
			char name[33] = {};
			uint32_t flags = 0, count = 0;
			if (!mem.read(e, name, 32) || !name[0] || !mem.read32(e + 0x2c, flags) || flags == 4) continue;
			mem.read32(e + 0x50, count);
			dump += "\npf proc " + std::to_string(i) + " " + name + " flags " + hex(flags) + " wait " + std::to_string(count);
		}
	}
	return std::string(b) + dump + "\npf: switches closed (program index):" + pf_closed_switches() + " (cabinet matrix reads " + std::to_string(m_pf_matrix_reads) + ")" +
		"\npf: program switch states (index 0-79) " + states + "\npf: program switch types  (index 0-79) " + types +
		"\npf: program sees active (index):" + (active.empty() ? std::string(" none") : active) +
		"\npf: program " + std::string(m_pf->version) + "; its coin door (state word + 0x28 = 1 when shut; 1.02: 0x23bd8 / 0x24f28, switch index 67): " + [&] { uint8_t d = 0; mem.read(m_pf->state + 0x28, &d, 1); return std::string(d ? "shut" : "OPEN"); }();
}
