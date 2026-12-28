// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - PinSound's pack config and folder ids. See cgc_pinsound.h

#include "cgc_pinsound.h"

#include <cstring>
#include <vector>

namespace {

// ---- SHA-256 (FIPS 180-4)

struct sha256
{
	uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
	uint8_t block[64] = {};
	uint64_t length = 0;

	static uint32_t rotr(uint32_t v, int n) { return (v >> n) | (v << (32 - n)); }
	void compress()
	{
		static const uint32_t K[64] = {
			0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
			0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
			0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
			0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
			0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
			0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
			0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
			0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2 };
		uint32_t w[64];
		for (int i = 0; i < 16; i++) w[i] = uint32_t(block[4 * i]) << 24 | uint32_t(block[4 * i + 1]) << 16 | uint32_t(block[4 * i + 2]) << 8 | block[4 * i + 3];
		for (int i = 16; i < 64; i++) {
			const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
			const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
			w[i] = w[i - 16] + s0 + w[i - 7] + s1;
		}
		uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
		for (int i = 0; i < 64; i++) {
			const uint32_t t1 = hh + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i];
			const uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
			hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
		}
		h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
	}
	void update(const uint8_t *p, size_t n)
	{
		for (size_t i = 0; i < n; i++) {
			block[length++ % 64] = p[i];
			if (length % 64 == 0) compress();
		}
	}
	void final(uint8_t out[32])
	{
		const uint64_t bits = length * 8;
		const uint8_t one = 0x80, zero = 0;
		update(&one, 1);
		while (length % 64 != 56) update(&zero, 1);
		uint8_t tail[8];
		for (int i = 0; i < 8; i++) tail[i] = uint8_t(bits >> (56 - 8 * i));
		update(tail, 8);
		for (int i = 0; i < 8; i++) for (int k = 0; k < 4; k++) out[4 * i + k] = uint8_t(h[i] >> (24 - 8 * k));
	}
};

void sha256_of(const uint8_t *a, size_t an, const uint8_t *b, size_t bn, uint8_t out[32])
{
	sha256 s;
	s.update(a, an);
	if (b) s.update(b, bn);
	s.final(out);
}

// ---- XSalsa20 (the stream under libsodium's secretbox)

uint32_t rotl(uint32_t v, int n) { return (v << n) | (v >> (32 - n)); }
uint32_t le32(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }

void salsa_rounds(uint32_t x[16])
{
	auto qr = [&](int a, int b, int c, int d) {
		x[b] ^= rotl(x[a] + x[d], 7);
		x[c] ^= rotl(x[b] + x[a], 9);
		x[d] ^= rotl(x[c] + x[b], 13);
		x[a] ^= rotl(x[d] + x[c], 18);
	};
	for (int i = 0; i < 10; i++) {
		qr(0, 4, 8, 12); qr(5, 9, 13, 1); qr(10, 14, 2, 6); qr(15, 3, 7, 11);
		qr(0, 1, 2, 3); qr(5, 6, 7, 4); qr(10, 11, 8, 9); qr(15, 12, 13, 14);
	}
}

const uint32_t SIGMA[4] = { 0x61707865, 0x3320646e, 0x79622d32, 0x6b206574 }; // "expand 32-byte k"

// The daemon's own keys, from a file of the user's (cgc_pinsound_keys): this source has none
struct { uint8_t config[32], nonce[24], ids[32]; bool have; } s_keys;

} // namespace

bool cgc_pinsound_keys(const uint8_t *file, size_t size)
{
	s_keys.have = file && size == PINSOUND_KEYS;
	if (!s_keys.have) return false;
	std::memcpy(s_keys.config, file, 32);
	std::memcpy(s_keys.nonce, file + 32, 24);
	std::memcpy(s_keys.ids, file + 56, 32);
	return true;
}

std::string cgc_pinsound_config(const uint8_t *box, size_t size)
{
	// [16-byte tag][body]: the body under the stream from its 32nd byte on (the first 32 key the tag,
	// which is not checked here: what comes out has to read as the config's text)
	if (!s_keys.have || !box || size < 17 || size > (1u << 20)) return std::string();
	const uint8_t *const key = s_keys.config, *const nonce = s_keys.nonce;
	uint32_t x[16] = { SIGMA[0], le32(key), le32(key + 4), le32(key + 8), le32(key + 12), SIGMA[1], le32(nonce), le32(nonce + 4),
		le32(nonce + 8), le32(nonce + 12), SIGMA[2], le32(key + 16), le32(key + 20), le32(key + 24), le32(key + 28), SIGMA[3] };
	salsa_rounds(x); // HSalsa20: the subkey
	const uint32_t sub[8] = { x[0], x[5], x[10], x[15], x[6], x[7], x[8], x[9] };
	const size_t n = size - 16;
	std::string text(n, '\0');
	uint64_t counter = 0;
	for (size_t at = 0; at < 32 + n; counter++) {
		const uint32_t in[16] = { SIGMA[0], sub[0], sub[1], sub[2], sub[3], SIGMA[1], le32(nonce + 16), le32(nonce + 20),
			uint32_t(counter), uint32_t(counter >> 32), SIGMA[2], sub[4], sub[5], sub[6], sub[7], SIGMA[3] };
		uint32_t s[16];
		std::memcpy(s, in, sizeof(s));
		salsa_rounds(s);
		for (int i = 0; i < 64; i++, at++) {
			if (at < 32 || at >= 32 + n) continue;
			const uint8_t k = uint8_t((s[i / 4] + in[i / 4]) >> (8 * (i % 4)));
			text[at - 32] = char(box[16 + at - 32] ^ k);
		}
	}
	while (!text.empty() && text.back() == '\0') text.pop_back();
	if (text.find('|') == std::string::npos) return std::string();
	for (unsigned char c : text) if (c < 0x20 || c > 0x7e) return std::string();
	return text;
}

cgc_pinsound_ids::cgc_pinsound_ids(const std::string &checksum, int version)
{
	if (!s_keys.have || checksum.empty() || version > 3) return;
	std::vector<uint8_t> key(s_keys.ids, s_keys.ids + 32);
	if (version > 1) key[0] = uint8_t(key[0] + version);
	key.insert(key.end(), checksum.begin(), checksum.end());
	// 48 bytes of state: half the key's hash, then the hash of that hash and the key
	uint8_t state[48], d[32];
	sha256_of(key.data(), key.size(), nullptr, 0, d);
	std::memcpy(state, d, 16);
	sha256_of(d, 32, key.data(), key.size(), state + 16);
	// each draw: the state's hash, its first word; the state moves on by its last byte, the hash
	// folded in at that byte's low four bits
	auto draw = [&]() {
		sha256_of(state, 48, nullptr, 0, d);
		const uint8_t c = state[47];
		state[47] = uint8_t(c + 1);
		for (int i = 0; i < 32; i++) state[(c & 15) + i] ^= d[i];
		return uint32_t(d[0]) << 24 | uint32_t(d[1]) << 16 | uint32_t(d[2]) << 8 | d[3];
	};
	m_a = uint16_t(draw());
	m_b = uint16_t(draw());
	for (auto &t : m_t1) t = uint8_t(draw());
	for (auto &t : m_t2) t = uint8_t(draw());
	m_keyed = true;
}

namespace {
// the round function: 16 bits through the two tables, the round's number in every index
uint16_t round16(const uint8_t *t1, const uint8_t *t2, unsigned r, uint16_t x)
{
	const uint8_t a = uint8_t(x), b = uint8_t(x >> 8);
	const uint8_t v1 = t1[uint8_t(r ^ a ^ t2[b])];
	const uint8_t v3 = uint8_t(t1[uint8_t(r ^ b ^ t2[uint8_t(r ^ a)])] + v1);
	const uint8_t b2 = uint8_t(t1[uint8_t(r ^ v1 ^ t2[v3])] - b);
	const uint8_t high = uint8_t(v3 ^ t1[uint8_t(b2 ^ t2[v1])]);
	const uint8_t low = uint8_t(v1 ^ t1[uint8_t(uint8_t(t1[uint8_t(r ^ v3 ^ t2[b2])] + b2) ^ t2[v3])]);
	return uint16_t(high << 8 | low);
}
}

uint32_t cgc_pinsound_ids::encode(uint32_t v) const
{
	if (!m_keyed) return v;
	uint16_t hi = uint16_t((v >> 16) + m_a), lo = uint16_t(v + m_b);
	for (unsigned r = 0; r < 12; r++) {
		const uint16_t s = round16(m_t2, m_t1, r, hi);
		lo = uint16_t(s + lo);
		hi = uint16_t(hi - round16(m_t1, m_t2, r, lo));
	}
	return uint32_t(hi) << 16 | lo;
}

uint32_t cgc_pinsound_ids::decode(uint32_t v) const
{
	if (!m_keyed) return v;
	uint16_t hi = uint16_t(v >> 16), lo = uint16_t(v);
	for (unsigned r = 12; r-- > 0; ) {
		hi = uint16_t(hi + round16(m_t1, m_t2, r, lo));
		lo = uint16_t(lo - round16(m_t2, m_t1, r, hi));
	}
	return uint32_t(uint16_t(hi - m_a)) << 16 | uint16_t(lo - m_b);
}
