// license:BSD-3-Clause

// PinMAME Spike 2 subsystem - SHA-256 and AES-192-OFB. See spike2_crypto.h

#include "spike2_crypto.h"

#include <cstring>
#include <vector>

namespace spike2_crypto {

namespace {

inline uint32_t ror(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

const uint32_t K256[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
	0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
	0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
	0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
	0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
	0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
	0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
	0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

void sha256_block(uint32_t h[8], const uint8_t *p)
{
	uint32_t w[64];
	for (int i = 0; i < 16; i++) w[i] = (uint32_t(p[4 * i]) << 24) | (uint32_t(p[4 * i + 1]) << 16) | (uint32_t(p[4 * i + 2]) << 8) | p[4 * i + 3];
	for (int i = 16; i < 64; i++) {
		const uint32_t s0 = ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ (w[i - 15] >> 3);
		const uint32_t s1 = ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}
	uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], k = h[7];
	for (int i = 0; i < 64; i++) {
		const uint32_t t1 = k + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + K256[i] + w[i];
		const uint32_t t2 = (ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
		k = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
	}
	h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += k;
}

// AES
uint8_t xtime(uint8_t x) { return uint8_t((x << 1) ^ ((x & 0x80) ? 0x1b : 0)); }

struct sbox_table
{
	uint8_t s[256];
	sbox_table()
	{
		// the S-box from the multiplicative inverse in GF(2^8) and the affine map
		uint8_t p = 1, q = 1;
		do {
			p = uint8_t(p ^ (p << 1) ^ ((p & 0x80) ? 0x1b : 0));   // p *= 3
			q ^= uint8_t(q << 1); q ^= uint8_t(q << 2); q ^= uint8_t(q << 4); // q /= 3
			if (q & 0x80) q ^= 0x09;
			const uint8_t x = uint8_t(q ^ (q << 1 | q >> 7) ^ (q << 2 | q >> 6) ^ (q << 3 | q >> 5) ^ (q << 4 | q >> 4));
			s[p] = uint8_t(x ^ 0x63);
		} while (p != 1);
		s[0] = 0x63;
	}
};
const sbox_table SBOX;

void expand_key192(const uint8_t key[24], uint8_t rk[208])
{
	std::memcpy(rk, key, 24);
	uint8_t rcon = 1;
	for (int i = 6; i < 52; i++) {
		uint8_t t[4] = { rk[4 * (i - 1)], rk[4 * (i - 1) + 1], rk[4 * (i - 1) + 2], rk[4 * (i - 1) + 3] };
		if (i % 6 == 0) {
			const uint8_t u = t[0];
			t[0] = uint8_t(SBOX.s[t[1]] ^ rcon); t[1] = SBOX.s[t[2]]; t[2] = SBOX.s[t[3]]; t[3] = SBOX.s[u];
			rcon = xtime(rcon);
		}
		for (int j = 0; j < 4; j++) rk[4 * i + j] = uint8_t(rk[4 * (i - 6) + j] ^ t[j]);
	}
}

void encrypt_block(const uint8_t rk[208], const uint8_t in[16], uint8_t out[16])
{
	uint8_t s[16];
	for (int i = 0; i < 16; i++) s[i] = uint8_t(in[i] ^ rk[i]);
	for (int round = 1; round <= 12; round++) {
		uint8_t t[16];
		for (int i = 0; i < 16; i++) t[i] = SBOX.s[s[(i + 4 * (i % 4)) % 16]]; // SubBytes + ShiftRows
		if (round < 12) {
			for (int c = 0; c < 4; c++) { // MixColumns
				uint8_t *col = t + 4 * c;
				const uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3], all = uint8_t(a0 ^ a1 ^ a2 ^ a3);
				col[0] = uint8_t(a0 ^ all ^ xtime(uint8_t(a0 ^ a1)));
				col[1] = uint8_t(a1 ^ all ^ xtime(uint8_t(a1 ^ a2)));
				col[2] = uint8_t(a2 ^ all ^ xtime(uint8_t(a2 ^ a3)));
				col[3] = uint8_t(a3 ^ all ^ xtime(uint8_t(a3 ^ a0)));
			}
		}
		for (int i = 0; i < 16; i++) s[i] = uint8_t(t[i] ^ rk[16 * round + i]);
	}
	std::memcpy(out, s, 16);
}

} // anonymous namespace

void sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
	uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
	size_t done = 0;
	for (; len - done >= 64; done += 64) sha256_block(h, data + done);
	uint8_t tail[128] = {};
	const size_t rest = len - done;
	std::memcpy(tail, data + done, rest);
	tail[rest] = 0x80;
	const size_t blocks = rest + 9 > 64 ? 2 : 1;
	const uint64_t bits = uint64_t(len) * 8;
	for (int i = 0; i < 8; i++) tail[blocks * 64 - 1 - i] = uint8_t(bits >> (8 * i));
	for (size_t b = 0; b < blocks; b++) sha256_block(h, tail + 64 * b);
	for (int i = 0; i < 8; i++) { out[4 * i] = uint8_t(h[i] >> 24); out[4 * i + 1] = uint8_t(h[i] >> 16); out[4 * i + 2] = uint8_t(h[i] >> 8); out[4 * i + 3] = uint8_t(h[i]); }
}

void aes192_ofb(const uint8_t key[24], const uint8_t iv[16], const uint8_t *in, uint8_t *out, size_t len)
{
	uint8_t rk[208];
	expand_key192(key, rk);
	uint8_t stream[16];
	std::memcpy(stream, iv, 16);
	for (size_t at = 0; at < len; at += 16) {
		encrypt_block(rk, stream, stream);
		for (size_t i = 0; i < 16 && at + i < len; i++) out[at + i] = uint8_t(in[at + i] ^ stream[i]);
	}
}

} // namespace spike2_crypto
