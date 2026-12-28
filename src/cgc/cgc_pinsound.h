// license:BSD-3-Clause

// PinMAME Chicago Gaming subsystem - two things PinSound's daemon (playPinSound, on FunHouse 2.0's
// Raspberry Pi) does to a sound pack before it can play it, read out of the daemon itself:
//
// - a pack's config.pinsound is libsodium's secretbox (XSalsa20-Poly1305) under one key and nonce
//   of the daemon's: its text names the pack (pspack_id), its engine, the gains, the limits, the
//   ducking, and the "checksum" its ids are keyed with;
// - a member's folder id (the manifest's `addr`) is the instruction that plays it - a cue number for
//   the kit's own game, a Williams sound command for the classic one - through a 32-bit block
//   cipher keyed with that checksum: twelve rounds over two 16-bit halves, two 256-byte tables and
//   two whitening words drawn from SHA-256 of the key. An addr below 0x10000 is the instruction
//   itself; so is every addr of a pack with no checksum, or a checksum_version above 3.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

// The daemon's keys are not in this source. They come from a file the user has, PINSOUND_KEYS bytes: the
// config's key (32), its nonce (24), the head of every ids key (32). False when it is not one; without
// it no config opens and an addr is taken as it stands.
constexpr size_t PINSOUND_KEYS = 88;
bool cgc_pinsound_keys(const uint8_t *file, size_t size);

// The text of a config.pinsound (its bytes as the pack holds them, the pack's own XOR undone):
// "key value|key value|...". Empty when the bytes are not one.
std::string cgc_pinsound_config(const uint8_t *box, size_t size);

class cgc_pinsound_ids
{
public:
	cgc_pinsound_ids() = default; // no checksum: an addr is its instruction
	cgc_pinsound_ids(const std::string &checksum, int version);
	uint32_t encode(uint32_t instruction) const;
	uint32_t decode(uint32_t id) const;
	// A member's addr as the daemon reads it
	uint32_t instruction(uint32_t addr) const { return addr < 0x10000 || !m_keyed ? addr : decode(addr); }

private:
	bool m_keyed = false;
	uint16_t m_a = 0, m_b = 0;
	uint8_t m_t1[256] = {}, m_t2[256] = {};
};
