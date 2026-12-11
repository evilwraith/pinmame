// license:BSD-3-Clause

// PinMAME Spike 2 subsystem - the two ciphers the CPU board's factory provisioning needs: SHA-256
// and AES-192 in OFB mode (FIPS 180-4, FIPS 197, SP 800-38A). See spike2_devices.cpp,
// provision_factory_config()

#pragma once

#include <cstddef>
#include <cstdint>

namespace spike2_crypto {

void sha256(const uint8_t *data, size_t len, uint8_t out[32]);
// OFB: the same call encrypts and decrypts
void aes192_ofb(const uint8_t key[24], const uint8_t iv[16], const uint8_t *in, uint8_t *out, size_t len);

} // namespace spike2_crypto
