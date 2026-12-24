#pragma once
//
// tel_sha256.h — SHA-256 (FIPS 180-4), pure, for the telemetry key (FSD 13.2, TEL-08).
//
// ESP-IDF 6.0.1 does not expose a public SHA-256 header (its mbedtls component wraps
// TF-PSA-Crypto and keeps the legacy headers private), so the component carries its own
// small implementation. The dongle firmware uses this same file, so the device and the
// dongle derive the same ESP-NOW LMK from the same telemetry.key text:
//
//     LMK = SHA-256(key)[0:16]
//
// tests/host/test_telemetry.py checks the NIST vectors on the PC.

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define TEL_SHA256_LEN 32

    // SHA-256 of len bytes, written to out (32 bytes). data may be NULL only when len is 0.
    void tel_sha256(const uint8_t *data, size_t len, uint8_t out[TEL_SHA256_LEN]);

#ifdef __cplusplus
}
#endif