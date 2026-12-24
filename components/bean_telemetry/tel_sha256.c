// tel_sha256.c — SHA-256 (FIPS 180-4), pure, see tel_sha256.h.
//
// Written the slow, obvious way on purpose: one block transform, no tables beyond the
// round constants, no platform code. The same file compiles on the device, on the dongle
// and on the PC (tests/host/test_telemetry.py with the NIST vectors), so all three derive
// the same ESP-NOW LMK from the same telemetry.key.

#include "tel_sha256.h"
#include <string.h>

static const uint32_t K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

static const uint32_t H0[8] = {
    0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
};

typedef struct
{
    uint32_t h[8];
    uint8_t block[64];
    size_t fill; // bytes held in block
    uint64_t total; // bytes fed so far, for the length padding
} sha256_ctx_t;

static uint32_t right(uint32_t x, int n)
{
    return (x >> n) | (x << (32 - n));
}

// One 64-byte block, FIPS 180-4 section 6.2.2
static void transform(sha256_ctx_t *c, const uint8_t p[64])
{
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) | ((uint32_t)p[4 * i + 2] << 8) |
               (uint32_t)p[4 * i + 3];
    for (int i = 16; i < 64; i++)
    {
        uint32_t s0 = right(w[i - 15], 7) ^ right(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = right(w[i - 2], 17) ^ right(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i]        = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = c->h[0], b = c->h[1], f = c->h[2], g = c->h[3];
    uint32_t e = c->h[4], h = c->h[5], i = c->h[6], j = c->h[7];
    for (int n = 0; n < 64; n++)
    {
        uint32_t S1  = right(e, 6) ^ right(e, 11) ^ right(e, 25);
        uint32_t ch  = (e & h) ^ ((~e) & i);
        uint32_t t1  = j + S1 + ch + K[n] + w[n];
        uint32_t S0  = right(a, 2) ^ right(a, 13) ^ right(a, 22);
        uint32_t maj = (a & b) ^ (a & f) ^ (b & f);
        uint32_t t2  = S0 + maj;
        j            = i;
        i            = h;
        h            = e;
        e            = g + t1;
        g            = f;
        f            = b;
        b            = a;
        a            = t1 + t2;
    }
    c->h[0] += a;
    c->h[1] += b;
    c->h[2] += f;
    c->h[3] += g;
    c->h[4] += e;
    c->h[5] += h;
    c->h[6] += i;
    c->h[7] += j;
}

static void sha_init(sha256_ctx_t *c)
{
    memcpy(c->h, H0, sizeof(H0));
    c->fill  = 0;
    c->total = 0;
}

static void sha_update(sha256_ctx_t *c, const uint8_t *data, size_t len)
{
    c->total += len;
    while (len > 0)
    {
        size_t n = 64 - c->fill;
        if (n > len)
            n = len;
        memcpy(c->block + c->fill, data, n);
        c->fill += n;
        data += n;
        len -= n;
        if (c->fill == 64)
        {
            transform(c, c->block);
            c->fill = 0;
        }
    }
}

// Appends 0x80, zeros to 56 mod 64, then the 64-bit big-endian bit length, and digests.
// The partial block (c->block[0..fill-1]) goes into the buffer first: hashing only the
// padding would drop the message bytes of the last, incomplete block.
static void sha_finish(sha256_ctx_t *c, uint8_t out[TEL_SHA256_LEN])
{
    uint8_t buf[128];
    size_t n = c->fill;
    memcpy(buf, c->block, n);
    buf[n++] = 0x80;
    while (n % 64 != 56)
        buf[n++] = 0x00;
    uint64_t bits = c->total << 3;
    for (int i = 7; i >= 0; i--)
        buf[n++] = (uint8_t)(bits >> (8 * i));
    for (size_t at = 0; at < n; at += 64)
        transform(c, buf + at);
    for (int i = 0; i < 8; i++)
    {
        out[4 * i]     = (uint8_t)(c->h[i] >> 24);
        out[4 * i + 1] = (uint8_t)(c->h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(c->h[i] >> 8);
        out[4 * i + 3] = (uint8_t)c->h[i];
    }
}

void tel_sha256(const uint8_t *data, size_t len, uint8_t out[TEL_SHA256_LEN])
{
    sha256_ctx_t c;
    sha_init(&c);
    if (len > 0 && data != NULL)
        sha_update(&c, data, len);
    sha_finish(&c, out);
}