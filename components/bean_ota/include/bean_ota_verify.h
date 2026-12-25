#pragma once
/*
 * Pure firmware-update verification (FSD 13.3, V7 / B31). No ESP-IDF in this
 * file: the same code runs on the device (bean_ota.c) and in the PC tests
 * (tests/host/test_ota.py), so the upload split and the signature encoding are
 * tested against real signatures made by tools/sign_ota.py.
 *
 * The upload format is [app image][64-byte ECDSA P-256 signature, raw r||s].
 * The signature is the fixed 64-byte tail of the upload, so the image is
 * everything except the last OTA_SIG_LEN bytes. bean_ota_split_* keeps a rolling
 * window of the last 64 bytes and hands the image bytes out in order, without
 * ever holding the whole image in memory.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OTA_SIG_LEN            64     /* raw ECDSA P-256 signature: r (32) || s (32) */
#define OTA_IMG_MAGIC          0xE9   /* esp_image_header_t.magic, at offset 0 */
#define OTA_CHIP_ID_ESP32S3    0x0009 /* esp_chip_id_t, 2 bytes little endian at offset 12 */

#define OTA_OK                0
#define OTA_ERR_SHORT        (-1)  /* the upload ended before the 64 signature bytes */
#define OTA_ERR_HEADER       (-2)  /* the image header is not an ESP32-S3 app image */

/* Splits an upload stream into the image bytes (handed to commit in order) and
 * the trailing 64-byte signature. */
typedef struct
{
    uint8_t tail[OTA_SIG_LEN]; /* rolling window: the last OTA_SIG_LEN bytes seen */
    size_t tail_len;
    uint8_t head[16];          /* the first bytes of the stream, for the header check */
    size_t head_len;
    bool head_checked;
    uint64_t total;
    bool failed;
    int err;
    int (*commit)(const uint8_t *data, size_t len, void *arg); /* image bytes, in order */
    void *arg;
} bean_ota_split_t;

void bean_ota_split_init(bean_ota_split_t *s, int (*commit)(const uint8_t *data, size_t len, void *arg), void *arg);

/* Feeds upload bytes. Returns OTA_OK, or the first error, which stays sticky:
 * after a failure every later feed returns the same error. */
int bean_ota_split_feed(bean_ota_split_t *s, const uint8_t *data, size_t len);

/* Ends the upload. Returns OTA_OK when the upload held at least OTA_SIG_LEN bytes
 * and the header passed; on success *sig points at the 64 signature bytes (valid
 * until the next feed). OTA_ERR_SHORT when the upload was too short, OTA_ERR_HEADER
 * when the header check failed, or the error the commit callback returned. */
int bean_ota_split_finish(bean_ota_split_t *s, const uint8_t **sig);

/* The esp_image_header_t checks (OTA-04): magic byte at offset 0 and the chip
 * id (esp_chip_id_t, 2 bytes) at offset 12 must say ESP32-S3. */
bool bean_ota_header_ok(const uint8_t *head, size_t len);

/* Raw r||s (each 32 bytes, big endian) -> DER SEQUENCE { INTEGER r, INTEGER s },
 * the form mbedtls_pk_verify wants. Canonical DER: leading zero bytes dropped,
 * a 0x00 prefix added when the high bit is set. Returns 0 and sets *der_len, or
 * -1 when der_cap is too small (the result needs at most 72 bytes). */
int bean_ota_rs_to_der(const uint8_t rs[OTA_SIG_LEN], uint8_t *der, size_t der_cap, size_t *der_len);