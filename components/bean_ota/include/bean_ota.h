#pragma once
/*
 * Firmware updates over WiFi (FSD 13.3, V7). The craft keeps two app slots
 * (ota_0 / ota_1); an update is streamed into the inactive slot while the craft
 * sits unarmed on the ground, verified against the ECDSA P-256 key compiled in
 * (B31), and booted from after a reboot. The first boot of a new image runs a
 * sensor self-test; when it fails the bootloader rolls back to the other slot
 * (OTA-05, CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE).
 *
 * The one-shot confirm flag (B32 / OTA-07): after a successful update the craft
 * boots once with both auto-arm variants suppressed, until the first config save
 * confirms the new firmware. The flag lives in NVS and survives reboots.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "bean_ota_verify.h"

// The one-shot confirm flag. Pending means: this boot suppresses auto-arm until
// the next config save clears it. Also true when the flag cannot be read.
bool bean_ota_confirm_pending(void);
esp_err_t bean_ota_confirm_hold(void); // before an update, or after NVS was erased: no auto-arm until a config save
void bean_ota_confirm_clear(void); // on the first config save after the update

// A streaming upload session: [app image][OTA_SIG_LEN raw ECDSA P-256 signature]
typedef struct bean_ota_upload bean_ota_upload_t;

// Starts an upload into the inactive app slot. expected_total is the total upload
// size in bytes, or 0 when unknown. ESP_ERR_NOT_FOUND when there is no inactive
// slot, ESP_ERR_INVALID_SIZE when the size does not fit the slot or is too short.
esp_err_t bean_ota_upload_begin(bean_ota_upload_t **out, size_t expected_total);

// Feeds upload bytes. ESP_ERR_INVALID_ARG when the image header says this is not
// an ESP32-S3 app image (OTA-04), ESP_FAIL when the flash write failed.
esp_err_t bean_ota_upload_feed(bean_ota_upload_t *up, const uint8_t *data, size_t len);

// Verifies the signature and the image, marks the slot bootable and raises the
// confirm flag. ESP_OK, ESP_ERR_INVALID_SIZE (too short), ESP_ERR_INVALID_ARG
// (header or signature) or ESP_FAIL (image verification / boot partition).
esp_err_t bean_ota_upload_finish(bean_ota_upload_t *up);

// Ends a session and frees it, also after a finish. The start of an image that was
// not accepted is erased, so the bootloader can never fall back to it.
void bean_ota_upload_abort(bean_ota_upload_t *up);

// Boot self-test (OTA-05): when the running image has not been confirmed yet,
// confirm it when the sensors came up and the settings loaded, otherwise roll back
// to the other slot. Call it before anything that can restart the device: a restart
// of an unconfirmed image is a rollback too.
void bean_ota_boot_check(bool imu_ok, bool baro_ok, bool config_ok);
