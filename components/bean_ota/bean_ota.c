#include "bean_ota.h"
#include "ota_public_key.h"
#include "esp_ota_ops.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/md.h"
#include "mbedtls/pk.h"
#include "nvs_flash.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "BEAN_OTA";

// ---- the one-shot confirm flag (B32 / OTA-07) --------------------------------------------
// NVS, namespace "bean_ota", key "confirm". Absent means false: a craft that was
// never updated runs its auto-arm settings as configured.

static void nvs_flag_set(bool pending)
{
    nvs_handle_t h;
    if (nvs_open("bean_ota", NVS_READWRITE, &h) != ESP_OK)
    {
        ESP_LOGE(TAG, "confirm flag: NVS unavailable");
        return;
    }
    nvs_set_u8(h, "confirm", pending ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

bool bean_ota_confirm_pending(void)
{
    nvs_handle_t h;
    if (nvs_open("bean_ota", NVS_READONLY, &h) != ESP_OK)
        return false;
    uint8_t pending = 0;
    esp_err_t err = nvs_get_u8(h, "confirm", &pending);
    nvs_close(h);
    return err == ESP_OK && pending != 0;
}

void bean_ota_confirm_hold(void)
{
    nvs_flag_set(true);
    ESP_LOGI(TAG, "update confirmed pending: auto-arm stays off until the next config save");
}

void bean_ota_confirm_clear(void)
{
    if (!bean_ota_confirm_pending())
        return;
    nvs_flag_set(false);
    ESP_LOGI(TAG, "config saved: the new firmware is confirmed, auto-arm follows the settings");
}

// ---- the upload session -------------------------------------------------------------------

struct bean_ota_upload
{
    bean_ota_split_t split;
    esp_ota_handle_t ota;
    const esp_partition_t *target;
    mbedtls_md_context_t md; // SHA-256 over the image bytes the signature covers (IDF 6: no sha256.h, use md.h)
    bool md_ready;            // the md context above was set up, so abort must free it
    size_t image_bytes;       // committed image bytes, for the log
};

// The split hands the image bytes out in order: they go straight to the inactive
// slot and into the SHA-256 of the message the signature covers.
static int ota_commit_cb(const uint8_t *data, size_t len, void *arg)
{
    struct bean_ota_upload *up = arg;
    if (esp_ota_write(up->ota, data, len) != ESP_OK)
        return ESP_FAIL;
    if (mbedtls_md_update(&up->md, data, len) != 0)
    {
        ESP_LOGE(TAG, "SHA-256 update failed mid-upload");
        return ESP_FAIL;
    }
    up->image_bytes += len;
    return 0;
}

esp_err_t bean_ota_upload_begin(bean_ota_upload_t **out, size_t expected_total)
{
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (target == NULL)
    {
        ESP_LOGE(TAG, "no inactive firmware slot");
        return ESP_ERR_NOT_FOUND;
    }
    if (expected_total != 0 && (expected_total <= OTA_SIG_LEN || expected_total - OTA_SIG_LEN > target->size))
    {
        ESP_LOGE(TAG, "update of %u bytes does not fit the %s slot (%u bytes)",
                 (unsigned)expected_total, target->label, (unsigned)target->size);
        return ESP_ERR_INVALID_SIZE;
    }

    struct bean_ota_upload *up = calloc(1, sizeof(*up));
    if (up == NULL)
        return ESP_ERR_NO_MEM;
    up->target = target;
    const mbedtls_md_info_t *md_info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    // Mbed TLS 4.0 (IDF 6) requires mbedtls_md_init() before mbedtls_md_setup();
    // skipping it leaves the context half-initialized and the digest nondeterministic.
    if (md_info == NULL)
    {
        ESP_LOGE(TAG, "SHA-256 is not available in this build");
        free(up);
        return ESP_ERR_NOT_SUPPORTED;
    }
    mbedtls_md_init(&up->md);
    if (mbedtls_md_setup(&up->md, md_info, 0) != 0)
    {
        ESP_LOGE(TAG, "SHA-256 setup failed in this build");
        free(up);
        return ESP_ERR_NOT_SUPPORTED;
    }
    // Mbed TLS 4.0 (IDF 6): mbedtls_md_setup() only binds the algorithm; the digest
    // operation itself is started by mbedtls_md_starts(). Without it every
    // mbedtls_md_update() fails on the inactive PSA operation and the digest buffer
    // is never written, so the signature check would run on stack garbage.
    if (mbedtls_md_starts(&up->md) != 0)
    {
        ESP_LOGE(TAG, "SHA-256 could not be started");
        mbedtls_md_free(&up->md);
        free(up);
        return ESP_ERR_NOT_SUPPORTED;
    }
    up->md_ready = true;

    esp_err_t err = esp_ota_begin(target, expected_total ? expected_total - OTA_SIG_LEN : OTA_SIZE_UNKNOWN, &up->ota);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_begin on %s failed: %s", target->label, esp_err_to_name(err));
        free(up);
        return err;
    }
    bean_ota_split_init(&up->split, ota_commit_cb, up);
    ESP_LOGI(TAG, "update starts into %s (%u bytes), %u byte image expected",
             target->label, (unsigned)target->size, (unsigned)(expected_total ? expected_total - OTA_SIG_LEN : 0));
    *out = up;
    return ESP_OK;
}

esp_err_t bean_ota_upload_feed(bean_ota_upload_t *up, const uint8_t *data, size_t len)
{
    int rc = bean_ota_split_feed(&up->split, data, len);
    if (rc == OTA_OK)
        return ESP_OK;
    if (rc == OTA_ERR_HEADER)
    {
        ESP_LOGE(TAG, "the uploaded image is not an ESP32-S3 app image");
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_FAIL;
}

esp_err_t bean_ota_upload_finish(bean_ota_upload_t *up)
{
    const uint8_t *sig;
    int rc = bean_ota_split_finish(&up->split, &sig);
    if (rc == OTA_ERR_SHORT)
    {
        ESP_LOGE(TAG, "the upload ended before the signature: too short");
        return ESP_ERR_INVALID_SIZE;
    }
    if (rc != OTA_OK)
    {
        return ESP_ERR_INVALID_ARG; // the header check failed; feed already logged it
    }

    uint8_t hash[32];
    uint8_t der[80];
    size_t der_len;
    if (mbedtls_md_finish(&up->md, hash) != 0)
    {
        ESP_LOGE(TAG, "SHA-256 finish failed");
        mbedtls_md_free(&up->md);
        up->md_ready = false;
        return ESP_ERR_INVALID_ARG;
    }
    mbedtls_md_free(&up->md);
    up->md_ready = false;
    if (bean_ota_rs_to_der(sig, der, sizeof(der), &der_len) != 0)
    {
        ESP_LOGE(TAG, "signature encoding failed");
        return ESP_ERR_INVALID_ARG;
    }

    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    // err starts as ESP_OK: only a failed parse or a failed verify sets it. (The
    // committed version initialised it to ESP_FAIL and only ever assigned it on
    // failure paths, so a successful signature verification returned ESP_FAIL.)
    esp_err_t err = ESP_OK;
    if (mbedtls_pk_parse_public_key(&pk, OTA_PUBLIC_KEY_DER, sizeof(OTA_PUBLIC_KEY_DER)) != 0)
    {
        ESP_LOGE(TAG, "the built-in public key does not parse");
        err = ESP_FAIL;
    }
    else if (mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, sizeof(hash), der, der_len) != 0)
    {
        ESP_LOGE(TAG, "the signature does not match the firmware key");
        err = ESP_ERR_INVALID_ARG;
    }
    mbedtls_pk_free(&pk);
    if (err != ESP_OK)
        return err;

    if (esp_ota_end(up->ota) != ESP_OK)
    {
        ESP_LOGE(TAG, "the image did not pass its own verification");
        return ESP_FAIL;
    }
    if (esp_ota_set_boot_partition(up->target) != ESP_OK)
    {
        ESP_LOGE(TAG, "the new image could not be marked bootable");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "update accepted: %u image bytes in %s, booting it after the reboot",
             (unsigned)up->image_bytes, up->target->label);
    bean_ota_confirm_hold();
    return ESP_OK;
}

void bean_ota_upload_abort(bean_ota_upload_t *up)
{
    // The partial image stays in the inactive slot; the next esp_ota_begin erases
    // it, and the otadata still selects the running slot, so nothing boots from it.
    // Safe after finish: finish already freed the md context and cleared md_ready.
    if (up != NULL)
    {
        if (up->md_ready)
            mbedtls_md_free(&up->md);
        free(up);
    }
}

// ---- the boot self-test (OTA-05) -----------------------------------------------------------

void bean_ota_boot_check(bool imu_ok, bool baro_ok)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run == NULL)
        return;
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(run, &state) != ESP_OK)
        return;
    if (state != ESP_OTA_IMG_PENDING_VERIFY)
        return;

    if (imu_ok && baro_ok)
    {
        ESP_LOGI(TAG, "self-test passed: the new firmware in %s is confirmed", run->label);
        esp_ota_mark_app_valid_cancel_rollback();
    }
    else
    {
        // The bootloader marks the image ABORTED on the next boot and falls back
        // to the other slot, which is still VALID
        ESP_LOGE(TAG, "self-test failed (imu %d, baro %d): rolling back", imu_ok, baro_ok);
        vTaskDelay(pdMS_TO_TICKS(500)); // let the log flush
        esp_restart();
    }
}