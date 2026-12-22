#include "bean_webui.h"
#include "bean_webui_http.h"
#include "bean_webui_sampler.h"
#include "bean_webui_wifi.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "BEAN_WEBUI";

static bean_context_t *webui_ctx; // set when the web UI is enabled
static bool sampler_running = false;

// Every step is done once. After an error the next call continues with the step that failed (n1)
static esp_err_t start(void)
{
    if (!bean_webui_wifi_configured())
    {
        // The web server does not run yet, so nobody replaces the settings during this
        const cJSON *webui_cfg = cJSON_GetObjectItem(config_store_get(), "bean_webui");
        ESP_RETURN_ON_ERROR(bean_webui_wifi_init(webui_cfg), TAG, "WiFi init failed");
    }
    else
    {
        ESP_RETURN_ON_ERROR(bean_webui_wifi_start(), TAG, "WiFi start failed");
    }
    ESP_RETURN_ON_ERROR(bean_webui_http_init(webui_ctx), TAG, "HTTP server init failed");
    if (!sampler_running)
    {
        ESP_RETURN_ON_ERROR(bean_webui_sampler_start(webui_ctx), TAG, "Sampler start failed");
        sampler_running = true;
    }
    return ESP_OK;
}

esp_err_t bean_webui_init(bean_context_t *ctx)
{
    const cJSON *config    = config_store_get();
    const cJSON *webui_cfg = config ? cJSON_GetObjectItem(config, "bean_webui") : NULL;
    if (webui_cfg == NULL)
    {
        ESP_LOGW(TAG, "No bean_webui config found, web UI disabled");
        return ESP_OK;
    }

    const cJSON *enabled = cJSON_GetObjectItem(webui_cfg, "enabled");
    if (cJSON_IsBool(enabled) && !cJSON_IsTrue(enabled))
    {
        ESP_LOGI(TAG, "Web UI disabled by configuration");
        return ESP_OK;
    }

    webui_ctx = ctx;
    ESP_RETURN_ON_ERROR(start(), TAG, "Web UI start failed");
    ESP_LOGI(TAG, "Web UI up");
    return ESP_OK;
}

esp_err_t bean_webui_set_radio(bool on)
{
    if (webui_ctx == NULL)
        return ESP_OK; // disabled, or never started: the radio is off
    ESP_LOGI(TAG, "WiFi %s", on ? "on" : "off");
    esp_err_t err = on ? start() : bean_webui_wifi_stop();
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Switching WiFi failed (%s)", esp_err_to_name(err));
    return err;
}
