#include "bean_webui.h"
#include "bean_webui_http.h"
#include "bean_webui_sampler.h"
#include "bean_webui_wifi.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "BEAN_WEBUI";

static bean_context_t *webui_ctx; // set when the web UI is enabled
static bool sampler_running = false;

static esp_err_t configure(void)
{
    if (bean_webui_wifi_configured())
        return ESP_OK;
    // The web server does not run yet, so nobody replaces the settings during this
    const cJSON *config  = config_store_get();
    const cJSON *channel = config_find(config, "telemetry.channel");
    bool telemetry       = cJSON_IsTrue(config_find(config, "telemetry.enabled"));
    return bean_webui_wifi_init(cJSON_GetObjectItem(config, "bean_webui"),
                                telemetry ? (cJSON_IsNumber(channel) ? channel->valueint : 1) : 0);
}

// Every step is done once. After an error the next call continues with the step that failed (n1)
static esp_err_t start(void)
{
    ESP_RETURN_ON_ERROR(bean_webui_wifi_start(), TAG, "WiFi start failed");
    ESP_RETURN_ON_ERROR(bean_webui_http_init(webui_ctx), TAG, "HTTP server init failed");
    if (!sampler_running)
    {
        ESP_RETURN_ON_ERROR(bean_webui_sampler_start(webui_ctx), TAG, "Sampler start failed");
        sampler_running = true;
        ESP_LOGI(TAG, "Web UI up");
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
    return ESP_OK;
}

esp_err_t bean_webui_set_radio(bean_webui_radio_t mode)
{
    if (webui_ctx == NULL)
        return ESP_OK; // disabled
    static const char *names[] = { "off", "only for telemetry", "on" };
    ESP_LOGI(TAG, "WiFi %s", names[mode]);
    if (mode == BEAN_WEBUI_RADIO_OFF)
        return bean_webui_wifi_stop();
    ESP_RETURN_ON_ERROR(configure(), TAG, "WiFi init failed");
    return mode == BEAN_WEBUI_RADIO_ON ? start() : bean_webui_wifi_telemetry_only();
}
