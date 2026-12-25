#pragma once
#include "esp_err.h"
#include "bean_context.h"

typedef enum
{
    BEAN_WEBUI_RADIO_OFF,
    BEAN_WEBUI_RADIO_TELEMETRY, // in flight with telemetry: no access point, no network, no web page (ARM-05, B30)
    BEAN_WEBUI_RADIO_ON, // SoftAP and/or STA, mDNS, the HTTP server and the sensor sampler task
} bean_webui_radio_t;

// Reads whether the web UI is enabled. The radio stays off until bean_webui_set_radio().
esp_err_t bean_webui_init(bean_context_t *ctx);

// On an error, call it again later with the same value: it is safe to repeat, and "on" also completes a start that
// failed halfway. ESP_OK without effect when the web UI is disabled
esp_err_t bean_webui_set_radio(bean_webui_radio_t mode);
