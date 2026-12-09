#pragma once
#include "esp_err.h"
#include "bean_context.h"

// Starts WiFi (SoftAP + optional STA), mDNS, the HTTP server and the sensor
// sampler task. No-op returning ESP_OK when config bean_webui.enabled is false.
esp_err_t bean_webui_init(bean_context_t *ctx);

// WiFi off in flight and on again after landing. No effect when the web UI is not running
void bean_webui_set_radio(bool on);
