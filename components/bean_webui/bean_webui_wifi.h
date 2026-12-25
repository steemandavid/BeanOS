#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "cJSON.h"

// Prepares the WiFi driver and the settings; nothing transmits yet. telemetry_channel is 0 without telemetry. After an
// error it can be called again.
esp_err_t bean_webui_wifi_init(const cJSON *webui_cfg, int telemetry_channel);
// SoftAP and/or STA as configured, and mdns_hostname.local. ESP_OK as long as the AP starts: STA join failures only
// log. Also from the telemetry mode below, and safe to repeat
esp_err_t bean_webui_wifi_start(void);
// In flight: only the station side for the ESP-NOW frames, without access point and without looking for a network
esp_err_t bean_webui_wifi_telemetry_only(void);
esp_err_t bean_webui_wifi_stop(void);
bool bean_webui_wifi_configured(void); // the init is done

// The password the access point really uses since the start, which can differ from the saved one until a
// restart. Empty when the access point is open
const char *bean_webui_wifi_ap_password(void);
