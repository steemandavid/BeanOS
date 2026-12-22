#pragma once
#include <stdbool.h>
#include "esp_err.h"
#include "cJSON.h"

// Brings up SoftAP (always) and STA (if bean_webui.wifi.sta is enabled with a
// non-empty SSID), then announces mdns_hostname.local. Returns ESP_OK as long
// as the AP starts; STA join failures only log. After an error it can be called again.
esp_err_t bean_webui_wifi_init(const cJSON *webui_cfg);
esp_err_t bean_webui_wifi_stop(void);
esp_err_t bean_webui_wifi_start(void); // after a stop, or after a failed start when configured
bool bean_webui_wifi_configured(void); // the init got as far as switching the radio on

// The password the access point really uses since the start, which can differ from the saved one until a
// restart. Empty when the access point is open
const char *bean_webui_wifi_ap_password(void);
