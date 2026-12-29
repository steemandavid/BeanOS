#pragma once

#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "pins.h"
#include <stdbool.h>
#include <stdint.h>
#include "cJSON.h"
#include "config_rules.h"

typedef struct bean_context
{
    EventGroupHandle_t system_event_group;
} bean_context_t;

// Settings that tasks read while the web page can change them
typedef struct
{
    bool wifi_off_in_flight;
    bool leds, buzzer; // B44: false switches them off, to save the battery or for silence
    int low_mv, critical_mv;
    int64_t shutdown_ms;
    int live_hz;
    int tel_hz;
    char tel_key[64], tel_mac[18]; // telemetry.key and telemetry.dongle_mac
    uint8_t drogue_channels, main_channels, backup_channels; // bit n: pyro channel n has this function
} config_live_t;

esp_err_t bean_context_init(bean_context_t **ctx);

// The tree can be replaced by the web server task. Use it only there or before that task starts. Other tasks use
// config_store_live
const cJSON *config_store_get(void);
const cJSON *config_store_defaults(void);
config_live_t config_store_live(void);

bool config_store_load(const cJSON *stored); // at the start. true: the file needs an update
void config_store_replace(config_update_t *update); // takes over update->config
bool config_store_restart_needed(void); // a saved change waits for a restart

// CFG-03: true after an unreadable conf.json or a repaired recovery or channel value. No pyro may be armed then. It
// stays true after a restart, until the user saves or restores the settings on the web page
bool config_store_needs_review(void);
void config_store_set_needs_review(void); // for bean_storage, at the start

const char *config_store_warnings(void); // about conf.json at the start, empty when there are none
void config_store_add_warning(const char *text);
