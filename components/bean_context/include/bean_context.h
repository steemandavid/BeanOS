#pragma once

#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "pins.h"
#include <stdbool.h>
#include "cJSON.h"

typedef struct bean_context
{
    EventGroupHandle_t system_event_group;
} bean_context_t;

typedef struct config_merge_result
{
    bool config_changed;
    bool needs_storage_update;
    int items_updated;
    int items_ignored;
    int type_mismatches;
    int out_of_range; // replaced by the default
} config_merge_result_t;

const cJSON *config_store_get(void);
const char *config_store_warnings(void); // problems found in the last merge, empty when none
void config_store_add_warning(const char *text);

config_merge_result_t bean_context_initialize_config(cJSON *config);

esp_err_t bean_context_init(bean_context_t **ctx);
