#include "bean_context.h"
#include <esp_log.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Linker symbols from EMBED_FILES */
extern const uint8_t _binary_default_json_start[]; // start of bytes
extern const uint8_t _binary_default_json_end[]; // one past last byte

static const char *TAG = "BEAN_CONTEXT";

static cJSON *config;
static cJSON *defaults;
static config_live_t live;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bool restart_needed;
static volatile bool needs_review;
static char warnings[800];

const cJSON *config_store_get(void)
{
    return config;
}

const cJSON *config_store_defaults(void)
{
    return defaults;
}

config_live_t config_store_live(void)
{
    taskENTER_CRITICAL(&lock);
    config_live_t copy = live;
    taskEXIT_CRITICAL(&lock);
    return copy;
}

static double number(const char *path)
{ // the rules guarantee that it exists
    const cJSON *item = config_find(config, path);
    return cJSON_IsNumber(item) ? item->valuedouble : 0;
}

static void copy_text(char *out, size_t size, const char *path)
{
    const cJSON *item = config_find(config, path);
    snprintf(out, size, "%s", cJSON_IsString(item) ? item->valuestring : "");
}

static uint8_t channels_with(const char *function)
{
    uint8_t channels = 0;
    for (int i = 0; i < 4; i++)
    {
        char path[20];
        snprintf(path, sizeof(path), "act.p%d.function", i);
        const cJSON *item = config_find(config, path);
        if (cJSON_IsString(item) && strcmp(item->valuestring, function) == 0)
        {
            channels |= (uint8_t)(1u << i);
        }
    }
    return channels;
}

static void update_live(void)
{
    config_live_t v = {
        .wifi_off_in_flight = cJSON_IsTrue(config_find(config, "flight.wifi_off_in_flight")),
        .leds               = cJSON_IsTrue(config_find(config, "signals.leds")),
        .buzzer             = cJSON_IsTrue(config_find(config, "signals.buzzer")),
        .low_mv             = (int)lround(number("bean_battery.low_voltage_v") * 1000),
        .critical_mv        = (int)lround(number("bean_battery.critical_voltage_v") * 1000),
        .shutdown_ms        = (int64_t)number("bean_battery.shutdown_delay_s") * 1000,
        .live_hz            = (int)number("bean_webui.sensor_update_hz"),
        .tel_hz             = (int)number("telemetry.hz"),
        .drogue_channels    = channels_with("drogue"),
        .main_channels      = channels_with("main"),
        .backup_channels    = channels_with("backup"),
    };
    copy_text(v.tel_key, sizeof(v.tel_key), "telemetry.key");
    copy_text(v.tel_mac, sizeof(v.tel_mac), "telemetry.dongle_mac");
    taskENTER_CRITICAL(&lock);
    live = v;
    taskEXIT_CRITICAL(&lock);
}

const char *config_store_warnings(void)
{
    return warnings;
}

void config_store_add_warning(const char *text)
{
    ESP_LOGW(TAG, "%s", text);
    size_t n = strlen(warnings);
    snprintf(warnings + n, sizeof(warnings) - n, "%s%s", n > 0 ? "; " : "", text);
}

bool config_store_needs_review(void)
{
    return needs_review;
}

void config_store_set_needs_review(void)
{
    needs_review = true;
}

bool config_store_load(const cJSON *stored)
{
    config_update_t update;
    bool changed = false;
    if (config_update(defaults, defaults, stored, true, &update))
    {
        const cJSON *item;
        char line[200];
        cJSON_ArrayForEach(item, update.errors)
        {
            snprintf(line,
                     sizeof(line),
                     "%s %s, using the default",
                     cJSON_GetObjectItem(item, "path")->valuestring,
                     cJSON_GetObjectItem(item, "text")->valuestring);
            config_store_add_warning(line);
        }
        cJSON_ArrayForEach(item, update.notes)
        {
            config_store_add_warning(item->valuestring);
        }
        cJSON_ArrayForEach(item, update.warnings)
        {
            snprintf(line, sizeof(line), "check the settings: %s", item->valuestring);
            config_store_add_warning(line);
        }
        if (update.review)
        {
            needs_review = true;
        }
        cJSON_Delete(config);
        config        = update.config;
        update.config = NULL;
        changed       = !cJSON_Compare(config, stored, true);
        update_live();
    }
    config_update_free(&update);
    return changed;
}

void config_store_replace(config_update_t *update)
{
    cJSON_Delete(config);
    config         = update->config;
    update->config = NULL;
    restart_needed |= update->restart;
    needs_review = false;
    warnings[0]  = '\0'; // the user has seen and checked the settings
    update_live();
}

bool config_store_restart_needed(void)
{
    return restart_needed;
}

esp_err_t bean_context_init(bean_context_t **ctx)
{
    *ctx = (bean_context_t *)calloc(1, sizeof(bean_context_t));
    if (!*ctx)
        return ESP_ERR_NO_MEM;

    defaults = config_parse((const char *)_binary_default_json_start,
                            (size_t)(_binary_default_json_end - _binary_default_json_start));
    config   = cJSON_Duplicate(defaults, true);
    if (config == NULL)
    {
        ESP_LOGE(TAG, "Failed to parse embedded default.json");
        return ESP_FAIL;
    }
    update_live();

    (*ctx)->system_event_group = xEventGroupCreate();
    if (!(*ctx)->system_event_group)
        return ESP_ERR_NO_MEM;

    return ESP_OK;
}
