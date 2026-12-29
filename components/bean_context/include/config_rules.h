#pragma once
// Rules for every setting in conf.json: type, limits, conversion of older files and what may leave the device.
// Needs only cJSON, so the PC tests run the same code.
#include <stdbool.h>
#include <stddef.h>
#include "cJSON.h"

#define CONFIG_VERSION  4
#define CONFIG_MAX_TEXT 16384 // bytes of a file or upload

typedef struct
{
    cJSON *config; // the complete new configuration
    cJSON *errors; // [{path, text}]
    cJSON *changes; // [{path, from, to}], only {path} for a password
    cJSON *notes; // [text], about older files
    cJSON *warnings; // [text], conflicting but allowed combinations (ACT-08)
    bool restart; // a change works after a restart
    bool review; // CFG-03: a recovery or channel value was wrong, so the user must check it before a pyro is armed
} config_update_t;

// NULL when the text is not a JSON object. Also refuses deep nesting and very long lists,
// which would overflow the stack or fill the memory
cJSON *config_parse(const char *text, size_t length);

// Applies incoming to a copy of current. Settings that are missing keep their value.
// fix = false (web): with any error the result may not be used, and the function returns false.
// fix = true (file at the start): a bad value becomes the default, and the function returns true.
// Returns false without errors when the memory is full. Always call config_update_free.
bool config_update(const cJSON *current, const cJSON *defaults, const cJSON *incoming, bool fix, config_update_t *out);
void config_update_free(config_update_t *update);

cJSON *config_without_passwords(const cJSON *config); // CFG-08, CFG-09
// Text for the flight log, NULL without memory. Logs get shared, so without the WiFi settings and the radio key
char *config_for_log(const cJSON *config);
// [{path, type, default, min, max, whole, options, restart, set}] for the web page. set: a password is present
cJSON *config_describe(const cJSON *config, const cJSON *defaults);
const cJSON *config_find(const cJSON *config, const char *path); // "flight.launch_accel_g"
