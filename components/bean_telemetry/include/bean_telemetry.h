#pragma once
// bean_telemetry.h — V6 telemetry transmitter (FSD 13.2). Builds one frame per tick with
// tel_logic.c and broadcasts it over ESP-NOW while the flight is not in PRELAUNCH.
#include "bean_context.h"
#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    // Starts the telemetry task when telemetry.enabled is true. A no-op returning ESP_OK otherwise.
    // Call after bean_init(): the config tree, including telemetry.key, must exist by then.
    esp_err_t bean_telemetry_init(bean_context_t *ctx);

    // True when telemetry.enabled is set. main.c uses this to keep the radio on in flight.
    bool bean_telemetry_enabled(void);

#ifdef __cplusplus
}
#endif