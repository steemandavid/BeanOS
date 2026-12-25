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

    // True when telemetry.enabled was set at the start. main.c then keeps the radio for the frames in flight.
    bool bean_telemetry_enabled(void);

    // What goes wrong with the telemetry, for the web page. Empty when all is well or telemetry is off.
    void bean_telemetry_problem(char *text, size_t size);

#ifdef __cplusplus
}
#endif