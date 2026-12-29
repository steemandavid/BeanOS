#include <stdio.h>
#include "bean_webui_sampler.h"
#include "bean_webui_ws.h"
#include "bean_battery.h"
#include "bean_flight.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BEAN_WEBUI_SAMPLER";

static TaskHandle_t sampler_task_handle = NULL;

static void vtask_webui_sampler(void *pvParameter)
{
    static char msg[WEBUI_WS_MAX_MESSAGE];
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        int hz = config_store_live().live_hz; // can change while running (CFG-07)
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000 / (hz > 0 ? hz : 5)));

        static bool had_clients = false;
        bool has_clients        = bean_webui_ws_has_clients();
        if (has_clients != had_clients)
        {
            had_clients = has_clients;
            ESP_LOGI(TAG, "%s", has_clients ? "Client connected, streaming telemetry" : "No clients, telemetry paused");
        }
        if (!has_clients)
            continue;

        // The flight task reads the sensors, this task only shows the last values
        bean_flight_status_t s;
        bean_flight_get_status(&s);
        bean_sound_t sound = bean_flight_sound();
        int len            = snprintf(msg,
                           sizeof(msg),
                           "{\"t\":%lu,\"p\":%.2f,\"tc\":%.2f,"
                                      "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
                                      "\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,"
                                      "\"h\":%.1f,\"tilt\":%.1f,\"vbat\":%d,\"armed\":%s,\"state\":\"%s\",\"snd\":[%d,%lu]}",
                           (unsigned long)(esp_timer_get_time() / 1000),
                           s.pressure,
                           s.temperature,
                           s.accel[0],
                           s.accel[1],
                           s.accel[2],
                           s.gyro[0],
                           s.gyro[1],
                           s.gyro[2],
                           s.height,
                           s.tilt_deg,
                           bean_battery_get_voltage_mv(),
                           s.state == FLIGHT_STATE_ARMED ? "true" : "false",
                           flight_logic_state_name(s.state),
                           sound.id,
                           (unsigned long)sound.at_ms);
        if (len > 0 && len < sizeof(msg))
            bean_webui_ws_broadcast(msg, len);
    }
}

esp_err_t bean_webui_sampler_start(bean_context_t *ctx)
{
    xTaskCreate(&vtask_webui_sampler, "webui_sampler", 4096, NULL, tskIDLE_PRIORITY + 1, &sampler_task_handle);
    if (sampler_task_handle == NULL)
    {
        ESP_LOGE(TAG, "Failed to create sampler task");
        return ESP_FAIL;
    }
    return ESP_OK;
}

void bean_webui_sampler_stop(void)
{
    if (sampler_task_handle != NULL)
    {
        vTaskDelete(sampler_task_handle);
        sampler_task_handle = NULL;
    }
}
