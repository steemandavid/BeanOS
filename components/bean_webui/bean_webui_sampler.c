#include <stdio.h>
#include "bean_webui_sampler.h"
#include "bean_webui_ws.h"
#include "bean_battery.h"
#include "bean_flight.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BEAN_WEBUI_SAMPLER";

static TaskHandle_t sampler_task_handle = NULL;
static uint32_t period_ms;

static void vtask_webui_sampler(void *pvParameter)
{
    static char msg[320];
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms));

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
        int len = snprintf(msg,
                           sizeof(msg),
                           "{\"t\":%lu,\"p\":%.2f,\"tc\":%.2f,"
                           "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
                           "\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,"
                           "\"h\":%.1f,\"tilt\":%.1f,\"vbat\":%d,\"armed\":%s,\"state\":\"%s\"}",
                           (unsigned long)esp_log_timestamp(),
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
                           flight_logic_state_name(s.state));
        if (len > 0 && len < sizeof(msg))
            bean_webui_ws_broadcast(msg, len);
    }
}

esp_err_t bean_webui_sampler_start(bean_context_t *ctx, int update_hz)
{
    if (update_hz < 1)
        update_hz = 1;
    if (update_hz > 10)
        update_hz = 10;

    period_ms = 1000 / update_hz;

    xTaskCreate(&vtask_webui_sampler, "webui_sampler", 4096, NULL, tskIDLE_PRIORITY + 1, &sampler_task_handle);
    if (sampler_task_handle == NULL)
    {
        ESP_LOGE(TAG, "Failed to create sampler task");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Live values at %d Hz", update_hz);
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
