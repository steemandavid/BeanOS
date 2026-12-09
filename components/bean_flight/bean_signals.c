#include "bean_signals.h"
#include <stdio.h>
#include "bean_battery.h"
#include "bean_beep.h"
#include "bean_context.h"
#include "bean_flight.h"
#include "bean_led.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STEP_MS 50

static const led_color_rgb_t OFF = { 0, 0, 0 }, RED = { 255, 0, 0 }, GREEN = { 0, 255, 0 }, BLUE = { 0, 0, 255 },
                             YELLOW = { 255, 255, 0 }, ORANGE = { 255, 165, 0 }, WHITE = { 255, 255, 255 };

static void pause_ms(int ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static bool still_landed(void)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    return s.state == FLIGHT_STATE_LANDED;
}

// 305 m: 3 beeps, one long beep for zero, 5 beeps
static void beep_height(float height)
{
    char digits[12];
    snprintf(digits, sizeof(digits), "%d", height > 0 ? (int)(height + 0.5f) : 0);
    for (const char *d = digits; *d != '\0' && still_landed(); d++)
    {
        if (*d == '0')
        {
            bean_beep_sound(NOTE_E7, 700);
        }
        for (int i = 0; i < *d - '0'; i++)
        {
            bean_beep_sound(NOTE_E7, 120);
            pause_ms(180);
        }
        pause_ms(900);
    }
}

static led_color_rgb_t battery_color(void)
{
    const cJSON *section  = cJSON_GetObjectItem(config_store_get(), "bean_battery");
    const cJSON *low      = cJSON_GetObjectItem(section, "low_voltage");
    const cJSON *critical = cJSON_GetObjectItem(section, "critical_voltage");
    int mv                = bean_battery_get_voltage_mv();
    if (mv < 0)
    {
        return OFF;
    }
    if (mv <= (cJSON_IsNumber(critical) ? critical->valuedouble : 3.3) * 1000)
    {
        return RED;
    }
    return mv <= (cJSON_IsNumber(low) ? low->valuedouble : 3.5) * 1000 ? YELLOW : GREEN;
}

static void signals_task(void *arg)
{
    flight_state_t previous = FLIGHT_STATE_PRELAUNCH;
    uint32_t beep_at = 0, error_at = 0, height_at = 0;
    while (1)
    {
        bean_flight_status_t s;
        bean_flight_get_status(&s);
        uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (s.state != previous)
        {
            beep_at = error_at = height_at = ms;
            previous                       = s.state;
        }
        bool error = s.refused || s.slow_only || (s.problems & (BEAN_FAULT_IMU | BEAN_FAULT_BARO | BEAN_FAULT_STORAGE));
        bool slow_blink    = ms % 2000 < 1000;
        led_color_rgb_t l1 = OFF;
        bool quiet         = false;
        switch (s.state)
        {
        case FLIGHT_STATE_PRELAUNCH:
            l1 = error ? RED : BLUE;
            break;
        case FLIGHT_STATE_ARMED:
            l1 = slow_blink ? YELLOW : (error ? RED : OFF);
            if ((int32_t)(ms - beep_at) >= 0)
            {
                beep_at = ms + 2000;
                bean_beep_sound(NOTE_E7, 80);
            }
            break;
        case FLIGHT_STATE_LANDED:
            l1 = ms % 1000 < 100 ? WHITE : OFF;
            bean_led_set_color(LED_L1, l1);
            if ((int32_t)(ms - height_at) >= 0)
            {
                beep_height(s.max_height);
                height_at = (uint32_t)(esp_timer_get_time() / 1000) + 30000;
            }
            else if ((int32_t)(ms - beep_at) >= 0)
            { // search signal
                beep_at = ms + 3000;
                bean_beep_sound(NOTE_C7, 150);
                bean_beep_sound(NOTE_G7, 150);
                bean_beep_sound(NOTE_D8, 150);
            }
            break;
        default:
            l1    = ORANGE;
            quiet = true;
            break;
        }
        bean_led_set_color(LED_L1, l1);
        bean_led_set_color(LED_L2, battery_color());
        if (error && !quiet && s.state != FLIGHT_STATE_LANDED && (int32_t)(ms - error_at) >= 0)
        {
            error_at = ms + 5000;
            bean_beep_sound(NOTE_A4, 400);
        }
        pause_ms(STEP_MS);
    }
}

esp_err_t bean_signals_start(void)
{
    return xTaskCreatePinnedToCore(signals_task, "signals", 3072, NULL, 1, NULL, 0) == pdPASS ? ESP_OK : ESP_FAIL;
}
