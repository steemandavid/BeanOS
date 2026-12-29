#include "bean_signals.h"
#include <stdio.h>
#include "bean_battery.h"
#include "bean_beep.h"
#include "bean_context.h"
#include "bean_flight.h"
#include "bean_pyro.h"
#include "bean_led.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STEP_MS 50

static const led_color_rgb_t OFF = { 0, 0, 0 }, RED = { 255, 0, 0 }, GREEN = { 0, 255, 0 }, BLUE = { 0, 0, 255 },
                             YELLOW = { 255, 255, 0 }, ORANGE = { 255, 165, 0 }, WHITE = { 255, 255, 255 };

static volatile bool saved; // the settings: play the tones

// B44: the settings can switch the lights off
static void light(led_select_t led, led_color_rgb_t color)
{
    bean_led_set_color(led, config_store_live().leds ? color : OFF);
}

// Always sounds, also with the buzzer off in the settings: the battery warnings and finding the rocket after landing (B44)
static void sound(uint32_t frequency, uint32_t ms)
{
    bean_beep_tone(frequency, true);
    vTaskDelay(pdMS_TO_TICKS(ms));
    bean_beep_tone(frequency, false);
}

// The other sounds follow the setting
static void optional_sound(uint32_t frequency, uint32_t ms)
{
    if (config_store_live().buzzer)
    {
        sound(frequency, ms);
    }
}

void bean_flight_beep_saved(void)
{
    saved = true;
}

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

// False as soon as the height signal has to stop: new flight state, or a critical battery (BAT-08)
static bool height_wait(int ms)
{
    for (; ms > 0; ms -= STEP_MS)
    {
        if (!still_landed() || bean_battery_get_state() == BATTERY_CRITICAL)
        {
            return false;
        }
        pause_ms(ms < STEP_MS ? ms : STEP_MS);
    }
    return true;
}

static bool height_beep(int ms)
{
    bean_beep_tone(NOTE_E7, true);
    bool go_on = height_wait(ms);
    bean_beep_tone(NOTE_E7, false);
    return go_on;
}

// 305 m: 3 beeps, one long beep for zero, 5 beeps
static void beep_height(float height)
{
    char digits[12];
    snprintf(digits, sizeof(digits), "%d", height > 0 ? (int)(height + 0.5f) : 0);
    for (const char *d = digits; *d != '\0'; d++)
    {
        if (*d == '0' && !height_beep(700))
        {
            return;
        }
        for (int i = 0; i < *d - '0'; i++)
        {
            if (!height_beep(120) || !height_wait(180))
            {
                return;
            }
        }
        if (!height_wait(900))
        {
            return;
        }
    }
}

static led_color_rgb_t battery_color(void)
{
    config_live_t config = config_store_live();
    int mv               = bean_battery_get_voltage_mv();
    if (mv < 0)
    {
        return OFF;
    }
    if (mv <= config.critical_mv)
    {
        return RED;
    }
    return mv <= config.low_mv ? YELLOW : GREEN;
}

static void signals_task(void *arg)
{
    flight_state_t previous = FLIGHT_STATE_PRELAUNCH;
    uint32_t beep_at = 0, error_at = 0, low_at = 0, height_at = 0;
    while (1)
    {
        bean_flight_status_t s;
        bean_flight_get_status(&s);
        uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (s.state != previous)
        {
            beep_at = error_at = low_at = height_at = ms;
            previous                                = s.state;
        }
        bool error = s.refused || s.slow_only || (s.problems & (BEAN_FAULT_IMU | BEAN_FAULT_BARO | BEAN_FAULT_STORAGE));
        bool slow_blink = ms % 2000 < 1000;
        // FSD-387 (6.1): armed with pyros is a distinct, more urgent state: red/yellow
        // alternating on L1 and 3 fast beeps every 2 s.
        bool pyro_armed     = bean_pyro_state() == PYRO_STATE_ARMED;
        battery_state_t bat = bean_battery_get_state();
        bool critical       = bat == BATTERY_CRITICAL;
        bool low            = bat == BATTERY_LOW;

        led_color_rgb_t l1 = OFF;
        bool quiet = false, phase = false;
        switch (s.state)
        {
        case FLIGHT_STATE_PRELAUNCH:
            l1 = error ? RED : BLUE;
            break;
        case FLIGHT_STATE_ARMED:
            // FSD-387: with pyros armed, red and yellow alternate (over the plain armed yellow).
            l1    = pyro_armed ? (slow_blink ? RED : YELLOW) : (slow_blink ? YELLOW : (error ? RED : OFF));
            phase = (int32_t)(ms - beep_at) >= 0;
            break;
        case FLIGHT_STATE_LANDED:
            l1    = ms % 1000 < 100 ? WHITE : OFF;
            phase = true; // height beeps, then search signal
            break;
        default:
            l1    = ORANGE;
            quiet = true;
            break;
        }
        light(LED_L1, l1);

        led_color_rgb_t l2;
        if (critical)
            l2 = (ms % 200) < 100 ? RED : OFF; // BAT-02: 0.1 s on / 0.1 s off
        else if (low)
            l2 = slow_blink ? YELLOW : OFF; // BAT-01: yellow, slow
        else
            l2 = battery_color(); // normal
        light(LED_L2, l2);

        // O18: while armed or in flight (ARMED, LAUNCH, ASCENT, DESCENT) the battery buzzer stays silent;
        // LED L2 still signals above. Only PRELAUNCH and LANDED may beep the battery.
        bool in_flight = s.state != FLIGHT_STATE_PRELAUNCH && s.state != FLIGHT_STATE_LANDED;
        bool can_low   = !in_flight; // BAT-01 low beeps only before launch and after landing

        if (saved)
        {
            saved                      = false;
            static const uint32_t up[] = { NOTE_C6, NOTE_E6, NOTE_G6, NOTE_C7 };
            for (int i = 0; i < 4 && s.state == FLIGHT_STATE_PRELAUNCH; i++) // only then settings can change
                optional_sound(up[i], i == 3 ? 200 : 90);
        }

        // BAT-08 priority: battery critical > fault > battery low > phase signals
        if (critical)
        {
            // BAT-02: sharp tone, 0.1 s on and 0.1 s off, in step with L2. O18: silent while armed or in flight
            bean_beep_tone(NOTE_C7, !in_flight && ms % 200 < 100);
        }
        else
        {
            bean_beep_tone(NOTE_C7, false);
            if (error && !quiet && s.state != FLIGHT_STATE_LANDED && (int32_t)(ms - error_at) >= 0)
            {
                error_at = ms + 5000;
                optional_sound(NOTE_A4, 400);
            }
            else if (low && can_low && (int32_t)(ms - low_at) >= 0)
            {
                low_at = ms + 5000; // BAT-01: two short low beeps every 5 s
                sound(NOTE_A4, 120);
                pause_ms(150);
                sound(NOTE_A4, 120);
            }
            else if (phase)
            {
                if (s.state == FLIGHT_STATE_ARMED)
                {
                    beep_at = ms + 2000; // every 2 s
                    if (pyro_armed)
                    {
                        for (int i = 0; i < 3; i++) // FSD-387: 3 fast beeps
                        {
                            optional_sound(NOTE_E7, 80);
                            pause_ms(60);
                        }
                    }
                    else
                    {
                        optional_sound(NOTE_E7, 80);
                    }
                }
                else if (s.state == FLIGHT_STATE_LANDED)
                {
                    if ((int32_t)(ms - height_at) >= 0)
                    {
                        beep_height(s.max_height);
                        height_at = (uint32_t)(esp_timer_get_time() / 1000) + 30000;
                    }
                    else if ((int32_t)(ms - beep_at) >= 0)
                    {
                        beep_at = ms + 3000; // search signal
                        sound(NOTE_C7, 150);
                        sound(NOTE_G7, 150);
                        sound(NOTE_D8, 150);
                    }
                }
            }
        }
        pause_ms(STEP_MS);
    }
}

esp_err_t bean_signals_start(void)
{
    return xTaskCreatePinnedToCore(signals_task, "signals", 3072, NULL, 1, NULL, 0) == pdPASS ? ESP_OK : ESP_FAIL;
}
