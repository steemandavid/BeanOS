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

// B47: every sound is planned LEAD_MS ahead and announced, so the ground station can play the same one at the same moment.
// It has the same tunes (TUNES in groundstation.html, checked by a PC test). All start times are multiples of ALIGN_MS on
// the clock of the craft
#define LEAD_MS     500
#define ALIGN_MS    250
#define CRITICAL_MS 1000
#define MAX_NOTES   7

typedef struct
{
    uint16_t frequency, ms; // frequency 0: silence
} note_t;

static const note_t TUNES[SOUND_COUNT][MAX_NOTES] = {
    [SOUND_ARMED]      = { { NOTE_E7, 80 } },
    [SOUND_ARMED_PYRO] = { { NOTE_E7, 80 }, { 0, 60 }, { NOTE_E7, 80 }, { 0, 60 }, { NOTE_E7, 80 } }, // FSD-387
    [SOUND_FAULT]      = { { NOTE_A4, 400 } },
    [SOUND_LOW]        = { { NOTE_A4, 120 }, { 0, 150 }, { NOTE_A4, 120 } }, // BAT-01
    [SOUND_SAVED]      = { { NOTE_C6, 90 }, { NOTE_E6, 90 }, { NOTE_G6, 90 }, { NOTE_C7, 200 } },
    [SOUND_DISARMED]   = { { NOTE_G6, 120 }, { NOTE_C6, 180 } },
    [SOUND_LAUNCH]     = { { NOTE_C6, 70 }, { NOTE_E6, 70 }, { NOTE_G6, 70 }, { NOTE_C7, 300 } },
    [SOUND_APOGEE]     = { { NOTE_C7, 120 }, { 0, 60 }, { NOTE_C7, 120 } },
    [SOUND_CHUTE]      = { { NOTE_G6, 100 }, { NOTE_C7, 200 } },
    [SOUND_SEARCH]     = { { NOTE_C7, 150 }, { NOTE_G7, 150 }, { NOTE_D8, 150 } },
};

// From the start of one to the start of the next. The height: from its end. 0: once
static const uint16_t EVERY_MS[SOUND_COUNT] = {
    [SOUND_ARMED] = 2000, [SOUND_ARMED_PYRO] = 2000, [SOUND_FAULT] = 5000,
    [SOUND_LOW] = 5000,   [SOUND_HEIGHT] = 30000,    [SOUND_SEARCH] = 3000
};

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bean_sound_t announced;

static void announce(sound_id_t id, uint32_t at_ms)
{
    taskENTER_CRITICAL(&lock);
    announced = (bean_sound_t){ .id = id, .at_ms = at_ms };
    taskEXIT_CRITICAL(&lock);
}

bean_sound_t bean_flight_sound(void)
{
    taskENTER_CRITICAL(&lock);
    bean_sound_t sound = announced;
    taskEXIT_CRITICAL(&lock);
    return sound;
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static uint32_t aligned(uint32_t ms)
{
    return (ms + ALIGN_MS - 1) / ALIGN_MS * ALIGN_MS;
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

// These always sound, also with the buzzer off in the settings: the battery warnings and finding the rocket (B44)
static bool always(sound_id_t id)
{
    return id == SOUND_LOW || id == SOUND_HEIGHT || id == SOUND_SEARCH;
}

static void play(sound_id_t id, float height)
{
    if (!always(id) && !config_store_live().buzzer)
    {
        return; // the ground station has its own switch
    }
    if (id == SOUND_HEIGHT)
    {
        beep_height(height);
        return;
    }
    for (int i = 0; i < MAX_NOTES && TUNES[id][i].ms > 0; i++)
    {
        if (TUNES[id][i].frequency > 0)
        {
            bean_beep_tone(TUNES[id][i].frequency, true);
        }
        pause_ms(TUNES[id][i].ms);
        bean_beep_tone(NOTE_C7, false);
    }
}

// The next sound of every kind. Only signals_task uses it
static struct
{
    bool wanted;
    uint32_t at;
} plan[SOUND_COUNT];

static void want(sound_id_t id, bool wanted)
{
    if (wanted && !plan[id].wanted)
    {
        plan[id].at = aligned(now_ms() + LEAD_MS);
    }
    plan[id].wanted = wanted;
}

static uint8_t fired_channels(uint8_t of)
{
    uint8_t fired = 0;
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        fired |= bean_pyro_channel_state(i) == PYRO_STATE_FIRED ? (uint8_t)(1u << i) : 0;
    }
    return fired & of;
}

// The sounds of the events in a flight, once each
static void want_events(flight_state_t previous, flight_state_t state)
{
    static bool drogue, main;
    if (state != previous)
    {
        bool rising = previous == FLIGHT_STATE_LAUNCH || previous == FLIGHT_STATE_ASCENT;
        if (state == FLIGHT_STATE_PRELAUNCH || state == FLIGHT_STATE_ARMED || state == FLIGHT_STATE_LANDED)
        {
            for (sound_id_t id = SOUND_SAVED; id <= SOUND_CHUTE; id++)
            {
                want(id, false);
            }
        }
        want(SOUND_DISARMED, state == FLIGHT_STATE_PRELAUNCH && previous != FLIGHT_STATE_LANDED);
        if (state == FLIGHT_STATE_LAUNCH)
        {
            want(SOUND_LAUNCH, true);
        }
        if (rising && (state == FLIGHT_STATE_DESCENT || state == FLIGHT_STATE_DROGUE))
        {
            want(SOUND_APOGEE, true);
        }
    }
    config_live_t config = config_store_live();
    bool in_flight       = bean_flight_in_flight(state);
    bool drogue_now      = in_flight && fired_channels(config.drogue_channels) != 0;
    bool main_now        = in_flight && fired_channels(config.main_channels) != 0;
    if ((drogue_now && !drogue) || (main_now && !main))
    {
        want(SOUND_CHUTE, true);
    }
    drogue = drogue_now;
    main   = main_now;
}

// The first one of the plan. At the same time the first one in the list goes first (BAT-08)
static sound_id_t next_sound(void)
{
    static const sound_id_t order[] = { SOUND_LAUNCH, SOUND_APOGEE, SOUND_CHUTE,     SOUND_DISARMED,
                                        SOUND_SAVED,  SOUND_FAULT,  SOUND_LOW,       SOUND_HEIGHT,
                                        SOUND_SEARCH, SOUND_ARMED,  SOUND_ARMED_PYRO };
    sound_id_t first                = SOUND_NONE;
    for (int i = 0; i < sizeof(order) / sizeof(order[0]); i++)
    {
        sound_id_t id = order[i];
        if (plan[id].wanted && (first == SOUND_NONE || (int32_t)(plan[id].at - plan[first].at) < 0))
        {
            first = id;
        }
    }
    return first;
}

static void after(sound_id_t id)
{
    uint32_t end = now_ms(), earliest = aligned(end + LEAD_MS);
    plan[id].wanted = EVERY_MS[id] > 0;
    plan[id].at     = id == SOUND_HEIGHT ? aligned(end + EVERY_MS[id]) : plan[id].at + EVERY_MS[id];
    for (sound_id_t other = SOUND_NONE; other < SOUND_COUNT; other++)
    { // what had to wait for this one is announced first too
        if (plan[other].wanted && (int32_t)(plan[other].at - earliest) < 0)
        {
            plan[other].at = earliest;
        }
    }
}

static void signals_task(void *arg)
{
    bean_flight_status_t s;
    bean_flight_get_status(&s);
    flight_state_t previous = s.state; // after a restart in flight nothing is news
    while (1)
    {
        bean_flight_get_status(&s);
        uint32_t ms = now_ms();
        bool error = s.refused || s.slow_only || (s.problems & (BEAN_FAULT_IMU | BEAN_FAULT_BARO | BEAN_FAULT_STORAGE));
        bool slow_blink = ms % 2000 < 1000;
        // FSD-387 (6.1): armed with pyros is a distinct, more urgent state: red/yellow
        // alternating on L1 and 3 fast beeps every 2 s.
        bool pyro_armed     = bean_pyro_state() == PYRO_STATE_ARMED;
        battery_state_t bat = bean_battery_get_state();
        bool critical       = bat == BATTERY_CRITICAL;
        bool low            = bat == BATTERY_LOW;
        bool on_pad         = s.state == FLIGHT_STATE_PRELAUNCH || s.state == FLIGHT_STATE_ARMED;

        led_color_rgb_t l1;
        switch (s.state)
        {
        case FLIGHT_STATE_PRELAUNCH:
            l1 = error ? RED : BLUE;
            break;
        case FLIGHT_STATE_ARMED:
            // FSD-387: with pyros armed, red and yellow alternate (over the plain armed yellow).
            l1 = pyro_armed ? (slow_blink ? RED : YELLOW) : (slow_blink ? YELLOW : (error ? RED : OFF));
            break;
        case FLIGHT_STATE_LANDED:
            l1 = ms % 1000 < 100 ? WHITE : OFF;
            break;
        default:
            l1 = ORANGE;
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

        // O18: while armed or in flight the battery buzzer stays silent; LED L2 still signals above. Only PRELAUNCH and
        // LANDED may beep the battery.
        bool may_warn = s.state == FLIGHT_STATE_PRELAUNCH || s.state == FLIGHT_STATE_LANDED;
        want_events(previous, s.state);
        if (s.state != previous)
        {
            for (sound_id_t id = SOUND_ARMED; id <= SOUND_LOW; id++)
            {
                want(id, false); // starts again
            }
        }
        previous = s.state;
        if (saved)
        {
            saved = false;
            want(SOUND_SAVED, s.state == FLIGHT_STATE_PRELAUNCH); // only then settings can change
        }
        want(SOUND_FAULT, error && on_pad);
        want(SOUND_LOW, low && may_warn);
        want(SOUND_ARMED, s.state == FLIGHT_STATE_ARMED && !pyro_armed);
        want(SOUND_ARMED_PYRO, s.state == FLIGHT_STATE_ARMED && pyro_armed);
        want(SOUND_HEIGHT, s.state == FLIGHT_STATE_LANDED);
        want(SOUND_SEARCH, s.state == FLIGHT_STATE_LANDED);

        // BAT-08 priority: battery critical > everything else
        if (critical)
        {
            // BAT-02: sharp tone, 0.1 s on and 0.1 s off, in step with L2
            for (sound_id_t id = SOUND_NONE; id < SOUND_COUNT; id++)
            {
                plan[id].wanted = false;
            }
            bean_beep_tone(NOTE_C7, may_warn && ms % 200 < 100);
            announce(may_warn ? SOUND_CRITICAL : SOUND_NONE, (ms / CRITICAL_MS + 1) * CRITICAL_MS);
            pause_ms(STEP_MS);
            continue;
        }
        bean_beep_tone(NOTE_C7, false);
        sound_id_t id = next_sound();
        announce(id, plan[id].at);
        int32_t left = id == SOUND_NONE ? STEP_MS : (int32_t)(plan[id].at - now_ms());
        if (left >= STEP_MS)
        {
            pause_ms(STEP_MS);
            continue;
        }
        pause_ms(left > 0 ? left : 0);
        play(id, s.max_height);
        after(id);
    }
}

esp_err_t bean_signals_start(void)
{
    return xTaskCreatePinnedToCore(signals_task, "signals", 3072, NULL, 1, NULL, 0) == pdPASS ? ESP_OK : ESP_FAIL;
}
