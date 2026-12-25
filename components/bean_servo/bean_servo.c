// bean_servo.c — the device-side servo wrapper (FSD 13.1, ACT-05 / ACT-06 / ACT-07,
// and the servo half of ACT-03).
//
// servo_logic.c already decides, purely and PC-tested, whether a servo may move and to
// which position. This file owns the per-servo session state (the ACT-06 "moved" latch)
// and the ACT-05 config, and is the single place that WOULD drive a servo pin.
//
// FSD 703 / O2 / O15: the S0/S1 connector parts ran hot on this craft, so the pin drive
// is GATED OFF by default (servo_drive_enabled == false). Until it is turned on and the
// hardware is measured safe, no code path here touches a pin: the test and free-action
// calls report their decision, and the sim build records the would-drive. This keeps the
// whole V5 decision path live and testable now, with the risky act deliberately absent.

#include "bean_servo.h"
#include "servo_logic.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

const static char *TAG = "bean_servo";

// One state and one config per servo (S0 = slot 0, S1 = slot 1).
static servo_cfg_t cfg[SERVO_CHANNELS];
static servo_state_t state[SERVO_CHANNELS];
static servo_boot_ctx_t boot; // not fresh until bean_servo_init() says so
static esp_timer_handle_t test_timer[SERVO_CHANNELS]; // ends a test (ACT-07)
static SemaphoreHandle_t lock; // decision and movement together: a test must not end after a free action
static bool servo_ready         = false;
static bool servo_drive_enabled = false; // FSD 703 / O2 / O15: OFF by default

#ifdef BEAN_SERVO_SIM
// Instead of driving a pin, record what would have been driven.
static int sim_last_slot    = -1; // -1 until a would-drive
static uint16_t sim_last_us = SERVO_NO_DRIVE;
static int sim_drive_count  = 0;
#endif

static void servo_would_drive(int slot, uint16_t us);

static void test_done(void *arg)
{
    int slot = (int)(intptr_t)arg;
    xSemaphoreTake(lock, portMAX_DELAY);
    servo_would_drive(slot, servo_test_position(&cfg[slot], &state[slot], UINT32_MAX));
    xSemaphoreGive(lock);
}

esp_err_t bean_servo_init(bool fresh)
{
    if (lock == NULL)
        lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(lock != NULL, ESP_ERR_NO_MEM, TAG, "No memory for the lock");

    for (int i = 0; i < SERVO_CHANNELS; i++)
    {
        const esp_timer_create_args_t args = { .callback = test_done,
                                               .arg      = (void *)(intptr_t)i,
                                               .name     = "servo_test" };
        if (test_timer[i] == NULL)
            ESP_RETURN_ON_ERROR(esp_timer_create(&args, &test_timer[i]), TAG, "Timer failed");
        cfg[i].rest_us   = SERVO_REST_DEFAULT_US;
        cfg[i].active_us = SERVO_ACTIVE_DEFAULT_US;
        cfg[i].motion_ms = SERVO_MOTION_DEFAULT_MS;
        servo_session_init(&state[i]);
    }
    boot.fresh_boot     = fresh;
    servo_drive_enabled = false; // OFF until O2/O15 are measured and it is enabled
    servo_ready         = true;
    ESP_LOGI(TAG, "Servo wrapper ready: drive GATED OFF (FSD 703, O2/O15 pending)");
    // No movement yet: the rest position of this craft comes with bean_servo_set_cfg()
    return ESP_OK;
}

void bean_servo_set_cfg(int slot, int32_t rest_us, int32_t active_us, uint32_t motion_ms)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return;
    if (!servo_pulse_in_range(rest_us) || !servo_pulse_in_range(active_us))
        ESP_LOGW(TAG, "Servo %d position outside %d to %d us, limited", slot, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
    xSemaphoreTake(lock, portMAX_DELAY);
    cfg[slot].rest_us   = servo_clamp_pulse(rest_us);
    cfg[slot].active_us = servo_clamp_pulse(active_us);
    cfg[slot].motion_ms = servo_clamp_motion_ms(motion_ms);
    // ACT-06: rest before start. After a restart in flight servo_position() gives SERVO_NO_DRIVE
    if (!servo_has_moved(&state[slot]))
        servo_would_drive(slot, servo_position(&cfg[slot], &state[slot], &boot));
    xSemaphoreGive(lock);
}

void bean_servo_get_cfg(int slot, servo_cfg_t *out)
{
    if (out == NULL || !servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return;
    xSemaphoreTake(lock, portMAX_DELAY); // a struct copy while set_cfg writes it can tear
    *out = cfg[slot];
    xSemaphoreGive(lock);
}

// The single point that would drive a pin. In the gated build it does nothing and, in sim,
// records the would-drive. When O2/O15 are resolved this is the one function that gains
// the real PWM, and the only one that needs the pin map — every other path funnels here.
// FL-13: called with the lock held and also from the flight task, so no messages here: the serial
// port can be slow.
static void servo_would_drive(int slot, uint16_t us)
{
    if (us == SERVO_NO_DRIVE)
        return; // nothing to command; leave the line alone (ACT-06 safe default)
    if (!servo_drive_enabled)
    {
        // Gated off (FSD 703 / O2 / O15): do not touch hardware.
#ifdef BEAN_SERVO_SIM
        sim_last_slot = slot;
        sim_last_us   = us;
        sim_drive_count++;
#endif
        return;
    }
    // Drive-enabled path: intentionally empty until O2/O15 are measured. This is the
    // one place a servo pin will be driven, added here only when the hardware is safe.
}

bool bean_servo_test(int slot, servo_phase_t phase)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return false;
    // ACT-07: test only in PRELAUNCH; every other phase is an error.
    if (!servo_test_allowed(phase))
    {
        ESP_LOGW(TAG, "Servo %d test refused: not PRELAUNCH (ACT-07)", slot);
        return false;
    }
    // To the active position now; test_done() brings it back to rest after the motion time
    xSemaphoreTake(lock, portMAX_DELAY);
    esp_timer_stop(test_timer[slot]); // an error only means that no test was running
    bool started = esp_timer_start_once(test_timer[slot], cfg[slot].motion_ms * 1000ULL) == ESP_OK;
    if (started) // without the timer it would never return
        servo_would_drive(slot, servo_test_position(&cfg[slot], &state[slot], 0));
    uint16_t us = cfg[slot].active_us;
    xSemaphoreGive(lock);
    if (started && !servo_drive_enabled)
        ESP_LOGW(TAG, "Servo %d test would drive %u us (gated OFF, O2/O15 pending)", slot, (unsigned)us);
    return started;
}

bool bean_servo_free_action(int slot, servo_phase_t phase)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return false;
    // ACT-03: confirmed flight, at most once, not after a restart in flight; or after landing.
    // The latch is set only when the move is actually allowed, so a refused attempt never latches.
    xSemaphoreTake(lock, portMAX_DELAY);
    bool allowed = servo_move_allowed(phase, &state[slot], &boot);
    if (allowed)
    {
        servo_mark_moved(&state[slot]); // ACT-06: now latched, will not return
        servo_would_drive(slot, servo_clamp_pulse(cfg[slot].active_us));
    }
    xSemaphoreGive(lock);
    return allowed; // the flight task notes the result in events.txt
}

uint16_t bean_servo_position(int slot)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return SERVO_NO_DRIVE;
    return servo_position(&cfg[slot], &state[slot], &boot);
}

bool bean_servo_has_moved(int slot)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return false;
    return servo_has_moved(&state[slot]);
}

void bean_servo_session_init(void)
{
    if (!servo_ready)
        return;
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int i = 0; i < SERVO_CHANNELS; i++)
        esp_timer_stop(test_timer[i]); // a test of the previous session must not drive the new one
    servo_session_begin(state, SERVO_CHANNELS, &boot);
    for (int i = 0; i < SERVO_CHANNELS; i++)
        servo_would_drive(i, servo_position(&cfg[i], &state[i], &boot)); // ACT-06: rest before start
    xSemaphoreGive(lock);
}

bool bean_servo_fresh_boot(void)
{
    return boot.fresh_boot;
}

void bean_servo_set_drive_enabled(bool enabled)
{
    servo_drive_enabled = enabled;
}

bool bean_servo_drive_enabled(void)
{
    return servo_drive_enabled;
}

#ifdef BEAN_SERVO_SIM
void bean_servo_sim_reset(void)
{
    sim_last_slot   = -1;
    sim_last_us     = SERVO_NO_DRIVE;
    sim_drive_count = 0;
}
int bean_servo_sim_last_slot(void)
{
    return sim_last_slot;
}
uint16_t bean_servo_sim_last_us(void)
{
    return sim_last_us;
}
int bean_servo_sim_drive_count(void)
{
    return sim_drive_count;
}
#endif
