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
#include "esp_log.h"

const static char *TAG = "bean_servo";

// One state and one config per servo (S0 = slot 0, S1 = slot 1).
static servo_cfg_t    cfg[SERVO_CHANNELS];
static servo_state_t  state[SERVO_CHANNELS];
static bool           fresh_boot = true; // assume a real prelaunch until told otherwise
static bool           servo_ready = false;
static bool           servo_drive_enabled = false; // FSD 703 / O2 / O15: OFF by default

#ifdef BEAN_SERVO_SIM
// Instead of driving a pin, record what would have been driven.
static int       sim_last_slot = -1; // -1 until a would-drive
static uint16_t  sim_last_us = SERVO_NO_DRIVE;
static int       sim_drive_count = 0;
#endif

esp_err_t bean_servo_init(void)
{
    for (int i = 0; i < SERVO_CHANNELS; i++)
    {
        cfg[i].rest_us = SERVO_REST_DEFAULT_US;
        cfg[i].active_us = SERVO_ACTIVE_DEFAULT_US;
        cfg[i].motion_ms = SERVO_MOTION_DEFAULT_MS;
        servo_session_init(&state[i]); // ACT-06: rest before start
    }
    fresh_boot = true;
    servo_drive_enabled = false; // OFF until O2/O15 are measured and it is enabled
    servo_ready = true;
    ESP_LOGI(TAG, "Servo wrapper ready: drive GATED OFF (FSD 703, O2/O15 pending)");
    return ESP_OK;
}

void bean_servo_set_cfg(int slot, uint16_t rest_us, uint16_t active_us, uint32_t motion_ms)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return;
    cfg[slot].rest_us = servo_clamp_pulse(rest_us);
    cfg[slot].active_us = servo_clamp_pulse(active_us);
    cfg[slot].motion_ms = servo_clamp_motion_ms(motion_ms);
}

void bean_servo_get_cfg(int slot, servo_cfg_t *out)
{
    if (out == NULL || !servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return;
    *out = cfg[slot];
}

// The single point that would drive a pin. In the gated build it only logs and, in sim,
// records the would-drive. When O2/O15 are resolved this is the one function that gains
// the real PWM, and the only one that needs the pin map — every other path funnels here.
static void servo_would_drive(int slot, uint16_t us)
{
    if (us == SERVO_NO_DRIVE)
        return; // nothing to command; leave the line alone (ACT-06 safe default)
    if (!servo_drive_enabled)
    {
        // Gated off (FSD 703 / O2 / O15): report, do not touch hardware.
        ESP_LOGW(TAG, "Servo %d would drive %u us (gated OFF, O2/O15 pending)", slot, (unsigned)us);
#ifdef BEAN_SERVO_SIM
        sim_last_slot = slot;
        sim_last_us = us;
        sim_drive_count++;
#endif
        return;
    }
    // Drive-enabled path: intentionally empty until O2/O15 are measured. This is the
    // one place a servo pin will be driven, added here only when the hardware is safe.
    ESP_LOGI(TAG, "Servo %d drive enabled; commanding %u us", slot, (unsigned)us);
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
    // A test slews the servo to its active position and back; the would-drive target is
    // the active endpoint. (Rest-before-start is re-established by the next session.)
    servo_would_drive(slot, servo_clamp_pulse(cfg[slot].active_us));
    return true;
}

bool bean_servo_free_action(int slot, servo_phase_t phase)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return false;
    // ACT-03: confirmed flight, at most once; after landing. The latch is set only when
    // the move is actually allowed, so a refused attempt never latches.
    if (!servo_move_allowed(phase, &state[slot]))
    {
        ESP_LOGW(TAG, "Servo %d free action refused in this phase (ACT-03)", slot);
        return false;
    }
    servo_mark_moved(&state[slot]); // ACT-06: now latched, will not return
    servo_would_drive(slot, servo_clamp_pulse(cfg[slot].active_us));
    return true;
}

uint16_t bean_servo_position(int slot)
{
    if (!servo_ready || slot < 0 || slot >= SERVO_CHANNELS)
        return SERVO_NO_DRIVE;
    servo_boot_ctx_t boot;
    boot.fresh_boot = fresh_boot;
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
    for (int i = 0; i < SERVO_CHANNELS; i++)
        servo_session_init(&state[i]); // ACT-06: rest before a real prelaunch
}

void bean_servo_set_fresh_boot(bool fresh)
{
    fresh_boot = fresh;
}

bool bean_servo_fresh_boot(void)
{
    return fresh_boot;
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
    sim_last_slot = -1;
    sim_last_us = SERVO_NO_DRIVE;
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
