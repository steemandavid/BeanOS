// servo_logic.c — the pure servo decisions of FSD 13.1 (ACT-05, ACT-06, ACT-07, and the
// servo half of ACT-03).
//
// No RTOS, no hardware, no configuration access: the PC tests
// (tests/host/test_servo.py) compile this exact file and drive these exact functions, so
// the "should the servo move, and to where" logic is verified without a pin. The device
// half (bean_servo.c) owns the actual drive and is gated OFF by default (FSD 703,
// O2/O15: the S0/S1 connector parts ran hot).

#include "servo_logic.h"

uint16_t servo_clamp_pulse(uint16_t us)
{
    if (us < SERVO_PULSE_MIN_US)
        return SERVO_PULSE_MIN_US;
    if (us > SERVO_PULSE_MAX_US)
        return SERVO_PULSE_MAX_US;
    return us;
}

uint16_t servo_clamp_motion_ms(uint32_t ms)
{
    if (ms < SERVO_MOTION_MIN_MS)
        return SERVO_MOTION_MIN_MS;
    if (ms > SERVO_MOTION_MAX_MS)
        return SERVO_MOTION_MAX_MS;
    return (uint16_t)ms;
}

bool servo_config_in_range(const servo_cfg_t *cfg)
{
    if (cfg == NULL)
        return false;
    if (cfg->rest_us < SERVO_PULSE_MIN_US || cfg->rest_us > SERVO_PULSE_MAX_US)
        return false;
    if (cfg->active_us < SERVO_PULSE_MIN_US || cfg->active_us > SERVO_PULSE_MAX_US)
        return false;
    if (cfg->motion_ms < SERVO_MOTION_MIN_MS || cfg->motion_ms > SERVO_MOTION_MAX_MS)
        return false;
    return true;
}

void servo_session_init(servo_state_t *s)
{
    if (s == NULL)
        return;
    s->moved = false; // ACT-06: before start the servo sits at rest (un-moved)
}

bool servo_test_allowed(servo_phase_t phase)
{
    // ACT-07: test only in PRELAUNCH; every other phase is an error.
    return phase == SERVO_PHASE_PRELAUNCH;
}

bool servo_move_allowed(servo_phase_t phase, const servo_state_t *s)
{
    bool moved = (s != NULL) && s->moved;
    switch (phase)
    {
    case SERVO_PHASE_PRELAUNCH:
        return false; // ACT-03: a free action needs a confirmed flight, not the ground
    case SERVO_PHASE_INFLIGHT:
        return !moved; // ACT-03: at most once this session (the ACT-06 latch)
    case SERVO_PHASE_LANDED:
        return true; // ACT-03: servos may move after landing
    default:
        return false; // an unknown phase refuses, never drives
    }
}

void servo_mark_moved(servo_state_t *s)
{
    if (s != NULL)
        s->moved = true;
}

bool servo_has_moved(const servo_state_t *s)
{
    return (s != NULL) && s->moved;
}

uint16_t servo_position(const servo_cfg_t *cfg, const servo_state_t *s, const servo_boot_ctx_t *boot)
{
    const uint16_t rest_us = (cfg != NULL) ? cfg->rest_us : SERVO_REST_DEFAULT_US;
    const uint16_t active_us = (cfg != NULL) ? cfg->active_us : SERVO_ACTIVE_DEFAULT_US;

    // ACT-06, the safe default: a restart in flight erases the "moved" latch (RAM only),
    // so we cannot tell a moved servo from an un-moved one. The one action we must never
    // take is a return to rest on a servo that already moved, so a non-fresh boot commands
    // nothing at all rather than a position.
    if (boot != NULL && !boot->fresh_boot)
        return SERVO_NO_DRIVE;

    // Moved this session: hold the active position (ACT-06 no-return).
    if (servo_has_moved(s))
        return servo_clamp_pulse(active_us);

    // Fresh prelaunch boot, not yet moved: rest position (ACT-06 before start).
    return servo_clamp_pulse(rest_us);
}
