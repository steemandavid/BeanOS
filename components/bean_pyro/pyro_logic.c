#include <string.h>

#include "pyro_logic.h"

void pyro_logic_init(pyro_logic_t *py)
{
    py->armed    = false; // B20: a fresh session is always safe
    py->fired    = false;
    py->channel  = -1;
    py->pulse_ms = -1;
}

static bool pyro_config_ok(int channel, int pulse_ms)
{
    // SAF-03 and SAF-04: a channel or pulse outside the FSD range never fires.
    return channel >= 0 && channel < PYRO_CHANNELS && pulse_ms >= PYRO_PULSE_MIN_MS &&
           pulse_ms <= PYRO_PULSE_MAX_MS;
}

bool pyro_logic_arm(pyro_logic_t *py, int channel, int pulse_ms)
{
    if (py->fired)
    {
        // B20: once a channel fired in this session, the pyro cannot be armed again.
        return false;
    }
    py->armed    = true;
    py->channel  = channel;
    py->pulse_ms = pulse_ms;
    return true;
}

void pyro_logic_disarm(pyro_logic_t *py)
{
    // SAF-05: disarm blocks firing immediately and is always allowed, including in flight.
    // The fired latch is kept: a channel that already fired stays fired.
    py->armed = false;
}

void pyro_auto_arm_reset(pyro_auto_arm_t *s)
{
    s->still_us = 0;
}

bool pyro_auto_arm_sample(pyro_auto_arm_t *s, bool still_upright, uint32_t dt_us)
{
    uint32_t hold_us = PYRO_AUTO_ARM_HOLD_MS * 1000U;
    if (!still_upright)
    {
        // FSD 480, SAF-06: "Bewegen herstart de 30 s" — movement or tilt restarts the hold.
        s->still_us = 0;
        return false;
    }
    if (s->still_us >= hold_us)
    {
        return true; // already complete: stay complete, do not overflow
    }
    uint32_t add = dt_us;
    if (add > hold_us - s->still_us)
    {
        add = hold_us - s->still_us; // saturate at the hold
    }
    s->still_us += add;
    return s->still_us >= hold_us;
}

void pyro_disarm_hold_reset(pyro_disarm_hold_t *s)
{
    s->tilted_us = 0;
}

bool pyro_disarm_hold_sample(pyro_disarm_hold_t *s, bool tilted_still, uint32_t dt_us)
{
    uint32_t hold_us = PYRO_DISARM_HOLD_MS * 1000U;
    if (!tilted_still)
    {
        // FSD 484, SAF-10: upright or moving restarts the hold; only a laid-down, still craft disarms.
        s->tilted_us = 0;
        return false;
    }
    if (s->tilted_us >= hold_us)
    {
        return true; // already complete: stay complete, do not overflow
    }
    uint32_t add = dt_us;
    if (add > hold_us - s->tilted_us)
    {
        add = hold_us - s->tilted_us; // saturate at the hold
    }
    s->tilted_us += add;
    return s->tilted_us >= hold_us;
}

bool pyro_arm_tilt_refused(bool recovery_single, float tilt_deg)
{
    // FL-16 (FSD 264): a parachute flight (pyros) may only be armed while the craft is upright.
    // "De logger waarschuwt alleen": a logger flight is never refused for tilt.
    return recovery_single && tilt_deg > PYRO_ARM_MAX_TILT_DEG;
}

bool pyro_web_arm_refused_password(const char *ap_password)
{
    // SAF-07 (FSD 481): while the public AP password is still the factory default, anyone on the
    // network could arm the pyros, so a web arm is refused. "Weigering met skybean123".
    // A NULL or empty password (an open AP) is at least as insecure, so refuse that too.
    if (ap_password == NULL || ap_password[0] == '\0')
    {
        return true;
    }
    return strcmp(ap_password, PYRO_AP_PASSWORD_DEFAULT) == 0;
}

bool pyro_web_arm_refused_switch(bool recovery_single, bool switch_confirmed)
{
    // SAF-09 (FSD 483): a pyro flight must be armed with the operator's confirmation that the
    // mechanical safety switch (fire cut-off or battery disconnect) is in place. "Wapenen zonder
    // bevestiging wordt geweigerd." A logger flight has no pyros, so no confirmation is needed.
    return recovery_single && !switch_confirmed;
}

static uint32_t arm_code_rng;

void pyro_arm_code_seed(uint32_t seed)
{
    // SAF-12: a zero seed (the PC tests) gives a fixed, deterministic stream.
    arm_code_rng = seed ? seed : 0x9E3779B9u;
}

static uint32_t arm_code_next(void)
{
    // 31-bit xorshift: a small, dependency-free PRNG good enough for a one-time display code.
    uint32_t x = arm_code_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    if (x == 0)
    {
        x = 0x9E3779B9u; // never sit in the all-zero fixed point
    }
    arm_code_rng = x;
    return x;
}

void pyro_arm_code_request(pyro_arm_code_t *s, int64_t now_ms)
{
    s->code      = (uint16_t)(PYRO_ARM_CODE_MIN + (int32_t)(arm_code_next() % PYRO_ARM_CODE_RANGE));
    s->issued_ms = now_ms;
    s->have      = true;
}

bool pyro_arm_code_ok(const pyro_arm_code_t *s, uint16_t entered, int64_t now_ms)
{
    // SAF-12 (FSD 486): the entered code must be the displayed one and still within the 60 s window.
    if (!s->have)
    {
        return false; // nothing displayed yet
    }
    if (entered < PYRO_ARM_CODE_MIN || entered >= PYRO_ARM_CODE_MIN + PYRO_ARM_CODE_RANGE)
    {
        return false; // not a 4-digit code
    }
    if (now_ms - s->issued_ms >= PYRO_ARM_CODE_TTL_MS)
    {
        return false; // expired after 60 s (a clock step back is treated as still valid)
    }
    return s->code == entered;
}

pyro_reason_t pyro_logic_event(pyro_logic_t *py, const pyro_context_t *ctx)
{
    if (ctx == NULL)
    {
        return PYRO_NOT_ARMED;
    }
    if (ctx->usb_powered)
    {
        // SAF-02: on the connector nothing may fire, even when armed and confirmed.
        return PYRO_USB;
    }
    if (!py->armed)
    {
        // SAF-03: not armed.
        return PYRO_NOT_ARMED;
    }
    if (!pyro_config_ok(py->channel, py->pulse_ms))
    {
        // SAF-03: an out-of-range channel or pulse never fires.
        return PYRO_BAD_CONFIG;
    }
    if (!ctx->recovery_set)
    {
        // SAF-03: no parachute recovery selected (logger).
        return PYRO_NO_RECOVERY;
    }
    if (!ctx->flight_confirmed)
    {
        // SAF-03: the flight is not confirmed yet.
        return PYRO_NOT_CONFIRMED;
    }
    if (!ctx->at_apogee)
    {
        // SAF-03: the phase does not allow a fire (the highest point is not reached).
        return PYRO_NOT_APOGEE;
    }
    if (py->fired)
    {
        // SAF-04: this channel already fired in this session.
        return PYRO_ALREADY_FIRED;
    }
    py->fired = true;
    return PYRO_FIRED;
}

pyro_state_t pyro_logic_state(const pyro_logic_t *py)
{
    if (py->fired)
    {
        return PYRO_STATE_FIRED;
    }
    return py->armed ? PYRO_STATE_ARMED : PYRO_STATE_SAFE;
}

const char *pyro_state_name(pyro_state_t state)
{
    switch (state)
    {
    case PYRO_STATE_ARMED:
        return "ARMED";
    case PYRO_STATE_FIRED:
        return "FIRED";
    default:
        return "SAFE";
    }
}

const char *pyro_reason_name(pyro_reason_t reason)
{
    switch (reason)
    {
    case PYRO_FIRED:
        return "FIRED";
    case PYRO_NOT_ARMED:
        return "NOT_ARMED";
    case PYRO_BAD_CONFIG:
        return "BAD_CONFIG";
    case PYRO_NO_RECOVERY:
        return "NO_RECOVERY";
    case PYRO_NOT_CONFIRMED:
        return "NOT_CONFIRMED";
    case PYRO_NOT_APOGEE:
        return "NOT_APOGEE";
    case PYRO_ALREADY_FIRED:
        return "ALREADY_FIRED";
    case PYRO_USB:
        return "USB";
    default:
        return "?";
    }
}
