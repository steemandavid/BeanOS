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
