#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "pyro_logic.h"

void pyro_logic_init(pyro_logic_t *py)
{
    py->armed    = false; // B20: a fresh session is always safe
    py->fired    = false;
    py->channel  = -1;
    py->pulse_ms = -1;
    py->session  = 0;
}

static bool pyro_config_ok(int channel, int pulse_ms)
{
    // SAF-03 and SAF-04: a channel or pulse outside the FSD range never fires.
    return channel >= 0 && channel < PYRO_CHANNELS && pulse_ms >= PYRO_PULSE_MIN_MS && pulse_ms <= PYRO_PULSE_MAX_MS;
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
    py->session++;
}

bool pyro_logic_can_arm(const pyro_logic_t *py, int channel, int pulse_ms)
{
    return !py->fired && pyro_config_ok(channel, pulse_ms);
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
    s->wrong     = 0;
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

bool pyro_arm_code_use(pyro_arm_code_t *s, uint16_t entered, int64_t now_ms)
{
    if (pyro_arm_code_ok(s, entered, now_ms))
    {
        s->have = false; // single use
        return true;
    }
    bool guess = entered >= PYRO_ARM_CODE_MIN && entered < PYRO_ARM_CODE_MIN + PYRO_ARM_CODE_RANGE;
    if (s->have && guess && ++s->wrong >= PYRO_ARM_CODE_MAX_WRONG)
    {
        s->have = false;
    }
    return false;
}

// SAF-11 (FSD 485): compare two host parts of the given lengths, case-insensitively, without
// assuming NUL termination (the hosts are slices of header strings).
static bool host_equals(const char *a, size_t a_len, const char *b, size_t b_len)
{
    if (a_len != b_len)
    {
        return false;
    }
    for (size_t i = 0; i < a_len; i++)
    {
        char ca = a[i];
        char cb = b[i];
        if (ca >= 'A' && ca <= 'Z')
        {
            ca = (char)(ca - 'A' + 'a');
        }
        if (cb >= 'A' && cb <= 'Z')
        {
            cb = (char)(cb - 'A' + 'a');
        }
        if (ca != cb)
        {
            return false;
        }
    }
    return true;
}

// SAF-11 (FSD 485): parse an authority (host, with an optional :port) out of a header value.
// host_len_out receives the host length (without the port); port_out the port, or 80 when the
// header had none. An IPv6 bracket, an empty host, or a bad port is rejected.
static bool authority_parse(const char *value, size_t *host_len_out, unsigned *port_out)
{
    if (value == NULL || value[0] == '\0' || value[0] == '[')
    {
        return false;
    }
    size_t len = 0;
    while (value[len] != '\0' && value[len] != ':' && value[len] != ' ' && value[len] != '/')
    {
        len++;
    }
    if (len == 0)
    {
        return false;
    }
    unsigned port = 80;
    if (value[len] == ':')
    {
        char *end = NULL;
        long p    = strtol(value + len + 1, &end, 10);
        if (end == value + len + 1 || p <= 0 || p > 65535)
        {
            return false;
        }
        port = (unsigned)p;
    }
    *host_len_out = len;
    *port_out     = port;
    return true;
}

bool pyro_web_origin_allowed(const char *origin, const char *host)
{
    // SAF-11 (FSD 485): no Origin header (curl, the ground station, a redirect) is allowed.
    // With an Origin, it must name the same authority the request arrived on (its Host header).
    // B27 (FSD 13.2): the "null" origin of a file:// page is allowed too: that page lives on
    // the craft's own USB stick, not on a foreign site.
    if (origin == NULL || origin[0] == '\0')
    {
        return true;
    }
    if (strcmp(origin, "null") == 0)
    {
        return true;
    }
    const char *auth = NULL;
    if (strncmp(origin, "http://", 7) == 0)
    {
        auth = origin + 7;
    }
    else if (strncmp(origin, "https://", 8) == 0)
    {
        auth = origin + 8;
    }
    else
    {
        return false; // another scheme (ftp://, ...): not our host
    }
    // The Origin is a bare authority; a '/' (a path) or an '@' (credentials) makes it not one.
    size_t auth_len = strlen(auth);
    if (memchr(auth, '/', auth_len) != NULL)
    {
        return false;
    }
    if (memchr(auth, '@', auth_len) != NULL)
    {
        return false;
    }
    size_t a_host_len = 0;
    unsigned a_port   = 80;
    size_t b_host_len = 0;
    unsigned b_port   = 80;
    if (!authority_parse(auth, &a_host_len, &a_port))
    {
        return false;
    }
    if (!authority_parse(host, &b_host_len, &b_port))
    {
        return false; // no usable Host header: a command that carries an Origin cannot be verified
    }
    if (a_port != b_port)
    {
        return false;
    }
    return host_equals(auth, a_host_len, host, b_host_len);
}

bool pyro_web_session_valid(const char *stored, const char *presented, int64_t now_ms, int64_t expiry_ms)
{
    // SAF-11 (FSD 485): a stored (non-empty) session must be presented, and not expired.
    if (stored == NULL || stored[0] == '\0')
    {
        return false;
    }
    if (presented == NULL || presented[0] == '\0')
    {
        return false;
    }
    if (now_ms >= expiry_ms)
    {
        return false; // the session is over
    }
    size_t stored_len    = strlen(stored);
    size_t presented_len = strlen(presented);
    unsigned diff        = 0;
    size_t min_len       = stored_len < presented_len ? stored_len : presented_len;
    for (size_t i = 0; i < min_len; i++)
    {
        diff |= (unsigned)(unsigned char)stored[i] ^ (unsigned)(unsigned char)presented[i];
    }
    diff |= (stored_len == presented_len) ? 0u : 1u;
    return diff == 0u;
}

void pyro_dual_init(pyro_dual_t *d, float main_alt_m, bool fl17)
{
    // FSD 461: the set altitude is clamped to 50..500 m; 150 m is the default the config layer uses.
    if (main_alt_m < PYRO_DUAL_MAIN_ALT_MIN_M)
    {
        main_alt_m = PYRO_DUAL_MAIN_ALT_MIN_M;
    }
    if (main_alt_m > PYRO_DUAL_MAIN_ALT_MAX_M)
    {
        main_alt_m = PYRO_DUAL_MAIN_ALT_MAX_M;
    }
    d->main_alt_m = main_alt_m;
    d->fl17       = fl17; // FSD 265: FL-17 is an explicit choice, default off
    pyro_dual_reset(d);
}

void pyro_dual_reset(pyro_dual_t *d)
{
    // B20: fresh session, nothing fired, no time accumulated.
    d->drogue_fired   = false;
    d->drogue_us      = 0;
    d->main_requested = false;
    d->main_ended     = false;
    d->main_fired     = false;
    d->fast_descent   = false;
    d->baro_lost      = false;
    d->fast_us        = 0;
    d->lost_us        = 0;
    d->below_us       = 0;
    d->last_us        = 0;
}

void pyro_dual_drogue_fired(pyro_dual_t *d, uint64_t now_us)
{
    if (d->drogue_fired)
    {
        return; // the first fire is the reference time (SAF-04: one fire per channel)
    }
    d->drogue_fired = true;
    d->drogue_us    = now_us;
    d->below_us     = 0; // the 300 ms windows start at the fire
    d->fast_us      = 0;
    d->lost_us      = 0;
    d->last_us      = now_us;
}

// Continuous time of a condition: saturates at the limit, restarts when the condition ends
static uint32_t hold_time(uint32_t held_us, bool condition, uint64_t dt_us, uint32_t limit_us)
{
    if (!condition)
    {
        return 0;
    }
    return dt_us >= limit_us - held_us ? limit_us : held_us + (uint32_t)dt_us;
}

bool pyro_dual_sample(pyro_dual_t *d, uint64_t now_us, float altitude_m, float v_down_m_s, bool baro_ok)
{
    if (d->main_requested || d->main_fired)
    {
        return false; // already handed to the executor, or fired (B20)
    }
    if (!d->drogue_fired)
    {
        // Hard gate: the main parachute never fires without the drogue (FSD 257, FL-09).
        return false;
    }
    // Also zero in the first step after a restart, so that one sample never counts as the whole 300 ms
    uint64_t dt = now_us >= d->last_us ? now_us - d->last_us : 0;
    d->last_us  = now_us;
    // FL-08 (FSD 256): 300 ms below the set altitude without interruption. FL-17: the same for the speed.
    const uint32_t below_limit = PYRO_DUAL_BELOW_MS * 1000U, fast_limit = PYRO_DUAL_FL17_PERSIST_MS * 1000U;
    d->below_us = hold_time(d->below_us, baro_ok && altitude_m < d->main_alt_m, dt, below_limit);
    d->fast_us  = hold_time(d->fast_us, baro_ok && v_down_m_s > PYRO_DUAL_FL17_RATE_M_S, dt, fast_limit);
    d->lost_us  = hold_time(d->lost_us, !baro_ok, dt, PYRO_DUAL_BARO_LOST_MS * 1000U);

    // Signed: the pulse can be slightly newer than this sample, or lie before the zero of the clock after a restart
    int64_t since     = (int64_t)(now_us - d->drogue_us);
    uint64_t since_us = since > 0 ? (uint64_t)since : 0;
    // FL-08 + FL-09 (FSD 256/257): at least 2 s after the drogue, which also lets the ejection
    // pressure pulse settle (FSD 282).
    bool height_due = d->below_us >= below_limit && since_us >= PYRO_DUAL_MAIN_DELAY_MS * 1000ULL;
    // FL-17 (FSD 265): 3 s after the drogue still faster than 50 m/s, so the drogue did not open.
    // The altitude condition is waived.
    bool fast_due   = d->fl17 && d->fast_us >= fast_limit && since_us >= PYRO_DUAL_FL17_HOLD_MS * 1000ULL;
    bool lost_due   = d->lost_us >= PYRO_DUAL_BARO_LOST_MS * 1000U && since_us >= PYRO_DUAL_MAIN_DELAY_MS * 1000ULL;
    d->fast_descent = fast_due && !height_due;
    d->baro_lost    = lost_due;
    return height_due || fast_due || lost_due;
}

void pyro_dual_main_requested(pyro_dual_t *d)
{
    d->main_requested = true;
}

void pyro_dual_main_result(pyro_dual_t *d, bool fired)
{
    d->main_ended = true;
    d->main_fired = fired;
}

bool pyro_dual_log_fast(const pyro_dual_t *d, float altitude_m, float v_down_m_s)
{
    if (d->main_ended)
    {
        return false;
    }
    float margin = v_down_m_s > PYRO_DUAL_FAST_MIN_M ? v_down_m_s : PYRO_DUAL_FAST_MIN_M; // 1 s of descent
    if (d->lost_us > 0)
    {
        return true;
    }
    // At free fall, 10 m/s below the FL-17 rate is also about 1 s before it
    return altitude_m < d->main_alt_m + margin || (d->fl17 && v_down_m_s > PYRO_DUAL_FL17_RATE_M_S - 10.0f);
}

bool pyro_dual_main_fired(const pyro_dual_t *d)
{
    return d->main_fired;
}

// Every gate, without latching anything
static pyro_reason_t check_gates(const pyro_logic_t *py, const pyro_context_t *ctx, bool require_apogee)
{
    if (ctx == NULL)
    {
        return PYRO_NOT_ARMED;
    }
    if (ctx->usb_powered && !ctx->flight_confirmed)
    {
        // SAF-02: on the connector nothing may fire. In a confirmed flight the pin does not count: there is no
        // cable, and a wrong reading must never cost a parachute (David, 2026-12-22).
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
        // SAF-03: not a pyro flight (logger).
        return PYRO_NO_RECOVERY;
    }
    if (!ctx->flight_confirmed)
    {
        // SAF-03: the flight is not confirmed yet.
        return PYRO_NOT_CONFIRMED;
    }
    if (require_apogee && !ctx->at_apogee)
    {
        // SAF-03: the phase does not allow a fire (the highest point is not reached).
        return PYRO_NOT_APOGEE;
    }
    if (py->fired)
    {
        // SAF-04: this channel already fired in this session.
        return PYRO_ALREADY_FIRED;
    }
    return PYRO_FIRED;
}

static pyro_reason_t pyro_logic_event_impl(pyro_logic_t *py, const pyro_context_t *ctx, bool require_apogee)
{
    pyro_reason_t reason = check_gates(py, ctx, require_apogee);
    if (reason == PYRO_FIRED)
    {
        py->fired = true;
    }
    return reason;
}

pyro_reason_t pyro_logic_event(pyro_logic_t *py, const pyro_context_t *ctx)
{
    // The drogue channel of a (single or dual) deploy fires at the confirmed apogee.
    return pyro_logic_event_impl(py, ctx, true);
}

pyro_reason_t pyro_logic_event_main(pyro_logic_t *py, const pyro_context_t *ctx)
{
    // V4 dual deploy (FSD 256-257): the main parachute fires below the set altitude, not at
    // the apogee; that timing is the pyro_dual_t decision. Every other SAF gate is identical,
    // and ctx->recovery_set must then mean "dual deploy selected" (a single deploy has no
    // main parachute and may never fire one).
    return pyro_logic_event_impl(py, ctx, false);
}

pyro_reason_t pyro_fire_request(pyro_fire_t *f,
                                const pyro_logic_t *py,
                                const pyro_context_t *ctx,
                                bool apogee_gate,
                                uint64_t now_us,
                                uint32_t delay_ms)
{
    pyro_reason_t reason = check_gates(py, ctx, apogee_gate);
    if (reason != PYRO_FIRED)
    {
        return reason;
    }
    f->session = py->session;
    f->due_us  = now_us + delay_ms * 1000ULL;
    return PYRO_PENDING;
}

pyro_reason_t pyro_fire_step(pyro_fire_t *f, pyro_logic_t *py, bool on_bench, uint64_t now_us)
{
    if (!py->armed || py->session != f->session)
    {
        return PYRO_CANCELLED;
    }
    if (now_us < f->due_us)
    {
        return PYRO_PENDING;
    }
    if (on_bench)
    {
        return PYRO_USB;
    }
    // Recovery, confirmation and phase were checked by the request; a landing disarms
    const pyro_context_t ctx = { .recovery_set = true, .flight_confirmed = true, .at_apogee = true };
    return pyro_logic_event(py, &ctx);
}

void pyro_logic_resume(pyro_logic_t *py, const pyro_logic_t *kept, float outage_s)
{
    pyro_logic_init(py);
    py->fired = kept->fired;
    if (pyro_config_ok(kept->channel, kept->pulse_ms))
    {
        py->channel  = kept->channel;
        py->pulse_ms = kept->pulse_ms;
        py->armed    = kept->armed && outage_s >= 0.0f && outage_s <= PYRO_RESUME_MAX_OUTAGE_S;
    }
}

bool pyro_resume_may_fire(bool baro_ok, bool baro_settled, uint64_t since_us, float altitude_m)
{
    if (!baro_settled)
    { // No fresh height. A failed barometer must not cost the parachute
        return since_us >= PYRO_RESUME_SETTLE_MS * 1000ULL;
    }
    return !baro_ok || altitude_m > PYRO_RESUME_MIN_M;
}

pyro_state_t pyro_logic_state(const pyro_logic_t *py)
{
    if (py->fired)
    {
        return PYRO_STATE_FIRED;
    }
    return py->armed ? PYRO_STATE_ARMED : PYRO_STATE_SAFE;
}

void pyro_set_init(pyro_set_t *s)
{
    for (int i = 0; i < PYRO_CHANNELS; i++)
        pyro_logic_init(&s->ch[i]);
}

bool pyro_set_can_arm(const pyro_set_t *s, const bool used[PYRO_CHANNELS], int pulse_ms)
{
    if (s == NULL || used == NULL)
        return false;
    for (int i = 0; i < PYRO_CHANNELS; i++)
        if (used[i] && !pyro_logic_can_arm(&s->ch[i], i, pulse_ms))
            return false;
    return true;
}

bool pyro_set_arm(pyro_set_t *s, const bool used[PYRO_CHANNELS], int pulse_ms)
{
    if (!pyro_set_can_arm(s, used, pulse_ms))
        return false;
    for (int i = 0; i < PYRO_CHANNELS; i++)
        if (used[i])
            pyro_logic_arm(&s->ch[i], i, pulse_ms);
    return true;
}

void pyro_set_disarm(pyro_set_t *s)
{
    for (int i = 0; i < PYRO_CHANNELS; i++)
        pyro_logic_disarm(&s->ch[i]);
}

bool pyro_set_slot_fired(const pyro_set_t *s, int channel)
{
    return s != NULL && channel >= 0 && channel < PYRO_CHANNELS && s->ch[channel].fired;
}

bool pyro_set_any_fired(const pyro_set_t *s)
{
    for (int i = 0; i < PYRO_CHANNELS; i++)
        if (s->ch[i].fired)
            return true;
    return false;
}

pyro_state_t pyro_set_state(const pyro_set_t *s)
{
    pyro_state_t worst = PYRO_STATE_SAFE;
    for (int i = 0; i < PYRO_CHANNELS; i++)
    {
        pyro_state_t state = pyro_logic_state(&s->ch[i]);
        if (state > worst)
            worst = state;
    }
    return worst;
}

void pyro_set_resume(pyro_set_t *s, const pyro_set_t *kept, float outage_s)
{
    pyro_set_init(s);
    if (kept == NULL)
        return;
    for (int i = 0; i < PYRO_CHANNELS; i++)
        pyro_logic_resume(&s->ch[i], &kept->ch[i], outage_s);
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
    case PYRO_PENDING:
        return "PENDING";
    case PYRO_BUSY:
        return "BUSY";
    case PYRO_CANCELLED:
        return "CANCELLED";
    default:
        return "?";
    }
}
