// act_logic.c — the per-channel decisions of FSD 13.1 (V5 part 2): ACT-01 the
// channel functions, ACT-02 the free-action trigger/delay/minimum altitude,
// ACT-03 the once-per-confirmed-flight rule (with the servo-after-landing clause),
// ACT-04 recovery winning over a free action, ACT-09 the absence of a
// "motor" function, and ACT-10 the back-up that always follows its parachute. Pure C: no RTOS, no hardware, no configuration access, so
// the PC tests (tests/host/test_act.py) run the exact same code as the device.

#include "act_logic.h"

// Latch one channel: it is triggered and its delay starts running (ACT-02).
static void latch_channel(act_t *a, int i, uint64_t now)
{
    a->ch[i].status   = ACT_ST_LATCHED;
    a->ch[i].latch_us = now;
}

// A free action may fire now when the flight was confirmed (ACT-03), the
// minimum altitude holds (ACT-02), and the phase fits the trigger: a pyro must
// never fire on the ground (SAF-03) unless the trigger is "landing" itself
// (ACT-02 lists it), and a servo may move again after landing (ACT-03).
static bool fireable(act_channel_t ch, const act_ch_t *c, const act_ctx_t *ctx)
{
    if (!c->was_confirmed)
        return false;
    // The minimum altitude is a hard floor, except for a descent trigger where it
    // is the crossing level itself (fire at/below it); the floor would block it.
    if (c->cfg.trig != ACT_TRIG_ALT_DOWN && ctx->height_m < c->cfg.min_alt_m)
        return false;
    // B36: close to the ground, or without a trusted height, a pyro could fire after touchdown
    if (act_is_pyro(ch) && ctx->phase == ACT_PHASE_DESCENT &&
        !(ctx->height_ok && ctx->height_m >= ACT_PYRO_DESCENT_MIN_M))
        return false;
    if (act_is_pyro(ch))
        return c->cfg.trig == ACT_TRIG_LANDED ? ctx->phase == ACT_PHASE_LANDED : ctx->phase != ACT_PHASE_LANDED;
    return true;
}

bool act_is_pyro(act_channel_t ch)
{
    return ch < ACT_PYRO_CHANNELS;
}

int act_used_pyros(const act_cfg_t cfgs[ACT_CHANNELS], bool used[ACT_PYRO_CHANNELS])
{
    if (used == NULL)
        return 0;
    for (int i = 0; i < ACT_PYRO_CHANNELS; i++)
        used[i] = false;
    if (cfgs == NULL)
        return 0;
    int n = 0;
    for (int i = 0; i < ACT_PYRO_CHANNELS; i++)
        if (cfgs[i].fn != ACT_FN_OFF)
        {
            used[i] = true;
            n++;
        }
    return n;
}

const act_cfg_t *act_cfg_of(const act_t *a, act_channel_t ch)
{
    if (a == NULL || ch >= ACT_CHANNELS)
        return NULL;
    return &a->ch[ch].cfg;
}

act_status_t act_status(const act_t *a, act_channel_t ch)
{
    if (a == NULL || ch >= ACT_CHANNELS)
        return ACT_ST_IDLE;
    return a->ch[ch].status;
}

bool act_backup_pending(const act_t *a)
{
    if (a == NULL)
        return false;
    for (int i = 0; i < ACT_CHANNELS; i++)
        if (a->ch[i].cfg.fn == ACT_FN_BACKUP && (a->ch[i].status == ACT_ST_LATCHED || a->ch[i].status == ACT_ST_DUE))
            return true;
    return false;
}

// ---------------------------------------------------------------------------
// Validation (ACT-01 / ACT-08 / ACT-09)
// ---------------------------------------------------------------------------

bool act_cfg_ok(const act_cfg_t *cfg)
{
    if (cfg == NULL)
        return false;
    if (cfg->fn < ACT_FN_OFF || cfg->fn > ACT_FN_FREE)
        return false; // ACT-09: no other function exists (no "motor" until V8)
    if (cfg->trig < ACT_TRIG_START || cfg->trig > ACT_TRIG_LANDED)
        return false;
    if (cfg->backup_of != ACT_BACKUP_DROGUE && cfg->backup_of != ACT_BACKUP_MAIN)
        return false; // ACT-10: a back-up follows the drogue or the main, nothing else
    if (!act_delay_in_range(cfg->delay_ms))
        return false;
    return act_min_alt_in_range(cfg->min_alt_m);
}

bool act_delay_in_range(uint32_t delay_ms)
{
    return delay_ms <= ACT_FREE_DELAY_MAX_MS;
}

bool act_min_alt_in_range(float min_alt_m)
{
    return min_alt_m == min_alt_m && min_alt_m >= ACT_MIN_ALT_MIN_M && min_alt_m <= ACT_MIN_ALT_MAX_M;
}

bool act_channel_ok(act_channel_t ch, const act_cfg_t *cfg)
{
    if (ch >= ACT_CHANNELS || cfg == NULL)
        return false;
    if (!act_cfg_ok(cfg))
        return false;
    // A parachute needs a pyro charge: the recovery functions live on P0..P3.
    if (!act_is_pyro(ch) && (cfg->fn == ACT_FN_DROGUE || cfg->fn == ACT_FN_MAIN || cfg->fn == ACT_FN_BACKUP))
        return false;
    return true;
}

bool act_cfgs_ok(const act_cfg_t cfgs[ACT_CHANNELS])
{
    if (cfgs == NULL)
        return false;
    for (int i = 0; i < ACT_CHANNELS; i++)
        if (!act_channel_ok((act_channel_t)i, &cfgs[i]))
            return false;
    return true;
}

int act_find(const act_t *a, act_fn_t fn)
{
    if (a == NULL)
        return -1;
    for (int i = 0; i < ACT_CHANNELS; i++)
        if (a->ch[i].cfg.fn == fn)
            return i;
    return -1;
}

act_deploy_t act_deploy(const act_cfg_t cfgs[ACT_CHANNELS])
{
    act_deploy_t d = { .has_pyros = false, .dual = false, .drogue_ch = -1, .main_ch = -1, .backup_ch = -1 };
    if (cfgs == NULL)
        return d;
    for (int i = 0; i < ACT_CHANNELS; i++)
    {
        if (!act_is_pyro((act_channel_t)i))
            continue; // a parachute needs a pyro charge (ACT-01): recovery lives on P0..P3
        if (cfgs[i].fn == ACT_FN_DROGUE && d.drogue_ch < 0)
            d.drogue_ch = i;
        else if (cfgs[i].fn == ACT_FN_MAIN && d.main_ch < 0)
            d.main_ch = i;
        else if (cfgs[i].fn == ACT_FN_BACKUP && d.backup_ch < 0)
            d.backup_ch = i;
    }
    d.has_pyros = d.drogue_ch >= 0; // a pyro flight is built on the apogee (drogue) slot
    d.dual      = d.has_pyros && d.main_ch >= 0; // the main follows the drogue (FL-08)
    return d;
}

// ---------------------------------------------------------------------------
// The decision session
// ---------------------------------------------------------------------------

void act_init(act_t *a, const act_cfg_t cfgs[ACT_CHANNELS])
{
    if (a == NULL)
        return;
    for (int i = 0; i < ACT_CHANNELS; i++)
        if (cfgs != NULL)
            a->ch[i].cfg = cfgs[i];
        else
            a->ch[i].cfg = (act_cfg_t){ ACT_FN_OFF, ACT_TRIG_START, 0, 0.0f, ACT_BACKUP_DROGUE };
    act_reset(a);
}

void act_reset(act_t *a)
{
    if (a == NULL)
        return;
    for (int i = 0; i < ACT_CHANNELS; i++)
    {
        a->ch[i].status        = ACT_ST_IDLE;
        a->ch[i].latch_us      = 0;
        a->ch[i].was_confirmed = false;
    }
}

void act_restore(act_t *a, const act_t *kept, uint64_t shift_us)
{
    if (a == NULL || kept == NULL)
        return;
    *a = *kept;
    for (int i = 0; i < ACT_CHANNELS; i++)
        a->ch[i].latch_us += shift_us;
}

void act_event(act_t *a, const act_ctx_t *ctx, act_event_t ev)
{
    if (a == NULL || ctx == NULL)
        return;
    uint64_t now = ctx->time_us;
    switch (ev)
    {
    case ACT_EV_START:
    case ACT_EV_BURNOUT:
    case ACT_EV_APOGEE:
        // The event numbers 0..2 line up with the trigger numbers 0..2.
        for (int i = 0; i < ACT_CHANNELS; i++)
        {
            act_ch_t *c = &a->ch[i];
            if (c->cfg.fn == ACT_FN_FREE && c->status == ACT_ST_IDLE && c->cfg.trig == (act_trigger_t)ev)
                latch_channel(a, i, now);
        }
        break;
    case ACT_EV_LANDED:
        // "Landing" is a trigger (ACT-02): those channels latch now. Every other
        // pending pyro is consumed without firing - a pyro must never fire on the
        // ground (SAF-03, B26). A servo keeps its pending state (ACT-03: a servo may
        // move again after landing).
        for (int i = 0; i < ACT_CHANNELS; i++)
        {
            act_ch_t *c = &a->ch[i];
            if (c->cfg.fn == ACT_FN_BACKUP)
            {
                // B26: no pyro after landing. A back-up that was still pending (latched
                // during the 1 s ACT-10 window, or already due) is consumed without
                // firing, like every other pending pyro. Otherwise it would keep
                // act_backup_pending() true forever and block the servo free actions.
                if (c->status == ACT_ST_LATCHED || c->status == ACT_ST_DUE)
                    c->status = ACT_ST_CANCELLED;
                continue;
            }
            if (c->cfg.fn != ACT_FN_FREE)
                continue;
            if (c->status == ACT_ST_IDLE && c->cfg.trig == ACT_TRIG_LANDED)
                latch_channel(a, i, now);
            else if (c->status == ACT_ST_LATCHED || c->status == ACT_ST_DUE)
            {
                if (act_is_pyro((act_channel_t)i))
                    c->status = ACT_ST_CANCELLED;
            }
        }
        break;
    case ACT_EV_DROGUE_FIRED:
    case ACT_EV_MAIN_FIRED:
        // ACT-10 (B24): a back-up always fires, also when its parachute fired and opened. Every back-up
        // of that parachute is due ACT_BACKUP_DELAY_MS after the moment it fired, or should have fired
        // and could not. One event covers both: the device cannot tell an open parachute from a dud.
        for (int i = 0; i < ACT_CHANNELS; i++)
        {
            act_ch_t *c        = &a->ch[i];
            act_backup_of_t of = ev == ACT_EV_DROGUE_FIRED ? ACT_BACKUP_DROGUE : ACT_BACKUP_MAIN;
            if (c->cfg.fn == ACT_FN_BACKUP && c->status == ACT_ST_IDLE && c->cfg.backup_of == of)
                latch_channel(a, i, now);
        }
        break;
    case ACT_EV_FALSE_LAUNCH:
    case ACT_EV_DISARM:
        // A false start voids the flight (ACT-02: no action on a false start);
        // disarm clears everything (SAF-03).
        act_reset(a);
        break;
    }
}

int act_step(act_t *a, const act_ctx_t *ctx, act_action_t *out, int max)
{
    if (a == NULL || ctx == NULL || out == NULL || max <= 0)
        return 0;
    uint64_t now = ctx->time_us;
    float h      = ctx->height_m;
    for (int i = 0; i < ACT_CHANNELS; i++)
    {
        act_ch_t *c = &a->ch[i];
        // ALT crossings are owned by the core (ACT-02 "hoogte bij stijgen/dalen"):
        // latch on the crossing, the delay then runs from the crossing. The latch
        // comes first so a 0 s delay can be due in the same step.
        if (c->cfg.fn == ACT_FN_FREE && c->status == ACT_ST_IDLE)
        {
            if (c->cfg.trig == ACT_TRIG_ALT_UP && ctx->phase == ACT_PHASE_ASCENT && h >= c->cfg.min_alt_m)
                latch_channel(a, i, now);
            else if (c->cfg.trig == ACT_TRIG_ALT_DOWN && ctx->phase == ACT_PHASE_DESCENT && h <= c->cfg.min_alt_m)
                latch_channel(a, i, now);
        }
        if (ctx->confirmed && (c->status == ACT_ST_LATCHED || c->status == ACT_ST_DUE))
            c->was_confirmed = true; // ACT-03: latched in a confirmed flight
        uint32_t delay_ms = c->cfg.fn == ACT_FN_BACKUP ? ACT_BACKUP_DELAY_MS : c->cfg.delay_ms; // ACT-10: fixed
        // Signed: after a restart the trigger can lie before the zero of the clock
        if (c->status == ACT_ST_LATCHED && (int64_t)(now - c->latch_us) >= (int64_t)delay_ms * 1000)
            c->status = ACT_ST_DUE;
    }
    int n = 0;
    // Back-up parachutes first (they are the recovery, ACT-04), then free actions,
    // which wait while a recovery fire is due or pending (ACT-04) and honor the
    // ACT-02/ACT-03 fire gates.
    for (int i = 0; i < ACT_CHANNELS && n < max; i++)
        if (a->ch[i].cfg.fn == ACT_FN_BACKUP && a->ch[i].status == ACT_ST_DUE)
            out[n++] = (act_action_t){ (act_channel_t)i, true };
    for (int i = 0; i < ACT_CHANNELS && n < max; i++)
    {
        act_ch_t *c = &a->ch[i];
        if (c->cfg.fn != ACT_FN_FREE || c->status != ACT_ST_DUE)
            continue;
        if (ctx->recovery_active)
            continue;
        if (!fireable((act_channel_t)i, c, ctx))
            continue;
        out[n++] = (act_action_t){ (act_channel_t)i, false };
    }
    return n;
}

static void act_settle(act_t *a, act_channel_t ch, bool ok, bool give_up)
{
    if (a == NULL || ch >= ACT_CHANNELS)
        return;
    act_ch_t *c = &a->ch[ch];
    if (c->status != ACT_ST_DUE)
        return;
    if (give_up)
    {
        c->status = ACT_ST_CANCELLED; // consumed without firing
        return;
    }
    if (!ok)
        return; // stay due: the glue may ask again (a reset or landing ends it)
    c->status = ACT_ST_DONE; // fired once: spent for this flight (ACT-03, ACT-10)
}

void act_abandon(act_t *a, act_channel_t ch)
{
    act_settle(a, ch, false, true);
}

void act_settled(act_t *a, act_channel_t ch, bool ok)
{
    act_settle(a, ch, ok, false);
}
