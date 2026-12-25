// act_run.c — the glue between the act layer and the pyro executor (V5 part 5, FSD 13.1): the back-up
// of a failed recovery (ACT-04), the free actions on the pyro channels (ACT-02, ACT-03) and the free
// actions on the servo channels (the servo half of ACT-03). Pure C, like act_logic.c and pyro_logic.c, so
// the PC tests run whole flights over the real decisions.

#include "act_run.h"

void act_run_init(act_run_t *r)
{
    if (r == NULL)
        return;
    for (int i = 0; i < ACT_RUN_CHANNELS; i++)
        r->waiting[i] = 0;
}

bool act_run_waiting(const act_run_t *r, int channel)
{
    return r != NULL && channel >= 0 && channel < ACT_RUN_CHANNELS && r->waiting[channel];
}

int act_run_step(act_run_t *r,
                 act_t *a,
                 const act_ctx_t *ctx,
                 bool allowed,
                 bool servo_allowed,
                 act_run_cmd_t *out,
                 int max)
{
    if (r == NULL || out == NULL || max <= 0)
        return 0;
    int n = 0;
    if (allowed || servo_allowed)
    {
        act_action_t due[ACT_CHANNELS];
        int count = act_step(a, ctx, due, ACT_CHANNELS);
        for (int k = 0; k < count && n < max; k++)
        {
            int ch = due[k].ch;
            if (act_is_pyro(ch))
            {
                if (allowed && !r->waiting[ch]) // one request per channel at a time (SAF-04)
                    out[n++] = (act_run_cmd_t){ ch, ACT_RUN_ASK, due[k].is_backup };
            }
            else if (servo_allowed)
            {
                // A servo free action runs on its own gate: the servo layer decides per move
                // (ACT-03/ACT-06), and a servo may move after landing while no pyro may (SAF-03).
                out[n++] = (act_run_cmd_t){ ch, ACT_RUN_MOVE, false };
            }
        }
    }
    for (int ch = 0; ch < ACT_RUN_CHANNELS && n < max; ch++)
        if (r->waiting[ch])
        {
            const act_cfg_t *cfg = act_cfg_of(a, (act_channel_t)ch);
            out[n++]             = (act_run_cmd_t){ ch, ACT_RUN_POLL, cfg != NULL && cfg->fn == ACT_FN_BACKUP };
        }
    return n;
}

act_run_answer_t act_run_asked(act_run_t *r, act_t *a, int channel, pyro_reason_t reason)
{
    if (r == NULL || channel < 0 || channel >= ACT_RUN_CHANNELS)
        return ACT_RUN_REFUSED;
    switch (reason)
    {
    case PYRO_PENDING:
        r->waiting[channel] = 1;
        return ACT_RUN_ACCEPTED;
    case PYRO_ALREADY_FIRED:
        act_settled(a, channel, true); // it fired before a restart: spent for this flight (ACT-03)
        return ACT_RUN_ALREADY_FIRED;
    case PYRO_BUSY:
        return ACT_RUN_BUSY; // stays due, the next run asks again
    default:
        act_abandon(a, channel); // asking again cannot change this refusal
        return ACT_RUN_REFUSED;
    }
}

act_run_answer_t act_run_polled(act_run_t *r, act_t *a, int channel, pyro_reason_t reason)
{
    if (r == NULL || channel < 0 || channel >= ACT_RUN_CHANNELS || !r->waiting[channel])
        return ACT_RUN_QUIET;
    if (reason == PYRO_PENDING)
        return ACT_RUN_QUIET;
    r->waiting[channel] = 0;
    if (reason == PYRO_FIRED || reason == PYRO_USB)
    {
        act_settled(a, channel, true); // fired once: spent for this flight (ACT-03)
        return reason == PYRO_FIRED ? ACT_RUN_FIRED : ACT_RUN_BENCH;
    }
    // Ended without a pulse. The action stays due in the act layer until the landing or disarm that
    // caused this resets it; if it was something else the next run asks again.
    return ACT_RUN_ENDED;
}
