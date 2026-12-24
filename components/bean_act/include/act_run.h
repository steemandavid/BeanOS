#pragma once
#include <stdbool.h>
#include "act_logic.h"
#include "pyro_logic.h"

// The glue between the act layer and the pyro executor (V5 part 5, FSD 13.1): the back-up of a failed
// recovery (ACT-04), the free actions on the pyro channels (ACT-02, ACT-03) and the free actions on the
// servo channels (the servo half of ACT-03, ACT-05/ACT-06).
//
// Pure C like the two layers it connects, so the PC tests run whole flights over the real decisions
// (tests/host/test_act_run.py). One flight run goes like this:
//   1. act_run_step() lists what to ask of the executor, and which pending request to read;
//   2. the flight task calls the executor for every command;
//   3. it reports each answer with act_run_asked() (after an ask) or act_run_polled() (after a read).
// The flight task decides when the executor may be asked at all (in a flight, with a fresh height after a
// restart): allowed carries that. A servo free action has its own gate (servo_allowed: a confirmed flight
// or landed), because a servo may move after landing while no pyro may fire then (SAF-03). A refusal for
// good consumes the action without firing (act_abandon), so the next run does not ask the same thing again
// and again.

#define ACT_RUN_CHANNELS PYRO_CHANNELS

typedef enum
{
    ACT_RUN_ASK = 0, // ask a fire of this channel (no delay: the act layer ran it)
    ACT_RUN_POLL, // read the result of the pending request of this channel
    ACT_RUN_MOVE // move a servo channel to its free-action position (the servo layer decides per move)
} act_run_op_t;

typedef struct
{
    int channel;
    act_run_op_t op;
    bool backup; // the fire is a back-up rescue (for the log)
} act_run_cmd_t;

typedef enum
{
    ACT_RUN_QUIET = 0, // still pending, nothing to log
    ACT_RUN_ACCEPTED, // the executor took the request
    ACT_RUN_FIRED, // the pulse started
    ACT_RUN_BENCH, // a bench simulation took the request and did not drive the pin
    ACT_RUN_ALREADY_FIRED, // this channel fired before a restart
    ACT_RUN_ENDED, // ended without a pulse (a disarm or a landing)
    ACT_RUN_BUSY, // refused for now: ask again on the next run
    ACT_RUN_REFUSED // refused for good: consumed without firing
} act_run_answer_t;

typedef struct
{
    uint8_t waiting[ACT_RUN_CHANNELS]; // 1 while a request of this pyro channel is pending
} act_run_t;

void act_run_init(act_run_t *r);

// True while a request of this pyro channel is pending. The flight task counts a waiting back-up as
// "recovery active" (ACT-04).
bool act_run_waiting(const act_run_t *r, int channel);

// The commands of one flight run: first the asks and moves (back-up before free actions, as act_step lists
// them), then a poll for every pending request. out takes at most max commands; 2 * ACT_RUN_CHANNELS plus
// the servo channels is enough. A servo channel only ever yields ACT_RUN_MOVE, and only when servo_allowed.
int act_run_step(act_run_t *r,
                 act_t *a,
                 const act_ctx_t *ctx,
                 bool allowed,
                 bool servo_allowed,
                 act_run_cmd_t *out,
                 int max);

// The answer of the executor on an ask (PYRO_BUSY: again later; PYRO_PENDING: taken; anything else is final).
act_run_answer_t act_run_asked(act_run_t *r, act_t *a, int channel, pyro_reason_t reason);

// The answer on a poll. FIRED (or USB, a bench simulation) spends the action (ACT-03); anything else
// than PENDING ends the wait without firing.
act_run_answer_t act_run_polled(act_run_t *r, act_t *a, int channel, pyro_reason_t reason);
