#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The per-channel decisions of FSD 13.1 (V5 part 2): ACT-01 every channel gets a
// function (off, drogue, main, backup or a free action); ACT-02 a free action starts
// on one of six events with a 0..60 s delay and a minimum altitude; ACT-03 a free
// action only in a confirmed flight and at most once, while a servo may move again
// after landing; ACT-04 recovery always wins over a free action; ACT-09 there is no
// "motor" function (that arrives with V8, so the enum has no such member and an
// out-of-range value is rejected instead of guessed at).
//
// ACT-10 (B24, David 2026-12-24): a back-up ALWAYS fires, also when the parachute it backs up
// fired and opened. It follows one second after that parachute fired, or should have fired and
// could not. Each back-up channel says which parachute it backs up (ACT_BACKUP_DROGUE or
// ACT_BACKUP_MAIN).
//
// This layer decides WHICH channel does WHAT and WHEN. It adds the channel
// assignment, the back-up parachutes (ACT-10) and the free actions on
// top of the existing recovery windows (FL-08/FL-09/FL-17), which stay in
// pyro_dual. The glue (the flight task) feeds events, reads the due actions and
// settles them; the pyro and servo executors carry out the pulses.
//
// Pure C: no RTOS, no hardware, no configuration access, so the PC tests
// (tests/host/test_act.py) run the exact same code as the device.

// P0..P3 are the four pyro channels (SAF-01), S0/S1 the two servo outputs.
// The kind (pyro or servo) is fixed by the channel index; there are 6 channels.
#define ACT_CHANNELS      6
#define ACT_PYRO_CHANNELS 4

typedef enum
{
    ACT_CH_P0 = 0,
    ACT_CH_P1,
    ACT_CH_P2,
    ACT_CH_P3,
    ACT_CH_S0, // the first servo (kind fixed by the index)
    ACT_CH_S1
} act_channel_t;

// ACT-01: the five channel functions.
// ACT-09: deliberately no "motor" function (V8); act_cfg_ok rejects other values.
typedef enum
{
    ACT_FN_OFF = 0, // uit
    ACT_FN_DROGUE, // drogue
    ACT_FN_MAIN, // hoofdparachute
    ACT_FN_BACKUP, // back-up
    ACT_FN_FREE // vrije actie
} act_fn_t;

// ACT-02: the six triggers of a free action.
typedef enum
{
    ACT_TRIG_START = 0, // start (ontsteking)
    ACT_TRIG_BURNOUT, // uitgebrand
    ACT_TRIG_APOGEE, // hoogste punt
    ACT_TRIG_ALT_UP, // hoogte bij stijgen (core-owned crossing)
    ACT_TRIG_ALT_DOWN, // hoogte bij dalen (core-owned crossing)
    ACT_TRIG_LANDED // landing
} act_trigger_t;

// Events the glue feeds. 0..2 line up with the same-named triggers on purpose,
// so act_event can map them without a table.
typedef enum
{
    ACT_EV_START = 0,
    ACT_EV_BURNOUT,
    ACT_EV_APOGEE,
    ACT_EV_LANDED,
    ACT_EV_DROGUE_FIRED, // the drogue fired, or should have fired and could not (ACT-10)
    ACT_EV_MAIN_FIRED, // the main parachute fired, or should have fired and could not (ACT-10)
    ACT_EV_FALSE_LAUNCH, // back to armed: the flight is void
    ACT_EV_DISARM // full reset
} act_event_t;

// ACT-01, ACT-10: the parachute a back-up channel backs up.
typedef enum
{
    ACT_BACKUP_DROGUE = 0, // follows the drogue (the default)
    ACT_BACKUP_MAIN // follows the main parachute
} act_backup_of_t;

// ACT-10: a back-up fires this long after its parachute fired or should have fired.
#define ACT_BACKUP_DELAY_MS 1000

// The flight phase, as seen by this layer (kept as its own enum so bean_act
// does not depend on bean_flight).
typedef enum
{
    ACT_PHASE_GROUND = 0, // prelaunch/armed on the ground
    ACT_PHASE_ASCENT, // confirmed launch and ascent
    ACT_PHASE_DESCENT, // descent, drogue, main
    ACT_PHASE_LANDED
} act_phase_t;

// One snapshot of the world, fed with every act_event/act_step call.
//
// confirmed: this flight is confirmed (set while it runs; keep it true through
//            LANDED - a landing of a real flight was a confirmed flight, ACT-03).
// height_ok: height_m comes from a working barometer.
// recovery_active: a recovery fire (drogue, main or a back-up) is due or still pending; while
//            true, free actions wait (ACT-04). A back-up is the recovery itself.
typedef struct
{
    uint64_t time_us;
    float height_m;
    act_phase_t phase;
    bool confirmed;
    bool recovery_active;
    bool height_ok;
} act_ctx_t;

// B36 (David, 2026-12-25): the landing is only detected some 10 s after touchdown, so during the descent a free
// pyro action needs a trusted height of at least this. The same limit as B14 for the parachutes.
#define ACT_PYRO_DESCENT_MIN_M 15.0f

// ACT-02: the delay is 0..60 s. The minimum altitude is a hard floor for every
// trigger except "hoogte bij dalen": for that one the configured altitude IS the
// crossing level (fire at/below it during the descent), so the floor would block
// the action it defines. 0..1000 m is chosen here (a suggestion, as in the FSD):
// it is far above the 15 m confirm height, yet covers any model flight.
#define ACT_FREE_DELAY_MIN_MS 0
#define ACT_FREE_DELAY_MAX_MS 60000
#define ACT_MIN_ALT_MIN_M     0.0f
#define ACT_MIN_ALT_MAX_M     1000.0f

// The per-channel configuration. For a channel without ACT_FN_FREE the trigger,
// delay and minimum altitude are ignored at run time (they are still range-checked
// so one validator serves the UI, ACT-08).
typedef struct
{
    act_fn_t fn;
    act_trigger_t trig;
    uint32_t delay_ms;
    float min_alt_m;
    act_backup_of_t backup_of; // read for ACT_FN_BACKUP only: the parachute this channel backs up
} act_cfg_t;

typedef enum
{
    ACT_ST_IDLE = 0, // waiting for its trigger
    ACT_ST_LATCHED, // triggered, the delay is running
    ACT_ST_DUE, // due: act_step lists it until the glue settles it
    ACT_ST_DONE, // fired once (ACT-03), spent for this flight
    ACT_ST_CANCELLED // consumed without firing (landing, recovery ok)
} act_status_t;

typedef struct
{
    act_cfg_t cfg;
    act_status_t status;
    uint64_t latch_us; // when the trigger latched (the delay start)
    bool was_confirmed; // latched during a confirmed flight (ACT-03 fire gate)
} act_ch_t;

typedef struct
{
    act_ch_t ch[ACT_CHANNELS];
} act_t;

// One due action for the glue to carry out.
typedef struct
{
    act_channel_t ch;
    bool is_backup; // true for a back-up parachute, false for a free action
} act_action_t;

// ---------------------------------------------------------------------------
// Validation (ACT-01 / ACT-08 / ACT-09)
// ---------------------------------------------------------------------------

// The field ranges of one channel config: function 0..ACT_FN_FREE (ACT-09 leaves
// no room for a "motor"), trigger in range, back-up of the drogue or the main, delay 0..60 s, min
// altitude 0..1000 m.
bool act_cfg_ok(const act_cfg_t *cfg);

// True for the 0..60 s delay window (ACT-02).
bool act_delay_in_range(uint32_t delay_ms);

// True for the 0..1000 m minimum altitude window (ACT-02); NaN is out of range.
bool act_min_alt_in_range(float min_alt_m);

// One channel plus its config: act_cfg_ok, and the recovery functions
// (drogue/main/backup) only on P0..P3 - a parachute needs a pyro charge.
bool act_channel_ok(act_channel_t ch, const act_cfg_t *cfg);

// All six channels valid at once (the ACT-01 "every combination" gate).
bool act_cfgs_ok(const act_cfg_t cfgs[ACT_CHANNELS]);

// The first channel with this function, or -1 if none (the glue finds the
// drogue/main/backup channel with this instead of separate config fields).
int act_find(const act_t *a, act_fn_t fn);

// The recovery deploy the six channel configs describe (ACT-01): which pyro channel
// is the drogue (the apogee slot), which is the main, and which is the backup. The
// glue maps this onto the drogue and main slots instead of separate config fields
// (V5 part 4). A parachute needs a pyro charge, so a recovery function on a servo
// channel is ignored here even if it slipped past the config validation (ACT-01).
// A main without a drogue is not a deploy: the main follows the drogue (FL-08), so
// it is not a pyro flight and nothing arms (safe).
typedef struct
{
    bool has_pyros;
    bool dual; // a drogue and a main
    int drogue_ch; // first ACT_FN_DROGUE pyro channel, or -1
    int main_ch; // first ACT_FN_MAIN pyro channel, or -1
    int backup_ch; // first ACT_FN_BACKUP pyro channel, or -1
} act_deploy_t;

// NULL cfgs are all OFF (no pyro).
act_deploy_t act_deploy(const act_cfg_t cfgs[ACT_CHANNELS]);

// True for a pyro channel (P0..P3); S0/S1 are servos.
bool act_is_pyro(act_channel_t ch);

// V5 part 5: the pyro channels this flight may fire, for pyro_set_arm(). Every P0..P3 with a function
// (drogue, main, back-up or free). B25 (David, 2026-12-24): a free action alone is a pyro flight too, so
// nothing needs a drogue to be armed. What then fires is another matter: a main still follows the drogue
// (FL-08) and a back-up follows the parachute it backs up (ACT-10).
// Fills used[4] and returns how many channels are used. NULL-safe: nothing is used.
int act_used_pyros(const act_cfg_t cfgs[ACT_CHANNELS], bool used[ACT_PYRO_CHANNELS]);

// The stored config of one channel (NULL when out of range).
const act_cfg_t *act_cfg_of(const act_t *a, act_channel_t ch);

// The current status of one channel (ACT_ST_IDLE when out of range).
act_status_t act_status(const act_t *a, act_channel_t ch);

// ACT-10: true while a back-up parachute still has to fire (it waits its second, or is due).
// The glue passes that on as recovery_active, so free actions wait for it (ACT-04).
bool act_backup_pending(const act_t *a);

// ---------------------------------------------------------------------------
// The decision session (one launch attempt, from the ground until the reset)
// ---------------------------------------------------------------------------

// Store the six channel configs and start idle. NULL cfgs are stored as OFF.
void act_init(act_t *a, const act_cfg_t cfgs[ACT_CHANNELS]);

// Back to idle with all latches cleared (a new session, disarm, or the end of a
// flight). The glue calls it after it has handled a landing; the core calls it
// itself on FALSE_LAUNCH and DISARM.
void act_reset(act_t *a);

// Continue after a reset in flight (FL-12) with a stored copy: what already happened stays, and a delay that was
// running continues. shift_us moves the stored times to the new clock (it may wrap around). NULL-safe.
void act_restore(act_t *a, const act_t *kept, uint64_t shift_us);

// Feed one flight event (see the ACT_EV_* notes in act_event_t). NULL-safe.
void act_event(act_t *a, const act_ctx_t *ctx, act_event_t ev);

// Tick the session: latch altitude crossings, run the delays down to DUE and
// list the due actions (back-up parachutes first, ACT-04; a back-up is due ACT_BACKUP_DELAY_MS
// after its event, ACT-10), honoring the ACT-02/03
// fire gates. The glue carries out the actions it wants and settles them;
// unsettled actions stay due and are listed again. Returns the number of
// actions (at most max). NULL-safe.
int act_step(act_t *a, const act_ctx_t *ctx, act_action_t *out, int max);

// The glue reports the outcome of one due action: ok settles it (spent, ACT-03);
// not ok leaves it due so it may be asked again. NULL-safe.
void act_settled(act_t *a, act_channel_t ch, bool ok);

// The glue cannot carry out a due action at all (the executor refused it for good): it is consumed
// without firing, like at a landing. A back-up may become due again on a later recovery failure.
void act_abandon(act_t *a, act_channel_t ch);
