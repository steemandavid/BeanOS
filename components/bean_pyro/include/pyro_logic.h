#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The pyro fire decisions of FSD 7 (SAF-02, SAF-03, SAF-04, SAF-05), based on the recovery
// choice, the armed state and the flight phase.
// Pure C: no RTOS, no hardware, no configuration access, so the PC tests run the exact same
// code as the device (tests/host/test_pyro.py).
//
// B20: a power loss leaves this module unarmed until it is armed again. After a reset in flight
// pyro_logic_resume() continues with the kept state. A channel that already fired never fires again.

// Pulse duration limits of FSD 7 (SAF-04): 100..2000 ms, 1000 ms default.
#define PYRO_PULSE_MIN_MS     100
#define PYRO_PULSE_MAX_MS     2000
#define PYRO_PULSE_DEFAULT_MS 1000

// P0..P3: the four pyro channels (SAF-01).
#define PYRO_CHANNELS 4

typedef enum
{
    PYRO_STATE_SAFE = 0, // not armed: nothing can fire
    PYRO_STATE_ARMED, // armed: a fire is still possible if the flight allows it
    PYRO_STATE_FIRED // a channel has fired in this session
} pyro_state_t;

// The four external conditions of SAF-03, supplied for every fire check.
typedef struct
{
    bool recovery_set; // a pyro flight is selected: at least one pyro channel has a function (B25), not a logger
    bool flight_confirmed; // the launch is confirmed, not a false start
    bool usb_powered; // powered from the connector; SAF-02: never fire
    bool at_apogee; // the phase allows a fire: the highest point is reached
} pyro_context_t;

typedef enum
{
    PYRO_FIRED = 0, // the fire happened
    PYRO_NOT_ARMED, // SAF-03: not armed
    PYRO_BAD_CONFIG, // SAF-03: the armed channel or pulse is out of range
    PYRO_NO_RECOVERY, // SAF-03: not a pyro flight (no pyro channel has a function)
    PYRO_NOT_CONFIRMED, // SAF-03: the flight is not confirmed
    PYRO_NOT_APOGEE, // SAF-03: the phase does not allow a fire
    PYRO_ALREADY_FIRED, // SAF-04: this channel already fired in this session
    PYRO_USB, // SAF-02: powered from the connector, and no confirmed flight
    PYRO_PENDING, // accepted, waiting for its delay
    PYRO_BUSY, // the fire queue was full, ask again
    PYRO_CANCELLED, // disarmed or landed before the pulse
    PYRO_COUNT
} pyro_reason_t;

typedef struct
{
    bool armed; // armed in this session; survives a reset in flight, never a power loss
    bool fired; // a fire has happened in this session; SAF-04: never fires twice
    int channel; // the armed channel, 0..3; set by pyro_logic_arm
    int pulse_ms; // the armed pulse duration in ms; set by pyro_logic_arm
    uint32_t session; // counts disarms, so a waiting fire can never outlive the session it belongs to
} pyro_logic_t;

// SAF-06: on the auto-armed path the pyro may only arm once the craft has been still and
// upright for a fixed hold. "Bewegen herstart de 30 s" (FSD 480): any movement or tilt restarts it.
#define PYRO_AUTO_ARM_HOLD_MS 30000

// The still-and-upright hold of SAF-06. Single-task only (the flight task feeds it every run).
typedef struct
{
    uint32_t still_us; // accumulated still-and-upright time; saturates at the hold, so it cannot overflow
} pyro_auto_arm_t;

void pyro_auto_arm_reset(pyro_auto_arm_t *s);

// Feed one still-and-upright sample. still_upright false restarts the hold (FSD 480).
// dt_us is the logical time this sample covers. Returns true once the full hold has been reached.
bool pyro_auto_arm_sample(pyro_auto_arm_t *s, bool still_upright, uint32_t dt_us);

// SAF-10 (FSD 484): a pyro-armed craft laid down (more than 45 deg from vertical, still, in ARMED)
// disarms itself after a fixed hold. "Kantelen ontwapent. Geen enkele opgenomen start ontwapent".
#define PYRO_DISARM_HOLD_MS  5000
#define PYRO_DISARM_TILT_DEG 45.0f

// The laid-down, still-and-tilted hold of SAF-10. Single-task only (the flight task feeds it every run).
typedef struct
{
    uint32_t tilted_us; // accumulated still-and-tilted time; saturates at the hold, so it cannot overflow
} pyro_disarm_hold_t;

void pyro_disarm_hold_reset(pyro_disarm_hold_t *s);

// Feed one still-and-tilted sample. tilted_still false (upright or moving) restarts the hold (FSD 484).
// dt_us is the logical time this sample covers. Returns true once the full hold has been reached.
bool pyro_disarm_hold_sample(pyro_disarm_hold_t *s, bool tilted_still, uint32_t dt_us);

// FL-16 (FSD 264): a parachute flight may only be armed while the craft is within 20 deg of vertical.
// "De logger waarschuwt alleen": a logger flight is not refused for tilt, it only warns.
// Returns true when arming must be refused because the craft is too tilted.
#define PYRO_ARM_MAX_TILT_DEG 20.0f
bool pyro_arm_tilt_refused(bool recovery_single, float tilt_deg);

// SAF-07 (FSD 481): arming the pyros over the web needs the public access-point password
// changed away from the factory default, or anyone on the network could arm them.
// "Weigering met skybean123." Returns true when the web arm must be refused.
#define PYRO_AP_PASSWORD_DEFAULT "skybean123"
bool pyro_web_arm_refused_password(const char *ap_password);

// SAF-09 (FSD 483): arming the pyros over the web needs the operator to confirm the mechanical
// safety switch (fire cut-off or battery disconnect) is in place; software or WiFi alone is not
// enough. "Wapenen zonder bevestiging wordt geweigerd." Returns true when the web arm must be
// refused because the confirmation is missing on a pyro flight.
bool pyro_web_arm_refused_switch(bool recovery_single, bool switch_confirmed);

// SAF-12 (FSD 486): arming the pyros from the ground needs a 4-digit code the craft displays,
// valid for 60 s. "Foute en vervallen code worden geweigerd." Disarm stays one-click (SAF-05).
#define PYRO_ARM_CODE_TTL_MS 60000
#define PYRO_ARM_CODE_MIN    1000 // 4-digit code: 1000..9999
#define PYRO_ARM_CODE_RANGE  9000

// The pending arm code of SAF-12. Single-task only (the flight service task serves requests).
typedef struct
{
    bool have; // a code is displayed and pending
    uint16_t code; // the displayed 4-digit code (1000..9999)
    int64_t issued_ms; // logical time it was displayed
    uint8_t wrong; // wrong attempts on this code
} pyro_arm_code_t;

// Seed the code generator. A zero seed gives a fixed, deterministic stream (the PC tests).
void pyro_arm_code_seed(uint32_t seed);

// Display a fresh 4-digit code, superseding the pending one. now_ms is the logical time.
void pyro_arm_code_request(pyro_arm_code_t *s, int64_t now_ms);

// Accept an entered code: it must be the displayed one and not expired (60 s).
bool pyro_arm_code_ok(const pyro_arm_code_t *s, uint16_t entered, int64_t now_ms);

// The same check for a real arm: a correct code is used up, and PYRO_ARM_CODE_MAX_WRONG wrong
// 4-digit codes make the displayed one invalid. A missing code (not 4 digits) is not counted.
#define PYRO_ARM_CODE_MAX_WRONG 5
bool pyro_arm_code_use(pyro_arm_code_t *s, uint16_t entered, int64_t now_ms);

// SAF-11 (FSD 485): mutating commands (arm, configure, update) need a login, and a command
// coming from a foreign page is refused. Two pure checks for the web server:
//
// origin_allowed: the Origin header, when present, must point at the same host the request
// arrived on (its Host header). A request without an Origin header (curl, ground station)
// is allowed; "Origin: null" (a file:// page) is refused. The comparison is done on the
// authority (host plus explicit port, default 80), case-insensitive.
bool pyro_web_origin_allowed(const char *origin, const char *host);

// session_valid: the presented session token must match the stored one, and the session
// must not be expired. The compare is constant-time in the length (no early return).
// now_ms and expiry_ms are logical times in ms.
bool pyro_web_session_valid(const char *stored, const char *presented, int64_t now_ms, int64_t expiry_ms);

// V4 dual deploy (FSD 256-265): the main parachute fires below the set altitude, always after
// the drogue, and a failed drogue (FL-17) is the fallback. The drogue itself fires at apogee
// exactly like the single deploy; this state tracks only the main parachute.
//
// FSD 461: main parachute altitude 50..500 m, 150 m default.
#define PYRO_DUAL_MAIN_ALT_MIN_M     50.0f
#define PYRO_DUAL_MAIN_ALT_MAX_M     500.0f
#define PYRO_DUAL_MAIN_ALT_DEFAULT_M 150.0f

// FL-09 (FSD 257): the main parachute follows at least 2 s after the drogue, even when the
// apogee was below the set altitude. This also lets the pressure pulse from the drogue charge
// settle before a decision (FSD 282).
#define PYRO_DUAL_MAIN_DELAY_MS 2000

// FL-08 (FSD 256): the main parachute fires when the estimated altitude has been below the set
// altitude for 300 ms. Leaving the altitude below again restarts the window.
#define PYRO_DUAL_BELOW_MS 300

// FL-17 (FSD 265): descending faster than 50 m/s for the 3 s after the drogue means the drogue
// did not open; fire the main parachute immediately. Default OFF.
#define PYRO_DUAL_FL17_RATE_M_S   50.0f
#define PYRO_DUAL_FL17_HOLD_MS    3000
#define PYRO_DUAL_FL17_PERSIST_MS 300 // one wrong speed estimate must not fire the main

// Without a barometer nobody knows the altitude. After this time under the drogue the main fires at any
// height: a long drift is better than a landing at drogue speed (David, 2026-12-22).
#define PYRO_DUAL_BARO_LOST_MS 3000

// Fast logging around the main (FSD 5.1): the band above the set altitude covers 1 s of descent,
// and never less than this.
#define PYRO_DUAL_FAST_MIN_M 10.0f

// The main-parachute decision of a dual deploy. Single-task only (the flight task feeds it every
// run).
typedef struct
{
    bool drogue_fired; // the drogue charge fired in this session; hard gate for the main
    uint64_t drogue_us; // logical time the drogue fired; start of the 2 s / 3 s clocks
    bool main_requested; // the fire was handed to the executor; no new request
    bool main_ended; // the executor gave a final answer, fired or not
    bool main_fired; // the main parachute really fired in this session; B20: never fires again
    bool fast_descent; // the last due decision came from FL-17, not from the altitude
    bool baro_lost; // the last due decision came from a failed barometer
    uint32_t lost_us; // continuous time without a barometer; saturates at PYRO_DUAL_BARO_LOST_MS
    uint32_t fast_us; // continuous time faster than the FL-17 rate; saturates at 300 ms
    uint32_t below_us; // continuous time below the set altitude; saturates at the 300 ms window
    uint64_t last_us; // logical time of the last sample, so the dt comes from inside the state
    float main_alt_m; // the set main parachute altitude, clamped to the FSD range
    bool fl17; // FL-17 fallback enabled (FSD 265: default off)
} pyro_dual_t;

// Set the altitude (clamped to 50..500 m) and the FL-17 flag; resets the latches.
void pyro_dual_init(pyro_dual_t *d, float main_alt_m, bool fl17);

// Mark the drogue charge as fired. now_us is the moment of the pulse, not of the request (FL-09), and may
// lie slightly after the next sample. After a restart it can lie before the zero of the clock (wrapped around).
void pyro_dual_drogue_fired(pyro_dual_t *d, uint64_t now_us);

// One sample per flight run, while the craft is descending after the drogue.
// altitude_m is the estimated altitude in m; v_down_m_s is the descent speed in m/s, positive
// while descending (the caller converts from the flight estimates, which are positive on ascent).
// baro_ok false: altitude and speed are only guesses and are not used.
// Returns true as long as the main parachute must fire (FL-08 plus FL-09, FL-17, or no barometer) and nobody confirmed
// the request with pyro_dual_main_requested().
// Before the drogue fired it never returns true: the main parachute never fires without the drogue.
bool pyro_dual_sample(pyro_dual_t *d, uint64_t now_us, float altitude_m, float v_down_m_s, bool baro_ok);

void pyro_dual_main_requested(pyro_dual_t *d);
void pyro_dual_main_result(pyro_dual_t *d, bool fired); // the final answer of the executor

bool pyro_dual_main_fired(const pyro_dual_t *d);

// Log fast now? True from 1 s above the set altitude until the main fired or was given up, and near the
// FL-17 speed.
bool pyro_dual_log_fast(const pyro_dual_t *d, float altitude_m, float v_down_m_s);

// Clear the latches (a new session, e.g. a disarm); keeps altitude and the FL-17 flag.
void pyro_dual_reset(pyro_dual_t *d);

void pyro_logic_init(pyro_logic_t *py);

// Arm the pyro for this session with channel (0..3) and pulse_ms (SAF-04).
// Refused once a channel already fired in this session (B20). The channel and pulse are kept
// even if out of range; pyro_logic_event then refuses to fire with them (SAF-03).
bool pyro_logic_arm(pyro_logic_t *py, int channel, int pulse_ms);

// May this slot still be armed with these settings? False once it fired (only a restart clears that).
bool pyro_logic_can_arm(const pyro_logic_t *py, int channel, int pulse_ms);

// Disarm (SAF-05): blocks firing immediately and is always allowed, including in flight.
// A channel that already fired stays fired; only arming again (refused by B20) would change it.
void pyro_logic_disarm(pyro_logic_t *py);

// One call per flight update, from a single task. Returns the fire decision and its reason;
// PYRO_FIRED means the channel must be fired with the armed channel and pulse duration.
// This is the drogue channel: it fires at the confirmed apogee (ctx->at_apogee).
pyro_reason_t pyro_logic_event(pyro_logic_t *py, const pyro_context_t *ctx);

// The main parachute of a dual deploy (FSD 256-257): the same SAF gates as pyro_logic_event,
// except the apogee gate. When is it due is the pyro_dual_t altitude decision; here
// ctx->recovery_set must mean "dual deploy selected" and ctx->at_apogee is ignored.
pyro_reason_t pyro_logic_event_main(pyro_logic_t *py, const pyro_context_t *ctx);

// A fire that waits for its delay
typedef struct
{
    uint32_t session;
    uint64_t due_us;
} pyro_fire_t;

// Checks every gate, and latches nothing. PYRO_PENDING: accepted, step it until it ends.
// apogee_gate: the slot is the drogue, which only fires while ctx->at_apogee holds (the main parachute, a
// back-up and a free action decide their own moment, so it is false for them).
pyro_reason_t pyro_fire_request(pyro_fire_t *f,
                                const pyro_logic_t *py,
                                const pyro_context_t *ctx,
                                bool apogee_gate,
                                uint64_t now_us,
                                uint32_t delay_ms);

// PYRO_PENDING: call again. PYRO_FIRED: drive the pulse now; only this sets py->fired. PYRO_CANCELLED: disarmed.
// USB does not count here: a request only exists in a confirmed flight. on_bench is for simulated flights with
// real pins; it refuses with PYRO_USB.
pyro_reason_t pyro_fire_step(pyro_fire_t *f, pyro_logic_t *py, bool on_bench, uint64_t now_us);

// A reset in flight (FL-12, SAF-08): continue with the slot as it was kept. A slot that fired stays fired. After a
// longer outage than this the rocket may be on the ground with people near it, so the slot is not armed again.
#define PYRO_RESUME_MAX_OUTAGE_S 10.0f
void pyro_logic_resume(pyro_logic_t *py, const pyro_logic_t *kept, float outage_s);

// After such a reset, may a parachute fire now? First the barometer must have a fresh height, at most
// PYRO_RESUME_SETTLE_MS. Below PYRO_RESUME_MIN_M (the confirmation height of FL-03) the rocket has probably landed.
#define PYRO_RESUME_SETTLE_MS 1000
#define PYRO_RESUME_MIN_M     15.0f
bool pyro_resume_may_fire(bool baro_ok, bool baro_settled, uint64_t since_us, float altitude_m);

pyro_state_t pyro_logic_state(const pyro_logic_t *py);

// V5 (FSD 13.1): every pyro channel a flight may fire has one slot, named by its channel number P0..P3:
// the drogue, the main parachute, the back-up and the free actions. A channel has one function, so one
// slot per channel is enough, and every slot keeps its own SAF-04 "fired in this session" latch.
typedef struct
{
    pyro_logic_t ch[PYRO_CHANNELS];
} pyro_set_t;

void pyro_set_init(pyro_set_t *s);

// used[i]: channel i has a function that may fire in this flight. True when every used slot can still be
// armed (not fired, and the pulse in range). NULL used is nothing.
bool pyro_set_can_arm(const pyro_set_t *s, const bool used[PYRO_CHANNELS], int pulse_ms);

// Arm every used slot with its own channel number, or none (C2: never a flight with one parachute missing).
bool pyro_set_arm(pyro_set_t *s, const bool used[PYRO_CHANNELS], int pulse_ms);

// SAF-05: disarm every slot at once.
void pyro_set_disarm(pyro_set_t *s);

bool pyro_set_slot_fired(const pyro_set_t *s, int channel);
bool pyro_set_any_fired(const pyro_set_t *s);

// The state of the worst slot: FIRED > ARMED > SAFE.
pyro_state_t pyro_set_state(const pyro_set_t *s);

// A reset in flight (FL-12, SAF-08): every slot as it was kept, see pyro_logic_resume.
void pyro_set_resume(pyro_set_t *s, const pyro_set_t *kept, float outage_s);

const char *pyro_state_name(pyro_state_t state);
const char *pyro_reason_name(pyro_reason_t reason);
