#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The pyro fire decisions of FSD 7 (SAF-02, SAF-03, SAF-04, SAF-05), based on the recovery
// choice, the armed state and the flight phase.
// Pure C: no RTOS, no hardware, no configuration access, so the PC tests run the exact same
// code as the device (tests/host/test_pyro.py).
//
// B20: arming lives in RAM only. A reboot or a power loss during the flight starts this
// module unarmed, so nothing can fire until it is armed again in the live session; a channel
// that already fired in this session never fires again.

// Pulse duration limits of FSD 7 (SAF-04): 100..2000 ms, 1000 ms default.
#define PYRO_PULSE_MIN_MS 100
#define PYRO_PULSE_MAX_MS 2000
#define PYRO_PULSE_DEFAULT_MS 1000

// P0..P3: the four pyro channels (SAF-01).
#define PYRO_CHANNELS 4

typedef enum
{
    PYRO_STATE_SAFE = 0,  // not armed: nothing can fire
    PYRO_STATE_ARMED,     // armed: a fire is still possible if the flight allows it
    PYRO_STATE_FIRED      // a channel has fired in this session
} pyro_state_t;

// The four external conditions of SAF-03, supplied for every fire check.
typedef struct
{
    bool recovery_set;     // a parachute recovery is selected (single or dual), not logger
    bool flight_confirmed; // the launch is confirmed, not a false start
    bool usb_powered;      // powered from the connector; SAF-02: never fire
    bool at_apogee;        // the phase allows a fire: the highest point is reached
} pyro_context_t;

typedef enum
{
    PYRO_FIRED = 0,       // the fire happened
    PYRO_NOT_ARMED,        // SAF-03: not armed
    PYRO_BAD_CONFIG,       // SAF-03: the armed channel or pulse is out of range
    PYRO_NO_RECOVERY,      // SAF-03: no parachute recovery selected
    PYRO_NOT_CONFIRMED,    // SAF-03: the flight is not confirmed
    PYRO_NOT_APOGEE,       // SAF-03: the phase does not allow a fire
    PYRO_ALREADY_FIRED,    // SAF-04: this channel already fired in this session
    PYRO_USB,              // SAF-02: powered from the connector
    PYRO_COUNT
} pyro_reason_t;

typedef struct
{
    bool armed;   // armed in this session; B20: RAM only, never written to flash
    bool fired;   // a fire has happened in this session; SAF-04: never fires twice
    int channel;  // the armed channel, 0..3; set by pyro_logic_arm
    int pulse_ms; // the armed pulse duration in ms; set by pyro_logic_arm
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
#define PYRO_DISARM_HOLD_MS 5000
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
#define PYRO_ARM_CODE_MIN 1000 // 4-digit code: 1000..9999
#define PYRO_ARM_CODE_RANGE 9000

// The pending arm code of SAF-12. Single-task only (the flight service task serves requests).
typedef struct
{
    bool have;        // a code is displayed and pending
    uint16_t code;    // the displayed 4-digit code (1000..9999)
    int64_t issued_ms; // logical time it was displayed
} pyro_arm_code_t;

// Seed the code generator. A zero seed gives a fixed, deterministic stream (the PC tests).
void pyro_arm_code_seed(uint32_t seed);

// Display a fresh 4-digit code, superseding the pending one. now_ms is the logical time.
void pyro_arm_code_request(pyro_arm_code_t *s, int64_t now_ms);

// Accept an entered code: it must be the displayed one and not expired (60 s).
bool pyro_arm_code_ok(const pyro_arm_code_t *s, uint16_t entered, int64_t now_ms);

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

void pyro_logic_init(pyro_logic_t *py);

// Arm the pyro for this session with channel (0..3) and pulse_ms (SAF-04).
// Refused once a channel already fired in this session (B20). The channel and pulse are kept
// even if out of range; pyro_logic_event then refuses to fire with them (SAF-03).
bool pyro_logic_arm(pyro_logic_t *py, int channel, int pulse_ms);

// Disarm (SAF-05): blocks firing immediately and is always allowed, including in flight.
// A channel that already fired stays fired; only arming again (refused by B20) would change it.
void pyro_logic_disarm(pyro_logic_t *py);

// One call per flight update, from a single task. Returns the fire decision and its reason;
// PYRO_FIRED means the channel must be fired with the armed channel and pulse duration.
pyro_reason_t pyro_logic_event(pyro_logic_t *py, const pyro_context_t *ctx);

pyro_state_t pyro_logic_state(const pyro_logic_t *py);

const char *pyro_state_name(pyro_state_t state);
const char *pyro_reason_name(pyro_reason_t reason);
