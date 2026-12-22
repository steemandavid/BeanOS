#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// The servo decisions of FSD 13.1 (ACT-05, ACT-06, ACT-07), plus the servo half of
// ACT-03. A servo is a position-holding output: unlike a pyro channel it holds a PWM
// pulse width (500..2500 us) rather than pulsing high and returning low.
//
// Pure C: no RTOS, no hardware, no configuration access, so the PC tests run the exact
// same code as the device (tests/host/test_servo.py).
//
// Safety posture (FSD 703, O2/O15): on this craft the servo connector parts ran hot
// (S0/S1), so the actual pin driving in bean_servo.c is gated OFF by default and this
// logic layer only decides what WOULD be commanded. The decision layer is fully
// testable on the PC; the driving is deliberately absent until O2/O15 are measured.
//
// ACT-06, in short: before start the servo sits at rest; after a restart in flight a
// servo that already moved does NOT return, and because a restart erases the "moved"
// latch (it is RAM only) the safe default on a non-fresh boot is to command nothing at
// all (SERVO_NO_DRIVE), never a return to rest.

// Pulse width range of FSD 13.1 (ACT-05): 500..2500 us. The rest and active positions
// are the two configurable endpoints inside this fixed hardware window.
#define SERVO_PULSE_MIN_US 500
#define SERVO_PULSE_MAX_US 2500

// Motion time (how long the PWM runs while the servo slews to a position) of ACT-05:
// 50..10000 ms, 500 ms default. Slow enough that a low supply does not brown-out
// mid-slew, fast enough to be useful in flight.
#define SERVO_MOTION_MIN_MS 50
#define SERVO_MOTION_MAX_MS 10000
#define SERVO_MOTION_DEFAULT_MS 500

// Default endpoints (inside the ACT-05 window), so a missing config still yields a
// sane, in-range position: rest dead-centre-ish, active one way of travel.
#define SERVO_REST_DEFAULT_US 1000
#define SERVO_ACTIVE_DEFAULT_US 1500

// Sentinel returned by servo_position() to mean "do not command the line at all".
// Kept at 0: it is outside the ACT-05 pulse window, so it can never be confused with
// a real position, and an uninitialised/zero drive reads as "no drive" (safe).
#define SERVO_NO_DRIVE 0

// The flight phases a servo may be tested or moved in (FSD 13.1, ACT-03 / ACT-07).
typedef enum
{
    SERVO_PHASE_PRELAUNCH = 0, // on the ground, before a confirmed launch
    SERVO_PHASE_INFLIGHT,      // a confirmed flight (the free-action window)
    SERVO_PHASE_LANDED         // after landing; the servo may move again
} servo_phase_t;

// The three adjustable parameters of ACT-05.
typedef struct
{
    uint16_t rest_us;    // rest position pulse width (SERVO_PULSE_MIN_US..MAX_US)
    uint16_t active_us;  // active position pulse width (SERVO_PULSE_MIN_US..MAX_US)
    uint16_t motion_ms;  // slew time (SERVO_MOTION_MIN_MS..MAX_MS)
} servo_cfg_t;

// RAM-only session state of ACT-06. "moved" is the in-flight "at most once" latch;
// it is lost on a reboot (B20-style), which is exactly why a non-fresh boot must not
// be allowed to command a return.
typedef struct
{
    bool moved; // a free action has moved the servo in this session (ACT-03/ACT-06)
} servo_state_t;

// Tells servo_position() whether this boot was a real prelaunch or a restart that
// happened in flight. The device wrapper supplies it; the pure layer only reacts.
typedef struct
{
    bool fresh_boot; // true = powered up at prelaunch; false = restarted mid-flight
} servo_boot_ctx_t;

// ACT-05: clamp a pulse width (us) to the 500..2500 hardware window.
// Takes the value as it was typed in: converting to 16 bits first would turn 66536 into a valid 1000.
uint16_t servo_clamp_pulse(int32_t us);

// ACT-05 / ACT-08: check a setting with this before it is converted to the 16 bits of servo_cfg_t.
bool servo_pulse_in_range(int32_t us);

// ACT-05: clamp the motion time (ms) to the 50..10000 window.
uint16_t servo_clamp_motion_ms(uint32_t ms);

// ACT-05 / ACT-08: true when the config is already in range (both positions inside the
// pulse window, motion time inside its window). The web UI uses this to WARN about an
// out-of-range setting (ACT-08) before the clamp would silently fix it.
bool servo_config_in_range(const servo_cfg_t *cfg);

// ACT-06 (before start): begin a fresh session with the servo un-moved, i.e. it sits
// at rest. Clears the "moved" latch.
void servo_session_init(servo_state_t *s);

// ACT-06: a new session on the ground, for all servos. Also ends the effect of a restart in flight,
// so servo_position() gives the rest position again.
void servo_session_begin(servo_state_t *states, size_t count, servo_boot_ctx_t *boot);

// ACT-07: a web-UI test of the servo is allowed only in PRELAUNCH. Any other phase
// gives an error.
bool servo_test_allowed(servo_phase_t phase);

// ACT-03: a free action (an automatic move to the active position) is allowed only in
// a confirmed flight, at most once per session; after landing the servo may move again
// (the latch bounds the in-flight action, it is not a permanent block). PRELAUNCH is
// refused: a free action needs a confirmed flight, not the ground or a false start.
// After a restart in flight (fresh_boot == false, or boot NULL) it is refused until landing: the
// latch is lost, so a second movement in the same flight could not be ruled out.
bool servo_move_allowed(servo_phase_t phase, const servo_state_t *s, const servo_boot_ctx_t *boot);

// Record that the servo has moved (call after servo_move_allowed() and the drive), so
// the ACT-03 "at most once" latch and ACT-06 no-return rule both hold.
void servo_mark_moved(servo_state_t *s);

// True once the servo has moved in this session (the ACT-06 latch).
bool servo_has_moved(const servo_state_t *s);

// The position to command now, as a pulse width in us, or SERVO_NO_DRIVE to leave the
// line alone. This encodes the safe default of ACT-06:
//   * a mid-flight restart (fresh_boot == false) never commands a return, so a servo
//     that already moved stays where it is (we cannot tell that it did not move);
//   * once moved in this session it holds the active position;
//   * a fresh prelaunch boot commands the rest position (before start, ACT-06).
// A NULL cfg falls back to the ACT-05 defaults; a NULL state reads as un-moved.
uint16_t servo_position(const servo_cfg_t *cfg, const servo_state_t *s, const servo_boot_ctx_t *boot);

// ACT-07: the position during a test that started elapsed_ms ago: active for the motion time, then
// back to rest. After a free action (s->moved) it stays at the active position.
uint16_t servo_test_position(const servo_cfg_t *cfg, const servo_state_t *s, uint32_t elapsed_ms);
