#pragma once
//
// bean_servo.h — the servo wrapper (FSD 13.1, ACT-05 / ACT-06 / ACT-07, and the
// servo half of ACT-03).
//
// servo_logic.c is the pure decision layer (whether the servo may move, and to where),
// PC-tested in tests/host/test_servo.py. This header is the device-side half: it owns
// the per-servo session state (the ACT-06 "moved" latch) and the ACT-05 config, and
// exposes the test (ACT-07) and free-action (ACT-03) entry points the web UI and the
// flight will call.
//
// FSD 703 / O2 / O15: on this craft the S0/S1 connector parts ran hot, so the servo pin
// driving is GATED OFF by default. This wrapper keeps the whole decision path live and
// testable, but it never drives a pin until bean_servo_set_drive_enabled(true) is called
// and the hardware is measured safe. Until then the test and free-action calls report
// the decision and, in the sim build, record the would-drive.

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "servo_logic.h"

#ifdef __cplusplus
extern "C"
{
#endif

// Two servos, S0 (PIN_SERVO1, GPIO21) and S1 (PIN_SERVO2, GPIO36). Slot 0 is S0.
#define SERVO_CHANNELS 2

    // Start the wrapper: a lock and two timers, no task and no pin (the drive is gated off by
    // default). Call once from app_main, before anything else here.
    // fresh_boot: false after a restart in flight, so pass !bean_flight_interrupted(). Then no
    // position is commanded and free actions are refused until landing (ACT-03, ACT-06).
    esp_err_t bean_servo_init(bool fresh_boot);

    // Store (and clamp) the ACT-05 config for one servo: rest and active positions in
    // 500..2500 us, motion time in 50..10000 ms. Out-of-range slots are clamped, never
    // rejected, so a bad value still yields a safe in-range position. Allowed at any time;
    // it only affects what WOULD be commanded.
    void bean_servo_set_cfg(int slot, int32_t rest_us, int32_t active_us, uint32_t motion_ms);

    // Read back the clamped ACT-05 config for one servo.
    void bean_servo_get_cfg(int slot, servo_cfg_t *out);

    // ACT-07: a web-UI test of one servo. Returns true only in PRELAUNCH (servo_test_allowed);
    // every other phase is an error and returns false without touching anything. When it is
    // allowed the servo goes to the active position and, after the motion time, back to rest.
    // With the drive gated off (the default) both steps are only logged and, in sim, recorded.
    bool bean_servo_test(int slot, servo_phase_t phase);

    // ACT-03: a free action (automatic move to the active position) of one servo. Returns
    // true exactly when servo_move_allowed(phase, state) allows it (confirmed flight, at
    // most once, not after a restart in flight; or after landing) and then sets the ACT-06 "moved" latch. The drive is
    // gated off by default, so this reports the decision rather than moving hardware.
    bool bean_servo_free_action(int slot, servo_phase_t phase);

    // The position servo_position() would command for one servo now (its clamped ACT-05
    // rest/active endpoint), or SERVO_NO_DRIVE after a mid-flight restart (ACT-06).
    uint16_t bean_servo_position(int slot);

    // True once the ACT-06 "moved" latch is set for a servo.
    bool bean_servo_has_moved(int slot);

    // ACT-06 before start: a new session in PRELAUNCH. Clears every latch and the effect of an earlier
    // restart in flight, and commands the rest position. Never call it during a flight.
    void bean_servo_session_init(void);

    // False after a restart in flight, until the next session.
    bool bean_servo_fresh_boot(void);

    // FSD 703 / O2 / O15 gating: the pin drive is OFF by default. When OFF the wrapper
    // never touches a pin, whatever it would otherwise command. Turning it ON is only
    // safe once the S0/S1 supply is measured (O15) and the charging history is clear (O2).
    void bean_servo_set_drive_enabled(bool enabled);
    bool bean_servo_drive_enabled(void);

#ifdef BEAN_SERVO_SIM
    // Test hooks: instead of driving a pin, record the last would-drive so a test can
    // assert on the slot, the commanded pulse width and how often it happened.
    void bean_servo_sim_reset(void);
    int bean_servo_sim_last_slot(void); // -1 until a would-drive
    uint16_t bean_servo_sim_last_us(void); // SERVO_NO_DRIVE until then
    int bean_servo_sim_drive_count(void);
#endif

#ifdef __cplusplus
}
#endif
