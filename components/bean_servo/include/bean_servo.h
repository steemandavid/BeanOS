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

// Start the wrapper. Pure-C: no task, no queue, no pin (the drive is gated off by
// default, so there is no dedicated task to create yet). Call once from app_main.
// Always succeeds in the gated build; it returns ESP_FAIL only on a bad argument.
esp_err_t bean_servo_init(void);

// Store (and clamp) the ACT-05 config for one servo: rest and active positions in
// 500..2500 us, motion time in 50..10000 ms. Out-of-range slots are clamped, never
// rejected, so a bad value still yields a safe in-range position. Allowed at any time;
// it only affects what WOULD be commanded.
void bean_servo_set_cfg(int slot, uint16_t rest_us, uint16_t active_us, uint32_t motion_ms);

// Read back the clamped ACT-05 config for one servo.
void bean_servo_get_cfg(int slot, servo_cfg_t *out);

// ACT-07: a web-UI test of one servo. Returns true only in PRELAUNCH (servo_test_allowed);
// every other phase is an error and returns false without touching anything. When it is
// allowed and the drive is enabled it would slew the servo; with the drive gated off
// (the default) it only reports the decision and, in sim, records the would-drive.
bool bean_servo_test(int slot, servo_phase_t phase);

// ACT-03: a free action (automatic move to the active position) of one servo. Returns
// true exactly when servo_move_allowed(phase, state) allows it (confirmed flight, at
// most once; or after landing) and then sets the ACT-06 "moved" latch. The drive is
// gated off by default, so this reports the decision rather than moving hardware.
bool bean_servo_free_action(int slot, servo_phase_t phase);

// The position servo_position() would command for one servo now (its clamped ACT-05
// rest/active endpoint), or SERVO_NO_DRIVE after a mid-flight restart (ACT-06).
uint16_t bean_servo_position(int slot);

// True once the ACT-06 "moved" latch is set for a servo.
bool bean_servo_has_moved(int slot);

// ACT-06 before start: a real prelaunch reboot clears every latch, so the servos sit
// at rest. (A mid-flight reboot is NOT a session init — it goes through
// bean_servo_set_fresh_boot(false) instead.)
void bean_servo_session_init(void);

// ACT-06: tell the wrapper whether this boot is a real prelaunch or a restart that
// happened in flight. On a non-fresh boot the safe default (servo_position) is
// SERVO_NO_DRIVE: never command a return to a servo that may already have moved.
void bean_servo_set_fresh_boot(bool fresh);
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
int bean_servo_sim_last_slot(void);      // -1 until a would-drive
uint16_t bean_servo_sim_last_us(void);   // SERVO_NO_DRIVE until then
int bean_servo_sim_drive_count(void);
#endif

#ifdef __cplusplus
}
#endif
