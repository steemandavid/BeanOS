#pragma once
//
// bean_pyro.h — the pyro executor (SAF-01..SAF-08).
//
// pyro_logic.c is the pure decision layer (which channel may fire, when, and why not),
// PC-tested in tests/host/test_pyro.py. This header is the real, device-side half:
// it owns the session state, the fire request queue, the one-channel-at-a-time mutex,
// and the dedicated fire task that actually drives the pin. Keeping the decision
// pure and the driving here means the "should I fire" logic stays testable without
// hardware, while the GPIO pulse is owned by exactly one high-priority task, so it
// always stops after the set duration even if another task hangs (SAF-04).
//
// The firing direction is fixed by the hardware: low is safe, a high pulse fires
// (SAF-01). The pin is configured output + pulled low + latched low by
// io_lock_pyros() in main.c before anything else runs; the fire task only releases
// that latch to drive the pulse and re-applies it afterwards, so an unexpected
// path can never leave a line high.

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "pyro_logic.h"

#ifdef __cplusplus
extern "C"
{
#endif

// Start the executor. Creates the one-channel mutex and the fire request queue and
// starts the dedicated fire task. Call it once from app_main before the flight.
// Failing it leaves the pyros SAFE: arm() refuses and the fire refuses (SAF-02).
esp_err_t bean_pyro_init(void);

// Arm one channel for this session. RAM-only (B20): it never reaches flash and
// a reboot leaves the pyro unarmed until it is armed again. Refused once a
// channel has fired (SAF-04) and, in any case, never when the line is already
// safe. Returns true when the pyro is now armed.
//
// V3 path: this arms the drogue slot (single deploy, or the drogue of a dual
// deploy). The drogue slot fires at the confirmed apogee via bean_pyro_on_apogee().
bool bean_pyro_arm(int channel, int pulse_ms);

// Arm the main parachute of a dual deploy (V4, FSD 256-265) on its own channel.
// Same session rules as bean_pyro_arm(), but a separate slot: its own armed
// channel, its own fired latch (B20), fired on the altitude decision via
// bean_pyro_on_main(). The flight picks two different channels for the two
// slots; arming the same channel on both would be a config error (check_together).
bool bean_pyro_arm_main(int channel, int pulse_ms);

// Disarm both slots immediately (SAF-05). Always allowed, including mid-flight.
void bean_pyro_disarm(void);

// Called by the flight exactly once, when it crosses into descent (apogee).
// recovery_set is the operator/config choice (SAF-03); the USB check (SAF-02) is
// enforced here, independently, so a caller cannot forget it. delay_ms is the
// wait the fire task keeps before it actually drives the pin: the apogee lock
// (apogee_lock_s, from launch) and the post-apogee delay (apogee_delay_s) folded
// into one wait by the flight. 0 fires as soon as possible. On a FIRED decision
// the pulse is queued for the fire task and the call returns straight away, so it
// never stalls the flight. Returns the decision, for the flight log.
pyro_reason_t bean_pyro_on_apogee(bool recovery_set, uint32_t delay_ms);

// Called by the flight when the main parachute's altitude decision (pyro_dual_t,
// FSD 256-265) says it is due: the set altitude has been below for 300 ms at
// least 2 s after the drogue (FL-08/FL-09), or the FL-17 over-speed fallback.
// dual_set is the "dual deploy selected" gate (SAF-03); the USB check (SAF-02)
// is enforced here, independently, as in bean_pyro_on_apogee(). The apogee gate
// does not apply: the main fires below the set altitude, not at the highest
// point. Queues the armed main-channel pulse for the fire task (same
// one-channel-at-a-time mutex, SAF-04) and returns the decision.
pyro_reason_t bean_pyro_on_main(bool dual_set, uint32_t delay_ms);

// The current decision-layer state of the worse slot (drogue or main), for the
// flight log and the web UI: FIRED > ARMED > SAFE.
pyro_state_t bean_pyro_state(void);

// True once either slot has fired in this session (SAF-04 latch).
bool bean_pyro_fired(void);

#ifdef BEAN_PYRO_SIM
// Test hooks: instead of driving the GPIO, record what would have been driven,
// so a test can assert on channel, pulse and how often the fire task ran.
void bean_pyro_sim_reset(void);
int bean_pyro_sim_last_channel(void); // -1 until a fire
int bean_pyro_sim_last_pulse_ms(void);
int bean_pyro_sim_fire_count(void);
#endif

#ifdef __cplusplus
}
#endif
