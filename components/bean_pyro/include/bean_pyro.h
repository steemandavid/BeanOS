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

    // Two slots: the drogue (or the only parachute), fired at the apogee, and the main parachute of a
    // dual deploy (V4), fired on its altitude decision. A power loss leaves both unarmed; after a
    // reset in flight bean_pyro_resume() continues with them. A slot that fired can only be armed again after a restart (SAF-04).

    // Once at every start, before any arming. in_flight: a reset in a confirmed or starting flight, outage_s after the
    // last sign of life. Returns true when a slot is armed again. Otherwise the kept state is thrown away.
    bool bean_pyro_resume(bool in_flight, float outage_s);

    // Can every slot this flight needs still be armed? Ask before arming the flight itself.
    bool bean_pyro_can_arm(bool dual, int channel, int main_channel, int pulse_ms);

    // Arm every slot this flight needs, or none. main_channel is ignored without dual.
    bool bean_pyro_arm_flight(bool dual, int channel, int main_channel, int pulse_ms);

    // Disarm both slots immediately (SAF-05). Always allowed, including mid-flight. A fire that still
    // waits is cancelled, also when a slot is armed again later.
    void bean_pyro_disarm(void);

    // Called by the flight once, at the apogee. recovery_set is the config choice (SAF-03). delay_ms is
    // the apogee lock and the post-apogee delay folded into one wait. PYRO_PENDING: accepted; the fire
    // task waits and fires, whatever the USB pin says: the flight only calls this in a confirmed flight. Anything else: refused. Never blocks.
    pyro_reason_t bean_pyro_on_apogee(bool recovery_set, uint32_t delay_ms);

    // The same for the main parachute, when pyro_dual_sample() says it is due. dual_set is the "dual
    // deploy selected" gate; the apogee gate does not apply.
    pyro_reason_t bean_pyro_on_main(bool dual_set, uint32_t delay_ms);

    // What became of the last request: PYRO_PENDING while it waits, PYRO_FIRED once the pulse started
    // (at_us, esp_timer clock), PYRO_USB only in a bench simulation, PYRO_CANCELLED after a disarm.
    pyro_reason_t bean_pyro_result(bool main_slot, uint64_t *at_us);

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
