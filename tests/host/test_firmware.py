"""Whole flights over the real bean_flight.c and bean_pyro.c, down to the pyro pins (firmware/board.c)."""
import unittest
from firmwarelib import *
DUAL = act(p0="drogue", p1="main"); ONE = act(p0="drogue")
HIGH = {"main_altitude_m": 150}

class Normal(unittest.TestCase):
    def test_dual_deploy(s):                                             # FL-08, FL-09, SAF-04
        f = Flight(DUAL, HIGH); s.assertAlmostEqual(f.fire(0), 9.8, delta=.2); s.assertAlmostEqual(f.height(1), 147, delta=4); s.assertEqual([c for _, c in f.fires()], [0, 1])
        s.assertAlmostEqual(f.pulse(0), 1.0, delta=.02)
    def test_back_ups_follow_one_second_later(s):                        # ACT-10
        f = Flight(act(p0="drogue", p1="main", p2="backup", p3={"function": "backup", "backup_of": "main"}), HIGH)
        s.assertAlmostEqual(f.fire(2) - f.fire(0), 1, delta=.03); s.assertAlmostEqual(f.fire(3) - f.fire(1), 1, delta=.03)
    def test_the_log_says_what_fired(s):                                 # LOG-01: (channel, function, result), 0 = fired
        s.assertEqual(Flight(DUAL, HIGH).log, [(0, 1, 0), (1, 2, 0)])
    def test_the_log_shows_no_second_pulse_after_a_restart(s):           # 6 = already fired
        s.assertEqual(Flight(DUAL, HIGH, reset=20).log, [(0, 1, 0), (0, 1, 6), (1, 2, 0)])

class Restart(unittest.TestCase):                                        # FL-12, SAF-08, B20
    def test_dual_deploy_in_every_phase(s):
        for t in (.3, 1, 5, 9.7, 9.82, 10.2, 12, 20, 35, 39.7, 41):      # LAUNCH, ASCENT, just before and during the drogue pulse, under the drogue, during and after the main pulse
            f = Flight(DUAL, HIGH, reset=t); s.assertIsNotNone(f.fire(0), t); s.assertIsNotNone(f.fire(1), t); s.assertGreater(f.height(1), 130, t); s.assertLess(f.fire(0), 11.5, t)
    def test_the_main_is_not_late_after_a_restart(s):                    # G2 of the review of 2026-12-26: the 2 s of FL-09 count from the pulse, not from the restart
        for alt in (50, 100, 150):
            due = Flight(DUAL, {"main_altitude_m": alt}, drag_drogue=.0157)
            for before in (2, 1, .6, .2): f = Flight(DUAL, {"main_altitude_m": alt}, drag_drogue=.0157, reset=due.fire(1) - before); s.assertIsNotNone(f.fire(1), (alt, before)); s.assertGreater(f.height(1), due.height(1) - 30, (alt, before))
    def test_a_drogue_that_was_still_waiting(s):
        for flight, reset, at in (({"apogee_delay_s": 3}, 10.8, 12.8), ({"apogee_lock_s": 15}, 11, 15.1)): f = Flight(ONE, flight, reset=reset); s.assertAlmostEqual(f.fire(0), at, delta=.1)
    def test_a_back_up_waits_for_its_drogue(s):                          # ACT-10
        f = Flight(act(p0="drogue", p1="backup"), {"apogee_delay_s": 3}, reset=10.8, main=1); s.assertAlmostEqual(f.fire(1) - f.fire(0), 1, delta=.03)
    def test_a_back_up_after_the_drogue_fired(s):
        f = Flight(act(p0="drogue", p1="main", p2="backup"), HIGH, reset=10.0); s.assertAlmostEqual(f.fire(2), 11, delta=.6); s.assertIsNotNone(f.fire(1))
    def test_the_delay_of_a_free_action_continues(s):                    # ACT-02
        for reset in (None, 5, 12): f = Flight(act(p0="drogue", p2=("start", 0, 15)), reset=reset); s.assertAlmostEqual(f.fire(2), 15.1, delta=.1)
    def test_a_fired_free_action_is_not_repeated(s): s.assertIsNotNone(Flight(act(p0="drogue", p2=("start", 0, 0)), reset=5).fire(2))
    def test_a_second_reset_while_starting(s):
        f = Flight(DUAL, HIGH, reset=10.2, again=2, outage=.4); s.assertIsNotNone(f.fire(1))
        s.assertEqual(Flight(DUAL, HIGH, reset=10.2, again=4, outage=.4).fire(1), None)      # a crash loop ends

class OnThePad(unittest.TestCase):                                       # B35, FL-02, FL-03, SAF-03
    def test_a_pressure_change_is_not_a_flight(s):
        for pa, sec in ((240, 1), (400, .5), (1000, .3), (400, 6)):
            f = Flight(act(p0="drogue", p2=("start", 0, 0)), stay=1, dip_pa=pa, dip_s=sec, end=30); s.assertEqual(f.pins, [], pa); s.assertIsNone(f.reached(ASCENT))
    def test_restless_air_after_it(s):
        for seed in range(8): s.assertEqual(Flight(DUAL, stay=1, dip_pa=400, dip_s=.6, wander_pa=40, seed=seed, end=40).pins, [], seed)
    def test_a_weak_rocket_is_confirmed(s):                              # 1.6 times its weight, far below the launch limit of 2 g net
        f = Flight(ONE, thrust=15.7, burn=8, drogue=0); s.assertIsNotNone(f.reached(ASCENT)); s.assertIsNotNone(f.fire(0))
    def test_a_weak_rocket_that_vibrates_is_confirmed(s):                # G1 of the review of 2026-12-26: one low sample must not forget the push
        for ratio, vibration in ((1.6, 5), (1.6, 10), (2, 10), (2.5, 10), (1.6, 20)):
            for seed in range(6): s.assertIsNotNone(Flight(ONE, thrust=9.81 * ratio, burn=5, vibration=vibration, seed=seed).fire(0), (ratio, vibration, seed))
    def test_an_accelerometer_with_gaps_does_not_block_it(s):            # G1: one good reading every so many seconds
        for every in (.05, .11, .2, .45, .6, 1): s.assertIsNotNone(Flight(ONE, thrust=20, burn=5, imu_every=every).fire(0), every)
    def test_a_failed_accelerometer_does_not_block_it(s):                # FL-11
        for t in (.05, .2, .5): s.assertIsNotNone(Flight(ONE, imu_dead=t).fire(0), t)

class FreeActions(unittest.TestCase):
    def test_a_parachute_does_not_wait_for_free_actions(s):              # ACT-04
        f = Flight(act(p0="drogue", p1="main", p2=("altitude_down", 155), p3=("altitude_down", 155)), HIGH); s.assertAlmostEqual(f.height(1), 147, delta=4)
        for pulse in (1000, 2000):
            f = Flight(act(p0="drogue", p1="main", p2=("altitude_down", 65), p3=("altitude_down", 65)), {"main_altitude_m": 50, "pulse_ms": pulse}, drag_drogue=.0157); s.assertGreater(f.height(1), 36)
    def test_a_running_free_pulse_makes_way(s):
        f = Flight(act(p0="drogue", p2=("start", 0, 9)), {"pulse_ms": 2000}); s.assertAlmostEqual(f.fire(2), 9.1, delta=.1); s.assertAlmostEqual(f.fire(0), 9.8, delta=.2); s.assertLess(f.pulse(2), .8)
    def test_a_free_pulse_is_not_cut_for_a_parachute_that_still_waits(s):     # m4 of the review of 2026-12-26: only when it is due
        f = Flight(act(p0="drogue", p2=("start", 0, 9)), {"pulse_ms": 1000, "apogee_delay_s": 3}); s.assertAlmostEqual(f.pulse(2), 1, delta=.02); s.assertAlmostEqual(f.fire(0), 12.8, delta=.2)
    def test_only_one_pulse_at_a_time(s):                                # SAF-04
        f = Flight(act(p0="drogue", p1=("apogee", 0, 0), p2=("apogee", 0, 0), p3=("apogee", 0, 0)), main=9); s.assertEqual(sorted(c for _, c in f.fires()), [0, 1, 2, 3]); on = 0
        for t, c, level, h in f.pins: on += 1 if level else -1; s.assertIn(on, (0, 1))
    def test_nothing_fires_near_or_on_the_ground(s):                     # B26, B36
        for drag in (.1, .13, .15, .16):
            f = Flight(act(p0="drogue", p2=("apogee", 0, 60)), drag_drogue=drag, end=100); s.assertTrue(f.fire(2) is None or f.height(2) >= 14, drag)
        s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("altitude_down", 10)), end=80).fires()], [0])
    def test_no_free_action_in_the_descent_without_a_barometer(s): s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("altitude_down", 100)), baro_dead=12, end=950).fires()], [0])
    def test_a_dead_accelerometer_is_not_a_burnout(s): s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("burnout", 0, 0)), imu_dead=.8).fires()], [0])

class SafetyRules(unittest.TestCase):                                     # m5 of the review of 2026-12-26: each of these could break unseen
    SAFE = (PRELAUNCH, 0)
    def test_arms_when_all_is_well(s): f = Flight(DUAL, HIGH, stay=1, end=2); s.assertFalse(f.refused); s.assertEqual(f.pyros[-1][1], 1)
    def test_why_it_does_not_arm(s):                                       # CFG-03, SAF-05, FL-16, ARM-03, LOG-07
        for why in ({"review": 1}, {"hold": 1}, {"disarm_while_arming": 1}, {"disarm_before_arming": 1}, {"tilt": 25}, {"battery": 3450}, {"no_storage": 1}, {"free_kb": 100}):
            s.assertEqual(Flight(DUAL, HIGH, stay=1, end=2, **why).refused, s.SAFE, why)
        for fine in ({"tilt": 15}, {"battery": 3550}, {"free_kb": 200}): s.assertFalse(Flight(DUAL, HIGH, stay=1, end=2, **fine).refused, fine)
        s.assertFalse(Flight({}, stay=1, end=2, tilt=60).refused)           # a logger only warns
    def test_nothing_fires_below_15_m_after_a_restart(s):                  # FL-12
        for reset in (28.6, 28.8, 29): f = Flight(DUAL, {"main_altitude_m": 50}, drag_drogue=.0157, reset=reset); s.assertTrue(f.fire(1) is None or f.height(1) > 13, (reset, f.pins)); s.assertIsNotNone(f.fire(0))
        s.assertIsNone(Flight(DUAL, {"main_altitude_m": 50}, drag_drogue=.0157, reset=27.2, outage=1.6).fire(1))
    def test_the_landing_disarms(s):                                       # SAF-05: also a parachute that never fired
        f = Flight(act(p0="drogue", p2=("altitude_up", 900)), end=80); at = f.reached(LANDED); s.assertIsNotNone(at); s.assertEqual([c for _, c in f.fires()], [0])
        f = Flight(act(p2=("altitude_up", 900)), end=60); s.assertIsNotNone(f.reached(LANDED)); s.assertEqual([p for _, p in f.pyros], [1, 0]); s.assertAlmostEqual(f.pyros[1][0], f.reached(LANDED), delta=.05)
    def test_nose_down_is_never_upright(s):                                # FL-15, B40: seen by David on 2026-12-28, it armed upside down
        for tilt in (90, 165, 180): s.assertEqual(Flight(DUAL, HIGH, stay=1, end=2, tilt=tilt).refused, Flight(DUAL, HIGH, stay=1, end=2, tilt=30).refused, tilt); s.assertTrue(Flight(DUAL, HIGH, stay=1, end=2, tilt=tilt).refused, tilt)
        f = Flight(DUAL, {**HIGH, "auto_arm_on_boot": True, "auto_arm_pyros": True}, auto=1, stay=1, pad=0, end=60, tilt=180); s.assertEqual([p for _, p in f.pyros if p == 1], [])
    def test_a_refusal_gives_the_reason(s):                                # the answer of POST /api/arm was empty for the tilt
        for why, text in (({"tilt": 25}, "20 degrees"), ({"tilt": 180}, "LEDs pointing up and connectors down"), ({"battery": 3450}, "battery"), ({"review": 1}, "settings"), ({"free_kb": 100}, "150 kB")):
            f = Flight(DUAL, HIGH, stay=1, end=2, **why); s.assertIn(text, f.why, why); s.assertNotIn(";", f.why, why)
        f = Flight(DUAL, HIGH, stay=1, end=2, tilt=25, battery=3450); s.assertIn("battery", f.why); s.assertIn("20 degrees", f.why)
    def test_laid_down_it_disarms_itself(s):                               # SAF-10
        f = Flight(DUAL, HIGH, stay=1, lay_at=3, end=20); s.assertAlmostEqual(f.reached(PRELAUNCH), 9.5, delta=1.5); s.assertEqual(f.pyros[-1][1], 0)
        s.assertIsNone(Flight(DUAL, HIGH, stay=1, end=20).reached(PRELAUNCH))
    def test_disarm(s):                                                    # SAF-05, and never in a confirmed flight
        f = Flight(DUAL, HIGH, stay=1, disarm_at=3, end=6); s.assertEqual((f.disarm, f.states[-1][1], f.pyros[-1][1]), (0, PRELAUNCH, 0))
        f = Flight(DUAL, HIGH, disarm_at=5); s.assertNotEqual(f.disarm, 0); s.assertIsNotNone(f.fire(0)); s.assertIsNotNone(f.fire(1))
    def test_automatic_arming(s):                                          # SAF-06: the pyros 30 s later, and only with their own option
        auto = lambda **k: {**HIGH, "auto_arm_on_boot": True, "auto_arm_pyros": True, **k}
        f = Flight(DUAL, auto(), auto=1, stay=1, pad=0, end=60); s.assertIsNotNone(f.reached(ARMED)); on = next(t for t, p in f.pyros if p == 1); s.assertAlmostEqual(on, 22, delta=.3)       # armed 8 s before t = 0
        f = Flight(DUAL, auto(auto_arm_pyros=False), auto=1, stay=1, pad=0, end=60); s.assertIsNone(f.reached(ARMED)); s.assertEqual([p for _, p in f.pyros], [0])

class Sounds(unittest.TestCase):                                           # B44
    def test_buzzer_off_keeps_the_battery_and_the_landing(s):
        for kw in (dict(state=PRELAUNCH, battery=1), dict(state=PRELAUNCH, battery=2), dict(state=LANDED), dict(state=LANDED, battery=1), dict(state=LANDED, battery=2)):
            on = tones(**kw); s.assertGreater(len(on), 10, kw); s.assertEqual(tones(buzzer=False, **kw), on, kw)
        s.assertEqual(tones(LANDED, buzzer=False)[:7], [2637] * 4 + [2093, 3136, 4699])        # 102 m: 1 beep, a long one, 2 beeps, then the search signal
    def test_buzzer_off_silences_the_rest(s):
        for kw in (dict(state=ARMED), dict(state=ARMED, pyros=True), dict(state=PRELAUNCH, fault=True), dict(state=PRELAUNCH, saved=True)):
            s.assertTrue(tones(**kw), kw); s.assertEqual(tones(buzzer=False, **kw), [], kw)
        s.assertEqual(tones(PRELAUNCH, saved=True), [1047, 1319, 1568, 2093]); s.assertEqual(tones(ARMED, battery=2), []); s.assertEqual(tones(DROGUE, battery=2), [])

class Announced(unittest.TestCase):                                        # B47
    FLIGHT = (ARMED, (LAUNCH, 5000, 0), (ASCENT, 5900, 0), (DROGUE, 9000, 0), (DROGUE, 9100, 1), (MAIN, 12000, 4), (LANDED, 15000, 0), (PRELAUNCH, 30000, 0))
    def test_every_sound_is_announced_and_starts_on_time(s):
        for a, kw in ((s.FLIGHT, {}), (s.FLIGHT, dict(fault=True)), ((PRELAUNCH,), dict(battery=1, fault=True, saved=True)), ((LANDED,), dict(battery=1)), ((ARMED,), dict(pyros=True)), ((ARMED, (PRELAUNCH, 7300, 0)), {})):
            heard, said = sounds(*a, **kw); starts = {t for t, _ in heard}; s.assertGreater(len(said), 5)
            for i, (t, k, at) in enumerate(said):
                if not k or i == len(said) - 1 or said[i + 1][0] < at: continue             # replaced before it began: another phase
                s.assertEqual(at % 250, 0); s.assertGreaterEqual(at - t, 400, (a, kw, t, k, at)); s.assertIn(at, starts)
            first = [t for i, (t, _) in enumerate(heard) if not i or t - heard[i - 1][0] > 1700]                      # nothing sounds that was not announced
            s.assertLessEqual(set(first), {at for _, _, at in said}, (a, kw))
    def test_the_events_of_a_flight(s):
        numbers = [k for _, k, _ in sounds(*s.FLIGHT)[1] if k]; s.assertEqual([k for i, k in enumerate(numbers) if not i or numbers[i - 1] != k], [1, 8, 9, 10, 11, 12])
        s.assertEqual(numbers.count(10), 2)                                                 # the drogue and the main
        s.assertEqual([k for _, k, _ in sounds(ARMED, (PRELAUNCH, 5000, 0))[1]][-2:], [7, 0]); s.assertEqual(tones(ARMED, (LAUNCH, 1000, 0), (ASCENT, 2000, 0), (DROGUE, 5000, 1), battery=2), [])
    def test_critical_is_on_the_clock(s):
        heard, said = sounds(PRELAUNCH, battery=2); s.assertTrue(all(t % 200 < 100 for t, _ in heard)); s.assertEqual({k for _, k, _ in said}, {5}); s.assertTrue(all(at % 1000 == 0 for _, _, at in said))

class Orientation(unittest.TestCase):                                      # TEL-22
    def test_one_reading_at_the_limit_is_enough(s):                        # m8: the average of a step hides it
        s.assertEqual([k for _, k in Flight(ONE, end=8).attitude], [1]); f = Flight(ONE, end=8, spin_at=4); s.assertEqual([k for _, k in f.attitude], [1, 0]); s.assertAlmostEqual(f.attitude[1][0], 4, delta=.05)

if __name__ == "__main__": unittest.main()
