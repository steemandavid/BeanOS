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
    def test_only_one_pulse_at_a_time(s):                                # SAF-04
        f = Flight(act(p0="drogue", p1=("apogee", 0, 0), p2=("apogee", 0, 0), p3=("apogee", 0, 0)), main=9); s.assertEqual(sorted(c for _, c in f.fires()), [0, 1, 2, 3]); on = 0
        for t, c, level, h in f.pins: on += 1 if level else -1; s.assertIn(on, (0, 1))
    def test_nothing_fires_near_or_on_the_ground(s):                     # B26, B36
        for drag in (.1, .13, .15, .16):
            f = Flight(act(p0="drogue", p2=("apogee", 0, 60)), drag_drogue=drag, end=100); s.assertTrue(f.fire(2) is None or f.height(2) >= 14, drag)
        s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("altitude_down", 10)), end=80).fires()], [0])
    def test_no_free_action_in_the_descent_without_a_barometer(s): s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("altitude_down", 100)), baro_dead=12, end=950).fires()], [0])
    def test_a_dead_accelerometer_is_not_a_burnout(s): s.assertEqual([c for _, c in Flight(act(p0="drogue", p2=("burnout", 0, 0)), imu_dead=.8).fires()], [0])

if __name__ == "__main__": unittest.main()
