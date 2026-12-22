import unittest

from servolib import *


class Act05ClampPulse(unittest.TestCase):
    """ACT-05: pulse width bounded to the 500..2500 us hardware window."""

    def test_in_window_is_kept(self):
        self.assertEqual(ServoCtl().clamp_pulse(1000), 1000)
        self.assertEqual(ServoCtl().clamp_pulse(2500), 2500)
        self.assertEqual(ServoCtl().clamp_pulse(500), 500)

    def test_below_window_clamps_up(self):
        self.assertEqual(ServoCtl().clamp_pulse(0), PULSE_MIN)
        self.assertEqual(ServoCtl().clamp_pulse(499), PULSE_MIN)

    def test_above_window_clamps_down(self):
        self.assertEqual(ServoCtl().clamp_pulse(2501), PULSE_MAX)
        self.assertEqual(ServoCtl().clamp_pulse(5000), PULSE_MAX)


class Act05ClampMotion(unittest.TestCase):
    """ACT-05: motion (slew) time bounded to 50..10000 ms."""

    def test_in_window_is_kept(self):
        self.assertEqual(ServoCtl().clamp_motion_ms(500), 500)
        self.assertEqual(ServoCtl().clamp_motion_ms(50), MOTION_MIN)
        self.assertEqual(ServoCtl().clamp_motion_ms(10000), MOTION_MAX)

    def test_below_window_clamps_up(self):
        self.assertEqual(ServoCtl().clamp_motion_ms(0), MOTION_MIN)
        self.assertEqual(ServoCtl().clamp_motion_ms(49), MOTION_MIN)

    def test_above_window_clamps_down(self):
        self.assertEqual(ServoCtl().clamp_motion_ms(10001), MOTION_MAX)
        self.assertEqual(ServoCtl().clamp_motion_ms(100000), MOTION_MAX)


class Act05ConfigInRange(unittest.TestCase):
    """ACT-05 / ACT-08: the config is in range only when both endpoints and the
    motion time are inside their windows (used by the UI to warn before a clamp)."""

    def test_defaults_are_in_range(self):
        self.assertTrue(ServoCtl().config_in_range())

    def test_in_range(self):
        self.assertTrue(ServoCtl(rest_us=600, active_us=2000, motion_ms=2000).config_in_range())

    def test_rest_too_small(self):
        self.assertFalse(ServoCtl(rest_us=400).config_in_range())

    def test_rest_too_big(self):
        self.assertFalse(ServoCtl(rest_us=3000).config_in_range())

    def test_active_too_small(self):
        self.assertFalse(ServoCtl(active_us=100).config_in_range())

    def test_active_too_big(self):
        self.assertFalse(ServoCtl(active_us=9999).config_in_range())

    def test_motion_too_small(self):
        self.assertFalse(ServoCtl(motion_ms=10).config_in_range())

    def test_motion_too_big(self):
        self.assertFalse(ServoCtl(motion_ms=20000).config_in_range())


class Act06Position(unittest.TestCase):
    """ACT-06: rest before start; a servo that moved does not return; a mid-flight
    restart commands nothing (the safe default), never a return."""

    def test_fresh_boot_not_moved_is_rest(self):
        # Before start: a fresh prelaunch boot commands the rest position.
        self.assertEqual(ServoCtl(rest_us=1000).position(fresh_boot=True), 1000)

    def test_fresh_boot_not_moved_uses_configured_rest(self):
        self.assertEqual(ServoCtl(rest_us=800, active_us=1700).position(fresh_boot=True), 800)

    def test_moved_holds_active(self):
        s = ServoCtl(rest_us=1000, active_us=1500)
        s.mark_moved()
        self.assertEqual(s.position(fresh_boot=True), 1500)

    def test_moved_uses_configured_active(self):
        s = ServoCtl(rest_us=800, active_us=1700)
        s.mark_moved()
        self.assertEqual(s.position(fresh_boot=True), 1700)

    def test_mid_flight_restart_commands_nothing(self):
        # A restart in flight erases the moved latch, so we cannot tell moved from not.
        # The one action we must never take is a return: a non-fresh boot commands NO_DRIVE.
        self.assertEqual(ServoCtl(rest_us=1000, active_us=1500).position(fresh_boot=False), NO_DRIVE)

    def test_mid_flight_restart_ignores_moved_latch(self):
        # Even a state that "moved" before the restart must not command a return.
        s = ServoCtl(rest_us=1000, active_us=1500)
        s.mark_moved()
        self.assertEqual(s.position(fresh_boot=False), NO_DRIVE)

    def test_out_of_window_endpoints_are_clamped(self):
        # Defaults are in range, but an out-of-window config still yields a safe in-window drive.
        s = ServoCtl(rest_us=100, active_us=9000)  # both out of window
        self.assertEqual(s.position(fresh_boot=True), PULSE_MIN)  # rest clamped to 500
        s.mark_moved()
        self.assertEqual(s.position(fresh_boot=True), PULSE_MAX)  # active clamped to 2500


class Act06Latch(unittest.TestCase):
    """ACT-06 / ACT-03: the moved latch starts cleared and is a one-way latch."""

    def test_fresh_session_not_moved(self):
        self.assertFalse(ServoCtl().has_moved)

    def test_latches_on_mark(self):
        s = ServoCtl()
        s.mark_moved()
        self.assertTrue(s.has_moved)

    def test_once_then_refused_inflight(self):
        s = ServoCtl()
        self.assertTrue(s.move_allowed(INFLIGHT))
        s.mark_moved()
        self.assertFalse(s.move_allowed(INFLIGHT))  # at most once per session


class Act07TestOnly(unittest.TestCase):
    """ACT-07: a web-UI servo test is allowed only in PRELAUNCH."""

    def test_allowed_in_prelaunch(self):
        self.assertTrue(ServoCtl().test_allowed(PRELAUNCH))

    def test_refused_inflight(self):
        self.assertFalse(ServoCtl().test_allowed(INFLIGHT))

    def test_refused_landed(self):
        self.assertFalse(ServoCtl().test_allowed(LANDED))


class Act03MoveWindow(unittest.TestCase):
    """The servo half of ACT-03: free action only in a confirmed flight, at most once;
    servos may move again after landing; never on the ground (PRELAUNCH)."""

    def test_refused_in_prelaunch(self):
        self.assertFalse(ServoCtl().move_allowed(PRELAUNCH))

    def test_allowed_inflight_first(self):
        self.assertTrue(ServoCtl().move_allowed(INFLIGHT))

    def test_refused_inflight_after_moved(self):
        s = ServoCtl()
        s.mark_moved()
        self.assertFalse(s.move_allowed(INFLIGHT))

    def test_allowed_after_landing_even_if_moved(self):
        s = ServoCtl()
        s.mark_moved()  # moved once in flight, then landed
        self.assertTrue(s.move_allowed(LANDED))


if __name__ == "__main__":
    unittest.main()
