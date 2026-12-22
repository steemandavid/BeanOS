import unittest

from pyrolib import *


def armed(**kw):
    """A pyro armed for P0, 1000 ms, with the extra kw used for the fire check."""
    p = Pyro()
    p.arm()
    return p, kw


class Saaf01FreshSafe(unittest.TestCase):
    def test_fresh_instance_is_safe(self):
        # B20: a new session starts unarmed, so nothing can fire even with all gates open.
        p = Pyro()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), NOT_ARMED)

    def test_state_names(self):
        p = Pyro()
        self.assertEqual(p.state_name(), "SAFE")
        p.arm()
        self.assertEqual(p.state_name(), "ARMED")
        p.event(recovery=True, confirmed=True, apogee=True)
        self.assertEqual(p.state_name(), "FIRED")


class Saaf02Usb(unittest.TestCase):
    def test_never_fires_on_the_connector(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True, usb=True), USB)

    def test_usb_blocks_even_when_armed_and_confirmed(self):
        p = Pyro()
        p.arm()
        r = p.event(recovery=True, confirmed=True, apogee=True, usb=True)
        self.assertEqual(r, USB)
        self.assertNotEqual(r, FIRED)


class Saaf03Gates(unittest.TestCase):
    """SAF-03: fire only when recovery is set, armed, confirmed and the phase allows it."""

    def test_fires_when_all_gates_open(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), FIRED)

    def test_no_recovery(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=False, confirmed=True, apogee=True), NO_RECOVERY)

    def test_not_confirmed(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=False, apogee=True), NOT_CONFIRMED)

    def test_phase_does_not_allow(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=False), NOT_APOGEE)

    def test_not_armed(self):
        p = Pyro()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), NOT_ARMED)


class Saaf03BadConfig(unittest.TestCase):
    """SAF-03 / CFG: a channel or pulse outside the FSD range never fires."""

    def test_channel_too_high(self):
        p = Pyro()
        p.arm(channel=4, pulse=PULSE_DEFAULT)
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), BAD_CONFIG)

    def test_pulse_too_short(self):
        p = Pyro()
        p.arm(channel=0, pulse=PULSE_MIN - 1)
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), BAD_CONFIG)

    def test_pulse_too_long(self):
        p = Pyro()
        p.arm(channel=0, pulse=PULSE_MAX + 1)
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), BAD_CONFIG)

    def test_boundary_values_fire(self):
        for ch in (0, CHANNELS - 1):
            for pulse in (PULSE_MIN, PULSE_MAX):
                p = Pyro()
                p.arm(channel=ch, pulse=pulse)
                self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), FIRED)


class Saaf04OncePerSession(unittest.TestCase):
    def test_fires_once_then_stays_latched(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), FIRED)
        # The same session reaches apogee again: no second fire (SAF-04, never twice).
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), ALREADY_FIRED)

    def test_disarm_does_not_unlatch_a_fired_channel(self):
        p = Pyro()
        p.arm()
        p.event(recovery=True, confirmed=True, apogee=True)
        p.disarm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), NOT_ARMED)

    def test_rearm_refused_once_fired(self):
        # B20: once a channel fired in this session, arming is refused again.
        p = Pyro()
        p.arm()
        p.event(recovery=True, confirmed=True, apogee=True)
        self.assertFalse(p.arm())


class Saaf05Disarm(unittest.TestCase):
    def test_disarm_blocks_immediately(self):
        p = Pyro()
        p.arm()
        # Armed, but the phase has not opened yet.
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=False), NOT_APOGEE)
        p.disarm()
        # Now even with the phase open it is blocked (SAF-05: disarm blocks at once).
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), NOT_ARMED)

    def test_rearm_after_disarm_still_fires(self):
        p = Pyro()
        p.arm()
        p.disarm()
        self.assertTrue(p.arm())
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True), FIRED)


class Session(unittest.TestCase):
    def test_fresh_session_after_reboot_is_safe(self):
        # Model a reboot: a brand new instance is safe, even though the flight is in progress.
        p = Pyro()
        p.arm()
        p.event(recovery=True, confirmed=True, apogee=True)  # fired in the old session
        fresh = Pyro()  # new session after the reboot
        self.assertEqual(fresh.state_name(), "SAFE")
        self.assertEqual(fresh.event(recovery=True, confirmed=True, apogee=True), NOT_ARMED)


class Saaf06AutoArmHold(unittest.TestCase):
    """SAF-06 (FSD 480): the pyro auto-arms only after 30 s still and upright, and
    movement or tilt restarts the 30 s. "Bewegen herstart de 30 s"."""

    SEC = 1_000_000  # one sample = 1 s, a fast stand-in for the 10 ms flight-task runs

    def test_still_and_upright_for_30_s_arms(self):
        h = Hold()
        self.assertFalse(h.complete)
        for _ in range(HOLD_MS // 1000 - 1):  # 29 s: close, but not there yet
            self.assertFalse(h.sample(True, self.SEC))
        self.assertTrue(h.sample(True, self.SEC))  # the 30th second completes the hold
        self.assertTrue(h.complete)

    def test_movement_restarts_the_hold(self):
        # One move resets to zero even after 29 s, and the full 30 s must be climbed again.
        h = Hold()
        for _ in range(HOLD_MS // 1000 - 1):
            h.sample(True, self.SEC)
        self.assertFalse(h.complete)
        self.assertFalse(h.sample(False, self.SEC))  # a move: the hold restarts
        self.assertFalse(h.complete)
        for _ in range(HOLD_MS // 1000 - 1):
            self.assertFalse(h.sample(True, self.SEC))
        self.assertTrue(h.sample(True, self.SEC))

    def test_tilt_restarts_the_hold(self):
        # Tilting past 20 deg is a "not still and upright" sample, exactly like movement.
        h = Hold()
        for _ in range(HOLD_MS // 1000 - 1):
            h.sample(True, self.SEC)
        self.assertFalse(h.sample(False, self.SEC))  # tilted over 20 deg
        self.assertFalse(h.complete)
        for _ in range(HOLD_MS // 1000 - 1):
            h.sample(True, self.SEC)
        self.assertTrue(h.sample(True, self.SEC))
        self.assertTrue(h.complete)

    def test_stays_complete_and_does_not_overflow(self):
        h = Hold()
        for _ in range(HOLD_MS // 1000):
            h.sample(True, self.SEC)
        self.assertTrue(h.complete)
        for _ in range(HOLD_MS // 1000):  # extra stillness: still complete, cap holds
            self.assertTrue(h.sample(True, self.SEC))
        self.assertTrue(h.complete)
        self.assertEqual(h.p.still_us, HOLD_MS * 1000)

    def test_progress_accumulates_not_saturation(self):
        # 15 s is real progress; a 15 s sample after it completes at exactly 30 s.
        h = Hold()
        for _ in range(15):
            self.assertFalse(h.sample(True, self.SEC))
        self.assertFalse(h.complete)
        self.assertTrue(h.sample(True, 15 * self.SEC))
        self.assertTrue(h.complete)


class Saaf10SelfDisarmHold(unittest.TestCase):
    """SAF-10 (FSD 484): a pyro-armed craft laid down (>45 deg, still, in ARMED) disarms
    itself after 5 s; upright or movement restarts the 5 s. "Kantelen ontwapent"."""

    SEC = 1_000_000  # one sample = 1 s, a fast stand-in for the 10 ms flight-task runs

    def test_laid_down_still_for_5_s_disarms(self):
        h = DisarmHold()
        self.assertFalse(h.complete)
        for _ in range(DISARM_HOLD_MS // 1000 - 1):  # 4 s: close, but not there yet
            self.assertFalse(h.sample(True, self.SEC))
        self.assertTrue(h.sample(True, self.SEC))  # the 5th second completes the hold
        self.assertTrue(h.complete)

    def test_upright_restarts_the_hold(self):
        h = DisarmHold()
        for _ in range(DISARM_HOLD_MS // 1000 - 1):
            h.sample(True, self.SEC)
        self.assertFalse(h.complete)
        self.assertFalse(h.sample(False, self.SEC))  # stood back upright: the hold restarts
        self.assertFalse(h.complete)
        for _ in range(DISARM_HOLD_MS // 1000 - 1):
            self.assertFalse(h.sample(True, self.SEC))
        self.assertTrue(h.sample(True, self.SEC))
        self.assertTrue(h.complete)

    def test_movement_restarts_the_hold(self):
        # Picked up and moving is not "still", so it restarts the hold like upright does.
        h = DisarmHold()
        for _ in range(DISARM_HOLD_MS // 1000 - 1):
            h.sample(True, self.SEC)
        self.assertFalse(h.sample(False, self.SEC))  # picked up: not still
        self.assertFalse(h.complete)
        for _ in range(DISARM_HOLD_MS // 1000 - 1):
            self.assertFalse(h.sample(True, self.SEC))
        self.assertTrue(h.sample(True, self.SEC))
        self.assertTrue(h.complete)

    def test_stays_complete_and_does_not_overflow(self):
        h = DisarmHold()
        for _ in range(DISARM_HOLD_MS // 1000):
            h.sample(True, self.SEC)
        self.assertTrue(h.complete)
        for _ in range(DISARM_HOLD_MS // 1000):  # extra laid-down time: still complete, cap holds
            self.assertTrue(h.sample(True, self.SEC))
        self.assertTrue(h.complete)
        self.assertEqual(h.p.tilted_us, DISARM_HOLD_MS * 1000)

    def test_progress_accumulates_not_saturation(self):
        # 3 s is real progress; a 2 s sample after it completes at exactly 5 s.
        h = DisarmHold()
        for _ in range(3):
            self.assertFalse(h.sample(True, self.SEC))
        self.assertFalse(h.complete)
        self.assertTrue(h.sample(True, 2 * self.SEC))
        self.assertTrue(h.complete)


class Fl16ArmTiltRefused(unittest.TestCase):
    """FL-16 (FSD 264): a pyro flight may only arm within 20 deg of vertical; a logger
    flight is not refused for tilt, it only warns. "De logger waarschuwt alleen"."""

    def test_pyro_flight_upright_arms(self):
        # 10 deg from vertical: within the limit, so arming is not refused.
        self.assertFalse(arm_tilt_refused(True, 10.0))

    def test_pyro_flight_tilted_is_refused(self):
        # 30 deg from vertical: beyond the 20 deg limit, so arming is refused.
        self.assertTrue(arm_tilt_refused(True, 30.0))

    def test_pyro_flight_laid_down_is_refused(self):
        # Liggend (90 deg): far beyond the limit, so arming is refused.
        self.assertTrue(arm_tilt_refused(True, 90.0))

    def test_logger_flight_never_refused_for_tilt(self):
        # A logger flight (recovery "logger") is only warned, never refused for tilt.
        self.assertFalse(arm_tilt_refused(False, 30.0))
        self.assertFalse(arm_tilt_refused(False, 90.0))

    def test_boundary_arms_at_20_deg(self):
        # "minder dan 20 deg" is the allowed side: exactly 20 still arms, just past is refused.
        self.assertFalse(arm_tilt_refused(True, MAX_ARM_TILT_DEG))
        self.assertTrue(arm_tilt_refused(True, MAX_ARM_TILT_DEG + 0.1))


if __name__ == "__main__":
    unittest.main(verbosity=2)
