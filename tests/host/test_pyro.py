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


class Saaf07Password(unittest.TestCase):
    """SAF-07 (FSD 481): a web arm of the pyros needs the public AP password changed from the
    factory default. "Weigering met skybean123." A changed password is accepted."""

    def test_factory_default_refused(self):
        self.assertTrue(web_arm_refused_password(AP_PASSWORD_DEFAULT))

    def test_empty_refused(self):
        # An empty password is an open AP, at least as insecure as the default.
        self.assertTrue(web_arm_refused_password(""))

    def test_none_refused(self):
        # A missing password (open AP) is refused, not treated as changed.
        self.assertTrue(web_arm_refused_password(None))

    def test_changed_password_allowed(self):
        self.assertFalse(web_arm_refused_password("hunter2-secret-pass"))

    def test_default_like_but_not_exact_allowed(self):
        # Near the default but different: this is a deliberate change, so it is allowed.
        self.assertFalse(web_arm_refused_password("skybean1234"))
        self.assertFalse(web_arm_refused_password("skybean124"))


class Saaf09Switch(unittest.TestCase):
    """SAF-09 (FSD 483): a web arm of the pyros needs the operator to confirm the mechanical
    safety switch is in place. "Wapenen zonder bevestiging wordt geweigerd." A logger flight
    never needs it."""

    def test_pyro_flight_without_confirm_refused(self):
        self.assertTrue(web_arm_refused_switch(True, False))

    def test_pyro_flight_with_confirm_allowed(self):
        self.assertFalse(web_arm_refused_switch(True, True))

    def test_logger_flight_without_confirm_allowed(self):
        self.assertFalse(web_arm_refused_switch(False, False))

    def test_logger_flight_with_confirm_allowed(self):
        self.assertFalse(web_arm_refused_switch(False, True))


class Saaf12ArmCode(unittest.TestCase):
    """SAF-12 (FSD 486): a pyro arm needs the 4-digit code the craft displays, valid 60 s.
    "Foute en vervallen code worden geweigerd." Disarm stays one-click (SAF-05)."""

    def test_fresh_needs_a_code(self):
        # No code has been displayed, so no entered code can be accepted.
        c = ArmCodeCtl()
        self.assertFalse(c.ok(1234, 0))

    def test_valid_code_accepted_within_window(self):
        c = ArmCodeCtl()
        code = c.request(now_ms=0)
        self.assertTrue(ARM_CODE_MIN <= code <= ARM_CODE_MIN + ARM_CODE_RANGE - 1)
        self.assertTrue(c.ok(code, 0))
        self.assertTrue(c.ok(code, ARM_CODE_TTL_MS - 1))

    def test_code_expires_at_60_s(self):
        # Still valid at 59.999 s; expired at exactly 60 s.
        c = ArmCodeCtl()
        code = c.request(now_ms=0)
        self.assertTrue(c.ok(code, ARM_CODE_TTL_MS - 1))
        self.assertFalse(c.ok(code, ARM_CODE_TTL_MS))

    def test_wrong_code_refused(self):
        c = ArmCodeCtl()
        code = c.request(now_ms=0)
        # A code one off, still in the 4-digit range, must be refused.
        near = code - 1 if code > ARM_CODE_MIN else code + 1
        self.assertTrue(ARM_CODE_MIN <= near <= ARM_CODE_MIN + ARM_CODE_RANGE - 1)
        self.assertNotEqual(near, code)
        self.assertFalse(c.ok(near, 0))

    def test_new_request_supersedes(self):
        c = ArmCodeCtl()
        first = c.request(now_ms=0)
        second = c.request(now_ms=100)
        # The old code is no longer valid; the fresh one is.
        self.assertFalse(c.ok(first, 100))
        self.assertTrue(c.ok(second, 100))
        # The fresh code also expires on its own 60 s window, not the first's.
        self.assertFalse(c.ok(second, 100 + ARM_CODE_TTL_MS))

    def test_out_of_range_refused(self):
        c = ArmCodeCtl()
        c.request(now_ms=0)
        self.assertFalse(c.ok(ARM_CODE_MIN - 1, 0))   # 999: only 3 digits
        self.assertFalse(c.ok(ARM_CODE_MIN + ARM_CODE_RANGE, 0))  # 10000: 5 digits


class Saaf11Origin(unittest.TestCase):
    """SAF-11 (FSD 485): a mutating command must come from the device's own page. A request
    with no Origin header (curl, ground station) is allowed; a foreign Origin is refused.
    The check is the Origin against the request's own Host header, case-insensitive."""

    def test_no_origin_allowed(self):
        # curl / a ground station sends no Origin header: allowed, but still needs a login.
        self.assertTrue(web_origin_allowed(None, "192.168.4.1"))

    def test_same_host_allowed(self):
        self.assertTrue(web_origin_allowed("http://192.168.4.1", "192.168.4.1"))

    def test_same_host_explicit_port_allowed(self):
        self.assertTrue(web_origin_allowed("http://192.168.4.1:80", "192.168.4.1"))

    def test_different_host_refused(self):
        self.assertFalse(web_origin_allowed("http://evil.example", "192.168.4.1"))

    def test_different_port_refused(self):
        # Same IP, different port: a different origin, so refused.
        self.assertFalse(web_origin_allowed("http://192.168.4.1:8080", "192.168.4.1"))

    def test_null_origin_refused(self):
        # "Origin: null" is a file:// (or sandboxed) page: a foreign page.
        self.assertFalse(web_origin_allowed("null", "192.168.4.1"))

    def test_hostname_case_insensitive(self):
        self.assertTrue(web_origin_allowed("http://Skybean.Local", "skybean.local"))

    def test_bad_scheme_refused(self):
        self.assertFalse(web_origin_allowed("ftp://192.168.4.1", "192.168.4.1"))

    def test_no_scheme_refused(self):
        self.assertFalse(web_origin_allowed("192.168.4.1", "192.168.4.1"))

    def test_path_in_origin_refused(self):
        self.assertFalse(web_origin_allowed("http://192.168.4.1/admin", "192.168.4.1"))

    def test_credentials_refused(self):
        self.assertFalse(web_origin_allowed("http://user:pw@192.168.4.1", "192.168.4.1"))

    def test_ipv6_literal_refused(self):
        # Bracketed IPv6 is not supported by the check; refused rather than guessed at.
        self.assertFalse(web_origin_allowed("http://[::1]", "[::1]"))


class Saaf11Session(unittest.TestCase):
    """SAF-11 (FSD 485): a mutating command needs the login token, and the session must not be
    expired. A missing or wrong token is refused; an expired session is refused."""

    def test_match_not_expired_valid(self):
        self.assertTrue(web_session_valid("abc123", "abc123", now_ms=0, expiry_ms=1000))

    def test_match_at_expiry_still_valid(self):
        # now < expiry; exactly at expiry (now == expiry) is the expired side.
        self.assertTrue(web_session_valid("abc123", "abc123", now_ms=999, expiry_ms=1000))
        self.assertFalse(web_session_valid("abc123", "abc123", now_ms=1000, expiry_ms=1000))

    def test_expired_refused(self):
        self.assertFalse(web_session_valid("abc123", "abc123", now_ms=1000, expiry_ms=999))

    def test_mismatch_refused(self):
        self.assertFalse(web_session_valid("abc123", "abc124", now_ms=0, expiry_ms=1000))

    def test_length_mismatch_refused(self):
        self.assertFalse(web_session_valid("abc123", "abc12", now_ms=0, expiry_ms=1000))

    def test_stored_empty_refused(self):
        # No session was ever issued: nothing can be valid.
        self.assertFalse(web_session_valid("", "abc123", now_ms=0, expiry_ms=1000))

    def test_presented_empty_refused(self):
        self.assertFalse(web_session_valid("abc123", "", now_ms=0, expiry_ms=1000))

    def test_presented_none_refused(self):
        # No X-Bean-Session header at all.
        self.assertFalse(web_session_valid("abc123", None, now_ms=0, expiry_ms=1000))


if __name__ == "__main__":
    unittest.main(verbosity=2)
