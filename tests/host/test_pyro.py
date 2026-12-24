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
    """SAF-02: nothing fires on the connector. In a confirmed flight the USB pin does not count."""

    def test_never_fires_on_the_connector(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=False, apogee=True, usb=True), USB)
        self.assertFalse(p.p.fired)

    def test_ignored_in_a_confirmed_flight(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=True, usb=True), FIRED)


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

    def test_null_origin_allowed(self):
        # B27 (FSD 13.2): "Origin: null" is a file:// page on the craft's own USB stick: allowed.
        self.assertTrue(web_origin_allowed("null", "192.168.4.1"))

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


class DualDeployV4(unittest.TestCase):
    """V4 dual deploy (FSD 256-265): the main parachute fires 300 ms below the set altitude
    (FL-08), always at least 2 s after the drogue (FL-09), and FL-17 (default off) fires it
    immediately when 3 s after the drogue the craft still falls faster than 50 m/s."""

    MS = 1000

    def test_never_fires_without_the_drogue(self):
        # Hard gate (FSD 257): even far below the set altitude and fast, the main needs the drogue.
        d = DualCtl(main_alt_m=150, fl17=True)
        self.assertFalse(d.sample(100 * 1000 * self.MS, 10.0, 80.0))
        self.assertFalse(d.main_fired)

    def test_fl09_fires_at_least_2_s_after_the_drogue(self):
        # Apogee below the set altitude: the craft is already under 150 m when the drogue fires,
        # but the main must still wait the 2 s (FSD 257).
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.sample(300 * self.MS, 100.0, 10.0))
        self.assertFalse(d.sample(1999 * self.MS, 100.0, 10.0))
        self.assertTrue(d.sample(2000 * self.MS, 100.0, 10.0))

    def test_fl08_needs_300_ms_continuously_below(self):
        # The 300 ms below-window only completes after 2 s of drogue flight: without an
        # interruption the first sample at 2 s is already due (the window saturated long before).
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.sample(1900 * self.MS, 100.0, 10.0))
        self.assertTrue(d.sample(2000 * self.MS, 100.0, 10.0))

    def test_fl08_reset_when_back_above(self):
        # Climbing back above the set altitude restarts the 300 ms window: the fire is delayed
        # past the moment it would have happened without the interruption (FSD 256).
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.sample(1900 * self.MS, 100.0, 10.0))  # window full, but 2 s not reached
        self.assertFalse(d.sample(2000 * self.MS, 200.0, 10.0))  # back above: window restarts
        self.assertFalse(d.sample(2100 * self.MS, 100.0, 10.0))  # 100 ms below
        self.assertFalse(d.sample(2200 * self.MS, 100.0, 10.0))  # 200 ms below
        self.assertTrue(d.sample(2300 * self.MS, 100.0, 10.0))   # 300 ms below again: due

    def test_fl17_off_by_default(self):
        # FSD 265: FL-17 is a default-off choice. Above the set altitude, falling at 60 m/s
        # 4 s after the drogue, nothing fires unless fl17 is enabled.
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.sample(4000 * self.MS, 400.0, 60.0))
        self.assertFalse(d.main_fired)

    def test_fl17_ignites_below_50_m_s(self):
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        self.assertFalse(d.sample(4000 * self.MS, 400.0, 50.0))  # not "faster than 50 m/s"
        self.assertFalse(d.main_fired)

    def test_fl17_before_3_s_after_drogue(self):
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        self.assertFalse(d.sample(2900 * self.MS, 400.0, 80.0))
        self.assertFalse(d.main_fired)

    def test_fl17_fires_above_the_set_altitude(self):
        # A drogue that never opens (FSD 265 "Done: sim met drogue die niet opent"): the main
        # fires on speed alone, even well above the set altitude.
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        self.assertFalse(d.sample(2900 * self.MS, 400.0, 80.0))
        self.assertTrue(d.sample(3000 * self.MS, 400.0, 80.0))
        self.assertTrue(d.p.fast_descent)  # FL-20: logged as a fast descent, not as height

    def test_fl17_waived_below_altitude_after_delay(self):
        # With FL-17 on, the normal FL-08+FL-09 path still works (a slow descent).
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        self.assertFalse(d.sample(1900 * self.MS, 100.0, 5.0))
        self.assertTrue(d.sample(2000 * self.MS, 100.0, 5.0))

    def test_fires_exactly_once(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.sample(1900 * self.MS, 100.0, 10.0))
        self.assertTrue(d.sample(2000 * self.MS, 100.0, 10.0))
        self.assertFalse(d.p.fast_descent)
        # M1: not accepted yet, so it stays due and is not reported as fired.
        self.assertFalse(d.main_fired)
        self.assertTrue(d.sample(2010 * self.MS, 100.0, 10.0))
        d.requested()
        self.assertFalse(d.sample(2020 * self.MS, 100.0, 10.0))
        self.assertFalse(d.main_fired)
        d.result(True)
        # B20: the latch holds; later samples never fire again.
        self.assertFalse(d.sample(3000 * self.MS, 10.0, 60.0))
        self.assertTrue(d.main_fired)

    def test_reset_clears_the_latches(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertTrue(d.sample(2000 * self.MS, 100.0, 10.0))
        d.requested()
        d.result(True)
        d.reset()
        self.assertFalse(d.main_fired)
        # Without a fresh drogue fire the main stays refused (the drogue latch is the gate).
        self.assertFalse(d.sample(2100 * self.MS, 10.0, 60.0))
        # A new session arms again and fires once more.
        d.drogue_fired(2100 * self.MS)
        self.assertTrue(d.sample(4200 * self.MS, 10.0, 60.0))

    def test_altitude_is_clamped_to_the_fsd_range(self):
        self.assertEqual(DualCtl(main_alt_m=1.0).p.main_alt_m, DUAL_MAIN_ALT_MIN)
        self.assertEqual(DualCtl(main_alt_m=9000.0).p.main_alt_m, DUAL_MAIN_ALT_MAX)
        self.assertEqual(DualCtl().p.main_alt_m, DUAL_MAIN_ALT_DEFAULT)
        self.assertEqual(DUAL_MAIN_ALT_MIN, 50.0)
        self.assertEqual(DUAL_MAIN_ALT_MAX, 500.0)
        self.assertEqual(DUAL_MAIN_ALT_DEFAULT, 150.0)


class DualMainEventV4(unittest.TestCase):
    """pyro_logic_event_main: the same SAF gates as pyro_logic_event, minus the apogee
    gate (the main parachute fires below the set altitude, not at the highest point)."""

    def test_fires_where_the_drogue_gate_would_not(self):
        p = Pyro()
        p.arm()
        # Mid-descent: no apogee. The drogue slot refuses here...
        self.assertEqual(p.event(recovery=True, confirmed=True, apogee=False), NOT_APOGEE)
        # ...but the main slot fires (FSD 256: "Ingestelde hoogte bereikt").
        self.assertEqual(p.event_main(dual=True, confirmed=True), FIRED)

    def test_dual_not_selected_is_no_recovery(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event_main(dual=False, confirmed=True), NO_RECOVERY)

    def test_not_confirmed(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event_main(dual=True, confirmed=False), NOT_CONFIRMED)

    def test_usb_only_counts_without_a_confirmed_flight(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.event_main(dual=True, confirmed=False, usb=True), USB)
        self.assertEqual(p.event_main(dual=True, confirmed=True, usb=True), FIRED)

    def test_not_armed(self):
        p = Pyro()
        self.assertEqual(p.event_main(dual=True, confirmed=True), NOT_ARMED)

    def test_bad_config_never_fires(self):
        p = Pyro()
        p.arm(channel=4, pulse=PULSE_DEFAULT)
        self.assertEqual(p.event_main(dual=True, confirmed=True), BAD_CONFIG)
        p2 = Pyro()
        p2.arm(channel=1, pulse=PULSE_MIN - 1)
        self.assertEqual(p2.event_main(dual=True, confirmed=True), BAD_CONFIG)

    def test_fires_exactly_once(self):
        # SAF-04 / B20: one main parachute per session, even though the gate stays open.
        p = Pyro()
        p.arm()
        self.assertEqual(p.event_main(dual=True, confirmed=True), FIRED)
        self.assertEqual(p.event_main(dual=True, confirmed=True), ALREADY_FIRED)

    def test_disarm_cancels(self):
        p = Pyro()
        p.arm()
        p.disarm()
        self.assertEqual(p.event_main(dual=True, confirmed=True), NOT_ARMED)

    def test_reason_names_are_stable(self):
        p = Pyro()
        self.assertEqual(p.reason_name(FIRED), "FIRED")
        self.assertEqual(p.reason_name(ALREADY_FIRED), "ALREADY_FIRED")


class SecondFlight(unittest.TestCase):
    """C2: a flight whose pyros cannot fire must not be armed."""

    DUAL = (True, True, False, False)

    def fire(s, p, main=False):
        r, f = p.request(main=main)
        s.assertEqual(r, PENDING)
        s.assertEqual(p.run(f, 0)[0], FIRED)

    def test_fresh_flight_can_arm(s):
        s.assertTrue(PyroSet().can_arm(SecondFlight.DUAL))

    def test_fired_drogue_refuses_until_restart(s):
        ps = PyroSet()
        s.assertTrue(ps.arm(SecondFlight.DUAL))
        drogue = ps.slot(0)
        s.fire(drogue)
        ps.disarm()
        s.assertFalse(ps.can_arm(SecondFlight.DUAL))
        s.assertFalse(ps.can_arm((True, False, False, False))) # the drogue itself is spent

    def test_fired_main_refuses_dual_only(s):
        ps = PyroSet()
        s.assertTrue(ps.arm(SecondFlight.DUAL))
        s.fire(ps.slot(1), main=True)
        s.assertFalse(ps.can_arm(SecondFlight.DUAL))
        s.assertTrue(ps.can_arm((True, False, False, False)))

    def test_bad_settings_refuse(s):
        ps = PyroSet()
        s.assertFalse(ps.can_arm(SecondFlight.DUAL, pulse=PULSE_MAX + 1))
        s.assertFalse(ps.can_arm(SecondFlight.DUAL, pulse=PULSE_MIN - 1))
        s.assertFalse(ps.arm(SecondFlight.DUAL, pulse=0))
        s.assertEqual(ps.state(), STATE_SAFE) # all or none


class ChannelSet(unittest.TestCase):
    """V5 (FSD 13.1): one slot per pyro channel. The drogue, the main parachute, the back-up and the
    free actions each use the slot of their own channel."""

    ALL = (True, True, True, True)

    def test_fresh_set_is_safe(s):
        ps = PyroSet()
        s.assertEqual(ps.state(), STATE_SAFE)
        for ch in range(4):
            s.assertEqual(ps.slot(ch).event(apogee=True), NOT_ARMED)

    def test_only_the_used_channels_are_armed(s):
        ps = PyroSet()
        s.assertTrue(ps.arm((True, False, True, False)))
        s.assertEqual((ps.state(0), ps.state(1), ps.state(2), ps.state(3)), (STATE_ARMED, STATE_SAFE) * 2)
        for ch in (0, 2): # each slot carries its own channel number
            s.assertEqual(ps.slot(ch).p.channel, ch)
            s.assertEqual(ps.slot(ch).p.pulse_ms, PULSE_DEFAULT)

    def test_all_or_none(s):
        ps = PyroSet()
        s.assertTrue(ps.arm((True, True, False, False)))
        ps.slot(1).event_main() # the main is spent
        s.assertFalse(ps.arm(s.ALL))
        # A refusal changes nothing: the drogue stays as the first arm left it, P3 stays safe
        s.assertEqual((ps.state(0), ps.state(1), ps.state(2), ps.state(3)), (STATE_ARMED, STATE_FIRED, STATE_SAFE, STATE_SAFE))
        s.assertFalse(ps.arm((True, True, False, False))) # the spent main is needed: refused
        s.assertTrue(ps.arm((False, False, False, True))) # a spent channel the flight does not need does not block
        s.assertEqual(ps.state(3), STATE_ARMED)

    def test_a_channel_fires_once_and_only_its_own_slot(s):
        ps = PyroSet()
        s.assertTrue(ps.arm(s.ALL))
        for ch in range(4):
            s.assertEqual(ps.slot(ch).event(apogee=True), FIRED)
            s.assertEqual(ps.slot(ch).event(apogee=True), ALREADY_FIRED)
            s.assertEqual([ps.state(i) for i in range(4)], [STATE_FIRED] * (ch + 1) + [STATE_ARMED] * (3 - ch))
        s.assertTrue(ps.fired())
        s.assertTrue(all(ps.fired(i) for i in range(4)))
        s.assertFalse(ps.fired(4))

    def test_one_slot_per_channel_so_never_two_fires_of_a_channel(s):
        # The old two-slot model could aim both slots at one channel number; a set cannot.
        ps = PyroSet()
        s.assertTrue(ps.arm((True, True, True, True)))
        s.assertEqual([ps.slot(i).p.channel for i in range(4)], [0, 1, 2, 3])

    def test_disarm_disarms_every_slot(s):
        ps = PyroSet()
        ps.arm(s.ALL)
        ps.disarm()
        s.assertEqual(ps.state(), STATE_SAFE)
        for ch in range(4):
            s.assertEqual(ps.slot(ch).event(apogee=True), NOT_ARMED)

    def test_state_is_the_worst_slot(s):
        ps = PyroSet()
        ps.arm((True, False, False, False))
        s.assertEqual(ps.state(), STATE_ARMED)
        ps.slot(0).event(apogee=True)
        s.assertEqual(ps.state(), STATE_FIRED)

    def test_backup_and_free_action_have_no_apogee_gate(s):
        # The flight decides their moment (ACT-02, ACT-04). Every other gate is the one of a parachute.
        ps = PyroSet()
        s.assertTrue(ps.arm((True, False, True, True)))
        for ch, why in ((2, "back-up"), (3, "free action")):
            p = ps.slot(ch)
            r, f = p.request(main=True)
            s.assertEqual(r, PENDING, why)
            s.assertEqual(p.run(f, 0)[0], FIRED, why)
        s.assertEqual(PyroSet().slot(3).request(main=True)[0], NOT_ARMED) # not armed: no fire
        q = PyroSet()
        s.assertTrue(q.arm(s.ALL))
        s.assertEqual(q.slot(2).request(main=True, recovery=False)[0], NO_RECOVERY) # no recovery set (SAF-03)
        s.assertEqual(q.slot(2).request(main=True, recovery=True)[0], PENDING)

    def test_resume_keeps_every_slot(s):
        ps = PyroSet()
        ps.arm((True, True, False, False))
        ps.slot(0).event(apogee=True) # the drogue fired before the reset
        q = ps.resume()
        s.assertEqual(q.slot(0).event(apogee=True), ALREADY_FIRED) # never again (B20)
        s.assertEqual(q.slot(1).event_main(), FIRED) # the main continues
        s.assertEqual(q.slot(2).event(apogee=True), NOT_ARMED) # unused before, unused after
        s.assertEqual(q.state(), STATE_FIRED)

    def test_resume_after_a_long_outage_or_from_nothing(s):
        ps = PyroSet()
        ps.arm(s.ALL)
        s.assertEqual(ps.resume(10.5).state(), STATE_SAFE)
        q = ps.resume()
        q.disarm()
        s.assertEqual(q.resume().state(), STATE_SAFE) # a disarm is kept too
        s.assertEqual(PyroSet().resume().state(), STATE_SAFE)

    def test_fresh_after_a_restart_is_safe(s):
        ps = PyroSet() # a restart clears the slots: nothing is armed until the flight arms again
        s.assertFalse(ps.fired())
        s.assertEqual(ps.state(), STATE_SAFE)


class WaitingFire(unittest.TestCase):
    """M2, M3: the fire that waits for its delay."""

    S = 1_000_000

    def pending(self, **kw):
        p = Pyro()
        p.arm()
        r, f = p.request(**kw)
        self.assertEqual(r, PENDING)
        self.assertFalse(p.p.fired)  # not latched before the pulse
        return p, f

    def test_fires_at_once(self):
        p, f = self.pending()
        self.assertEqual(p.run(f, 0), (FIRED, 0))
        self.assertEqual(p.step(f, 10_000), ALREADY_FIRED)

    def test_waits_for_the_delay(self):
        p, f = self.pending(delay_ms=3000)
        self.assertEqual(p.run(f, 0), (FIRED, 3 * self.S))

    def test_bench_simulation_on_usb_refuses(self):
        p, f = self.pending()
        self.assertEqual(p.run(f, 0, usb=lambda t: True), (USB, 0))
        self.assertFalse(p.p.fired)

    def test_landing_cancels_a_delayed_fire(self):
        p, f = self.pending(delay_ms=30_000)
        self.assertEqual(p.step(f, self.S), PENDING)
        p.disarm()
        self.assertEqual(p.step(f, 2 * self.S), CANCELLED)

    def test_rearming_does_not_revive_an_old_fire(self):
        p, f = self.pending(delay_ms=30_000)
        p.disarm()
        self.assertTrue(p.arm())
        self.assertEqual(p.step(f, 40 * self.S), CANCELLED)

    def test_request_checks_the_gates(self):
        self.assertEqual(Pyro().request()[0], NOT_ARMED)
        p = Pyro()
        p.arm()
        self.assertEqual(p.request(recovery=False)[0], NO_RECOVERY)


class DualClocks(unittest.TestCase):
    MS = 1000

    def test_clock_starts_at_the_pulse(self):
        # M2: apogee at 0, drogue pulse 3 s later. The main waits until 5 s.
        d = DualCtl(main_alt_m=150)
        for ms in range(0, 3000, 10):
            self.assertFalse(d.sample(ms * self.MS, 100.0, 10.0))
        d.drogue_fired(3000 * self.MS)
        due = next(ms for ms in range(3010, 9000, 10) if d.sample(ms * self.MS, 100.0, 10.0))
        self.assertEqual(due, 5000)

    def test_pulse_newer_than_the_sample_does_not_wrap(self):
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(3005 * self.MS)
        self.assertFalse(d.sample(3000 * self.MS, 100.0, 80.0))
        self.assertFalse(d.sample(3500 * self.MS, 100.0, 80.0))

    def test_fl17_needs_300_ms(self):
        # N9: one wrong estimate is not enough.
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        for ms in range(10, 4000, 10):
            self.assertFalse(d.sample(ms * self.MS, 400.0, 20.0))
        self.assertFalse(d.sample(4000 * self.MS, 400.0, 80.0))
        self.assertFalse(d.sample(4010 * self.MS, 400.0, 20.0))
        due = next(ms for ms in range(4020, 9000, 10) if d.sample(ms * self.MS, 400.0, 80.0))
        self.assertEqual(due, 4310)

    def test_fast_logging_band(self):
        # M7: 1 s of descent above the set altitude, and on through the confirmation below it.
        d = DualCtl(main_alt_m=150)
        self.assertFalse(d.log_fast(180.0, 25.0))
        self.assertTrue(d.log_fast(174.0, 25.0))
        self.assertTrue(d.log_fast(159.0, 2.0))
        self.assertTrue(d.log_fast(140.0, 25.0))
        d.requested()
        self.assertTrue(d.log_fast(140.0, 25.0))
        d.result(False)
        self.assertFalse(d.log_fast(140.0, 25.0))

    def test_fast_logging_before_fl17(self):
        self.assertTrue(DualCtl(fl17=True).log_fast(900.0, 45.0))
        self.assertFalse(DualCtl(fl17=False).log_fast(900.0, 45.0))


class DualWithoutBarometer(unittest.TestCase):
    """The main opens at any height after 3 s without a barometer (David, 2026-12-22)."""

    MS = 1000

    def first_due(self, d, start, stop, ok, altitude=400.0, v=0.0):
        return next((ms for ms in range(start, stop, 10) if d.sample(ms * self.MS, altitude, v, ok(ms))), None)

    def test_main_after_3_s(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertEqual(self.first_due(d, 10, 20000, lambda ms: ms < 5000), 7990)
        self.assertTrue(d.p.baro_lost)
        self.assertFalse(d.p.fast_descent)

    def test_already_lost_at_the_apogee(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertEqual(self.first_due(d, 10, 9000, lambda ms: False), 3000)

    def test_short_dropouts_do_not_fire(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertIsNone(self.first_due(d, 10, 60000, lambda ms: ms % 3000 < 50))

    def test_guessed_height_and_speed_are_not_used(self):
        d = DualCtl(main_alt_m=150, fl17=True)
        d.drogue_fired(0)
        self.assertEqual(self.first_due(d, 10, 9000, lambda ms: False, altitude=10.0, v=90.0), 3000)

    def test_never_without_the_drogue(self):
        self.assertIsNone(self.first_due(DualCtl(main_alt_m=150), 10, 9000, lambda ms: False))

    def test_logs_fast_meanwhile(self):
        d = DualCtl(main_alt_m=150)
        d.drogue_fired(0)
        self.assertFalse(d.log_fast(400.0, 5.0))
        d.sample(10 * self.MS, 400.0, 5.0, False)
        self.assertTrue(d.log_fast(400.0, 5.0))


class ResetInFlight(unittest.TestCase):
    """FL-12 and SAF-08: the pyros continue after a reset in flight (David, 2026-12-22)."""

    def test_armed_slot_fires_after_a_reset(self):
        p = Pyro(channel=2, pulse=500)
        p.arm()
        q = p.after_reset()
        self.assertEqual((q.p.channel, q.p.pulse_ms), (2, 500))
        self.assertEqual(q.event(apogee=True), FIRED)

    def test_fired_slot_never_fires_again(self):
        p = Pyro()
        p.arm()
        p.event(apogee=True)
        self.assertEqual(p.after_reset().event(apogee=True), ALREADY_FIRED)
        self.assertEqual(p.after_reset().after_reset().event(apogee=True), ALREADY_FIRED)

    def test_brownout_by_the_drogue_leaves_the_main(self):
        drogue, main = Pyro(channel=0), Pyro(channel=1)
        drogue.arm()
        main.arm()
        drogue.event(apogee=True)
        self.assertEqual(drogue.after_reset().event(apogee=True), ALREADY_FIRED)
        self.assertEqual(main.after_reset().event_main(), FIRED)

    def test_unarmed_stays_unarmed(self):
        self.assertEqual(Pyro().after_reset().event(apogee=True), NOT_ARMED)
        p = Pyro()
        p.arm()
        p.disarm()
        self.assertEqual(p.after_reset().event(apogee=True), NOT_ARMED)

    def test_not_after_a_long_outage(self):
        p = Pyro()
        p.arm()
        self.assertEqual(p.after_reset(10.0).event(apogee=True), FIRED)
        self.assertEqual(p.after_reset(10.5).event(apogee=True), NOT_ARMED)
        self.assertEqual(p.after_reset(-1.0).event(apogee=True), NOT_ARMED)

    def test_damaged_copy_is_not_armed(self):
        p = Pyro()
        p.arm(channel=7)
        self.assertEqual(p.after_reset().event(apogee=True), NOT_ARMED)

    def test_waits_for_a_fresh_height(self):
        self.assertFalse(resume_may_fire(True, False, 500, 300.0))
        self.assertTrue(resume_may_fire(True, True, 500, 300.0))

    def test_not_on_the_ground(self):
        self.assertFalse(resume_may_fire(True, True, 5000, 14.0))

    def test_failed_barometer_does_not_cost_the_parachute(self):
        self.assertFalse(resume_may_fire(False, False, 900, 0.0))
        self.assertTrue(resume_may_fire(False, False, 1000, 0.0))


class ArmCodeUse(unittest.TestCase):
    """M6: single use, and at most 5 wrong attempts."""

    def test_single_use(self):
        c = ArmCodeCtl()
        code = c.request()
        self.assertTrue(c.use(code))
        self.assertFalse(c.use(code))

    def test_five_wrong_attempts_end_the_code(self):
        for wrong, accepted in ((4, True), (5, False)):
            c = ArmCodeCtl()
            code = c.request()
            for _ in range(wrong):
                self.assertFalse(c.use(code - 1 if code > ARM_CODE_MIN else code + 1))
            self.assertEqual(c.use(code), accepted)

    def test_missing_code_is_not_an_attempt(self):
        c = ArmCodeCtl()
        code = c.request()
        for _ in range(9):
            self.assertFalse(c.use(0))
        self.assertTrue(c.use(code))

    def test_new_code_starts_over(self):
        c = ArmCodeCtl()
        for _ in range(3):
            code = c.request()
            for _ in range(4):
                c.use(code - 1 if code > ARM_CODE_MIN else code + 1)
        self.assertTrue(c.use(code))


if __name__ == "__main__":
    unittest.main(verbosity=2)
