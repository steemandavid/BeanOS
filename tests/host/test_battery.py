"""BAT-01..BAT-06 against the C battery logic, following the FSD "Klaar als" (FSD 6.2)."""
import unittest
from batterylib import *

def hold(b, mv, n, **kw):
    """n one-second steps at mv; returns the final (state, remaining)."""
    for _ in range(n):
        s = b.step(mv, **kw)
    return s

class Bat01Low(unittest.TestCase):
    def test_signal_starts_after_5_s_below_3_5(s):
        b = Battery()
        s.assertEqual(b.step(3400)[0], NORMAL)
        s.assertEqual(b.step(3400)[0], NORMAL)
        s.assertEqual(b.step(3400)[0], NORMAL)
        s.assertEqual(b.step(3400)[0], NORMAL)
        s.assertEqual(b.step(3400)[0], LOW)   # 5 s below the limit
    def test_no_signal_after_4_s(s):
        b = Battery()
        s.assertEqual(hold(b, 3400, 4)[0], NORMAL)
    def test_signal_stops_above_limit_plus_50mV(s):
        b = Battery()
        hold(b, 3400, 5); s.assertEqual(b.state, LOW)
        s.assertEqual(b.step(3500)[0], LOW)   # the 0.05 V hysteresis band holds the signal
        s.assertEqual(b.step(3549)[0], LOW)
        s.assertEqual(b.step(3550)[0], NORMAL)
    def test_dip_and_recover_restarts_the_5_s(s):
        b = Battery()
        hold(b, 3400, 4)
        b.step(3600)
        s.assertEqual(hold(b, 3400, 4)[0], NORMAL)
        s.assertEqual(hold(b, 3400, 1)[0], LOW)

class Bat02Critical(unittest.TestCase):
    def test_separate_dips_do_not_add_up(s):                             # BAT-01: 5 s without interruption
        b = Battery()
        for _ in range(10): s.assertEqual(hold(b, 3480, 3)[0], NORMAL); s.assertEqual(hold(b, 3520, 1)[0], NORMAL)
        s.assertEqual(hold(b, 3480, 6)[0], LOW)
    def test_critical_below_3_3_immediately(s):
        b = Battery()
        s.assertEqual(b.step(3200)[0], CRITICAL)
    def test_boundary(s):
        b = Battery()
        s.assertEqual(b.step(3299)[0], CRITICAL)
        b = Battery()
        s.assertEqual(hold(b, 3300, 5)[0], LOW)   # at the limit, low, not critical
    def test_critical_hysteresis(s):
        b = Battery()
        b.step(3200); s.assertEqual(b.state, CRITICAL)
        s.assertEqual(b.step(3349)[0], CRITICAL)  # 0.05 V above the limit still critical
        s.assertEqual(b.step(3350)[0], LOW)       # back: low (still below 3.5 V)

class Bat03Shutdown(unittest.TestCase):
    def test_shutdown_after_20_s_critical(s):
        b = Battery()
        for i in range(1, 20):
            st, rem = b.step(3200)
            s.assertEqual(st, CRITICAL)
            s.assertEqual(rem, 20000 - i * 1000, i)
        st, rem = b.step(3200)
        s.assertEqual(st, CRITICAL)
        s.assertEqual(rem, 0)                    # shutdown due
    def test_shutdown_disabled_when_zero(s):
        b = Battery(shutdown=0)
        st, rem = b.step(3200)
        s.assertEqual(st, CRITICAL)
        s.assertNotEqual(rem, 0)                 # -1: no shutdown pending

class Bat04InFlight(unittest.TestCase):
    def test_countdown_pauses_while_armed_or_in_flight(s):
        b = Battery()
        hold(b, 3200, 10)
        s.assertEqual(b.remaining, 10000)
        hold(b, 3200, 10, flight=True)
        s.assertEqual(b.remaining, 10000)        # paused, not reset
        hold(b, 3200, 5, flight=True)
        s.assertEqual(b.remaining, 10000)
        hold(b, 3200, 10)
        s.assertEqual(b.remaining, 0)
    def test_flight_never_shuts_down(s):
        b = Battery()
        st, rem = hold(b, 3200, 30, flight=True)
        s.assertEqual(st, CRITICAL)
        s.assertEqual(rem, 20000)                # the count kept pausing, 30 s in flight

class Bat05Restart(unittest.TestCase):
    def test_recovery_within_20_s_prevents_shutdown(s):
        b = Battery()
        hold(b, 3200, 10); s.assertEqual(b.remaining, 10000)
        st, rem = b.step(3400)                    # back above critical + 0.05 V
        s.assertEqual(rem, -1)                    # the count restarts
        s.assertEqual(st, LOW)                    # still below 3.5 V
    def test_full_cycle_after_recovery(s):
        b = Battery()
        hold(b, 3200, 10)
        b.step(3400)
        st, rem = b.step(3200)                     # re-enters critical: a fresh 20 s, minus this step
        s.assertEqual(st, CRITICAL)
        s.assertEqual(rem, 19000)
        s.assertEqual(hold(b, 3200, 19)[1], 0)

class Bat06Usb(unittest.TestCase):
    def test_no_signal_on_the_connector(s):
        b = Battery()
        hold(b, 3200, 5)
        st, rem = b.step(3000, usb=True)
        s.assertEqual(st, NORMAL)
        s.assertNotEqual(rem, 0)
        st, rem = hold(b, 3000, 30, usb=True)
        s.assertEqual(st, NORMAL)
        s.assertNotEqual(rem, 0)                  # 3.0 V + USB: no beeps, no shutdown
    def test_usb_disconnect_restores_the_signal(s):
        b = Battery()
        b.step(3000, usb=True); s.assertEqual(b.state, NORMAL)
        s.assertEqual(b.step(3000)[0], CRITICAL)

class General(unittest.TestCase):
    def test_no_reading_yet(s):
        b = Battery()
        st, rem = b.step(-1)
        s.assertEqual(st, NORMAL)
        s.assertEqual(rem, -1)
        b.step(3200)
        st, rem = b.step(-1)
        s.assertEqual(st, CRITICAL)               # the last good reading decides
    def test_state_names(s):
        L = Battery().L
        s.assertEqual("NORMAL", L.battery_state_name(NORMAL).decode())
        s.assertEqual("LOW", L.battery_state_name(LOW).decode())
        s.assertEqual("CRITICAL", L.battery_state_name(CRITICAL).decode())

if __name__ == "__main__":
    unittest.main(verbosity=2)
