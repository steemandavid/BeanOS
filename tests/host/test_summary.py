"""Flight summary on simulated and real flights (WEB-03)"""
import ctypes, gzip, json, math, statistics, struct, sys, unittest
from flightlib import *
import test_flights, test_simulated
from test_log import L, flightlog, get, head, imu
K = "max_height_m apogee_s max_accel_ms2 accel_limited landed duration_s landing_speed_ms".split(); LSB = 24*9.80665/32768

class Recording(Flight):
    """Writes the same records as the device: estimates at 10 Hz, barometer and IMU at 100 Hz"""
    def __init__(s, *a, **k): super().__init__(*a, **k); s.rec = []; s.n = 0; s.t_launch = None
    def step(s, t, p, a, g=(0, 0, 0), flags=ALL):
        e = super().step(t, p, a, g, flags); k = round(t*1e4); st = s.get()["state"]; s.n += 1; L.log_reset(4096)
        if ARMED <= st < LANDED or e:
            if flags & ACC: imu(k, [max(-32768, min(32767, round(x/LSB))) for x in a]+[0]*3)
            if flags & BAR: L.log_put_baro(k, p, 20, 0)
            if s.n % 10 == 0: L.log_put_flight(k, s.p, 0, 0)
            if e: L.log_put_flight(k, s.p, 1, 0)
            s.rec.append((t, get()))
        if e and e[1] == STATE and e[3] == LAUNCH: s.t_launch = t-.2
        return e
    def keep(s, t): L.log_reset(4096); L.log_put_flight(round(t*1e4), s.p, 1, 0); s.rec.append((t, get()))
    def file(s): return head(s.get()["ground"], round(s.t_launch*1e4)) + b"".join(b for t, b in s.rec if t > s.t_launch-3)

def dual_flight(n, seed=3, sink=8.):
    """Dual deploy: DROGUE at the highest point, MAIN below 100 m"""
    F = Recording(1); F.dual(); f = lambda t, tap, F, x: F.get()["state"] == DROGUE and F.get()["h"] < 100 and F.enter_main(t+20) and F.keep(t+20)
    return test_simulated.run(test_simulated.ROCKETS[n], seed, sink=sink, F=F, fault=f)

def both(s, b):
    o = (ctypes.c_double*7)(); r = [dict(zip(K, o)) if L.log_summary(b, len(b), c, o) else None for c in (1, 2048)]; s.assertEqual(r[0], r[1]); c, p = r[0], flightlog.summary(b)
    if c is None or p is None: s.assertEqual(c, p); return None
    for k in K: s.assertAlmostEqual(c[k], p.get(k, 0), delta=.006, msg=(k, c, p))
    return c

class Summary(unittest.TestCase):
    def test_simulated(s):
        for n, p in test_simulated.ROCKETS.items():
            for sink in (5., 14.) if n != "K" else (20.,):                # K from 9.5 km at 5 m/s takes longer than the log
                F = test_simulated.run(p, 3, sink=sink, F=Recording(1)); c = both(s, F.file()); m = (n, sink, c, F.top, F.tap-F.t_launch, F.land-F.t_launch); s.assertTrue(c["landed"], m)
                s.assertLess(abs(c["max_height_m"]-F.top), max(4, .06*F.top), m); s.assertLess(abs(c["apogee_s"]-(F.tap-F.t_launch)), .7, m); s.assertLess(abs(c["landing_speed_ms"]-sink), .1*sink, m); s.assertLess(abs(c["duration_s"]-(F.land-F.t_launch)), 1, m)
    def test_dual_deploy(s):                                             # WEB-03 with DROGUE and MAIN in place of DESCENT
        for n in ("F", "H", "J"):
            F = dual_flight(n); b = F.file(); c = both(s, b); m = (n, c, F.events, F.top, F.tap-F.t_launch, F.land-F.t_launch); s.assertIn(DROGUE, [e[3] for e in F.events], m); s.assertNotIn(DESCENT, [e[3] for e in F.events], m); s.assertIsNotNone(F.at(MAIN), m)
            s.assertTrue(c["landed"], m); s.assertLess(abs(c["max_height_m"]-F.top), max(4, .06*F.top), m); s.assertLess(abs(c["apogee_s"]-(F.tap-F.t_launch)), .7, m); s.assertLess(abs(c["landing_speed_ms"]-8), .8, m); s.assertLess(abs(c["duration_s"]-(F.land-F.t_launch)), 1, m)
    def test_acceleration(s):
        F = test_simulated.run(test_simulated.ROCKETS["H"], F=Recording(1)); b = F.file(); t0 = round(F.t_launch*1e4); end = round(F.at(0, BURNOUT)[0]*1e4)
        want = max(math.sqrt(sum((x*LSB)**2 for x in struct.unpack_from("<3h", r, 5))) for t, k, r in flightlog.records(b) if t == "I" and t0 <= k <= end); s.assertAlmostEqual(both(s, b)["max_accel_ms2"], want, 2); s.assertFalse(both(s, b)["accel_limited"])
        s.assertTrue(both(s, test_simulated.run(test_simulated.ROCKETS["I_24g"], F=Recording(1)).file())["accel_limited"])
    def test_ejection_does_not_count(s):
        def fault(t, tap, F, x):
            if tap+1 < t < tap+1.3: x["p"] -= 4000; x["a"] = [200., 0, 0]
        a, b = (both(s, test_simulated.run(test_simulated.ROCKETS["F"], F=Recording(1), **k).file()) for k in ({}, {"fault": fault}))
        s.assertAlmostEqual(a["max_height_m"], b["max_height_m"], delta=.5); s.assertAlmostEqual(a["max_accel_ms2"], b["max_accel_ms2"], delta=.1)
    def test_incomplete_files(s):
        F = test_simulated.run(test_simulated.ROCKETS["F"], F=Recording(1)); b = F.file(); full = both(s, b)
        for part in (.2, .5, .8): c = both(s, b[:int(len(b)*part)]); s.assertFalse(c["landed"], c)
        c = both(s, b[:int(len(b)*.8)]); s.assertEqual(c["max_height_m"], full["max_height_m"]); o = (ctypes.c_double*7)(); s.assertFalse(L.log_summary(b"x"*200, 200, 50, o)); s.assertIsNone(both(s, b[:80]))
        bad = bytearray(b)
        for k in range(500, len(bad), 997): bad[k] ^= 0x55
        c = both(s, bytes(bad)); s.assertLess(abs(c["max_height_m"]-full["max_height_m"]), 3)
    def test_real_flights(s):
        real = test_flights.Flight; test_flights.Flight = Recording; res = []
        try:
            with gzip.open(test_flights.DATA) as f: flights = json.load(f)
            for f in flights:
                F = test_flights.replay(f); c = both(s, F.file()); ref = statistics.median(test_flights.alt(x[1]) for x in f["rows"] if abs(x[0]-f["apogee"]) < .4)-test_flights.alt(f["p0"]); res.append((f["name"].split("/")[0], c, ref, f["apogee"]+20-F.t_launch, (F.at(LANDED) or [""])[-1]))
        finally: test_flights.Flight = real
        if "-v" in sys.argv:
            for n, c, ref, ap, land in res: print("%-34s %7.1f m (ref %7.1f)  %5.1f s (ref %5.1f)  %5.1f g%s  %s" % (n, c["max_height_m"], ref, c["apogee_s"], ap, c["max_accel_ms2"]/9.80665, "+" if c["accel_limited"] else " ", "%.1f m/s after %.0f s" % (c["landing_speed_ms"], c["duration_s"]) if c["landed"] else "-"))
        s.assertGreaterEqual(sum(abs(c["max_height_m"]-r) < max(5, .02*r) for _, c, r, _, _ in res), 33); s.assertGreaterEqual(sum(abs(c["apogee_s"]-a) < 1 for _, c, _, a, _ in res), 32)
        # The other logs have one sample per 5 s at the end, too few for a landing speed
        for n, c, _, _, land in res: s.assertEqual(bool(c["landed"]), land == "still", (n, land)); s.assertFalse(c["landed"] and not 2 < c["landing_speed_ms"] < 60, (n, c))

if __name__ == "__main__": unittest.main()
