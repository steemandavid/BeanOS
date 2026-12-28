"""Simulated rockets and faults. Simple models: they find mistakes, they do not prove flight safety."""
import math, random, sys, unittest
from flightlib import *
G, DT = 9.80665, .01
ROCKETS = {  # mass, propellant, thrust, burn time, diameter, Cd
 "A8":  (.060, .0033, 3.5, .70, .025, .75), "C6": (.110, .0108, 4.7, 1.86, .025, .75), "F": (.700, .030, 40., 1.3, .054, .60),
 "H":   (1.5, .100, 130., 1.6, .066, .55), "J": (2.0, .450, 420., 2.2, .054, .45), "I_24g": (.700, .180, 420., .8, .038, .45), "K": (4.5, 1.5, 750., 4., .054, .35)}
press = lambda h, p0=100800.: 101325*((p0/101325)**.190263 - h/44330.8)**(1/.190263)

def fly(p, tilt=5., sink=6.):
    """-> rows (t, height, vertical speed, axial specific force, angle, pitch rate, mach), apogee time"""
    m0, mp, T, tb, d, cd = p; A = math.pi*d*d/4; h = vx = vz = t = 0.; th = math.radians(tilt); o = []; tap = None; still = 0
    while still < 1500:
        m = m0-mp*min(t/tb, 1); v = math.hypot(vx, vz); old = th
        if tap is None:
            if h > 1.5 and v > 1: th = math.atan2(vx, vz)
            M = v/335; D = .5*1.2*math.exp(-h/8500)*v*v*cd*(1+math.exp(-((M-1.1)/.15)**2))*A; f = ((T if t < tb else 0)-D)/m
            vx += f*math.sin(th)*DT; vz += (f*math.cos(th)-G)*DT; h += vz*DT
            if h <= 0 and t < tb: h = vz = vx = 0.; f = G*math.cos(th); th = old
            if t > tb and vz < 0: tap = t
        else:
            M = 0; vz = max(vz-G*DT, -sink) if h > 0 else 0.; h = max(0., h+vz*DT); f = G if vz <= -sink or h == 0 else 0.; still += h == 0
        t += DT; o.append((t, h, vz, f, th, (th-old)/DT, M))
    return o, tap

def run(p, seed=1, tilt=5., axis=1, sign=1, port=.02, drift=0., pad=20, fault=lambda t, tap, st, x: None, roll=0., sink=6., F=None):
    """fault changes x = dict(p, a, g, flags) in place"""
    r = random.Random(seed); tr, tap = fly(p, tilt, sink); F = F or Flight(axis, imu_stuck=50, sign=sign); T0 = pad
    o1, o2 = (axis+1) % 3, (axis+2) % 3; off = r.gauss(0, .2); gb = [r.gauss(0, .01) for _ in range(3)]; th0 = math.radians(tilt); lag = 0.; phi = 0.
    def sample(h, f, side, rate, M, w):
        nonlocal lag, phi
        lag += (h-lag)*.2; phi += w*DT; b = lag + port*(min(M, 1.6)**2)*400 - 120*math.exp(-((M-1)/.04)**2)*(M > .8)
        a = [0.]*3; a[axis] = sign*(f+off) + r.gauss(0, .15); a[o1] = side*math.cos(phi)+r.gauss(0, .15); a[o2] = -sign*side*math.sin(phi)+r.gauss(0, .15)
        # pitch axis in the rolling body, so that up' = up x gyro
        g = list(gb); g[axis] += sign*w + r.gauss(0, .003); g[o2] += sign*rate*math.cos(phi) + math.radians(drift); g[o1] += rate*math.sin(phi)
        s = SAT if abs(a[axis]) >= 23.9*G else 0; a[axis] = max(-24*G, min(24*G, a[axis]))
        return dict(p=press(b)+r.gauss(0, 3), a=a, g=[max(-34.9, min(34.9, x)) for x in g], flags=ALL | s)
    n = int(pad/DT)
    for i in range(n):
        if i == n//2: F.arm(i*DT)
        x = sample(0, G*math.cos(th0), -G*math.sin(th0), 0, 0, 0); fault(i*DT-T0, tap, F, x); F.step(i*DT, x["p"], x["a"], x["g"], x["flags"])
    for t, h, v, f, th, rate, M in tr:
        x = sample(h, f, 0, rate, M, roll if h > 1.5 and t < tap else 0); fault(t, tap, F, x); F.step(T0+t, x["p"], x["a"], x["g"], x["flags"])
        if F.at(LANDED): break
    F.tap = T0+tap; F.land = T0+next((x[0] for x in tr if x[0] > tap and x[1] == 0), 1e9); F.top = max(x[1] for x in tr)
    return F

class Nominal(unittest.TestCase):
    def test_all_rockets(s):
        for n, p in ROCKETS.items():
            for tilt in (0, 5, 15):
                for seed in range(4):
                    F = run(p, seed, tilt, sink=20. if n == "K" else 6.); m = (n, tilt, seed, F.events, F.tap)
                    s.assertEqual([e[3] for e in F.events if e[1] == STATE], [ARMED, LAUNCH, ASCENT, DESCENT, LANDED], m)
                    s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .5, m); s.assertGreater(F.at(LANDED)[0], F.land, m); s.assertLess(F.at(LANDED)[0], F.land+14, m)
                    s.assertLess(abs(F.get()["hmax"]-F.top), max(4, .06*F.top), m)
                    if F.get()["timer"]: s.assertGreater(F.at(LAUNCH)[0]+F.get()["timer"], F.tap, m)
    def test_any_axis_and_direction(s):                                  # FL-15
        for axis in range(3):
            for sign in (1, -1):
                F = run(ROCKETS["H"], 3, 10, axis, sign); s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .5, (axis, sign, F.events)); s.assertLess(F.get()["tilt"], 180)
    def test_fixed_mounting(s):                                          # FL-15, B40: LEDs up is +x, and nothing on the pad changes that
        s.assertEqual(build().shim_default_mounting(), 1)
        for axis in range(3):
            for sign in (1, -1):
                F = Flight(axis, sign=sign)
                for deg in (0, 10, 30, 90, 135, 180):
                    a = [0.]*3; a[axis] = sign*G*math.cos(math.radians(deg)); a[(axis+1) % 3] = G*math.sin(math.radians(deg))
                    s.assertAlmostEqual(F.pad_tilt(a), deg, delta=.1)
                    for i in range(500): F.step(i*DT+deg*10, press(0)+(i % 2), a)
                    s.assertAlmostEqual(F.get()["tilt"], deg, delta=.1)
    def test_logger_upside_down(s):                                      # only a warning for a logger: the barometer still finds the flight
        for n, p in ROCKETS.items():
            F = run(p, 3, 5, sign=-1, sink=20. if n == "K" else 6., F=Flight(1, imu_stuck=50)); m = (n, F.events, F.tap)
            s.assertEqual([e[3] for e in F.events if e[1] == STATE], [ARMED, LAUNCH, ASCENT, DESCENT, LANDED], m)
            s.assertEqual(F.get()["unusable"], 1, m); s.assertTrue(-.5 < F.at(DESCENT)[0]-F.tap < 1.5, m)
    def test_tilt_is_tracked(s):
        for roll in (0., 20.):
            seen = []
            def f(t, tap, F, x):
                if .6*tap < t < .6*tap+DT: seen.append(F.get()["tilt"])
            run(ROCKETS["H"], 3, 10, 1, -1, fault=f, roll=roll); tr, tap = fly(ROCKETS["H"], 10)
            s.assertAlmostEqual(seen[0], math.degrees(min(tr, key=lambda x: abs(x[0]-.6*tap))[4]), delta=3)
    def test_spin_and_drift(s):
        for k in (dict(roll=20.), dict(drift=3.), dict(drift=-3.)):
            for n in ("F", "J"): F = run(ROCKETS[n], 5, 10, **k); s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .6, (n, k, F.events))
    def test_transonic_bad_ports(s):                                     # FL-07, FL-18
        for port in (-.1, .1):
            for seed in range(6): F = run(ROCKETS["J"], seed, 10, port=port); s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .6, (port, F.events))
    def test_slow_parachute(s):
        for sink in (.6, 2.): F = run(ROCKETS["C6"], 2, sink=sink); s.assertGreater(F.at(LANDED)[0], F.land, sink)

class Protection(unittest.TestCase):
    """Each test fails when the protection it names is taken out of flight_logic.c"""
    def test_mach_lock(s):                                               # FL-18: barometer shows a fall for 2 s while still above 100 m/s
        for seed in range(3):
            at = []
            def f(t, tap, F, x):
                if t > 4.5 and F.get()["vi"] < 220 and not at: at.append((t, x["p"]))
                if at and t < at[0][0]+2: x["p"] = at[0][1] + (t-at[0][0])*2000 + random.gauss(0, 3)
            F = run(ROCKETS["K"], seed, 3, fault=f, sink=20.); s.assertTrue(at); s.assertLess(abs(F.at(DESCENT)[0]-F.tap), 1, (F.events, F.tap))
    def test_mach_weight(s):                                             # FL-07: 120 m pressure peak at Mach 1 hardly moves the speed
        worst = []
        def f(t, tap, F, x):
            if 0 < t < tap: worst.append(abs(F.get()["v"]-f.v(t)))
        tr, tap = fly(ROCKETS["K"], 3); f.v = lambda t: tr[min(len(tr)-1, int(round(t/DT)))-1][2]
        run(ROCKETS["K"], 1, 3, port=0, fault=f); s.assertLess(max(worst), 25)
    def test_timer_waits_for_climbing_barometer(s):                      # FL-06: accelerometer reads far too low, so the timer is too short
        hit = []
        def f(t, tap, F, x):
            if .5 < t < tap: x["a"] = [.05*v for v in x["a"]]
            if 0 < t < tap-1 and F.get()["timer"] and F.at(LAUNCH) and 20+t > F.at(LAUNCH)[0]+F.get()["timer"]: hit.append(t)
        F = run(ROCKETS["H"], 1, fault=f); s.assertTrue(hit, "scenario does not reach the timer"); s.assertGreater(F.at(DESCENT)[0], F.tap-1.2, (F.events, F.tap))
    def test_stuck_barometer_is_noticed(s):                              # FL-11
        n = []
        def f(t, tap, F, x):
            if t > .3*tap: n or n.append(x["p"]); x["p"] = n[0]
        e = []
        for k in (8, 0): n.clear(); F = run(ROCKETS["H"], 1, fault=f, F=Flight(1, k)); e.append(F.at(DESCENT)[0]-F.tap)
        s.assertLess(abs(e[0]), 1.); s.assertLess(e[1], -1.5)            # without the check it is clearly too early

class Ground(unittest.TestCase):
    def pad(s, seconds, f, F=None, arm=12, axis=1):
        """f(t, rng) -> (height, accel xyz, gyro xyz)"""
        F = F or Flight(axis); r = random.Random(7)
        for i in range(int(seconds/DT)):
            if i == int(arm/DT): F.arm(i*DT)
            h, a, g = f(i*DT, r); F.step(i*DT, press(h)+r.gauss(0, 3), [x+r.gauss(0, .15) for x in a], [x+r.gauss(0, .003) for x in g])
        return F
    def launches(s, F): return sum(e[3] == LAUNCH for e in F.events if e[1] == STATE)
    def test_long_wait_with_weather(s):                                  # FL-01: 2 hPa per hour
        F = s.pad(1800, lambda t, r: (t*16.8/3600, (0, G, 0), (0, 0, 0))); s.assertEqual(s.launches(F), 0); s.assertLess(abs(F.get()["h"]), 2)
    def test_walking(s):
        f = lambda t, r: (.03*math.sin(12*t), (3*math.sin(6*t), G+6*math.sin(12*t)+(15 if (t*2) % 1 < .04 else 0), 2*math.sin(9*t)), (.5*math.sin(6*t), 0, .5*math.cos(6*t)))
        s.assertEqual(s.launches(s.pad(1800, f)), 0)
    def test_stairs(s):
        def f(t, r): k = max(0, t-20) % 120; return (min(k, 30)*.5 if k < 60 else 15-min(k-60, 30)*.5), (0, G+6*math.sin(12*t), 0), (0, 0, 0)
        s.assertEqual(s.launches(s.pad(1800, f)), 0)
    def test_put_down_hard(s):
        f = lambda t, r: (0, (0, G + (150 if 20 < t % 30 < 20.01 else 0), 0), (0, 0, 0))
        s.assertEqual(s.launches(s.pad(300, f)), 0)
    def test_bump_is_a_false_launch(s):                                  # FL-03: 5 g for 0.3 s
        F = s.pad(40, lambda t, r: (0, (0, G+(5*G if 20 < t < 20.3 else 0), 0), (0, 0, 0)))
        s.assertEqual([(e[3], e[4]) for e in F.events if e[1] == STATE], [(ARMED, "user"), (LAUNCH, "accel"), (ARMED, "false_launch")])
        s.assertLess(F.at(LAUNCH)[0], 20.3)
    def test_flight_after_false_launch(s):
        F = s.pad(40, lambda t, r: (0, (0, G+(5*G if 20 < t < 20.3 else 0), 0), (0, 0, 0)))
        n = len(F.events); r = random.Random(2); tr, tap = fly(ROCKETS["F"], 0)
        for t, h, v, f, th, rate, M in tr: F.step(40+t, press(h)+r.gauss(0, 3), (0, f, 0))
        e = [x for x in F.events[n:] if x[1] == STATE]; s.assertEqual([x[3] for x in e], [LAUNCH, ASCENT, DESCENT, LANDED]); s.assertLess(abs(e[2][0]-40-tap), .5)
    def test_launch_needs_arming(s):
        F = s.pad(20, lambda t, r: (0, (0, G+(50 if t > 15 else 0), 0), (0, 0, 0)), arm=99); s.assertEqual(F.events, [])
    def test_arm_and_disarm(s):
        F = s.pad(14, lambda t, r: (0, (0, G, 0), (0, 0, 0))); s.assertFalse(F.arm(14)); s.assertTrue(F.arm(14, False)); s.assertFalse(F.arm(14, False)); s.assertTrue(F.arm(14))
    def test_disarm_in_launch(s):                                        # SAF-05
        F = s.pad(20.2, lambda t, r: (0, (0, G+(5*G if t > 20 else 0), 0), (0, 0, 0))); s.assertEqual(F.get()["state"], LAUNCH); s.assertTrue(F.arm(21, False))
    def test_tilt_at_rest(s):                                            # FL-16
        for d in (0, 10, 30, 90):
            a = math.radians(d); F = s.pad(15, lambda t, r: (0, (G*math.sin(a), G*math.cos(a), 0), (0, 0, 0))); s.assertAlmostEqual(F.get()["tilt"], d, delta=1.5)
            s.assertLess(abs(F.get()["v"]), .5)

class Faults(unittest.TestCase):                                         # FL-11
    def late(s, n, fault, early=-.6, late=2.5, **k):
        for seed in range(3):
            F = run(ROCKETS[n], seed, fault=fault, **k); e = F.at(DESCENT); m = (n, F.events, F.tap); s.assertIsNotNone(e, m); s.assertGreater(e[0]-F.tap, early, m); s.assertLess(e[0]-F.tap, late, m)
        return F
    def drop(s, bit, when):
        def f(t, tap, F, x):
            if t > when(tap): x["flags"] &= ~bit
        return f
    def test_sensor_lost(s):
        for n in ("C6", "F", "H"):
            for frac in (.02, .3, .6, .9):
                for name, bit in (("baro", BAR), ("accel", ACC), ("gyro", GYR)):
                    with s.subTest(rocket=n, at=frac, sensor=name): s.late(n, s.drop(bit, lambda tap: frac*tap), -1.)
    def test_accel_dead_from_the_start(s):
        F = s.late("H", s.drop(ACC, lambda tap: -99)); s.assertEqual(F.at(LAUNCH)[4], "height"); s.assertIsNotNone(F.at(LANDED))
    def test_baro_stuck(s):
        for n in ("C6", "F", "H"):
            p = []
            def f(t, tap, F, x):
                if t > .5*tap: p or p.append(x["p"]); x["p"] = p[0]
                elif t < 0: p.clear()
            s.late(n, f, -1.)
    def test_single_bad_samples(s):
        r = random.Random(9)
        def f(t, tap, F, x):
            u = r.random()
            if u < .01: x["flags"] &= ~ACC
            elif u < .02: x["flags"] &= ~BAR
            elif u < .03: x["flags"] &= ~GYR
            elif u < .031: x["a"] = [float("nan")]*3
            elif u < .032: x["p"] = float("nan")
        for n in ROCKETS: s.late(n, f, -.5, .6)
    def test_saturation_gives_no_timer(s): F = run(ROCKETS["I_24g"]); s.assertEqual((F.get()["sat"], F.get()["timer"]), (1, 0))      # FL-06
    def test_reversed_after_rest(s):                                     # board turned over while never at rest: accelerometer ignored
        def f(t, tap, F, x):
            if t > 0: x["a"] = [-v for v in x["a"]]
        F = s.late("H", f); s.assertEqual(F.get()["unusable"], 1)
    def test_restart_in_flight(s):                                       # FL-12
        for n in ("F", "H"):
            for frac in (.3, .6, .9, 1.5):
                with s.subTest(rocket=n, at=frac):
                    p = ROCKETS[n]; tr, tap = fly(p, 5); r = random.Random(4); F = Flight(1); out = .8
                    for i in range(2000):
                        if i == 1000: F.arm()
                        F.step(i*DT, press(0)+r.gauss(0, 3), (0, G, 0))
                    cut = frac*tap; done = False
                    for t, h, v, f, th, rate, M in tr:
                        if cut < t < cut+out: continue
                        if t >= cut+out and not done: done = True; before = F.get()["state"]; s.assertTrue(F.resume(.5, out)); s.assertEqual(F.get()["state"], before)
                        F.step(20+t if not done else .5+t-cut-out, press(h)+r.gauss(0, 3), (0, f, 0))
                    e = F.at(DESCENT); s.assertIsNotNone(e); t = e[0]-20 if frac > 1 else e[0]-.5+cut+out
                    s.assertGreater(t, tap-.5, F.events); s.assertLess(t, tap+2, F.events); s.assertIsNotNone(F.at(LANDED)); s.assertEqual(sum(x[3] == DESCENT and x[2] != DESCENT for x in F.events if x[1] == STATE), 1)
    def test_no_resume_on_the_ground(s): F = Flight(1); s.assertFalse(F.resume(1, 1))

class Dual(unittest.TestCase):
    """V4: drogue + main. flight_logic only provides the DROGUE and MAIN states; when to enter MAIN is the glue's decision (pyro_dual_sample + enter_main)."""
    def pad_and_arm(s, F, r):
        for i in range(2000):
            if i == 1000: F.arm(i*DT)
            F.step(i*DT, press(0)+r.gauss(0, 3), (0, G, 0))
    def test_dual_goes_to_drogue(s):
        for n in ("F", "H"):
            for seed in range(2):
                tr, tap = fly(ROCKETS[n], 5); r = random.Random(seed); F = Flight(1); F.dual()
                s.pad_and_arm(F, r)
                for t, h, v, f, th, rate, M in tr:
                    F.step(t, press(h)+r.gauss(0, 3), (0, f, 0))
                    if F.at(LANDED): break
                m = (n, seed, F.events)
                s.assertEqual([e[3] for e in F.events if e[1] == STATE], [ARMED, LAUNCH, ASCENT, DROGUE, LANDED], m)
                s.assertLess(abs(F.at(DROGUE)[0]-tap), .5, m); s.assertIsNotNone(F.at(LANDED), m)
    def test_main_follows_drogue(s):
        for n in ("F", "H"):
            tr, tap = fly(ROCKETS[n], 5); r = random.Random(2); F = Flight(1); F.dual()
            s.pad_and_arm(F, r); dropped = False
            for t, h, v, f, th, rate, M in tr:
                if not dropped and F.get()["state"] == DROGUE:
                    dropped = True; s.assertTrue(F.enter_main(t), (n, F.events)); s.assertFalse(F.enter_main(t), n)
                F.step(t, press(h)+r.gauss(0, 3), (0, f, 0))
                if F.at(LANDED): break
            m = (n, F.events)
            s.assertTrue(dropped, m)
            s.assertEqual([e[3] for e in F.events if e[1] == STATE], [ARMED, LAUNCH, ASCENT, DROGUE, MAIN, LANDED], m)
            s.assertEqual((F.at(MAIN)[2], F.at(MAIN)[4]), (DROGUE, "height"), m)
            s.assertGreater(F.at(LANDED)[0], F.at(MAIN)[0], m)
    def test_main_only_from_drogue(s):
        r = random.Random(7); F = Flight(1); F.dual()
        s.assertFalse(F.enter_main(1)); s.pad_and_arm(F, r); s.assertFalse(F.enter_main(11)); s.assertEqual(F.get()["state"], ARMED)
        F2 = Flight(1); r = random.Random(7); s.pad_and_arm(F2, r)
        tr, _ = fly(ROCKETS["F"], 0); r = random.Random(2)
        for t, h, v, f, th, rate, M in tr:
            F2.step(20+t, press(h)+r.gauss(0, 3), (0, f, 0))
            if F2.get()["state"] == DESCENT: s.assertFalse(F2.enter_main(t)); break
        for t, h, v, f, th, rate, M in tr:
            F.step(20+t, press(h)+r.gauss(0, 3), (0, f, 0))
            if F.at(LANDED): break
        s.assertFalse(F.enter_main(20+t)); s.assertEqual(F.get()["state"], LANDED)
    def test_restart_under_drogue(s):
        p = ROCKETS["H"]; tr, tap = fly(p, 5); r = random.Random(4); F = Flight(1); F.dual(); out = .8
        s.pad_and_arm(F, r)
        cut = 1.2*tap; done = False
        for t, h, v, f, th, rate, M in tr:
            if cut < t < cut+out: continue
            if t >= cut+out and not done:
                done = True; before = F.get()["state"]; s.assertTrue(F.resume(.5, out)); s.assertEqual(F.get()["state"], before)
            F.step(20+t if not done else .5+t-cut-out, press(h)+r.gauss(0, 3), (0, f, 0))
            if F.at(LANDED): break
        s.assertEqual(before, DROGUE, (F.events, cut, tap))
        s.assertIsNotNone(F.at(DROGUE)); s.assertIsNotNone(F.at(LANDED), F.events)

class Review(unittest.TestCase):
    """One test per finding of the code review of 2026-12-22. Pad: 20 s, armed at 10 s, ignition at t = 20 s"""
    def pad(s, f, seconds=20., F=None):
        """f(t, x) changes x = dict(p, a, g, flags) in place"""
        F = F or Flight(1, imu_stuck=50); r = random.Random(3)
        for i in range(int(seconds/DT)):
            if i == 1000: F.arm(i*DT)
            x = dict(p=press(0)+r.gauss(0, 3), a=[r.gauss(0, .15), G+r.gauss(0, .15), r.gauss(0, .15)], g=[r.gauss(0, .003) for _ in range(3)], flags=ALL)
            f(i*DT, x); F.step(i*DT, x["p"], x["a"], x["g"], x["flags"])
        return F
    def states(s, F): return [(e[3], e[4]) for e in F.events if e[1] == STATE]
    def test_baro_fails_while_armed(s):                                  # F1: lost, stuck or out of range
        def lost(x): x["flags"] &= ~BAR
        def stuck(x): x["p"] = 100800.
        def low(x): x["p"] = 0.
        for bad in (lost, stuck, low):
            F = s.pad(lambda t, x: bad(x) if t > 15 else None, 30)
            s.assertEqual(s.states(F), [(ARMED, "user"), (PRELAUNCH, "sensor_failed")]); s.assertAlmostEqual(F.events[1][0], 16, delta=.1); s.assertFalse(F.baro_ok())
        F = s.pad(lambda t, x: lost(x) if 15 < t < 15.8 else None); s.assertEqual(s.states(F), [(ARMED, "user")]); s.assertTrue(F.baro_ok())
        s.assertFalse(Flight(1).baro_ok())
    def test_knock_without_baro_is_no_flight(s):                         # F1: 15 m/s from the knock passes 15 m within 4 s
        for g, dur in ((5, .3), (20, .1)):
            for lost in (19.6, 20.1, 20.5):
                top = []
                def f(t, x):
                    if t > lost: x["flags"] &= ~BAR
                    if 20 < t < 20+dur: x["a"][1] += g*G
                    if t > 20: top.append(F.get()["h"])
                F = Flight(1, imu_stuck=50); s.pad(f, 30, F); m = (g, lost, F.events)
                s.assertGreater(max(top), 15, m); s.assertEqual([x[0] for x in s.states(F)], [ARMED, LAUNCH, ARMED, PRELAUNCH], m)
    def test_flight_with_baro_lost_around_launch(s):                     # F1: a real flight is still confirmed
        for n, p in ROCKETS.items():
            for at in (-.5, 0, .1, .3):
                def f(t, tap, F, x):
                    if t > at: x["flags"] &= ~BAR
                F = run(p, 1, fault=f); m = (n, at, F.events, F.tap); s.assertIsNotNone(F.at(ASCENT), m); s.assertIsNotNone(F.at(DESCENT), m)
                if n != "I_24g": s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .5, m)      # above 24 g without a barometer the apogee comes far too early
    def test_knock_does_not_count_as_saturation(s):                      # F2
        def f(t, tap, F, x):
            if -3 < t < -3+1.5*DT: x["a"][1] = 24*G; x["flags"] |= SAT
        F = run(ROCKETS["H"], 1, fault=f); s.assertEqual(F.get()["sat"], 0); s.assertGreater(F.get()["timer"], 0)
    def test_saturation_during_detection_counts(s):                      # F2: only the first samples of the thrust, before LAUNCH
        n = []
        def f(t, tap, F, x):
            if t > 0 and F.get()["state"] == ARMED and len(n) < 2: n.append(t); x["flags"] |= SAT
        F = run(ROCKETS["H"], 1, fault=f); s.assertLess(n[-1]+20, F.at(LAUNCH)[0]); s.assertEqual((F.get()["sat"], F.get()["timer"]), (1, 0))
    def frozen(s, at, n, k):
        hold = []
        def f(t, tap, F, x):
            if t > at(tap): hold or hold.append((list(x["a"]), list(x["g"]))); x["a"], x["g"] = list(hold[0][0]), list(hold[0][1])
        return run(ROCKETS[n], 1, fault=f, F=Flight(1, imu_stuck=k))
    def test_frozen_imu(s):                                              # F3
        for n in ("F", "H", "J"):
            for name, at in (("boost", lambda tap: .5), ("coast", lambda tap: .5*tap)):
                F = s.frozen(at, n, 50); e = F.at(DESCENT); m = (n, name, F.events, F.tap); s.assertIsNotNone(e, m); s.assertGreater(e[0]-F.tap, -1, m); s.assertLess(e[0]-F.tap, 2.5, m)
        F = s.frozen(lambda tap: .5, "H", 0); s.assertTrue(F.at(DESCENT) is None or F.at(DESCENT)[0]-F.tap > 2.5, F.events)      # without the check
    def test_constant_imu_is_not_frozen_when_off(s):                     # F3
        F = Flight(1); r = random.Random(3)
        for i in range(1000): F.step(i*DT, press(0)+r.gauss(0, 3), (0, G, 0))
        s.assertLess(F.get()["tilt"], 1)
        F.arm(10.)
        for i in range(30): F.step(10+i*DT, press(0)+r.gauss(0, 3), (0, 6*G, 0))
        s.assertEqual(F.get()["state"], LAUNCH)
    def test_restart_does_not_assume_apogee(s):                          # n18: the stored timer has run out, but the rocket still climbs
        tr, tap = fly(ROCKETS["H"], 5); r = random.Random(4); F = s.pad(lambda t, x: None, F=Flight(1)); cut = None
        for t, h, v, f, th, rate, M in tr:
            if cut is None and F.get()["burnout"]: cut = t+.2; s.assertGreater(F.get()["timer"], 0)
            if cut and t > cut: break
            F.step(20+t, press(h)+r.gauss(0, 3), (0, f, 0))
        F.resume(.5, 60.); k = len(F.events)                             # the outage is estimated far too long
        for t, h, v, f, th, rate, M in tr:
            if t > cut: F.step(.5+t-cut, press(h)+r.gauss(0, 3), (0, f, 0))
            if F.at(DESCENT): break
        s.assertGreater(F.events[k][0]-.5+cut, tap-1.2, (F.events, tap))
    def test_pressure_jump(s):                                           # S2: a barometer that resets gives wrong readings for a moment
        for step in (-15000, 15000):
            for n in ("F", "H"):
                def f(t, tap, F, x):
                    if .6*tap < t < .6*tap+.1: x["p"] += step
                F = run(ROCKETS[n], 1, fault=f); m = (n, step, F.events, F.tap); s.assertLess(abs(F.at(DESCENT)[0]-F.tap), .5, m); s.assertLess(abs(F.get()["hmax"]-F.top), max(4, .06*F.top), m)
    def test_lasting_pressure_jump_is_accepted(s):                       # S2: never ignore a working barometer for long
        def f(t, tap, F, x):
            if t > .5*tap: x["p"] += 2500
        F = run(ROCKETS["H"], 1, fault=f); s.assertIsNotNone(F.at(DESCENT)); s.assertIsNotNone(F.at(LANDED)); s.assertTrue(F.baro_ok())
    def test_reason_of_main(s):                                          # N2
        for reason, name in ((R_HEIGHT, "height"), (R_FAST_DESCENT, "fast_descent")):
            tr, tap = fly(ROCKETS["F"], 5); r = random.Random(2); F = s.pad(lambda t, x: None, F=Flight(1)); F.dual()
            for t, h, v, f, th, rate, M in tr:
                F.step(20+t, press(h)+r.gauss(0, 3), (0, f, 0))
                if F.at(DROGUE): break
            s.assertTrue(F.enter_main(20+t, reason)); s.assertEqual(F.at(MAIN)[4], name)

if __name__ == "__main__": unittest.main()
