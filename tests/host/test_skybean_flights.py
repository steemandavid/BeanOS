"""The first flights of a real SkyBean Nano (Dragonfly, Klima B4-4, 2026-12-28, firmware 0ee23c9): the log of the craft and the
radio recording of the ground station. Both came down without an open parachute. Nothing was connected to the pyro outputs."""
import gzip, math, os, statistics, struct, unittest
from flightlib import *
from test_log import c_csv, flightlog, py_csv
from test_summary import both
import gslib, test_groundstation
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "skybean")
# Seconds after the launch: from the raw samples, not from the decisions of the firmware
FLIGHTS = {1: dict(burnout=.96, top=2.3, height=23.3, impact=4.63, drogue=2.51, speed=20), 2: dict(burnout=.90, top=2.7, height=31.2, impact=5.36, drogue=2.84, speed=22)}
EJECTION = (4.665, 4.73)             # flight 2: the charge fired in the air, 0.7 s before the impact
PULSE = (797, 810, 733, 586, 516, 302, 218, 185)      # Pa per 10 ms, about what the barometer saw of it

def load(name):
    with gzip.open(os.path.join(DATA, f"2026-12-28_{name}.bin.gz")) as f: return f.read()

def replay(b, pulse=None):
    """The log at 100 Hz through the flight logic. It starts 3 s before the launch, so the pad is repeated to measure the ground first.
    pulse: also an ejection charge at this time. -> Flight, with its events in seconds after the launch in the log"""
    h = flightlog.header(b); S = []; start = h["launch"]
    for typ, t, r in flightlog.records(b):
        if typ == "I": S.append(((t-start)/1e4, "I", struct.unpack_from("<6h", r, 5)))
        elif typ == "B": S.append(((t-start)/1e4, "B", struct.unpack_from("<I", r, 5)[0]/100))
    pad = [x for x in S if x[0] < -1]; length = pad[-1][0]-pad[0][0]+.0025; n = 8
    S = [(t-(n-i)*length, k, v) for i in range(n) for t, k, v in pad]+S; zero = S[0][0]
    F = Flight(); F.dual(); step = 1; raw = []; a, g, p = (9.8, 0, 0), (0, 0, 0), h["ground"]; armed = False
    for t, k, v in S:
        while t >= zero+step*.01:
            if raw: m = [sum(x)/len(raw) for x in zip(*raw)]; a = [x*h["accel_lsb"] for x in m[:3]]; g = [x*h["gyro_lsb"] for x in m[3:]]; raw = []
            now = zero+step*.01; armed = armed or now > -3 and F.arm(step*.01); i = int((now-pulse)*100) if pulse is not None and now >= pulse else 99
            F.step(step*.01, p+(PULSE[i] if i < len(PULSE) else 0), a, g); step += 1
        if k == "I": raw.append(v)
        else: p = v
    F.events = [(e[0]+zero, *e[1:]) for e in F.events]; return F

class SkyBeanFlights(unittest.TestCase):
    @classmethod
    def setUpClass(c): c.logs = {n: load(f"flight{n}") for n in FLIGHTS}

    def test_the_logs_are_complete(s):                                   # LOG-03, LOG-04, LOG-11
        for n, b in s.logs.items():
            p, info = py_csv(b); s.assertEqual(c_csv(b), p, n)
            s.assertEqual((info["bad"], info["dropped"], info["firmware"], info["mounting"], info["flags"]), (0, 0, "0ee23c9", 1, 0), n)
            t = [float(x.split(",")[0]) for x in p.split("\n")[1:-1]]; s.assertLessEqual(t[0], -3, n); fast = [y-x for x, y in zip(t, t[1:]) if x < FLIGHTS[n]["impact"]]; s.assertLess(max(fast), .01, n)

    def test_what_the_craft_decided(s):
        """All four channels, in order. The recording is fixed: this checks that the reader still understands it"""
        for n, b in s.logs.items():
            ev = py_csv(b)[1]["events"]; s.assertEqual([(e["type"], e["to"], e["reason"]) for e in ev if e["type"].startswith("pyro")],
                [("pyro P0", "drogue", "fired"), ("pyro P1", "backup", "fired"), ("pyro P2", "main", "fired"), ("pyro P3", "backup", "fired")], n)
            s.assertEqual([e["to"] for e in ev if e["type"] == "state"], ["LAUNCH", "ASCENT", "DROGUE", "MAIN", "LANDED"], n)

    def test_the_firmware_of_today_decides_the_same(s):
        """Low flights: 23 and 31 m, so little time. The drogue has to come at the highest point and well before the impact"""
        for n, b in s.logs.items():
            F, want = replay(b), FLIGHTS[n]; first = {k: F.at(k)[0] for k in (LAUNCH, ASCENT, DROGUE)}; m = (n, F.events)
            s.assertEqual(sum(e[1] == STATE and e[3] == LAUNCH for e in F.events), 1, m); s.assertAlmostEqual(first[LAUNCH], 0, delta=.05, msg=m)
            s.assertAlmostEqual(F.at(None, BURNOUT)[0], want["burnout"], delta=.15, msg=m); s.assertLess(first[ASCENT], first[DROGUE], m)
            s.assertAlmostEqual(first[DROGUE], want["drogue"], delta=.1, msg=m); s.assertGreater(first[DROGUE], want["top"]-.1, m); s.assertGreater(want["impact"]-first[DROGUE], 2, m)
            s.assertAlmostEqual(F.get()["hmax"], want["height"], delta=1, msg=m); s.assertFalse(F.get()["sat"], m)

    def test_the_tilt_goes_on_until_the_landing(s):
        """It used to stop at the highest point. After the impact gravity shows the real one: the nose down in the grass"""
        for n, b in s.logs.items():
            h = flightlog.header(b); a = [struct.unpack_from("<3h", r, 5) for k, _, r in flightlog.records(b) if k == "I"][-1]; rest = math.degrees(math.acos(a[0]/math.dist((0, 0, 0), a))); s.assertGreater(rest, 145, n)
            F = replay(b); s.assertGreaterEqual(F.get()["state"], DROGUE, n); s.assertAlmostEqual(F.get()["tilt"], rest, delta=4, msg=n)

    def test_summary(s):                                                 # WEB-03
        for n, b in s.logs.items():
            r, want = both(s, b), FLIGHTS[n]; s.assertAlmostEqual(r["max_height_m"], want["height"], delta=1, msg=(n, r)); s.assertAlmostEqual(r["apogee_s"], want["top"], delta=.2, msg=(n, r))
            s.assertFalse(r["accel_limited"], n); s.assertAlmostEqual(r["duration_s"], want["impact"], delta=.5, msg=(n, r))       # the shock of the impact is no thrust
            s.assertAlmostEqual(r["landing_speed_ms"], want["speed"], delta=4.5, msg=(n, r))     # still going faster at the impact, and in flight 2 the charge disturbs the last heights

    def test_the_ejection_charge_is_in_the_log(s):
        """About 800 Pa, for less than 0.1 s. It must not count as a height"""
        b = s.logs[2]; h = flightlog.header(b); P = [((t-h["launch"])/1e4, struct.unpack_from("<I", r, 5)[0]/100) for k, t, r in flightlog.records(b) if k == "B"]
        before = statistics.median(p for t, p in P if EJECTION[0]-.1 < t < EJECTION[0]); peak = max(p for t, p in P if EJECTION[0] <= t <= EJECTION[1])
        s.assertAlmostEqual(peak-before, 800, delta=60)

    def test_an_ejection_before_the_highest_point(s):
        """A motor delay that is too short: the pulse looks like a fall. The drogue may move a little, not come during the climb"""
        for n, b in s.logs.items():
            top = FLIGHTS[n]["top"]
            for i in range(12, int(top*10)):
                F = replay(b, i/10); t = F.at(DROGUE)[0]; s.assertGreater(t, i/10, (n, i)); s.assertAlmostEqual(t, FLIGHTS[n]["drogue"], delta=.5, msg=(n, i/10, F.events))

class SkyBeanRadio(unittest.TestCase):
    """The same flights as the laptop saw them, 30 m from the pad. The radio was lost at the impact"""
    CFG = gslib.settings(p0="drogue", p1="backup:drogue", p2="main", p3="backup:main")
    @classmethod
    def setUpClass(c):
        test_groundstation.Rules.setUpClass.__func__(c); c.frames = {}
        for n in FLIGHTS:
            b = load(f"radio{n}"); assert len(b) % 29 == 0; c.frames[n] = [b[i:i+29] for i in range(0, len(b), 29)]
    tearDownClass = classmethod(test_groundstation.CoreNode.tearDownClass.__func__)
    jobs = test_groundstation.Rules.jobs
    def test_flights(s):
        # The second recording was made without opening the page again, so it starts with flight 1. Flight 2 starts after the restart
        r = s.jobs([dict(frames=[f.hex() for f in s.frames[n]], cfg=s.CFG) for n in FLIGHTS])
        for n, x in zip(FLIGHTS, r):
            want, st = FLIGHTS[n], x["steps"]; zero = st["launch"]["t"]; s.assertAlmostEqual(x["results"]["height"], want["height"], delta=1, msg=n)
            for step, t in (("apogee", want["drogue"]), ("drogue", want["drogue"])): s.assertAlmostEqual(st[step]["t"]-zero, t, delta=.45, msg=(n, step, st))
            s.assertEqual({c["name"]: c["status"] for c in x["charges"] if c["name"] in ("P0", "P1", "P2")}, {"P0": "fired", "P1": "fired", "P2": "fired"}, (n, x["charges"]))

if __name__ == "__main__": unittest.main()
