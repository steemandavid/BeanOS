"""Replays real flights through the C flight logic (FL-14). Data: AerospaceNU/rocket-flight-data, GPL-3.0."""
import gzip, json, math, os, random, sys, unittest
from flightlib import *
G = 9.80665
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "flights.json.gz")
alt = lambda p: 44330.8*(1-(p/101325)**.190263)

def replay(f, flip=False, gyro=True):
    """12 s of rest before the log, then the log at 100 Hz. Times relative to the log."""
    r = random.Random(1); m = -1 if flip else 1; R = f["rows"]; F = Flight(f["axis"], 0, sign=m if f["g0"][f["axis"]] >= 0 else -m); lim = .98*f["lim"] if f["lim"] else 1e9
    flags = ALL if gyro else ACC | BAR; ax = f["axis"]; o = (ax+1) % 3
    def feed(t, x):
        a, g = list(x[2:5]), list(x[5:8])
        if flip: a[ax] *= -1; a[o] *= -1; g[ax] *= -1; g[o] *= -1     # board turned by 180 degrees, as a real rotation
        return F.step(t+20, x[1], a, g, flags | (SAT if abs(x[2+ax]) > lim else 0))
    for i in range(1200):
        if i == 600: F.arm(i*.01+8)
        feed(-12+i*.01, [0, f["p0"]+r.gauss(0, 3)] + [x+r.gauss(0, .05) for x in f["g0"]] + [0, 0, 0])
    t = R[0][0]; j = 0
    while j < len(R)-2:
        while j < len(R)-2 and R[j+1][0] <= t: j += 1
        a, b = R[j], R[j+1]; dt = b[0]-a[0]
        if dt >= .5: t = b[0]; j += 1; feed(t, b); t += .01; continue
        w = (t-a[0])/dt; feed(t, [x+(y-x)*w for x, y in zip(a, b)]); t += .01
        if F.at(LANDED): break
    return F

class RealFlights(unittest.TestCase):
    @classmethod
    def setUpClass(c):
        c.flights = json.load(gzip.open(DATA)); c.res = []
        for f in c.flights: c.res.append((f, replay(f)))
    def errors(s, res): return [(F.at(DESCENT)[0]-20-f["apogee"] if F.at(DESCENT) else 99, f["name"]) for f, F in res]
    def check(s, e, half, one):
        if "-v" in sys.argv: print(f"\nwithin 0.5 s: {sum(abs(x) <= .5 for x, _ in e)}/{len(e)}, 1 s: {sum(abs(x) <= 1 for x, _ in e)}, earliest {min(e)}, latest {max(e)}")
        s.assertGreaterEqual(sum(abs(x) <= .5 for x, _ in e), half, sorted(e)); s.assertGreaterEqual(sum(abs(x) <= 1 for x, _ in e), one, sorted(e))
        s.assertGreater(min(e)[0], -1.1, min(e)); s.assertLess(max(e)[0], 1.1, max(e))
    def test_launch(s):
        for f, F in s.res:
            L = [e for e in F.events if e[3] == LAUNCH and e[1] == STATE]
            s.assertEqual(len(L), 1, (f["name"], F.events)); s.assertIsNotNone(F.at(ASCENT), f["name"])
    def test_apogee(s): s.check(s.errors(s.res), 32, 33)
    def test_apogee_board_reversed(s):
        e = s.errors([(f, replay(f, flip=True)) for f in s.flights])
        for (a, n), (b, _) in zip(s.errors(s.res), e): s.assertAlmostEqual(a, b, delta=.05, msg=n)     # FL-15
    def test_apogee_without_gyro(s): s.check(s.errors([(f, replay(f, gyro=False)) for f in s.flights]), 29, 33)
    def test_backup_timer_after_apogee(s):
        for f, F in s.res:
            t = F.get()["timer"]
            if t: s.assertGreater(F.at(LAUNCH)[0]-20+t, f["apogee"]+.5, f["name"])
    def test_not_landed_in_the_air(s):
        n = 0
        for f, F in s.res:
            L = F.at(LANDED)
            if not L: continue
            n += 1; R = f["rows"]; end = [alt(x[1]) for x in R[-20:]]; t = L[0]-20
            h = min(R, key=lambda x: abs(x[0]-t)); s.assertLess(alt(h[1])-sum(end)/len(end), 8, f["name"])
        if "-v" in sys.argv: print(f"\n{n} logs run until the landing")
        s.assertGreaterEqual(n, 10)

if __name__ == "__main__": unittest.main()
