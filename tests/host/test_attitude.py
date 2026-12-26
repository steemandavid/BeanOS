"""The orientation for the ground station (TEL-22): attitude.c, the same code as the device, against calculated turns and the real flights."""
import ctypes, gzip, json, math, os, random, subprocess, tempfile, unittest
import flightlib, test_flights

G = 9.80665


class Attitude(ctypes.Structure):
    _fields_ = [("q", ctypes.c_float * 4), ("known", ctypes.c_bool), ("started", ctypes.c_bool), ("last_us", ctypes.c_uint64), ("gyro_limit", ctypes.c_float)]


def load():
    so = os.path.join(tempfile.mkdtemp(), "attitude.so")
    subprocess.check_call(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", "-fPIC", "-I" + os.path.join(flightlib.FL, "include"), os.path.join(flightlib.FL, "attitude.c"), "-lm", "-o", so])
    L = ctypes.CDLL(so)
    p, f3 = ctypes.POINTER(Attitude), ctypes.POINTER(ctypes.c_float)
    L.attitude_init.argtypes = [p, ctypes.c_float]
    L.attitude_step.argtypes = [p, ctypes.c_uint64, f3, f3, f3, ctypes.c_bool]
    L.attitude_rocket.argtypes = [p, ctypes.c_int, ctypes.c_float, f3]; L.attitude_rocket.restype = ctypes.c_bool
    L.attitude_tilt_deg.argtypes = [f3]; L.attitude_tilt_deg.restype = ctypes.c_float
    return L


L = load()
vec = lambda v: None if v is None else (ctypes.c_float * len(v))(*v)


def mul(a, b): return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotation(axis, angle):
    n = math.sqrt(sum(a * a for a in axis)) or 1; x, y, z = (a / n for a in axis); c, s, k = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[c + x*x*k, x*y*k - z*s, x*z*k + y*s], [y*x*k + z*s, c + y*y*k, y*z*k - x*s], [z*x*k - y*s, z*y*k + x*s, c + z*z*k]]


def rotate(q, v):
    w, x, y, z = q
    m = [[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)], [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)], [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]]
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


class Craft:
    """The orientation as the craft calculates it, 100 samples per second."""
    def __init__(s, axis=0, sign=1., bias=(0, 0, 0)):
        s.a = Attitude(); L.attitude_init(s.a, 34.); s.t = 5_000_000; s.axis, s.sign, s.bias = axis, sign, bias
    def step(s, accel, gyro=(0, 0, 0), ground=True, dt=.01):
        s.t += round(dt * 1e6); L.attitude_step(s.a, s.t, vec(accel), vec(gyro), vec(s.bias), ground)
    def rocket(s):
        q = (ctypes.c_float * 4)()
        return list(q) if L.attitude_rocket(s.a, s.axis, s.sign, q) else None
    def tilt(s): return L.attitude_tilt_deg(vec(s.rocket()))


UP = [[0, 0, -1], [0, 1, 0], [1, 0, 0]]  # sensor x straight up


class Calculated(unittest.TestCase):
    def fly(s, w, seconds, c=None, gyro_error=0.):
        """On the pad, then a turn with w rad/s in the axes of the sensor. The true nose, and the craft"""
        c = c or Craft(); R = UP
        for _ in range(100): c.step([G * R[2][k] for k in range(3)], [0, 0, 0])
        start = c.rocket()
        for _ in range(round(seconds * 100)):
            R = mul(R, rotation(w, math.sqrt(sum(x * x for x in w)) * .01)); c.step([90., 1, -2], [x + gyro_error for x in w], ground=False)
        return R, start, c

    def test_turns_in_flight(s):                                             # thrust and drag must not pull it straight
        for w in ((0, .4, 0), (0, 0, -1.5), (12, 0, 0), (9, .5, -.3), (.2, 3, 2)):
            R, start, c = s.fly(w, 6)
            q = c.rocket(); s.assertAlmostEqual(sum(x * x for x in q), 1, delta=1e-4)
            nose, side = rotate(q, [0, 0, 1]), rotate(q, [1, 0, 0])
            s.assertAlmostEqual(nose[2], R[2][0], delta=.005, msg=w); s.assertAlmostEqual(side[2], R[2][1], delta=.005, msg=w)
            s.assertAlmostEqual(c.tilt(), math.degrees(math.acos(max(-1, min(1, R[2][0])))), delta=.5, msg=w)
            # and around the vertical: the same turn as the true one, seen from the pad
            before = rotate(start, [1, 0, 0]); true = [R[k][1] for k in range(3)]                # at the start the true side is (0, 1, 0)
            turned = math.atan2(before[0], before[1])
            want = [true[0] * math.cos(turned) + true[1] * math.sin(turned), -true[0] * math.sin(turned) + true[1] * math.cos(turned)]
            s.assertAlmostEqual(side[0], want[0], delta=.02, msg=w); s.assertAlmostEqual(side[1], want[1], delta=.02, msg=w)

    def test_every_mounting(s):                                              # FL-15: any axis, both ways up
        for axis in range(3):
            for sign in (1, -1):
                c = Craft(axis, sign); up = [0, 0, 0]; up[axis] = G * sign
                for _ in range(50): c.step(up)
                q = c.rocket(); s.assertGreater(rotate(q, [0, 0, 1])[2], .9999); s.assertLess(c.tilt(), .5)
                x = [0, 0, 0]; x[(axis + 1) % 3] = 1                          # the rocket's x axis is the next axis of the sensor
                a, b = rotate(list(c.a.q), x), rotate(q, [1, 0, 0]); s.assertGreater(sum(i * j for i, j in zip(a, b)), .9999)

    def test_gravity_corrects_on_the_ground_only(s):
        c = Craft()
        for _ in range(100): c.step([G, 0, 0])
        for _ in range(100): c.step([0, G, 0], ground=False)
        s.assertLess(c.tilt(), .1)
        for _ in range(300): c.step([0, G, 0])
        s.assertAlmostEqual(c.tilt(), 90, delta=1)

    def test_the_bias_counts(s):
        c = Craft(bias=(.02, -.03, .01))
        for _ in range(100): c.step([G, 0, 0], c.bias)
        for _ in range(6000): c.step([1, 0, 0], c.bias, ground=False)        # a minute
        s.assertLess(c.tilt(), .1)

    def test_unknown_is_unknown(s):
        def pad():
            c = Craft()
            for _ in range(100): c.step([G, 0, 0])
            return c
        s.assertIsNone(Craft().rocket())
        c = Craft(); c.step([60, 0, 0]); s.assertIsNone(c.rocket())                                    # started while accelerating
        c = pad(); c.step([50, 0, 0], [34.5, 0, 0], False); s.assertIsNone(c.rocket())                  # the gyro at its limit
        for _ in range(500): c.step([G, 0, 0], ground=False)
        s.assertIsNone(c.rocket())                                                                      # and it stays so in flight
        c.step([G, 0, 0]); s.assertIsNotNone(c.rocket())
        c = pad(); c.step([50, 0, 0], [0, 0, 0], False, dt=.5); s.assertIsNone(c.rocket())              # a hole
        c = pad()
        for _ in range(9): c.step([50, 0, 0], None, False)                                              # a few missing samples do not matter
        c.step([50, 0, 0], [0, 0, 0], False); s.assertIsNotNone(c.rocket())
        for _ in range(12): c.step([50, 0, 0], None, False)
        s.assertIsNone(c.rocket())
        for bad in (float("nan"), float("inf")):
            c = pad(); c.step([bad, 0, 0], [bad, 0, 0]); c.step([G, 0, 0]); s.assertLess(c.tilt(), .5)


class RealFlights(unittest.TestCase):
    def test_the_tilt_is_that_of_the_flight_logic(s):                        # two calculations of the same thing, on the 34 real logs
        real, made = test_flights.Flight, []
        s.addCleanup(setattr, test_flights, "Flight", real)
        class Both(flightlib.Flight):
            def __init__(f, axis, *a):
                super().__init__(axis, *a); f.a = Attitude(); L.attitude_init(f.a, 1e6); f.axis = axis; f.off = f.top = 0.; f.seen = f.after = 0; made.append(f)
            def step(f, t, p, a, g=(0, 0, 0), flags=flightlib.ALL):
                e = super().step(t, p, a, g, flags); st = int(f.get()["state"])
                L.attitude_step(f.a, round((t + 100) * 1e6), vec(a), vec(g), vec((0, 0, 0)), st <= 1 or st == 7)
                q = (ctypes.c_float * 4)(); sign = getattr(f, "sign", 1.)
                if st == 0: f.sign = sign = 1. if a[f.axis] >= 0 else -1.          # standing still, as finish_pad_block()
                if L.attitude_rocket(f.a, f.axis, sign, q):
                    if st in (2, 3): f.off = max(f.off, abs(L.attitude_tilt_deg(q) - f.get()["tilt"])); f.seen += 1
                    f.after += st in (4, 5, 6)
                return e
        test_flights.Flight = Both
        for f in json.load(gzip.open(test_flights.DATA)): test_flights.replay(f)
        s.assertEqual(len(made), 34)
        s.assertGreater(sum(f.seen > 200 for f in made), 30)
        s.assertGreater(sum(f.after > 500 for f in made), 25)                 # and it goes on after the highest point
        worst = sorted(f.off for f in made)
        s.assertLess(worst[-1], 3, worst)


if __name__ == "__main__":
    unittest.main()
