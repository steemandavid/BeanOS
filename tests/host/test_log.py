"""Ring buffer, record format and CSV (LOG-03, LOG-04, LOG-05, LOG-09, LOG-11)"""
import ctypes, io, json, os, random, struct, subprocess, sys, tempfile, unittest
from flightlib import *
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
import flightlog
L = build(); u32, d, i = ctypes.c_uint32, ctypes.c_double, ctypes.c_int
L.log_put_imu.argtypes = [u32, ctypes.POINTER(ctypes.c_int16), i]; L.log_put_baro.argtypes = [u32, d, d, i]; L.log_put_battery.argtypes = [u32, i, i]
L.log_put_flight.argtypes = [u32, ctypes.c_void_p, i, i]; L.log_header.argtypes = [ctypes.c_char_p, d, u32]; L.log_trim.argtypes = [u32]
imu = lambda t, v, o=0: L.log_put_imu(t % 2**32, (ctypes.c_int16*6)(*v), o)
def get(n=1 << 16, stale=0): b = ctypes.create_string_buffer(n); k = L.log_get(b, n, stale); return b.raw[:k]
def head(ground=100800., launch=50000): b = ctypes.create_string_buffer(80); L.log_header(b, ground, launch); return b.raw[:80]
def c_csv(b, chunk=2048): o = ctypes.create_string_buffer(1 << 24); n = L.log_csv(b, len(b), chunk, o, 1 << 24); return None if n < 0 else o.raw[:n].decode()
def py_csv(b): o = io.StringIO(); s = flightlog.convert(b, o); return o.getvalue(), s

def settings(cfg, launch=50000): o = ctypes.create_string_buffer(8192); n = L.log_settings(o, u32(launch), json.dumps(cfg, separators=(",", ":")).encode()); return o.raw[:n]

class Log(unittest.TestCase):
    def flight(s, n=3000, launch=50000, seed=1):
        r = random.Random(seed); F = Flight(0); F.step(0, 100800, (9.8, 0, 0)); F.arm(); b = head(launch=launch); L.log_reset(4096)
        for k in range(n):
            t = launch-10000+k*25
            imu(t, [r.randint(-32768, 32767) if k % 50 == 0 else r.randint(-3000, 3000) for _ in range(6)])
            if k % 4 == 0: L.log_put_baro(t % 2**32, r.uniform(30000, 103000), r.uniform(-20, 50), 0)
            if k % 400 == 5: L.log_put_battery(t % 2**32, r.randint(3000, 4200), 0)
            if k % 40 == 0: L.log_put_flight(t % 2**32, F.p, k % 80 == 0, 0)
            b += get()
        s.assertEqual(L.log_lost(), 0); return b
    def test_the_settings_are_in_the_log(s):                             # LOG-12
        import configlib
        cfg = json.loads(json.dumps(configlib.DEFAULTS)); cfg["telemetry"].update(key="radio-secret", dongle_mac="aa:bb:cc:dd:ee:ff")
        cfg["bean_webui"]["wifi"]["ap"]["password"] = "pad-secret"; cfg["bean_webui"]["wifi"]["sta"].update(ssid="my-home", password="home-secret")
        kept = configlib.for_log(cfg); t = json.dumps(kept)
        for word in ("secret", "my-home", "\"wifi\"", "dd:ee"): s.assertNotIn(word, t)
        s.assertEqual((kept["flight"], kept["act"]), (cfg["flight"], cfg["act"])); s.assertLess(len(json.dumps(kept, separators=(",", ":"))), 1500)     # 1680 fit
        b = s.flight(); c = b[:80]+settings(kept)+b[80:]; s.assertIsNone(flightlog.settings(b)); s.assertEqual(flightlog.settings(c), kept)
        s.assertEqual(py_csv(c), py_csv(b)); s.assertEqual(c_csv(c), c_csv(b)); bad = bytearray(c); bad[300] ^= 1; s.assertIsNone(flightlog.settings(bytes(bad)))
        for n in (1, 55, 56, 57, 112): s.assertEqual(len(settings("x"*(n-2) if n > 1 else 1)), 64*((n+55)//56), n)
    def test_csv_same_on_device_and_pc(s):                               # LOG-11
        for seed in range(5):
            b = s.flight(seed=seed); p, info = py_csv(b)
            for chunk in (1, 7, 2048): s.assertEqual(c_csv(b, chunk), p)
            s.assertEqual((p.count("\n"), info["imu"], info["baro"], info["bad"]), (3001, 3000, 750, 0))
    def test_clock_wraps(s): b = s.flight(launch=2**32-3000); p, _ = py_csv(b); s.assertEqual(c_csv(b), p); T = [float(x.split(",")[0]) for x in p.split("\n")[1:-1]]; s.assertEqual(T, sorted(T)); s.assertEqual(T[0], -1.)
    def test_damage_costs_only_nearby_records(s):
        b = bytearray(s.flight()); r = random.Random(3)
        for _ in range(20): b[r.randrange(80, len(b))] ^= 1 << r.randrange(8)
        p, info = py_csv(bytes(b)); s.assertEqual(c_csv(bytes(b)), p); s.assertGreater(info["imu"], 2950); s.assertGreater(info["bad"], 0)
    def test_damaged_event_records(s):                                   # a record with a good CRC but impossible numbers
        def event(k, a, z, why): r = b"V" + struct.pack("<I4Bi5hB", 60000, k, a, z, why, 0, 0, 0, 0, 0, 0, 0); return r + bytes([flightlog.crc8(r)])
        b = s.flight()
        for e in ((1, 0, 99, 0), (1, 200, 8, 255), (9, 0, 0, 0), (255, 255, 255, 255)): x = b + event(*e) + b[80:4000]; p, info = py_csv(x); s.assertEqual(c_csv(x), p); s.assertEqual(info["bad"], 0); flightlog.summary(x)
    def test_script_continues_with_the_next_file(s):
        with tempfile.TemporaryDirectory() as d:
            f = lambda n: os.path.join(d, n)
            for n, x in (("a.bin", b"x"*200), ("b.bin", head(ground=-1.) + s.flight()[80:]), ("d.bin", s.flight())):
                with open(f(n), "wb") as o: o.write(x)
            r = subprocess.run([sys.executable, flightlog.__file__, *(f(n+".bin") for n in "abcd")], capture_output=True, text=True)
            s.assertEqual(r.returncode, 1); s.assertIn("d.csv: 3000 IMU", r.stdout); s.assertEqual(r.stderr, ""); s.assertTrue(os.path.exists(f("d.csv"))); s.assertFalse(os.path.exists(f("a.csv")))
    def test_cut_off_file(s):                                            # LOG-05
        b = s.flight()
        for cut in (80, 81, 97, 98, 5000): p, info = py_csv(b[:cut]); s.assertEqual(c_csv(b[:cut]), p); s.assertEqual(info["bad"], 0)
        for bad in (b"", b[:79], b"x"*200): s.assertIsNone(c_csv(bad)); s.assertRaises(ValueError, py_csv, bad)
    def test_limit_is_marked(s):                                         # LOG-09
        L.log_reset(4096)
        for v in (32767, -32768, 32100, 32099): imu(60000, [0, v, 0, 0, 0, 0])
        s.assertEqual([x[-1] for x in c_csv(head()+get()).strip().split("\n")[1:]], list("1110"))
    def test_ring_keeps_newest(s):
        L.log_reset(1000); n = 5000
        for k in range(n): imu(k, [k % 100]*6, 1); k % 4 == 0 and L.log_put_baro(k, 1e5, 20, 1)
        R = list(flightlog.records(get(), 0)); s.assertTrue(all(x[0] for x in R)); s.assertEqual(R[-1][1], n-1); T = [x[1] for x in R if x[0] == "I"]; s.assertEqual(T, list(range(T[0], n))); s.assertGreater(len(R)*18, 900)
    def test_trim_to_three_seconds(s):                                   # LOG-03
        for base in (0, 2**32-20000):
            L.log_reset(4096)
            for k in range(200): imu(base+k*250, [k]*6, 1)
            L.log_trim((base+199*250-30000) % 2**32); T = [struct.unpack_from("<h", r, 5)[0] for _, _, r in flightlog.records(get(), 0)]; s.assertEqual(T, list(range(79, 200)))
    def test_full_ring_counts_losses(s):                                 # LOG-04
        L.log_reset(180); s.assertEqual([imu(k, [0]*6) for k in range(13)], [1]*10+[0]*3); s.assertEqual(L.log_lost(), 3); s.assertEqual(len(list(flightlog.records(get(), 0))), 10)
    def test_old_reader_gets_nothing(s): L.log_reset(1000); imu(1, [0]*6); s.assertEqual(get(stale=1), b""); s.assertEqual(len(get()), 18)

class Numbers(unittest.TestCase):                                            # B48: a flight number is never used again
    @classmethod
    def setUpClass(c):
        from firmwarelib import C, HERE
        c.exe = os.path.join(tempfile.mkdtemp(), "recorder"); inc = [os.path.join(HERE, "firmware", "stub")] + [os.path.join(C, i, "include") for i in ("bean_flight", "bean_storage")] + [os.path.join(C, "bean_flight")]
        subprocess.check_call(["gcc", "-std=gnu11", "-O1", "-ffunction-sections", "-Wl,--gc-sections", "-Werror=implicit-function-declaration", "-Werror=int-conversion", "-Werror=incompatible-pointer-types", *("-I" + i for i in inc), os.path.join(HERE, "firmware", "recorder.c"), os.path.join(C, "bean_flight", "flight_log.c"), "-lm", "-o", c.exe])
    def setUp(s): s.dir = tempfile.mkdtemp(); s.kept = os.path.join(tempfile.mkdtemp(), "nvs")
    def next(s): return int(subprocess.run([s.exe, s.dir, s.kept], capture_output=True, text=True, check=True).stdout)
    def put(s, name, text=""):
        with open(os.path.join(s.dir, name), "w") as f: f.write(text)
    def test_counts_on_after_everything_is_deleted(s):
        s.assertEqual(s.next(), 1); s.put("flight_001.bin"); s.assertEqual(s.next(), 2); s.put("flight_002.bin"); s.assertEqual(s.next(), 3)
        for n in os.listdir(s.dir): os.remove(os.path.join(s.dir, n))
        s.assertEqual(s.next(), 3); s.put("FLIGHT_003.TMP"); s.assertEqual(s.next(), 4); s.put("flight_1204.bin"); s.assertEqual(s.next(), 1205)
    def test_first_time_the_deleted_flights_are_found_in_the_events(s):
        s.put("flight_001.bin"); s.put("events.old", "3.1 flight_009.bin complete, 0 records lost\n"); s.put("events.txt", "12.0 flight_007.bin complete, 0 records lost\n1.0 ready\n"); s.assertEqual(s.next(), 10)
    def test_a_file_with_a_higher_number_counts(s):                          # the kept number was erased
        s.put("flight_004.bin"); s.assertEqual(s.next(), 5); os.remove(s.kept); s.assertEqual(s.next(), 5)

if __name__ == "__main__": unittest.main()
