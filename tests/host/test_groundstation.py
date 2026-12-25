"""The ground station page (tools/groundstation.html, FSD 13.2 / B17 / TEL-01..TEL-11).

The page is one HTML file with the frame decoder in its own script block (id="gs-core").
These tests load exactly that JavaScript with node and check it against the C code the
device runs: telib compiles the same tel_logic.c as the firmware, so every frame the
ground station decodes here is a frame built by the device's own encoder. A small
playwright smoke test checks that the page opens from file:// and switches modes.
"""
import json, os, random, re, shutil, subprocess, tempfile, unittest
import telib

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.abspath(os.path.join(HERE, "..", "..", "tools", "groundstation.html"))

HARNESS = r"""
const fs = require('fs');
const src = fs.readFileSync(process.argv[2], 'utf8');
const api = new Function(src + '\n;return {crc16, hexToBytes, bytesToHex, magicVersionByte, frameValid, decodeFrame, parseDongleLine, framesToCsv};')();
const input = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
const out = {};
out.magic = api.magicVersionByte();
out.crc = input.crc.map((h) => api.crc16(api.hexToBytes(h)));
out.roundtrip = input.crc.map((h) => api.bytesToHex(api.hexToBytes(h)));
out.frames = input.frames.map((h) => {
  const b = api.hexToBytes(h);
  return { valid: api.frameValid(b), decoded: api.decodeFrame(b) };
});
out.lines = input.lines.map((line) => {
  const r = api.parseDongleLine(line);
  return { kind: r.kind, why: r.why === undefined ? null : r.why, text: r.text === undefined ? null : r.text,
           mac: r.mac === undefined ? null : r.mac, bytes: r.bytes ? Array.from(r.bytes) : null };
});
out.csv = input.csv === undefined ? null : api.framesToCsv(input.csv);
process.stdout.write(JSON.stringify(out));
"""


class CoreNode(unittest.TestCase):
    """The page's own JavaScript core, loaded with node and checked against telib."""

    @classmethod
    def setUpClass(c):
        if not shutil.which("node"):
            raise unittest.SkipTest("node is not installed")
        with open(PAGE, encoding="utf-8") as f:
            html = f.read()
        m = re.search(r'<script id="gs-core">\n(.*?)</script>', html, re.S)
        c.assertIsNotNone(m, "the gs-core script block is missing from the page")
        c.dir = tempfile.mkdtemp()
        with open(os.path.join(c.dir, "core.js"), "w", encoding="utf-8") as f:
            f.write(m.group(1))
        with open(os.path.join(c.dir, "harness.js"), "w", encoding="utf-8") as f:
            f.write(HARNESS)

    @classmethod
    def tearDownClass(c):
        shutil.rmtree(getattr(c, "dir", ""), ignore_errors=True)

    def js(self, payload):
        with open(os.path.join(self.dir, "in.json"), "w", encoding="utf-8") as f:
            json.dump(payload, f)
        r = subprocess.run(["node", os.path.join(self.dir, "harness.js"),
                            os.path.join(self.dir, "core.js"), os.path.join(self.dir, "in.json")],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    def test_magic_byte(self):
        self.assertEqual(self.js({"crc": [], "frames": [], "lines": []})["magic"], 0xA1)
        self.assertEqual(telib.magic_version_byte(), 0xA1)

    def test_crc_check_vectors(self):                                                    # CRC-16/CCITT-FALSE
        out = self.js({"crc": [(b"123456789").hex(), "", (b"\x00" * 8).hex()], "frames": [], "lines": []})
        self.assertEqual(out["crc"], [0x29B1, 0xFFFF, 0x313E])

    def test_crc_matches_the_c_code_over_random_data(self):                                  # TEL-08: one CRC everywhere
        rng = random.Random(20261225)
        blobs = [bytes(rng.randrange(256) for _ in range(n)) for n in [0, 1, 7, 8, 9, 21, 22, 23, 64, 255, 256, 257, 1000]]
        blobs += [bytes((i * 37 + 11) & 0xFF for i in range(n)) for n in range(0, 64)]
        out = self.js({"crc": [b.hex() for b in blobs], "frames": [], "lines": []})
        for blob, got in zip(blobs, out["crc"]):
            self.assertEqual(got, telib.crc16(blob), f"len {len(blob)}")
        self.assertEqual(out["roundtrip"], [b.hex() for b in blobs])                          # hex round-trips too

    def test_frame_decode_matches_the_c_encoder(self):
        frames = [
            telib.Frame(seq=0, tboot_ms=0, state=0, flags=0, batt_mv=0, height_dm=0, vz_dm_s=0, accel_dm_s2=0, tilt_deg=0, channels=0, events=0),
            telib.Frame(seq=0xFFFF, tboot_ms=0xFFFFFFFF, state=7, flags=0xFF, batt_mv=0xFFFF, height_dm=-32768, vz_dm_s=-32768, accel_dm_s2=0xFFFF, tilt_deg=255, channels=0xFF, events=0xFFFF),
            telib.Frame(seq=0x1234, tboot_ms=0xDEADBEEF, state=3, flags=telib.FLAG_ARMED | telib.FLAG_CONFIG_WARNING, batt_mv=3900, height_dm=-12, vz_dm_s=-1234, accel_dm_s2=5678, tilt_deg=200 % 256, channels=0b101011, events=telib.EVENT_LAUNCH | telib.EVENT_APOGEE),
        ]
        raws = [telib.build_frame(f) for f in frames]
        out = self.js({"crc": [], "frames": [r.hex() for r in raws], "lines": []})
        for f, r, got in zip(frames, raws, out["frames"]):
            self.assertTrue(got["valid"])
            d = got["decoded"]
            self.assertIsNotNone(d)
            self.assertEqual(d["seq"], f.seq)
            self.assertEqual(d["tboot_ms"], f.tboot_ms)
            self.assertEqual(d["state"], f.state)
            self.assertEqual(d["flags"], f.flags)
            self.assertEqual(d["batt_mv"], f.batt_mv)
            self.assertEqual(d["height_dm"], f.height_dm)
            self.assertEqual(d["vz_dm_s"], f.vz_dm_s)
            self.assertEqual(d["accel_dm_s2"], f.accel_dm_s2)
            self.assertEqual(d["tilt_deg"], f.tilt_deg)
            self.assertEqual(d["channels"], f.channels)
            self.assertEqual(d["events"], f.events)

    def test_any_corruption_is_rejected(self):                                                 # TEL-08
        raw = telib.build_frame(telib.Frame(seq=0x0102, tboot_ms=0x03040506, state=4, flags=0x01, batt_mv=4000,
                                            height_dm=123, vz_dm_s=-45, accel_dm_s2=900, tilt_deg=10, channels=0x11, events=0x0003))
        bad = []
        for i in range(telib.FRAME_LEN):
            for bit in (0x01, 0x80):
                b = bytearray(raw)
                b[i] ^= bit
                bad.append(bytes(b).hex())
        bad += [raw[:-1].hex(), (raw + b"\x00").hex(), "00" * telib.FRAME_LEN]                   # truncated, extended, all zero
        out = self.js({"crc": [], "frames": bad, "lines": []})
        for got in out["frames"]:
            self.assertFalse(got["valid"])
            self.assertIsNone(got["decoded"])

    def test_dongle_line_format(self):
        # the dongle prints: T <sender mac 12 hex> <payload 42 hex> <crc 4 hex>, and '# ...' info lines
        mac = "D0CF1309B5C0"
        raw = telib.build_frame(telib.Frame(seq=0x0001, tboot_ms=1500, state=1, flags=0x01, batt_mv=3950,
                                            height_dm=42, vz_dm_s=-7, accel_dm_s2=980, tilt_deg=3, channels=0x01, events=0x0001))
        crc = raw[21] | (raw[22] << 8)                                                          # the frame's own CRC, little-endian value
        good = f"T {mac} {raw[:21].hex()} {crc:04x}"
        broken_crc = f"T {mac} {raw[:21].hex()} {(crc ^ 1):04x}"
        lines = [
            good,
            good + "\r",                                                                                   # a stray carriage return
            broken_crc,
            f"T {mac.lower()} {raw[:21].hex()} {crc:04x}",                                                    # lower-case mac
            "# dongle says hello",
            "#",
            "",
            "T " + mac,                                                                                         # too few fields
            f"T {mac} {raw[:21].hex()} {crc:04x} extra",                                                          # too many fields
            f"T {mac[:-1]} {raw[:21].hex()} {crc:04x}",                                                               # short mac
            f"T {mac} {raw[:20].hex()} {crc:04x}",                                                                        # short payload
            f"T {mac} {raw[:21].hex()} {crc:08x}",                                                                        # long CRC field
            "X not a telemetry line",
            "T " + mac + " " + raw[:21].hex() + " " + "zzzz",                                                          # non-hex CRC
        ]
        out = self.js({"crc": [], "frames": [], "lines": lines})["lines"]
        self.assertEqual(out[0]["kind"], "frame")
        self.assertEqual(out[0]["mac"], "D0:CF:13:09:B5:C0")
        self.assertEqual(bytes(out[0]["bytes"]), raw)                                                                 # the full 23-byte frame is rebuilt
        self.assertEqual(out[1]["kind"], "frame")
        self.assertEqual(out[2]["kind"], "bad")
        self.assertEqual(out[2]["why"], "CRC mismatch")
        self.assertEqual(out[3]["kind"], "frame")
        self.assertEqual(out[3]["mac"], "D0:CF:13:09:B5:C0")
        self.assertEqual((out[4]["kind"], out[4]["text"]), ("info", "dongle says hello"))
        self.assertEqual((out[5]["kind"], out[5]["text"]), ("info", ""))
        for i in (6, 7, 8, 9, 10, 11, 12, 13):
            self.assertEqual(out[i]["kind"], "bad", f"line {i}: {lines[i]!r}")
        self.assertEqual(out[9]["why"], "bad sender address")
        self.assertEqual(out[10]["why"], "bad payload length")

    def test_csv_rows(self):
        frames = [telib.Frame(seq=s, tboot_ms=s * 100, state=s % 8, flags=0, batt_mv=3000 + s, height_dm=s - 100,
                              vz_dm_s=-s, accel_dm_s2=1000, tilt_deg=s % 90, channels=s % 64, events=0) for s in range(5)]
        decoded = []
        for s, f in enumerate(frames):
            raw = telib.build_frame(f)
            decoded.append({"seq": f.seq, "tboot_ms": f.tboot_ms, "t": s * 0.1, "state": f.state, "flags": 0,
                            "batt_mv": f.batt_mv, "height_dm": f.height_dm, "vz_dm_s": f.vz_dm_s,
                            "accel_dm_s2": f.accel_dm_s2, "tilt_deg": f.tilt_deg, "channels": f.channels, "events": 0})
        csv = self.js({"crc": [], "frames": [], "lines": [], "csv": decoded})["csv"]
        rows = csv.strip().split("\n")
        self.assertEqual(rows[0], "seq,tboot_ms,t_s,state,flags,battery_mv,height_m,vz_ms,accel_ms2,tilt_deg,channels,events")
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[1].split(",")[0], "0")
        self.assertEqual(rows[5].split(",")[0], "4")


class PagePlaywright(unittest.TestCase):
    """The page itself opens from file:// and switches modes (TEL-10: no install, no internet)."""

    @classmethod
    def setUpClass(c):
        try:
            from playwright.sync_api import sync_playwright
            c.pw = sync_playwright().start()
            c.browser = c.pw.chromium.launch()
        except Exception:
            raise unittest.SkipTest("playwright is not installed")

    @classmethod
    def tearDownClass(c):
        try:
            c.browser.close()
            c.pw.stop()
        except Exception:
            pass

    def setUp(s):
        ctx = s.browser.new_context(viewport={"width": 900, "height": 800})
        s.addCleanup(ctx.close)
        s.p = ctx.new_page()
        s.errors = []
        s.p.on("pageerror", lambda e: s.errors.append(str(e)))

    def tearDown(s):
        s.assertEqual(s.errors, [])

    def test_opens_and_switches_modes(s):
        s.p.goto("file://" + PAGE)
        s.p.wait_for_selector("#page-flight:not(.hidden)")
        s.assertEqual(s.p.title(), "SkyBean ground station")
        s.assertTrue(s.p.locator("#serial-btn").is_enabled() or s.p.locator("#serial-note").inner_text())
        s.p.click("#tab-platform")
        s.p.wait_for_selector("#page-platform:not(.hidden)")
        s.assertTrue(s.p.locator("#page-flight").get_attribute("class").find("hidden") >= 0)
        s.p.click("#tab-flight")
        s.p.wait_for_selector("#page-flight:not(.hidden)")
        s.assertEqual(s.errors, [])

    def test_playback_of_a_recorded_file(s):
        # a recorded file is the raw frames; the page must decode and chart them (TEL-04, B6)
        s.p.goto("file://" + PAGE)
        frames = []
        for i in range(50):
            f = telib.Frame(seq=i, tboot_ms=1000 + i * 100, state=3 if i > 5 else 1, flags=0x01, batt_mv=4000 - i,
                            height_dm=min(i * 10, 400), vz_dm_s=100 - i * 4, accel_dm_s2=900, tilt_deg=i % 30,
                            channels=0x01 if i == 6 else 0, events=0x0001 if i == 6 else 0)
            frames.append(telib.build_frame(f))
        blob = b"".join(frames)
        tmp = tempfile.NamedTemporaryFile(suffix=".bin", delete=False)
        tmp.write(blob)
        tmp.close() # the browser reads the file from disk, so it must be complete and closed first
        s.addCleanup(os.unlink, tmp.name)
        s.p.set_input_files("#rec-file", tmp.name)
        s.p.wait_for_function("document.querySelectorAll('#events-list li').length >= 1")
        s.assertEqual(s.p.locator("#stat-ok").inner_text(), "50")
        s.assertEqual(s.p.locator("#v-height").inner_text(), "40.0 m")
        s.assertEqual(s.p.locator("#x-height").inner_text(), "40.0 m")
        s.assertEqual(s.errors, [])


    # ---- frames as if they came from the dongle
    def feed(s, frames, mac="D0CF1309B5C0"):
        lines = ""
        for f in frames:
            raw = telib.build_frame(f)
            lines += f"T {mac} {raw[:21].hex()} {raw[21] | raw[22] << 8:04x}\n"
        s.p.evaluate("(t) => feedText(t)", lines)

    @staticmethod
    def flight(n, start=0, boot=1000, **kw):
        base = dict(state=3, flags=1, batt_mv=4000, height_dm=100, vz_dm_s=0, accel_dm_s2=98, tilt_deg=0, channels=0, events=0)
        return [telib.Frame(seq=start + i, tboot_ms=boot + i * 200, **{**base, **kw}) for i in range(n)]

    def record_file(s):
        """A file that, like the real one, only has the data after the writer was closed. fail: the disk is full."""
        s.p.evaluate("""() => {
          window.disk = { data: [], fail: false };
          window.showSaveFilePicker = async () => ({ name: 'flight.bin', createWritable: async (o) => {
            let copy = o && o.keepExistingData ? [...disk.data] : [];
            return { write: async (w) => { if (disk.fail) throw new Error('disk full.'); w.data.forEach((b, i) => { copy[w.position + i] = b; }); },
                     close: async () => { disk.data = copy; }, abort: async () => {} };
          } });
        }""")
        s.p.click("#rec-start")
        s.p.wait_for_selector("#rec-stop:enabled")

    def test_recording_is_in_the_file_without_a_stop(s):                    # TEL-05
        s.p.goto("file://" + PAGE)
        s.record_file()
        s.feed(s.flight(10))
        s.p.wait_for_function("disk.data.length === 230", timeout=8000)
        s.feed(s.flight(5, start=10, boot=3000))
        s.p.wait_for_function("disk.data.length === 345", timeout=8000)
        want = b"".join(telib.build_frame(f) for f in s.flight(10) + s.flight(5, start=10, boot=3000))
        s.assertEqual(bytes(s.p.evaluate("disk.data")), want)

    def test_write_errors_show_and_lose_nothing(s):
        s.p.goto("file://" + PAGE)
        s.record_file()
        s.p.evaluate("disk.fail = true")
        s.feed(s.flight(10))
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.startsWith('NOT SAVED')", timeout=8000)
        s.p.evaluate("disk.fail = false")
        s.p.evaluate("feedText('T D0CF1309B5C0 ' + '00'.repeat(21) + ' 0000\\n')")
        s.p.click("#rec-stop")
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.startsWith('Recorded 10')")
        s.assertEqual(s.p.evaluate("[disk.data.length, recBad]"), [230, 1])
        s.feed(s.flight(5, start=10, boot=3000))                             # after the stop nothing is recorded
        s.assertEqual(s.p.evaluate("memLog.length"), 10)

    def test_time_continues_after_a_restart_in_flight(s):
        s.p.goto("file://" + PAGE)
        s.feed(s.flight(10, start=500, boot=90000))
        s.feed(s.flight(10, start=0, boot=700))
        times = s.p.evaluate("live.store.map((f) => f.t)")
        s.assertEqual(times, sorted(times))
        s.assertGreaterEqual(times[0], 0)
        s.assertIn("RESTARTED", s.p.locator("#events-list").inner_text())
        s.assertEqual(s.p.evaluate("live.recv.lost"), 0)

    def test_playback_never_mixes_with_live(s):
        s.p.goto("file://" + PAGE)
        s.feed(s.flight(3, height_dm=100))
        tmp = tempfile.NamedTemporaryFile(suffix=".bin", delete=False)
        tmp.write(b"".join(telib.build_frame(f) for f in s.flight(20, height_dm=5000)))
        tmp.close()
        s.addCleanup(os.unlink, tmp.name)
        s.p.set_input_files("#rec-file", tmp.name)                          # the craft is sending: refused
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.includes('Disconnect the dongle')")
        s.p.evaluate("lastGoodAt -= 20000")
        s.p.set_input_files("#rec-file", tmp.name)
        s.p.wait_for_selector("#playback:not(.hidden)")
        s.p.wait_for_function("document.querySelector('#v-height').textContent === '500.0 m'")
        s.assertIn("not live", s.p.locator("#live-title").inner_text().lower())
        s.feed(s.flight(1, start=3, boot=1600, height_dm=120))              # the craft sends again: back to live
        s.p.wait_for_function("document.querySelector('#v-height').textContent === '12.0 m'")
        s.assertTrue(s.p.locator("#playback").is_hidden())
        s.assertEqual((s.p.evaluate("live.store.length"), s.p.locator("#x-height").inner_text()), (4, "12.0 m"))


class PageAndCraft(unittest.TestCase):
    """B27, TEL-06, TEL-07, TEL-10: the page opened as a file, with the web server of the craft on another address."""
    setUpClass = classmethod(PagePlaywright.setUpClass.__func__)
    tearDownClass = classmethod(PagePlaywright.tearDownClass.__func__)
    tearDown = PagePlaywright.tearDown

    def setUp(s):
        import fake_device
        s.dev, s.srv = fake_device.serve()
        s.addCleanup(s.srv.server_close)
        s.addCleanup(s.srv.shutdown)
        PagePlaywright.setUp(s)
        s.alerts, s.password = [], s.dev.password()
        s.p.on("dialog", s.dialog)

    def dialog(s, d):
        if d.type == "alert":
            s.alerts.append(d.message)
            d.accept()
        elif "WiFi password" in d.message:
            d.accept(s.password)
        elif "arm code" in d.message:
            d.accept(d.message.split()[-1])
        else:
            d.accept()

    def connect(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-platform")
        s.p.fill("#host-input", f"127.0.0.1:{s.srv.server_port}")
        s.p.click("#connect-btn")
        s.p.wait_for_selector("#cfg-form:not(.hidden)")
        s.p.wait_for_function("document.querySelector('#conn-state').textContent === 'connected'")

    def state(s, text):
        s.p.wait_for_function("(t) => document.querySelector('#p-state').textContent === t", arg=text)

    def test_login_arm_with_code_and_disarm(s):
        s.dev.update({"config_version": 4, "act": {"p0": {"function": "drogue"}}, "bean_webui": {"wifi": {"ap": {"password": "pad-password"}}}}, False)
        s.dev.running = s.password = "pad-password"
        s.connect()
        s.p.click("#arm-btn")
        s.state("ARMED")
        s.p.click("#arm-btn")
        s.state("PRELAUNCH")
        s.assertEqual(s.alerts, [])

    def test_a_refusal_says_why(s):
        s.password = "wrong"
        s.connect()
        s.p.click("#arm-btn")
        s.p.wait_for_function("document.querySelector('#dlg').open && document.querySelector('#dlg-text').textContent === 'wrong password'")
        s.assertEqual(s.dev.state, "PRELAUNCH")

    def test_settings(s):
        s.connect()
        s.p.fill("#c-flight-launch_accel_g", "3")
        s.p.click("#cfg-save")
        s.p.click("#dlg-yes")
        s.p.wait_for_function("cfg && cfg.flight.launch_accel_g === 3")
        s.assertEqual(s.dev.config["flight"]["launch_accel_g"], 3)

    def test_update_asks_first(s):
        s.dev.battery = 3600
        s.dev.ota_pending = True
        s.dev.telemetry_problem = "telemetry: the frames are not sent"
        s.connect()
        s.p.wait_for_selector("#ota-confirm", state="visible")              # B32
        s.assertIn("frames are not sent", s.p.locator("#p-problems").inner_text())
        with tempfile.NamedTemporaryFile(suffix=".bin") as f:
            f.write(bytes(2000))
            f.flush()
            with s.p.expect_event("dialog", lambda d: d.type == "alert"):
                s.p.set_input_files("#ota-file", f.name)
        s.assertIn("battery too low", s.alerts[0])
        s.assertEqual([path for path, _ in s.dev.posts], ["/api/ota?check=1"])

    def test_no_answer_is_not_a_safe_state(s):                              # TEL-03
        s.connect()
        s.state("PRELAUNCH")
        s.dev.silent = True
        s.state("unknown, last seen PRELAUNCH")
        s.assertEqual(s.p.locator("#p-armed").inner_text(), "may be ARMED")
        s.p.click("#disconnect-btn")
        s.assertEqual(s.p.locator("#conn-state").inner_text(), "not connected")

    def test_connecting_twice_leaves_no_timers(s):
        s.p.add_init_script("window.timers = new Set(); const a = setInterval, b = clearInterval; window.setInterval = (...x) => { const i = a(...x); timers.add(i); return i; }; window.clearInterval = (i) => { timers.delete(i); b(i); };")
        s.connect()
        n = s.p.evaluate("timers.size")
        for _ in range(3):
            s.p.click("#connect-btn")
        s.assertEqual(s.p.evaluate("timers.size"), n)


if __name__ == "__main__":
    unittest.main()
