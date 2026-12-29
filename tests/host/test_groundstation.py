"""The ground station page (tools/groundstation.html, FSD 13.2 and 13.2.1 / B17 / B37 / TEL-01..TEL-19).

The page is one HTML file with the frame decoder in its own script block (id="gs-core").
These tests load exactly that JavaScript with node and check it against the C code the
device runs: telib compiles the same tel_logic.c as the firmware, so every frame the
ground station decodes here is a frame built by the device's own encoder. The same block holds
the judgement of the flight, the GO list and the charges that can be live (TEL-16 to TEL-18).
The playwright tests open the page itself from file://, some with the fake device behind it.
"""
import base64, gzip, json, math, os, random, re, shutil, struct, subprocess, tempfile, time, unittest
import gslib, telib
from gslib import P0, P1, P2, P3, flight, settings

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
        self.assertEqual(self.js({"crc": [], "frames": [], "lines": []})["magic"], 0xA2)
        self.assertEqual(telib.magic_version_byte(), 0xA2)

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
            self.assertEqual(d["events"], f.events & 0xFF)                             # the other 8 bits: the next sound (B47)
            self.assertEqual(d["sound"] is None, f.events >> 12 == 0)

    def test_any_corruption_is_rejected(self):                                                 # TEL-08
        raw = telib.build_frame(telib.Frame(seq=0x0102, tboot_ms=0x03040506, state=4, flags=0x01, batt_mv=4000,
                                            height_dm=123, vz_dm_s=-45, accel_dm_s2=900, tilt_deg=10, channels=0x11, events=0x0003))
        bad = []
        for i in range(telib.FRAME_LEN):
            for bit in (0x01, 0x80):
                b = bytearray(raw)
                b[i] ^= bit
                bad.append(bytes(b).hex())
        bad += [raw[:-1].hex(), (raw + b"\x00").hex(), "00" * telib.FRAME_LEN, telib.build_frame_v1(telib.Frame())[:-1].hex()]                   # truncated, extended, all zero
        out = self.js({"crc": [], "frames": bad, "lines": []})
        for got in out["frames"]:
            self.assertFalse(got["valid"])
            self.assertIsNone(got["decoded"])

    def test_dongle_line_format(self):
        self.dongle_line(telib.build_frame_v1)
        self.dongle_line(telib.build_frame)

    def dongle_line(self, build):
        # the dongle prints: T <sender mac 12 hex> <payload 54 hex> <crc 4 hex>, and '# ...' info lines
        mac = "D0CF1309B5C0"
        raw = build(telib.Frame(seq=0x0001, tboot_ms=1500, state=1, flags=0x01, batt_mv=3950,
                                            height_dm=42, vz_dm_s=-7, accel_dm_s2=980, tilt_deg=3, channels=0x01, events=0x0001))
        crc = raw[-2] | (raw[-1] << 8)                                                          # the frame's own CRC, little-endian value
        good = f"T {mac} {raw[:-2].hex()} {crc:04x}"
        broken_crc = f"T {mac} {raw[:-2].hex()} {(crc ^ 1):04x}"
        lines = [
            good,
            good + "\r",                                                                                   # a stray carriage return
            broken_crc,
            f"T {mac.lower()} {raw[:-2].hex()} {crc:04x}",                                                    # lower-case mac
            "# dongle says hello",
            "#",
            "",
            "T " + mac,                                                                                         # too few fields
            f"T {mac} {raw[:-2].hex()} {crc:04x} extra",                                                          # too many fields
            f"T {mac[:-1]} {raw[:-2].hex()} {crc:04x}",                                                               # short mac
            f"T {mac} {raw[:-3].hex()} {crc:04x}",                                                                        # short payload
            f"T {mac} {raw[:-2].hex()} {crc:08x}",                                                                        # long CRC field
            "X not a telemetry line",
            "T " + mac + " " + raw[:-2].hex() + " " + "zzzz",                                                          # non-hex CRC
        ]
        out = self.js({"crc": [], "frames": [], "lines": lines})["lines"]
        self.assertEqual(out[0]["kind"], "frame")
        self.assertEqual(out[0]["mac"], "D0:CF:13:09:B5:C0")
        self.assertEqual(bytes(out[0]["bytes"]), raw)                                                                 # the full frame is rebuilt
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
        self.assertEqual(rows[0], "seq,tboot_ms,t_s,state,flags,battery_mv,height_m,vz_ms,accel_ms2,tilt_deg,channels,events,turn_w,turn_x,turn_y,turn_z")
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[1].split(",")[0], "0")
        self.assertEqual(rows[5].split(",")[0], "4")


class PagePlaywright(unittest.TestCase):
    """The page itself opens from file:// and switches tabs (TEL-10: no install, no internet)."""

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
        ctx = s.browser.new_context(viewport={"width": 1366, "height": 650})
        s.addCleanup(ctx.close)
        s.p = ctx.new_page()
        s.errors = []
        s.p.on("pageerror", lambda e: s.errors.append(str(e.stack)))

    def tearDown(s):
        s.assertEqual(s.errors, [])

    def test_opens_and_switches_tabs(s):                                    # TEL-12
        s.p.goto("file://" + PAGE)
        s.assertEqual(s.p.title(), "SkyBean ground station")
        for tab in ("arm", "flight", "post", "logs", "config"):
            s.p.click("#tab-" + tab)
            s.assertEqual(s.p.evaluate("[...document.querySelectorAll('main > section:not(.hidden)')].map((e) => e.id)"), ["page-" + tab])
        s.p.click("#b-radio")
        s.assertTrue(s.p.locator("#serial-btn").is_enabled() or s.p.locator("#serial-note").inner_text())

    def test_nothing_stops_the_page(s):                                     # TEL-15: alert, confirm and prompt stop the age and the reception
        with open(PAGE, encoding="utf-8") as f:
            code = re.sub(r"/\*[\s\S]*?\*/|//.*", "", "".join(re.findall(r"<script[^>]*>(.*?)</script>", f.read(), re.S)))
        s.assertEqual(re.findall(r"(?<![\w.])(?:window\.)?(?:alert|confirm|prompt)\(", code), [])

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
        s.p.wait_for_function("view.events.length >= 1")
        s.assertEqual(s.p.locator("#stat-ok").inner_text(), "50")
        s.assertEqual(s.p.locator("#tab-config").get_attribute("class"), "tab active")          # playing a file does not jump (13.2.1)
        s.p.click("#tab-flight")
        s.assertEqual(s.p.locator("#v-height").inner_text(), "40.0 m")
        s.assertEqual(s.p.locator("#hero-max").inner_text(), "40.0 m")
        s.assertEqual(s.errors, [])


    # ---- frames as if they came from the dongle
    def feed(s, frames, mac="D0CF1309B5C0"):
        s.p.evaluate("(t) => feedText(t)", gslib.lines(frames, mac))

    @staticmethod
    def level(n, start=0, boot=1000, **kw):
        base = dict(state=3, flags=1, batt_mv=4000, height_dm=100, vz_dm_s=0, accel_dm_s2=98, tilt_deg=0, channels=0, events=0)
        return [telib.Frame(seq=start + i, tboot_ms=boot + i * 200, **{**base, **kw}) for i in range(n)]

    # A folder whose files, like the real ones, only have the data after the writer was closed. disk.fail: the disk is full
    FOLDER = """() => {
      window.disk = { files: {}, fail: false, last: () => Object.values(disk.files).at(-1) || [] };
      folder = { name: 'Flights', getFileHandle: async (name, o) => {
        if (!(name in disk.files)) { if (!o || !o.create) throw Object.assign(new Error('none'), { name: 'NotFoundError' }); disk.files[name] = []; }
        return { name, createWritable: async (o) => {
          const copy = o && o.keepExistingData ? [...disk.files[name]] : [];
          return { write: async (w) => { if (disk.fail) throw new Error('disk full.'); w.data.forEach((b, i) => { copy[w.position + i] = b; }); },
                   close: async () => { disk.files[name] = copy; }, abort: async () => {} }; } };
      } };
      folderOk = true;
    }"""

    def record_file(s):
        s.p.evaluate(s.FOLDER)
        s.p.click("#b-rec")
        s.p.click("#rec-start")
        s.p.wait_for_function("rec && rec.handle")

    def test_recording_is_in_the_file_without_a_stop(s):                    # TEL-05
        s.p.goto("file://" + PAGE)
        s.record_file()
        s.feed(s.level(10))
        s.p.wait_for_function("disk.last().length === 290", timeout=8000)
        s.feed(s.level(5, start=10, boot=3000))
        s.p.wait_for_function("disk.last().length === 435", timeout=8000)
        want = b"".join(telib.build_frame(f) for f in s.level(10) + s.level(5, start=10, boot=3000))
        s.assertEqual(bytes(s.p.evaluate("disk.last()")), want)

    def test_write_errors_show_and_lose_nothing(s):
        s.p.goto("file://" + PAGE)
        s.record_file()
        s.p.evaluate("disk.fail = true")
        s.feed(s.level(10))
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.startsWith('NOT SAVED')", timeout=8000)
        s.p.evaluate("disk.fail = false")
        s.p.evaluate("feedText('T D0CF1309B5C0 ' + '00'.repeat(27) + ' 0000\\n')")
        s.p.click("#b-rec")                                                  # the launch opened the Flight tab
        s.p.click("#rec-stop")
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.startsWith('Recorded 10')")
        s.assertEqual(s.p.evaluate("[disk.last().length, lastRec.bad]"), [290, 1])
        s.feed(s.level(5, start=10, boot=3000))                             # stopped by hand: it does not start again in this flight
        s.assertEqual(s.p.evaluate("[rec, lastRec.log.length]"), [None, 10])

    def test_every_flight_has_its_own_file(s):                              # B42
        s.p.goto("file://" + PAGE)
        s.p.evaluate(s.FOLDER)
        one, two = flight(), flight(seq=2000, boot=900_000)
        off = [telib.Frame(seq=1900, tboot_ms=800_000, state=0, flags=0, batt_mv=3950, accel_dm_s2=98)]
        s.feed(one)                                                          # nobody pressed a button
        s.p.wait_for_function("rec && rec.handle")
        s.feed(off)                                                          # "Ready for next flight"
        s.p.wait_for_function("!rec && document.querySelector('#rec-status').textContent.startsWith('Recorded')")
        s.feed(two)
        s.p.wait_for_function("rec && rec.handle")
        s.feed(flight(seq=5000, boot=2_000_000)[:20])                        # armed again without that frame
        s.p.wait_for_function("Object.values(disk.files).filter((f) => f.length).length === 3", timeout=9000)
        raw = lambda fs: b"".join(telib.build_frame(f) for f in fs)
        s.assertEqual([bytes(f) for f in s.p.evaluate("Object.values(disk.files)")], [raw(one + off), raw(two), raw(flight(seq=5000, boot=2_000_000)[:20])])
        s.assertRegex(s.p.evaluate("Object.keys(disk.files)[0]"), r"^skybean_\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d\.bin$")

    def test_without_a_folder_the_flight_is_downloaded(s):
        s.p.goto("file://" + PAGE)
        fs = flight()
        with s.p.expect_download() as d:
            s.feed(fs + [telib.Frame(seq=len(fs), tboot_ms=fs[-1].tboot_ms + 200, state=0, flags=0, batt_mv=3950, accel_dm_s2=98)])
        with open(d.value.path(), "rb") as f:
            s.assertEqual(len(f.read()), 29 * (len(fs) + 1))
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.includes('Downloads folder')")

    def test_the_flight_goes_to_the_downloads_after_the_landing(s):         # B42: nobody has to press anything
        s.p.goto("file://" + PAGE)
        fs = flight(after=9)
        with s.p.expect_download(timeout=9000) as d:
            s.feed(fs)
        with open(d.value.path(), "rb") as f:
            s.assertEqual(f.read(), b"".join(telib.build_frame(x) for x in fs))
        s.assertRegex(d.value.suggested_filename, r"^skybean_\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d\.bin$")
        got = []
        s.p.on("download", got.append)
        s.feed([telib.Frame(seq=len(fs), tboot_ms=fs[-1].tboot_ms + 200, state=0, flags=0, batt_mv=3950, accel_dm_s2=98)])
        s.p.wait_for_function("!rec")
        s.p.wait_for_timeout(500)
        s.assertEqual(got, [])                                               # not twice
        s.assertFalse(s.p.evaluate("!window.dispatchEvent(new Event('beforeunload', { cancelable: true }))"))

    def test_a_flight_survives_a_closed_page(s):                            # B42
        s.p.goto("file://" + PAGE)
        fs = flight()[:120]
        s.feed(fs)
        s.p.wait_for_function("rec && rec.backedUp === 120", timeout=9000)
        two = s.p.context.new_page()
        two.goto("file://" + PAGE)
        two.wait_for_timeout(700)
        s.assertFalse(two.evaluate("dlg.open"))                              # the first page still records it
        s.p.close(run_before_unload=False)
        two.reload()
        two.wait_for_function("dlg.open && document.querySelector('#dlg-title').textContent === 'A flight was not saved'")
        with two.expect_download() as d:
            two.click("#dlg-yes")
        with open(d.value.path(), "rb") as f:
            s.assertEqual(f.read(), b"".join(telib.build_frame(x) for x in fs))
        two.wait_for_timeout(300)
        two.reload()
        two.wait_for_timeout(700)
        s.assertFalse(two.evaluate("dlg.open"))

    def test_choosing_a_folder(s):                                          # Chrome refuses Documents itself: seen by David on 2026-12-29
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-arm")
        s.p.evaluate("window.picked = 0; window.showDirectoryPicker = async () => { picked++; throw new DOMException('', 'AbortError'); }; recStatus()")
        yellow = lambda: s.p.evaluate("$('rec-card').classList.contains('todo')")
        s.assertTrue(yellow())
        s.p.click("#rec-folder")
        s.assertIn("INSIDE your Documents", s.p.locator("#dlg-text").inner_text())
        s.p.click("#dlg-yes")
        s.p.wait_for_function("picked === 1")
        s.p.evaluate(s.FOLDER)
        s.p.evaluate("recStatus()")
        s.assertFalse(yellow())

    def test_sounds(s):                                                     # B45
        s.p.goto("file://" + PAGE)
        s.p.evaluate("window.heard = []; play = (name) => heard.push(name); 0")
        fs = flight()
        at = lambda state: next(i for i, f in enumerate(fs) if f.state == state)
        s.p.wait_for_timeout(350)
        s.feed([telib.Frame(seq=0, tboot_ms=1000, state=0, flags=0, batt_mv=3950, accel_dm_s2=98)])
        s.p.wait_for_timeout(350)
        for to in (3, at(gslib.ASCENT) + 1, at(gslib.DROGUE) + 1, at(gslib.MAIN) + 1, len(fs)):
            s.feed(fs[s.p.evaluate("live.store.length") - 1:to])
            s.p.wait_for_timeout(350)
        s.assertEqual(s.p.evaluate("heard"), ["armedPyro", "launch", "apogee", "chute", "chute", "search"])      # older firmware announces nothing

    def test_the_tunes_are_those_of_the_craft(s):                           # B47
        import firmwarelib as fw
        s.p.goto("file://" + PAGE)
        starts = lambda tune: [(sum(ms for _, ms in tune[:i]), f) for i, (f, _) in enumerate(tune) if f]
        names, tunes, height = s.p.evaluate("[CRAFT_SOUNDS, TUNES, heightTune(102)]")
        flown = (fw.ARMED, (fw.LAUNCH, 5000, 0), (fw.ASCENT, 5900, 0), (fw.DROGUE, 9000, 0), (fw.DROGUE, 9100, 1), (fw.LANDED, 15000, 0))
        checked = set()
        for a, kw in ((flown, {}), ((fw.ARMED,), dict(pyros=True)), ((fw.PRELAUNCH,), dict(saved=True, battery=1, fault=True)), ((fw.ARMED, (fw.PRELAUNCH, 5000, 0)), {})):
            heard, said = fw.sounds(*a, **kw)
            for i, (_, k, at) in enumerate(said[:-1]):
                if not k or said[i + 1][0] < at:
                    continue
                want = starts(height if names[k] == "height" else tunes[names[k]])
                s.assertEqual([(t - at, f) for t, f in heard if at <= t < said[i + 1][0]], want, names[k])
                checked.add(names[k])
        s.assertEqual(checked, set(names[1:]) - {"critical"})

    def test_the_sound_in_a_frame(s):                                       # B47: 8 bits, for every distance
        s.p.goto("file://" + PAGE)
        cases = [(k, at, now) for k in (1, 5, 12) for at in range(100000, 104250, 250) for now in range(at - 3200, at + 1300, 90)]
        want = [[k, at] if -1000 <= at - now <= 2750 else None for k, at, now in cases]
        got = s.p.evaluate("(l) => l.map(([b, t]) => { const x = soundInFrame(b, t); return x && [x.id, x.at]; })", [(telib.sound(*c) >> 8, c[2]) for c in cases])
        s.assertEqual(got, want)
        s.assertEqual(telib.sound(0, 1000, 1000), 0)
        f = telib.Frame(seq=1, tboot_ms=50000, state=1, flags=1, batt_mv=4000, events=telib.sound(2, 50500, 50000) | 3)
        s.assertEqual(s.p.evaluate("(h) => { const f = decodeFrame(Uint8Array.from(h)); return [f.events, f.sound]; }", list(telib.build_frame(f))), [3, {"id": 2, "at": 50500}])

    def test_the_sounds_come_at_the_moment_of_the_craft(s):                 # B47: a radio with a delay that changes, and lost frames
        s.p.goto("file://" + PAGE)
        s.p.mouse.click(5, 5)
        got = s.p.evaluate("""async () => {
          const zero = performance.now() - 100000, clock = () => performance.now() - zero, heard = [], late = (ms) => new Promise((r) => setTimeout(r, ms));
          sound = (tune, when) => { heard.push([CRAFT_SOUNDS.findIndex((n) => TUNES[n] === tune), clock() + (when - audio.currentTime + (audio.outputLatency || 0)) * 1000]); return []; };
          const plan = [[1, 100500], [1, 102500], [8, 103750], [9, 105250]];
          for (let i = 0; clock() < 105800; i++) {
            const now = clock(), x = plan.find(([, at]) => at > now - 300), sent = { id: x ? x[0] : 0, at: x ? x[1] : 0 };
            if (i % 4 !== 2) setTimeout(() => hearCraft(sent.id ? sent : null, Math.floor(now), 'ARMED', 'frame'), 5 + (i * 37) % 60);
            await late(200);
          }
          return heard; }""")
        s.assertEqual([k for k, _ in got], [1, 1, 8, 9])
        for (_, t), at in zip(got, (100500, 102500, 103750, 105250)):
            s.assertLess(abs(t - at), 60, got)

    def test_the_tilt_of_a_craft_log_goes_on_after_the_highest_point(s):    # TEL-22
        import test_skybean_flights as real
        s.p.goto("file://" + PAGE)
        for n, rest in ((1, 148.6), (2, 165.2)):                             # from gravity, after the impact: with the nose down in the grass
            fs = s.p.evaluate("(t) => readCraftLog(Uint8Array.from(atob(t), (c) => c.charCodeAt(0))).frames.map((f) => [f.state, f.tilt_deg, f.tilt_known, Math.acos(qrot(f.turn, [0, 0, 1])[2]) * 180 / Math.PI])", base64.b64encode(real.load(f"flight{n}")).decode())
            s.assertTrue(all(f[2] for f in fs))
            s.assertLess(max(abs(f[1] - f[3]) for f in fs if f[0] in (2, 3)), 5)          # as the craft calculated it itself
            s.assertGreater(len({f[1] for f in fs if f[0] == 5}), 20)
            s.assertLess(max(abs(f[1] - rest) for f in fs[-300:]), 3)

    def test_the_sound_can_be_off(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-config")
        s.p.evaluate("window.heard = 0; sound = () => heard++; 0")
        s.p.evaluate("play('armed')")
        s.p.uncheck("#sound-on")
        s.p.evaluate("play('armed')")
        s.assertEqual(s.p.evaluate("heard"), 1)
        s.p.reload()
        s.assertFalse(s.p.is_checked("#sound-on"))

    def test_time_continues_after_a_restart_in_flight(s):
        s.p.goto("file://" + PAGE)
        s.feed(s.level(10, start=500, boot=90000))
        s.feed(s.level(10, start=0, boot=700))
        times = s.p.evaluate("live.store.map((f) => f.t)")
        s.assertEqual(times, sorted(times))
        s.assertGreaterEqual(times[0], 0)
        s.assertIn("RESTARTED", s.p.locator("#events-list").inner_text())
        s.assertEqual(s.p.evaluate("live.recv.lost"), 0)

    def test_lost_frames(s):                                               # m12, m13 of the review of 2026-12-26
        s.p.goto("file://" + PAGE)
        lost = lambda *frames: (s.p.evaluate("forgetLive()"), [s.feed(f) for f in frames], s.p.evaluate("live.recv.lost"))[-1]
        s.assertEqual(lost(s.level(5), s.level(5, start=2005, boot=401000)), 2000)                       # 400 s without radio
        s.assertEqual(lost(s.level(5), s.level(1, start=3, boot=1600), s.level(1, start=5, boot=2000)), 1)  # a late frame is not 65 000 lost ones
        s.assertEqual(lost(s.level(5, state=0), s.level(5, start=900, boot=180000)), 0)                   # disarmed: nothing was sent
        s.assertEqual(lost(s.level(1, start=65535), s.level(1, start=1, boot=1400)), 1)                   # the number starts again
        s.p.evaluate("""() => { const f = live.store[0]; live.store = new Array(300000).fill(f); forgetLive(); }""")
        s.assertGreaterEqual(s.p.evaluate("earlier.length"), 300000)

    def test_a_recording_in_memory_is_not_lost(s):                         # m17
        s.p.goto("file://" + PAGE)
        asks = lambda: s.p.evaluate("!window.dispatchEvent(new Event('beforeunload', { cancelable: true }))")
        s.feed(s.level(5, state=1))
        s.p.wait_for_function("rec")
        s.assertFalse(asks())                                                # nothing flew yet
        s.feed(s.level(5, start=5, boot=2000))
        s.assertTrue(asks())
        with s.p.expect_download():
            s.p.evaluate("document.querySelector('#rec-bin').click()")
        s.assertFalse(asks())
        s.feed(s.level(5, start=10, boot=3000))
        s.assertTrue(asks())
        with s.p.expect_download():                                          # a flight in memory goes to the disk by itself
            s.p.evaluate("document.querySelector('#rec-stop').click()")
        s.p.wait_for_function("document.querySelector('#rec-status').textContent.includes('is in your Downloads folder')")
        s.assertFalse(asks())

    # ---- the log of the craft in the page
    def open_file(s, data, name="flight_007.bin"):
        s.p.set_input_files("#rec-file", dict(name=name, mimeType="application/octet-stream", buffer=data))

    def test_the_page_reads_a_craft_log_like_the_others(s):                 # B42: the real flights of 2026-12-28
        import test_skybean_flights as real
        from test_log import flightlog, py_csv
        s.p.goto("file://" + PAGE)
        for n in real.FLIGHTS:
            b = real.load(f"flight{n}")
            want, info, damaged = flightlog.summary(b), py_csv(b)[1], bytearray(b)
            got = s.p.evaluate("""(t) => { const { frames, info, summary, settings } = readCraftLog(Uint8Array.from(atob(t), (c) => c.charCodeAt(0)));
              return { info, summary, settings, frames: frames.map((f) => [f.log_t, f.height_dm / 10, f.state, f.accel_dm_s2 / 10]) }; }""", base64.b64encode(b).decode())
            s.assertEqual((got["info"]["firmware"], got["info"]["damaged"], got["info"]["dropped"], got["settings"]), (info["firmware"], 0, info["dropped"], None))
            s.assertEqual(set(got["summary"]), set(want))
            for k, v in want.items():
                s.assertAlmostEqual(got["summary"][k], v, 3, (n, k))
            est = [((t - info["launch"]) / 1e4, struct.unpack_from("<i", r, 5)[0] / 100) for typ, t, r in flightlog.records(b) if typ == "E"]
            for t, h, _, _ in [f for f in got["frames"] if f[0] <= est[-1][0]][::37]:                        # on the line between the two estimates around it
                (t0, h0), (t1, h1) = max((e for e in est if e[0] <= t + 1e-6), key=lambda e: e[0]), min((e for e in est if e[0] >= t - 1e-6), key=lambda e: e[0])
                s.assertAlmostEqual(h, h0 + (h1 - h0) * ((t - t0) / (t1 - t0) if t1 > t0 else 0), 1)
            raw = [((t - info["launch"]) / 1e4, math.dist((0, 0, 0), struct.unpack_from("<3h", r, 5)) * info["accel_lsb"]) for typ, t, r in flightlog.records(b) if typ == "I"]
            top = max(raw, key=lambda x: x[1])                                # the impact lasts a few milliseconds: no peak gets lost
            s.assertAlmostEqual(max(f[3] for f in got["frames"]), top[1], 1)
            s.assertTrue(any(abs(f[3] - top[1]) < .1 and 0 <= f[0] - top[0] <= .021 for f in got["frames"]))
            for e in info["events"]:                                          # every change of the phase, within one step
                if e["type"] == "state":
                    s.assertTrue(any(flightlog.STATES[f[2]] == e["to"] and abs(f[0] - e["t"]) < .03 for f in got["frames"]) or e["t"] < got["frames"][0][0], e)
            damaged[2000] ^= 1
            s.assertGreater(s.p.evaluate("(t) => readCraftLog(Uint8Array.from(atob(t), (c) => c.charCodeAt(0))).info.damaged", base64.b64encode(damaged).decode()), 0)

    def test_open_a_craft_log_with_its_settings(s):                         # LOG-12
        import configlib, test_log
        import test_skybean_flights as real
        cfg = settings(p0="drogue", p1="main")
        cfg["flight"]["main_altitude_m"] = 123
        b = real.load("flight2")
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-post")
        s.open_file(b)
        s.p.wait_for_function("document.querySelector('#play-note').textContent.includes('needs newer firmware')")
        s.assertTrue(s.p.locator("#flown-with").is_disabled())
        s.open_file(b[:80] + test_log.settings(configlib.for_log(cfg)) + b[80:])
        s.p.wait_for_function("view.settings")
        s.p.wait_for_function("!document.querySelector('#flown-with').disabled")
        s.p.click("#flown-with")
        words = s.p.locator("#dlg-list").inner_text()
        s.assertIn("P0", words)
        s.assertIn("Main parachute height: 123 m", words)
        s.p.click("#dlg-yes, #dlg-no >> visible=true")
        s.assertIn("31.", s.p.locator("#results").inner_text())
        s.p.click("#tab-flight")
        s.p.wait_for_function("document.querySelector('#hero-max').textContent.startsWith('31.')")

    def test_a_wrong_file_says_so(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-post")
        import test_skybean_flights as real
        broken = bytearray(real.load("flight1"))
        broken[10] ^= 1
        for data, words in ((b"\x89PNG" + bytes(500), "no flight in it"), (b"", "no flight in it"), (bytes(broken), "not a flight log")):
            s.open_file(data, "holiday.bin")
            s.p.wait_for_function("dlg.open")
            s.assertEqual(s.p.locator("#dlg-title").inner_text(), "This file cannot be opened")
            s.assertIn(words, s.p.locator("#dlg-text").inner_text())
            s.p.click("#dlg-no")
            s.assertTrue(s.p.evaluate("view === live"))

    # ---- zoom
    def spans(s):
        return s.p.evaluate("['chart-h', 'chart-v', 'chart-a', 'chart-t'].map((id) => { const c = document.getElementById(id).span; return [c.x0, c.x1]; })")

    def test_zoom(s):                                                       # B42: all charts together
        s.p.goto("file://" + PAGE)
        s.p.evaluate("(b) => openFlight(readFlight(Uint8Array.from(atob(b), (c) => c.charCodeAt(0)), 'a.bin'))", base64.b64encode(b"".join(map(telib.build_frame, flight()))).decode())
        s.p.click("#tab-flight")
        s.p.wait_for_function("document.querySelector('#chart-h').span")
        whole = s.spans()
        s.assertEqual(len(set(map(tuple, whole))), 1)
        box = s.p.locator("#chart-v").bounding_box()
        y = box["y"] + box["height"] / 2
        s.p.mouse.move(box["x"] + box["width"] * .3, y)
        s.p.mouse.down()
        s.p.mouse.move(box["x"] + box["width"] * .5, y, steps=4)
        s.p.mouse.up()
        s.p.wait_for_selector(".zoom-reset >> visible=true")
        s.p.wait_for_timeout(100)
        part = s.spans()
        s.assertEqual(len(set(map(tuple, part))), 1)
        width = whole[0][1] - whole[0][0]
        s.assertTrue(.15 * width < part[0][1] - part[0][0] < .3 * width, (whole, part))
        s.p.mouse.wheel(0, -100)
        s.p.wait_for_timeout(100)
        s.assertAlmostEqual(s.spans()[0][1] - s.spans()[0][0], .8 * (part[0][1] - part[0][0]), 3)
        for _ in range(30):
            s.p.mouse.wheel(0, 100)
        s.p.wait_for_timeout(100)
        s.assertGreaterEqual(s.spans()[0][0], 0)                              # never past the ends
        s.p.locator("#chart-h").dblclick()
        s.p.wait_for_selector(".zoom-reset >> visible=true", state="detached")
        s.assertEqual(s.spans(), whole)

    def test_the_graphs_end_after_the_touchdown(s):                         # the real flight: LANDED came minutes later
        import test_skybean_flights as real
        s.p.goto("file://" + PAGE)
        s.p.evaluate("(b) => openFlight(readFlight(Uint8Array.from(atob(b), (c) => c.charCodeAt(0)), 'a.bin'))", base64.b64encode(real.load("radio1")).decode())
        got = s.p.evaluate("[span(view, true).x1 - view.tr.steps.launch.t, lastFrame(view).t - view.tr.steps.launch.t]")
        s.assertLess(got[0], 20)
        s.assertGreater(got[1], got[0])

    def test_playback_never_mixes_with_live(s):
        s.p.goto("file://" + PAGE)
        s.feed(s.level(3, height_dm=100))
        tmp = tempfile.NamedTemporaryFile(suffix=".bin", delete=False)
        tmp.write(b"".join(telib.build_frame(f) for f in s.level(20, height_dm=5000)))
        tmp.close()
        s.addCleanup(os.unlink, tmp.name)
        s.p.set_input_files("#rec-file", tmp.name)                          # the craft is sending: refused
        s.p.wait_for_function("document.querySelector('#play-note').textContent.includes('Disconnect the dongle')")
        s.p.evaluate("lastGoodAt -= 20000")
        s.p.set_input_files("#rec-file", tmp.name)
        s.p.wait_for_selector("#playback:not(.hidden)")
        s.p.wait_for_function("document.querySelector('#v-height').textContent === '500.0 m'")
        s.assertIn("not live", s.p.locator("#live-title").inner_text().lower())
        s.feed(s.level(1, start=3, boot=1600, height_dm=120))              # the craft sends again: back to live
        s.p.wait_for_function("document.querySelector('#v-height').textContent === '12.0 m'")
        s.assertTrue(s.p.locator("#playback").is_hidden())
        s.assertEqual((s.p.evaluate("live.store.length"), s.p.locator("#hero-max").inner_text()), (4, "12.0 m"))


class PageAndCraft(unittest.TestCase):
    """B27, TEL-06, TEL-07, TEL-10: the page opened as a file, with the web server of the craft on another address."""
    setUpClass = classmethod(PagePlaywright.setUpClass.__func__)
    tearDownClass = classmethod(PagePlaywright.tearDownClass.__func__)
    tearDown = PagePlaywright.tearDown
    feed = PagePlaywright.feed
    level = staticmethod(PagePlaywright.level)

    def setUp(s):
        import fake_device
        s.dev, s.srv = fake_device.serve()
        s.addCleanup(s.srv.server_close)
        s.addCleanup(s.srv.shutdown)
        PagePlaywright.setUp(s)
        s.password = s.dev.password()
        s.p.on("dialog", lambda d: s.errors.append("a window that stops the page: " + d.message))

    def connect(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#b-wifi")
        s.p.fill("#host-input", f"127.0.0.1:{s.srv.server_port}")
        s.p.click("#connect-btn")
        s.p.wait_for_selector("#cfg-form:not(.hidden)", state="attached")
        s.p.wait_for_function("document.querySelector('#conn-state').textContent === 'connected'")
        s.p.click("#conn-close")

    def test_the_sound_over_wifi(s):                                        # B47
        s.connect()
        s.p.mouse.click(5, 5)
        s.p.evaluate("window.heard = []; sound = (tune) => { heard.push(JSON.stringify(tune)); return []; }; 0")
        s.dev.sensors["snd"] = [4, int((time.time() - s.dev.boot) * 1000) // 250 * 250 + 1000]
        s.p.wait_for_timeout(2000)
        s.assertEqual(s.p.evaluate("heard.map((x) => x === JSON.stringify(TUNES.low))"), [True])
        s.p.evaluate("$('sound-on').checked = false")
        s.dev.sensors["snd"] = [4, int((time.time() - s.dev.boot) * 1000) // 250 * 250 + 1000]
        s.p.wait_for_timeout(1500)
        s.assertEqual(s.p.evaluate("heard.length"), 1)

    def main(s, label):
        """The large button, when it says this"""
        s.p.wait_for_function("(t) => { const b = document.querySelector('#main-btn'); return b.textContent === t && !b.disabled; }", arg=label, timeout=8000)
        s.p.click("#main-btn")

    def dialog(s, title, answer=None, button="yes"):
        """Waits for the question with this title and answers it"""
        s.p.wait_for_function("(t) => dlg.open && document.querySelector('#dlg-title').textContent === t", arg=title)
        words = s.p.locator("#dlg-text").inner_text()
        if answer is not None:
            s.p.fill("#dlg-input", answer(words) if callable(answer) else answer)
        s.p.click("#dlg-" + button)
        return words

    def arm(s):
        s.p.click("#tab-arm")
        s.main("Arm…")
        s.dialog("Log in to the craft", s.password)
        s.dialog("Arm code", lambda words: words.split()[-1])
        s.state("ARMED")

    def pyros(s, **functions):
        cfg = settings(**functions)
        cfg["bean_webui"]["wifi"]["ap"]["password"] = "pad-password"
        cfg["telemetry"]["enabled"] = True
        s.assertEqual(s.dev.update(cfg, False)[0], 200)
        s.dev.running = s.password = "pad-password"
        s.dev.restart = False

    def boot(s):
        """The clock of the craft now: with this the page knows that frames and WiFi are of the same craft"""
        return int((time.time() - s.dev.boot) * 1000)

    def now(s, frame):
        """The craft is at the moment of this frame, also over WiFi. The tests send minutes of frames at once"""
        s.dev.boot = time.time() - frame.tboot_ms / 1000
        s.p.wait_for_function("(t) => statusFresh() && Math.abs(uptime + statusAge() * 1000 - t) < 2500", arg=frame.tboot_ms, timeout=8000)

    def state(s, text):
        s.p.wait_for_function("(t) => document.querySelector('#p-state').textContent === t", arg=text)

    def test_login_arm_with_code_and_disarm(s):
        s.pyros(p0="drogue")
        s.connect()
        s.arm()
        s.main("Next: Flight")
        s.main("Disarm…")
        s.dialog("Disarm the craft?")
        s.state("PRELAUNCH")

    def test_one_button_through_the_whole_flight(s):                        # B42
        s.p.goto("file://" + PAGE)
        s.main("Connect…")
        s.pyros(p0="drogue", p1="main")
        s.connect()
        place = lambda: s.p.evaluate("(() => { const r = document.querySelector('#main-btn').getBoundingClientRect(); return [r.x, r.y, r.width, r.height]; })()")
        places = [place()]
        s.p.evaluate("""() => { const f = fields.get('flight.main_altitude_m').box.querySelector('input'); f.value = '140'; f.dispatchEvent(new Event('input', { bubbles: true })); f.dispatchEvent(new Event('change', { bubbles: true })); }""")
        s.main("Save and continue")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("dlg.open || tab === 'arm'")
        if s.p.evaluate("dlg.open"):
            s.p.click("#dlg-yes")
        s.p.wait_for_function("tab === 'arm'")
        s.assertEqual(s.dev.config["flight"]["main_altitude_m"], 140)
        places.append(place())
        s.main("Arm…")
        s.dialog("Arm code", lambda words: words.split()[-1])
        s.state("ARMED")
        s.main("Next: Flight")
        places.append(place())
        s.p.wait_for_function("document.querySelector('#main-btn').textContent === 'Disarm…'")
        fs = flight(boot=s.boot())
        s.feed(fs)
        s.dev.state = "LANDED"
        s.now(fs[-1])
        s.main("Landed: go to Post-flight")
        places.append(place())
        s.main("Ready for next flight")
        s.dialog("Ready for next flight?")
        s.p.wait_for_function("tab === 'config'")
        s.assertEqual(len(set(map(tuple, places))), 1)

    def test_a_double_click_does_one_step(s):
        s.pyros(p0="drogue")
        s.connect()
        s.p.wait_for_function("(() => { const b = document.querySelector('#main-btn'); return b.textContent === 'Next: Arming' && !b.disabled; })()")
        s.p.dblclick("#main-btn")                                            # the second click falls on "Arm…"
        s.p.wait_for_timeout(300)
        s.assertEqual(s.p.evaluate("[tab, dlg.open, !!arming]"), ["arm", False, False])
        s.assertEqual(s.dev.posts, [])

    def test_lost_in_the_air_then_found(s):
        s.pyros(p0="drogue")
        s.connect()
        s.dev.state = "ARMED"
        s.state("ARMED")
        fs = flight(boot=s.boot())
        s.feed(fs[:60])
        s.dev.silent = True
        s.p.evaluate("lastGoodAt -= 60000; statusAt -= 60")
        s.p.click("#tab-flight")
        s.main("I found the rocket")
        s.dialog("You found the rocket", button="no")
        s.assertEqual(s.p.evaluate("tab"), "post")
        s.assertFalse(s.p.locator("#conn-panel").is_hidden())

    def test_a_craft_log_over_wifi(s):
        import test_skybean_flights as real
        s.dev.files["flight_002.bin"] = dict(max_height_m=31.2, landed=False)
        s.dev.data["flight_002.bin"] = real.load("flight2")
        s.connect()
        s.p.click("#tab-post")
        s.p.wait_for_function("!document.querySelector('#log-open').disabled", timeout=8000)
        s.p.click("#log-open")
        s.p.wait_for_function("view !== live && view.log && Math.abs(view.log.summary.max_height_m - 31.2) < 1")

    # ---- control over the radio (B41)
    def dongle(s, dev=None, ready=True):
        """A dongle that carries the questions to the web server of the craft, as tel_control.c does. radio_off: out of range"""
        import urllib.error, urllib.request
        s.asked, s.radio_off, s.slow = [], False, None
        def ask(line):
            _, number, text = line.split(" ")
            method, path, rest = bytes.fromhex(text).decode().split(" ", 1)[0], *bytes.fromhex(text).decode().split(" ", 1)[1].split("\n", 1)
            session, body = rest.split("\n", 1)
            s.asked.append((method, path))
            if s.radio_off: return [f"A {number} error no answer from the craft"]
            if s.slow == path: return []
            q = urllib.request.Request(f"http://127.0.0.1:{s.srv.server_port}{path}", method=method, data=body.encode() if method == "POST" else None, headers={"X-Bean-Session": session} if session else {})
            try:
                with urllib.request.urlopen(q, timeout=5) as a: status, out = a.status, a.read()
            except urllib.error.HTTPError as e: status, out = e.code, e.read()
            out = status.to_bytes(2, "little") + out
            parts = [out[i:i + 226] for i in range(0, len(out), 226)]
            return [f"A {number} {i} {int(i == len(parts) - 1)} {p.hex()}" for i, p in enumerate(parts)]
        s.p.expose_function("askCraft", ask)
        s.p.evaluate("""(ready) => {
          port = { writable: { locked: false, getWriter: () => ({ releaseLock() {}, write: async (b) => {
            const line = new TextDecoder().decode(b).trim();
            if (line.startsWith('R ')) askCraft(line).then((lines) => feedText(lines.join('\\n') + '\\n'));
          } }) } };
          feedText('# control ' + (ready ? 'ready' : 'off, it needs a key') + '\\n# channel 1, key set, sender filter fixed\\n');
        }""", ready)

    def test_the_whole_flight_over_the_radio(s):                            # B41: no WiFi at all
        s.pyros(p0="drogue")
        s.p.goto("file://" + PAGE)
        s.dongle()
        s.p.wait_for_function("document.querySelector('#b-wifi').textContent.includes('over the radio') && cfg", timeout=8000)
        s.p.evaluate("""() => { const f = fields.get('flight.main_altitude_m').box.querySelector('input'); f.value = '145'; f.dispatchEvent(new Event('input', { bubbles: true })); f.dispatchEvent(new Event('change', { bubbles: true })); }""")
        s.main("Save and continue")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("tab === 'arm' || dlg.open")
        if s.p.evaluate("dlg.open"): s.p.click("#dlg-yes")
        s.p.wait_for_function("tab === 'arm'")
        s.assertEqual(s.dev.config["flight"]["main_altitude_m"], 145)
        s.p.wait_for_function("document.querySelector('#go-list').textContent.includes('answers over the radio') && document.querySelector('#go-list').textContent.includes('1° from vertical')")
        s.main("Arm…")
        s.dialog("Arm code", lambda words: words.split()[-1])
        s.state("ARMED")
        fs = flight(boot=s.boot())
        up = next(i for i, f in enumerate(fs) if f.state == gslib.ASCENT) + 2
        s.feed(fs[:up])
        s.dev.state = "ASCENT"
        n = len(s.asked)
        s.p.wait_for_timeout(1600)
        s.assertLessEqual(len(s.asked) - n, 1)                               # TEL-09: no questions in flight
        s.feed(fs[up:])
        s.dev.state = "LANDED"
        s.now(fs[-1])
        s.main("Landed: go to Post-flight")
        s.main("Ready for next flight")
        s.dialog("Ready for next flight?")
        s.state("PRELAUNCH")

    def test_after_a_disarm_the_radio_is_not_lost(s):                       # TEL-15, seen by David on 2026-12-29
        s.pyros(p0="drogue")
        s.p.goto("file://" + PAGE)
        s.dongle()
        s.p.wait_for_function("viaRadio && cfg", timeout=8000)
        s.arm()
        s.feed(flight(boot=s.boot())[:10])
        s.p.wait_for_function("document.querySelector('#b-radio').textContent.includes('✓')")
        s.p.click("#bar-disarm")
        s.p.click("#dlg-yes")
        s.state("PRELAUNCH")
        s.p.evaluate("lastGoodAt -= 180000")                                 # three minutes later
        s.p.click("#tab-flight")
        s.p.wait_for_timeout(1500)
        s.assertIn("✓", s.p.locator("#b-radio").inner_text())
        s.assertIn("answers, not armed", s.p.locator("#age-word").inner_text())
        s.assertIn("NOT ARMED", s.p.locator("#verdict-word").inner_text())
        s.radio_off = True                                                   # and now it is really gone
        s.p.evaluate("radioHeard -= 30000")
        s.p.wait_for_function("document.querySelector('#b-radio').textContent.includes('no answer')")

    def test_without_a_key_silence_after_a_disarm_is_normal(s):
        s.pyros(p0="drogue")
        s.connect()
        s.dongle(ready=False)
        s.arm()
        s.feed(flight(boot=s.boot())[:10])
        s.p.click("#bar-disarm")
        s.p.click("#dlg-yes")
        s.state("PRELAUNCH")
        s.p.evaluate("lastGoodAt -= 180000")
        s.p.wait_for_function("document.querySelector('#b-radio').textContent.includes('quiet, not armed')")

    def test_lights_and_buzzer_off_is_a_warning(s):                         # B44
        s.pyros(p0="drogue")
        s.connect()
        s.p.click("#tab-arm")
        s.p.wait_for_timeout(350)
        s.assertNotIn("Signals", s.p.locator("#go-list").inner_text())
        s.p.click("#tab-config")
        s.p.click("#tabgroup-Signals")
        s.p.uncheck("#c-signals-leds")
        s.p.uncheck("#c-signals-buzzer")
        s.main("Save and continue")
        s.dialog("Log in to the craft", s.password)
        s.dialog("These settings change.")
        s.p.wait_for_function("tab === 'arm' && document.querySelector('#go-list').textContent.includes('It still beeps after landing')")
        s.assertEqual(s.dev.config["signals"], {"leds": False, "buzzer": False})
        s.assertIn("! WARN", s.p.locator("#go-list li:has-text('Signals')").inner_text())
        s.assertNotIn("signals", s.p.locator("#go-text").inner_text().split("warning")[0])      # it blocks nothing

    def test_the_arm_step(s):                                               # the first arrow
        s.pyros(p0="drogue", p1="main")
        s.connect()
        s.p.click("#tab-flight")
        first = lambda: s.p.locator("#phases .step").first.inner_text().split("\n")
        s.p.wait_for_timeout(400)
        s.assertEqual(first(), ["Arm", "not armed"])
        s.arm()                                                              # over WiFi, before the first frame
        s.p.click("#tab-flight")
        s.p.wait_for_function("document.querySelector('#phases .step').className === 'step done'")
        s.assertEqual(first(), ["✓ Arm", "armed"])
        s.assertEqual(s.p.locator("#phases .step").nth(1).inner_text().split("\n")[0], "Launch")
        s.p.click("#bar-disarm")
        s.p.click("#dlg-yes")
        s.p.wait_for_function("document.querySelector('#phases .step').className === 'step wait'")

    def test_a_low_main_is_red(s):                                          # B43
        s.connect()
        q, w = s.p.locator("#c-flight-main_altitude_m"), s.p.get_by_text("Lower than 40 m")
        for v, low in (("40", False), ("39", True), ("15", True), ("150", False)):
            q.fill(v)
            s.assertEqual(w.is_visible(), low, v)

    def test_from_wifi_to_the_radio_and_back(s):
        s.pyros(p0="drogue")
        s.connect()
        s.dongle()
        s.arm()
        s.p.route("http://127.0.0.1:*/**", lambda r: r.abort())             # out of range of WiFi
        s.p.wait_for_function("viaRadio && document.querySelector('#conn-state').textContent === 'connected over the radio'", timeout=9000)
        s.p.click("#tab-flight")
        s.main("Disarm…")
        s.dialog("Disarm the craft?")
        s.state("PRELAUNCH")
        s.assertEqual(s.dev.state, "PRELAUNCH")
        s.assertIn(("POST", "/api/disarm"), s.asked)
        s.p.unroute("http://127.0.0.1:*/**")
        s.p.evaluate("wifiTried = -99")
        s.p.wait_for_function("!viaRadio && statusFresh()", timeout=9000)

    def test_the_radio_of_another_craft_is_never_this_one(s):               # it could say "not armed" for a craft that is armed
        s.pyros(p0="drogue")
        s.connect()
        s.arm()
        s.dongle()
        s.p.route("http://127.0.0.1:*/**", lambda r: r.abort())
        s.dev.mac, s.dev.state = "11:22:33:44:55:66", "PRELAUNCH"
        s.p.wait_for_function("document.querySelector('#conn-state').textContent.includes('ANOTHER craft')", timeout=9000)
        s.assertEqual(s.p.evaluate("viaRadio"), False)
        s.assertIn("may be ARMED", s.p.locator("#p-armed").inner_text())

    def test_a_disarm_waits_for_no_other_question(s):                       # SAF-05
        s.p.goto("file://" + PAGE)
        s.dongle()
        s.dev.state = "ARMED"
        s.state("ARMED")
        s.slow = "/api/logs"
        s.p.evaluate("() => { window.said = ''; call('/api/logs').catch((e) => { said = e.message; }); call('/api/config').catch(() => {}); }")
        s.p.wait_for_function("radioNow && radioNow.text.includes('/api/logs')")
        s.p.click("#bar-disarm")
        s.dialog("Disarm the craft?")
        s.state("PRELAUNCH")
        s.assertEqual(s.p.evaluate("said"), "A disarm went first.")

    def test_what_the_radio_cannot_do(s):
        s.p.goto("file://" + PAGE)
        s.dongle(ready=False)                                                # no key: only listening, as before
        s.p.wait_for_timeout(300)
        s.assertEqual((s.p.evaluate("host"), s.asked), ("", []))
        s.p.click("#b-wifi")
        s.assertIn("needs the key", s.p.locator("#control-note").inner_text())
        s.p.evaluate("feedText('# control ready\\n')")
        s.p.wait_for_function("statusFresh()")
        got = s.p.evaluate("""async () => { const out = []; for (const [path, init] of [['/api/ota', { method: 'POST', body: 'x' }], ['/api/logs/download?name=a.bin', {}], ['/api/config', { method: 'POST', body: 'x'.repeat(7000) }]]) { const a = await call(path, init); out.push([a.status, (await a.json()).error]); } return out; }""")
        s.assertEqual([g[0] for g in got], [403, 403, 413])
        s.assertTrue(all("WiFi" in g[1] for g in got))
        s.radio_off = True
        s.p.wait_for_function("document.querySelector('#p-armed').textContent === 'may be ARMED'", timeout=9000)
        s.p.evaluate("radioReady() && feedText('A 999999 0 1 c800\\nA x\\nA 3 0 1 zz\\n')")      # answers to nothing
        s.p.click("#disconnect-btn")
        s.p.evaluate("feedText('# control ready\\n')")
        s.assertEqual(s.p.evaluate("host"), "")                              # Disconnect stays Disconnect

    def test_a_refusal_says_why(s):
        s.connect()
        s.p.click("#tab-arm")
        s.main("Arm…")
        s.dialog("Log in to the craft", "wrong")
        s.assertEqual(s.dialog("Login refused", button="no"), "wrong password")
        s.assertEqual(s.dev.state, "PRELAUNCH")

    def hold(s, path):
        """The craft gets the request, but its answer never comes"""
        s.held = []
        s.p.route("**" + path + "*", lambda r: s.held.append(r))

    def test_disarm_ends_an_arming_that_waits(s):                          # m11 of the review of 2026-12-26
        s.pyros(p0="drogue")
        s.connect()
        s.p.click("#tab-arm")
        s.hold("/api/arm")
        s.main("Arm…")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("arming !== null")
        s.p.wait_for_timeout(300)
        s.assertEqual(len(s.held), 1)
        s.p.click("#bar-disarm")
        s.p.wait_for_function("arming === null")
        s.p.wait_for_timeout(300)
        s.assertFalse(s.p.evaluate("dlg.open"))
        s.assertEqual(s.dev.state, "PRELAUNCH")

    def test_no_answer_ends_the_waiting(s):                                # m11
        s.dev.files = {"flight_001.bin": None, "flight_002.bin": None}
        s.connect()
        s.p.evaluate("(p) => fetch(api('/api/login'), { method: 'POST', body: JSON.stringify({ password: p }) }).then((r) => r.json()).then((b) => { sessionToken = b.session; })", s.password)
        s.p.wait_for_function("sessionToken")
        s.logs()
        s.hold("/api/logs?name=")
        s.p.click("[aria-label='Delete… flight_002.bin']")
        s.dialog("Delete flight_002.bin?")
        s.p.wait_for_function("dlg.open && document.querySelector('#dlg-title').textContent === 'Not deleted'", timeout=12000)
        s.p.click("#dlg-no")
        s.assertIsNone(s.p.evaluate("logBusy"))

    def test_half_an_answer_is_no_answer(s):                               # m15: {} would show a green "not armed"
        s.connect()
        s.dev.state = "ARMED"
        s.state("ARMED")
        s.p.route("**/api/disarm", lambda r: r.fulfill(status=200, body='{"armed": fal', headers={"Access-Control-Allow-Origin": "*"}))
        s.p.click("#bar-disarm")
        s.dialog("Disarm the craft?")
        s.dialog("NOT DISARMED", button="no")
        s.assertEqual(s.p.evaluate("state"), "ARMED")

    def test_a_wrong_code_gets_a_new_one(s):                                # SAF-12
        s.pyros(p0="drogue")
        s.connect()
        s.p.click("#tab-arm")
        s.main("Arm…")
        s.dialog("Log in to the craft", s.password)
        s.dialog("Arm code", lambda words: "1000" if words.endswith("9999") else str(int(words.split()[-1]) + 1))
        s.assertEqual(s.dialog("Not armed", button="no"), "arm code wrong or expired")
        s.assertEqual(s.dev.state, "PRELAUNCH")
        s.dialog("Arm code", lambda words: words.split()[-1])
        s.state("ARMED")

    def test_settings(s):
        s.connect()
        s.p.fill("#c-flight-launch_accel_g", "3")
        s.p.click("#cfg-save")
        s.dialog("Log in to the craft", s.password)
        s.dialog("These settings change.")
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
            s.p.set_input_files("#ota-file", f.name)
            s.dialog("Install new firmware?")
            s.dialog("Log in to the craft", s.password)
            s.assertIn("battery too low", s.dialog("Not updated", button="no"))
        s.assertEqual([path for path, _ in s.dev.posts], ["/api/ota?check=1"])

    def test_no_answer_is_not_a_safe_state(s):                              # TEL-03
        s.connect()
        s.state("PRELAUNCH")
        s.dev.silent = True
        s.state("unknown, last seen PRELAUNCH")
        s.assertEqual(s.p.locator("#p-armed").inner_text(), "may be ARMED")
        s.p.wait_for_function("document.querySelector('#b-armed .v').textContent.startsWith('may be ARMED')", timeout=8000)
        s.assertNotIn("ok", s.p.locator("#b-phase").get_attribute("class").split())
        s.assertTrue(s.p.locator("#bar-disarm").is_enabled())               # SAF-05: also without a recent status
        s.p.click("#b-wifi")
        s.p.click("#disconnect-btn")
        s.assertEqual(s.p.locator("#conn-state").inner_text(), "not connected")

    def test_connecting_twice_leaves_no_timers(s):
        s.p.add_init_script("window.timers = new Set(); const a = setInterval, b = clearInterval; window.setInterval = (...x) => { const i = a(...x); timers.add(i); return i; }; window.clearInterval = (i) => { timers.delete(i); b(i); };")
        s.connect()
        n = s.p.evaluate("timers.size")
        s.p.click("#b-wifi")
        for _ in range(3):
            s.p.click("#connect-btn")
        s.assertEqual(s.p.evaluate("timers.size"), n)

    def test_values_of_the_craft_have_words(s):
        s.connect()
        s.p.click("#tabgroup-Channels")
        s.p.select_option("#c-act-p0-function", "drogue")
        s.p.select_option("#c-act-p1-function", "main")
        s.assertIn("changed", s.p.locator("#tabgroup-Channels").get_attribute("class"))
        s.p.click("#cfg-save")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("dlg.open && document.querySelectorAll('#dlg-list li').length === 2")
        s.assertEqual(s.p.locator("#dlg-list").inner_text().split("\n"), ["P0 function: Off → Drogue", "P1 function: Off → Main"])
        s.p.click("#dlg-yes")
        s.p.wait_for_function("document.querySelector('#plan-list').textContent === 'P0 drogue at apogeeP1 main at 150 m'")

    def test_errors_show_at_the_field(s):                                   # CFG-10
        s.connect()
        s.p.click("#tabgroup-Channels")
        s.p.fill("#c-act-s0-delay_s", "99")
        s.p.click("#tabgroup-WiFi")
        s.p.click("#cfg-save")
        s.dialog("Log in to the craft", s.password)
        s.dialog("These settings have errors", button="no")
        s.assertTrue(s.p.locator("#c-act-s0-delay_s").is_visible())          # back at the group with the error
        s.assertIn("wrong", s.p.locator("td:has(#c-act-s0-delay_s)").get_attribute("class"))
        s.assertEqual(s.dev.config["act"]["s0"]["delay_s"], 0)

    def test_every_setting_has_a_place(s):                                  # 13.2.1: also one this page does not know
        import configlib, fake_device
        real, extra = configlib.describe, {"path": "flight.brand_new", "type": "number", "min": 0, "max": 5}
        fake_device.cfg.describe = lambda c: real(c) + [extra]
        s.addCleanup(setattr, fake_device.cfg, "describe", real)
        s.connect()
        paths = {r["path"] for r in real(s.dev.config)} | {extra["path"]}
        s.assertEqual(set(s.p.evaluate("[...fields.keys()]")), paths)
        seen = set()
        for g in s.p.evaluate("[...document.querySelectorAll('#cfg-groups button')].map((b) => b.id)"):
            s.p.click("#" + g)
            seen |= set(s.p.evaluate("[...fields].filter(([p]) => $('c-' + p.replace(/\\W/g, '-')).checkVisibility()).map(([p]) => p)"))
        s.assertEqual(seen, paths)
        s.assertEqual(s.p.evaluate("[...fields].filter(([p, f]) => f.group === 'Other').map(([p]) => p)"), [extra["path"]])

    def test_the_form_survives_a_reload(s):
        s.connect()
        s.p.click("#tabgroup-Maintenance")
        s.p.evaluate("loadSettings()")
        s.p.wait_for_timeout(300)
        s.assertTrue(s.p.locator("#reboot-btn").is_visible())
        s.p.click("#tabgroup-Radio")
        s.assertFalse(s.p.locator("#reboot-btn").is_visible())

    def go(s):
        s.p.wait_for_timeout(350)
        return dict(s.p.evaluate("[...document.querySelectorAll('#go-list li')].map((li) => [li.children[1].textContent, li.children[0].textContent])"))

    def test_go_and_the_radio_after_arming(s):                              # TEL-17
        s.pyros(p0="drogue", p1="main")
        s.connect()
        s.p.click("#tab-arm")
        s.assertEqual({k for k, v in s.go().items() if "NO" in v}, {"Dongle"})
        s.assertIn("NO-GO", s.p.locator("#go-word").inner_text())
        s.p.evaluate("port = {}")                                           # a port, but nothing says that it is the dongle
        s.assertIn("NO", s.go()["Dongle"])
        s.p.evaluate("feedText('# channel 6, key none, sender filter none\\n')")
        s.assertIn("NO", s.go()["Dongle"])
        s.assertTrue(s.p.locator("#go-list button:has-text('Set channel 1')").is_visible())
        s.p.evaluate("feedText('# ok, listening on channel 1\\n')")
        s.assertIn("OK", s.go()["Dongle"])
        s.assertIn("! WARN", s.go()["Recording"])                              # only in memory
        s.p.evaluate(PagePlaywright.FOLDER)
        s.assertIn("✓ OK", s.go()["Recording"])
        s.p.wait_for_function("document.querySelector('#go-word').textContent === '✓ GO'")
        s.arm()
        s.p.wait_for_function("document.querySelector('#radio-proof').textContent.includes('NOT proven')")
        other = flight(boot=5_000_000)[:6]                                    # another craft on the same channel: never a proof
        s.feed(other, mac="AABBCCDDEEFF")
        s.p.wait_for_timeout(300)
        s.assertIn("NOT proven", s.p.locator("#radio-proof").inner_text())
        s.feed(flight(boot=s.boot())[:6])
        s.p.wait_for_function("document.querySelector('#radio-proof').textContent.includes('safe to walk away')")
        s.assertIn("ARMED", s.p.locator("#go-word").inner_text())
        s.p.wait_for_function("document.querySelector('#radio-proof').textContent.includes('NOT proven')", timeout=6000)      # and they stop again

    def test_a_sender_locked_before_arming_can_be_released(s):              # TEL-08
        s.pyros(p0="drogue")
        s.connect()
        s.feed(flight(boot=5_000_000)[:3], mac="AABBCCDDEEFF")
        s.arm()
        s.feed(flight(boot=5_002_000)[:3], mac="AABBCCDDEEFF")
        s.p.wait_for_function("document.querySelector('#radio-proof').textContent.includes('ANOTHER craft')")
        s.p.click("#b-radio")
        s.p.click("#sender-release")
        s.feed(flight(boot=s.boot())[:4])
        s.p.wait_for_function("document.querySelector('#radio-proof').textContent.includes('safe to walk away')")
        s.assertEqual(s.p.evaluate("[lockMac, live.store.length, live.tr.steps.launch]"), ["D0:CF:13:09:B5:C0", 4, None])
        s.assertEqual(s.p.evaluate("earlier.length"), 6)                     # still in the download

    def test_a_whole_flight(s):                                             # TEL-12, TEL-14, TEL-16, TEL-18
        s.pyros(p0="drogue", p1="main")
        s.dev.files = {"flight_009.bin": dict(max_height_m=1.0), "flight_010.bin": dict(max_height_m=850.4, max_accel_ms2=70., landed=True, duration_s=79., landing_speed_ms=6.1)}
        s.connect()
        s.arm()
        s.p.wait_for_function("planProven()")                                # read again at the arming
        fs = flight(main_fires=False, boot=s.boot(), pad=1.0)
        up = next(i for i, f in enumerate(fs) if f.state == gslib.LAUNCH)
        s.feed(fs[:up])
        s.assertTrue(s.p.locator("#page-arm").is_visible())
        s.p.wait_for_timeout(max(0, fs[up + 9].tboot_ms - s.boot()))          # in real time: a clock that jumps is another craft
        s.dev.state, s.dev.silent = "ASCENT", True                         # ARM-05: WiFi goes off in flight
        s.p.wait_for_function("statusAge() > 1")                             # an answer that was on its way still says ARMED
        s.feed(fs[up:up + 10])
        s.p.wait_for_selector("#page-flight", state="visible")               # one jump
        s.p.wait_for_function("document.querySelector('#verdict-word').textContent === '✓ NOMINAL'")
        s.p.wait_for_function("document.querySelector('#bar-disarm').disabled")      # drawn with the next frame of the screen
        s.p.wait_for_function("document.querySelector('#b-wifi .v').textContent.includes('normal')", timeout=8000)
        s.p.click("#tab-config")
        s.feed(fs[up + 10:])
        s.p.wait_for_function("document.querySelector('#tab-post').classList.contains('lit')")
        s.assertTrue(s.p.locator("#page-config").is_visible())               # no jump any more
        s.dev.state, s.dev.silent = "LANDED", False
        s.now(fs[-1])
        s.p.click("#tab-post")
        s.assertNotIn("lit", s.p.locator("#tab-post").get_attribute("class"))
        s.assertEqual(s.p.locator("#charge-list b").all_inner_texts(), ["✓ P0: pulse sent", "⚠ P1: charge may be LIVE", "P2: not used", "P3: not used"])
        s.p.wait_for_function("document.querySelector('#log-head').textContent === 'flight_010.bin'", timeout=8000)
        s.assertIn("850.4 m", s.p.locator("#results").inner_text())
        s.assertIn("stops the radio", s.p.locator("#next-why").inner_text())
        s.main("Ready for next flight")
        s.assertIn("also restarts", s.dialog("Ready for next flight?"))      # P0 fired: without a restart it cannot be armed again
        s.p.wait_for_function("tab === 'config'")
        s.state("PRELAUNCH")
        s.assertEqual(s.dev.reboots, 1)
        # The settings change after the flight: what flew stays as it was
        s.pyros(p0="drogue")
        s.p.evaluate("loadSettings()")
        s.p.wait_for_timeout(500)
        s.assertIn("P1: charge may be LIVE", s.p.locator("#charge-list").inner_text())

    def test_the_plan_of_this_craft_only(s):
        s.pyros(p0="drogue", p1="main")
        s.dev.mac = ""                                                       # firmware without the address in its status: the clock tells
        s.connect()
        s.feed(flight(boot=5_000_000)[:3])                                   # the clock says: not the craft on WiFi
        s.assertIsNone(s.p.evaluate("live.tr.plan"))
        s.p.reload()
        s.feed(flight()[:3])                                                # after a reload without WiFi the last settings count
        s.assertEqual(s.p.evaluate("live.tr.plan.main"), P1)

    def test_the_address_tells_which_craft_it_is(s):
        s.pyros(p0="drogue", p1="main")
        s.connect()
        s.feed(flight(boot=s.boot())[:3], mac="112233445566")                 # the clock is right by chance
        s.assertEqual(s.p.evaluate("[sameCraft(), live.tr.plan]"), [False, None])
        s.p.evaluate("$('sender-release').click()")
        s.feed(flight(boot=s.boot())[:3])
        s.assertEqual(s.p.evaluate("[sameCraft(), live.tr.plan.main]"), [True, P1])

    # ---- the review of 2026-12-26
    def charge_words(s):
        s.p.click("#tab-post")
        return [t.split(": ")[1] for t in s.p.locator("#charge-list b").all_inner_texts()]

    def test_settings_of_another_craft_prove_nothing(s):                    # G3, case 1
        s.pyros(p0="drogue")
        s.connect()
        s.p.evaluate("disconnect()")
        s.feed(flight(boot=5_000_000, main_fires=False), mac="AABBCCDDEEFF")
        s.assertEqual(s.charge_words(), ["pulse sent"] + ["charge may be LIVE"] * 3)
        s.p.click("#tab-flight")
        s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('CHECK')")
        s.assertIn("not proven", s.p.locator("#verdict-why").inner_text())

    def test_settings_changed_without_wifi(s):                              # G3, case 2: by phone, while the laptop is out of range
        s.pyros(p0="drogue")
        s.connect()
        s.arm()
        s.feed(flight(boot=s.boot())[:3])
        s.p.wait_for_function("live.tr.proven")
        s.dev.disarm()
        s.p.wait_for_function("state === 'PRELAUNCH'")
        s.dev.silent = True
        s.p.wait_for_function("!statusFresh()", timeout=8000)
        s.pyros(p0="drogue", p1="main")
        s.dev.state = "ARMED"
        fs = flight(boot=s.boot(), main_fires=False, seq=50)
        s.feed(fs)
        s.assertFalse(s.p.evaluate("live.tr.proven"))
        s.assertEqual(s.charge_words()[1], "charge may be LIVE")
        s.dev.state, s.dev.silent = "LANDED", False                          # WiFi is back: now the settings it flew with are known
        s.now(fs[-1])
        s.p.wait_for_function("live.tr.proven && live.tr.plan.main === 2", timeout=8000)
        s.assertEqual(s.charge_words(), ["pulse sent", "charge may be LIVE", "not used", "not used"])
        s.p.click("#tab-flight")
        s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('PROBLEM')")

    def test_the_settings_are_read_until_it_works(s):                       # G3
        s.pyros(p0="drogue")
        s.connect()
        tries = []
        def fail(route):
            tries.append(1)
            route.abort() if len(tries) < 3 else route.continue_()
        s.p.route("**/api/config", fail)
        s.arm()
        s.feed(flight(boot=s.boot())[:3])
        s.p.wait_for_function("live.tr.proven", timeout=8000)
        s.assertEqual(len(tries), 3)
        s.p.wait_for_timeout(1500)
        s.assertEqual(len(tries), 3)                                        # once is enough: the craft is not asked again and again

    def test_a_second_craft_never_speaks_for_this_one(s):                   # G4
        s.pyros(p0="drogue")
        s.connect()
        s.arm()
        s.feed(flight(boot=s.boot())[:3])
        s.p.wait_for_function("sameCraft() === true")
        s.p.evaluate("$('accept-all').click()")
        other = flight(boot=5_000_000)
        flying = next(i for i, f in enumerate(other) if f.state == gslib.DROGUE) + 3
        off = [telib.Frame(seq=9000 + i, tboot_ms=5_400_000 + i * 200, state=gslib.PRELAUNCH, flags=0, batt_mv=3950, accel_dm_s2=98) for i in range(3)]
        s.feed(other[:flying], mac="AABBCCDDEEFF")                           # WiFi still answers here
        s.dev.silent = True
        for wait in (0, 5000):
            s.p.wait_for_timeout(wait)
            for frames in (other[flying:flying + 3], off):
                s.feed(frames, mac="AABBCCDDEEFF")
                s.p.evaluate("renderBar()")
                s.assertIn("ARMED", s.p.locator("#b-armed .v").inner_text())
                s.assertIn("ARMED", s.p.locator("#b-phase .v").inner_text())
                s.assertTrue(s.p.locator("#bar-disarm").is_enabled())
        s.feed([telib.Frame(seq=3, tboot_ms=s.boot(), state=gslib.ARMED, flags=1, batt_mv=3950, accel_dm_s2=98)])       # its own frame counts again
        s.assertEqual(s.p.evaluate("[phaseNow().state, phaseNow().sure, phaseNow().age < 1]"), ["ARMED", True, True])

    def test_an_unknown_sender_never_says_not_armed(s):                     # G4: heard for the first time after WiFi was gone for long
        s.pyros(p0="drogue")
        s.connect()
        s.arm()
        s.dev.silent = True
        s.p.wait_for_timeout(300)
        s.p.evaluate("statusAt -= 60")
        s.p.evaluate("$('accept-all').click()")
        s.feed([telib.Frame(seq=i, tboot_ms=5_400_000 + i * 200, state=gslib.PRELAUNCH, flags=0, batt_mv=3950, accel_dm_s2=98) for i in range(3)], mac="AABBCCDDEEFF")
        s.p.evaluate("renderBar()")
        s.assertIn("may be ARMED", s.p.locator("#b-armed .v").inner_text())
        s.assertTrue(s.p.locator("#bar-disarm").is_enabled())

    def test_every_tab_has_the_bar(s):                                      # TEL-14
        s.connect()
        s.feed(flight(boot=s.boot())[:5])
        for tab in ("config", "arm", "flight", "post", "logs"):
            s.p.click("#tab-" + tab)
            for cell in ("phase", "armed", "wifi", "radio", "batt", "rec"):
                s.assertTrue(s.p.locator(f"#b-{cell}").is_visible() and s.p.locator(f"#b-{cell} .v").inner_text(), (tab, cell))
            s.assertTrue(s.p.locator("#bar-disarm").is_visible())

    # ---- TEL-13: nothing scrolls and nothing is cut off
    OUTSIDE = r"""() => {
      const out = [], w = innerWidth, h = innerHeight, d = document.documentElement;
      if (d.scrollWidth > w || d.scrollHeight > h || document.body.scrollHeight > h) out.push('the page scrolls: ' + [d.scrollWidth, d.scrollHeight, document.body.scrollHeight]);
      for (const e of document.querySelectorAll('header *, #playback, #playback *, main *, #conn-panel, #conn-panel *')) {
        if (!e.checkVisibility() || e.tagName === 'OPTION') continue;
        if (e.closest('.scroll') && !e.matches('.scroll')) continue;           // the list of files may be longer than the window
        const name = e.tagName + '#' + (e.id || e.closest('[id]')?.id) + ' ' + e.textContent.trim().slice(0, 30), r = e.getBoundingClientRect();
        if (r.width && (r.left < -1 || r.top < -1 || r.right > w + 1 || r.bottom > h + 1)) out.push('outside: ' + name);
        if (e.scrollWidth > e.clientWidth + 1 && e.clientWidth && getComputedStyle(e).display !== 'inline' && !['INPUT', 'SELECT'].includes(e.tagName)) out.push('too wide: ' + name);
        const card = e.parentElement.closest('.card, .cell, .step, .stat');
        if (card && r.width) { const c = card.getBoundingClientRect(); if (r.bottom > c.bottom + 1 || r.right > c.right + 1) out.push('out of its card: ' + name); }
      }
      // Parts below each other must not overlap
      for (const c of document.querySelectorAll('.card, .col, #cfg-form')) {
        const kids = [...c.children].filter((e) => e.checkVisibility() && e.getBoundingClientRect().height);
        for (let i = 1; i < kids.length; i++) {
          const a = kids[i - 1], ra = a.getBoundingClientRect(), rb = kids[i].getBoundingClientRect();
          if (rb.left < ra.right && ra.left < rb.right && a.lastElementChild) for (const x of a.querySelectorAll('*'))
            if (x.checkVisibility() && x.tagName !== 'OPTION' && x.getBoundingClientRect().bottom > rb.top + 1 && rb.top >= ra.top + 1) { out.push('overlap: ' + (x.id || x.textContent.slice(0, 30)) + ' / ' + (kids[i].id || kids[i].textContent.slice(0, 30))); break; }
        }
      }
      return out;
    }"""

    def test_every_tab_fits(s):
        s.every_tab_fits()

    def test_every_tab_fits_with_wide_letters(s):                           # G8: the default font of other computers. One of the widest
        s.wide_letters()
        s.every_tab_fits()

    def test_every_tab_fits_on_the_sunlight_screen_with_wide_letters(s):
        s.p.add_init_script("localStorage.setItem('skybean_gs_screen_v1', '\"sun\"')")
        s.wide_letters()
        s.every_tab_fits()

    def wide_letters(s):
        if "DejaVu Sans" not in subprocess.run(["fc-match", "DejaVu Sans"], capture_output=True, text=True).stdout: s.skipTest("the font DejaVu Sans is not installed")
        s.p.add_init_script("addEventListener('DOMContentLoaded', () => { document.body.style.fontFamily = '\"DejaVu Sans\"'; })")

    def test_every_tab_fits_on_the_sunlight_screen(s):
        s.p.add_init_script("localStorage.setItem('skybean_gs_screen_v1', '\"sun\"')")
        s.every_tab_fits()
        s.assertEqual(s.p.evaluate("document.documentElement.dataset.screen"), "sun")

    def test_the_screen_is_in_maintenance(s):
        s.connect()
        s.assertFalse(s.p.locator("#screen-select").is_visible())
        s.p.click("#tabgroup-Maintenance")
        s.p.evaluate("loadSettings()")
        s.p.wait_for_timeout(300)
        s.p.select_option("#screen-select", "sun")
        s.p.evaluate("disconnect()")
        s.assertTrue(s.p.locator("#screen-select").is_visible())             # also without a craft
        s.assertEqual(s.p.input_value("#screen-select"), "sun")

    def test_the_next_flight_button_says_why_not(s):
        why = lambda: s.p.locator("#next-why").inner_text()
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-post")
        s.assertIn("Connect to the craft", why())
        s.connect()
        s.p.click("#tab-post")
        for state, words, label, off in (("PRELAUNCH", "is ready", "Next: Configuration", False), ("ARMED", "Use Disarm", "Disarm…", False), ("LAUNCH", "after the landing", "Ready for next flight", True), ("LANDED", "stops the radio", "Ready for next flight", False)):
            s.dev.state = state
            s.p.wait_for_function("([w, t, off]) => document.querySelector('#next-why').textContent.includes(w) && $('main-btn').textContent === t && $('main-btn').disabled === off", arg=[words, label, off], timeout=5000)

    def test_the_screen_is_a_setting(s):
        s.p.goto("file://" + PAGE)
        color = lambda: s.p.evaluate("getComputedStyle(document.body).backgroundColor")
        dark = color()
        s.p.select_option("#screen-select", "sun")
        s.assertEqual(color(), "rgb(255, 255, 255)")
        s.p.reload()
        s.assertEqual((color(), s.p.input_value("#screen-select")), ("rgb(255, 255, 255)", "sun"))
        s.p.select_option("#screen-select", "dark")
        s.assertEqual(color(), dark)
        s.p.reload()
        s.assertEqual(color(), dark)

    # ---- the files on the craft
    def logs(s):
        s.p.click("#tab-logs")
        s.p.wait_for_selector("#logs-body tr")
        return s.p.evaluate("[...document.querySelectorAll('#logs-body tr')].map((r) => [...r.cells].slice(1, 6).map((c) => c.textContent))")

    def test_the_list_of_files(s):
        flown = dict(max_height_m=439.0, max_accel_ms2=75., accel_limited=False, landed=True, duration_s=80.5, landing_speed_ms=3.6)
        s.dev.files = {"events.txt": None, "flight_002.bin": flown, "log_d001.csv": None, "flight_010.bin": dict(flown, landed=False), "flight_003.bin": None}
        s.dev.sizes = {"log_d001.csv": 214}
        s.dev.active = {"events.txt"}
        s.connect()
        s.logs()
        s.p.wait_for_function("!document.querySelector('#logs-body').textContent.includes('…,') && [...document.querySelectorAll('#logs-body tr')].every((r) => r.cells[4].textContent !== '…')", timeout=8000)
        rows = s.logs()
        s.assertEqual([r[0] for r in rows], ["flight_010.bin", "flight_003.bin", "flight_002.bin", "events.txt", "log_d001.csv"])
        s.assertEqual([r[3] for r in rows], ["439 m, no landing recorded", "no result in this file", "439 m, 81 s, landed at 3.6 m/s", "", ""])
        s.assertEqual((rows[3][1], rows[4][2]), ("list of events, in use", "214 B"))
        s.assertIn("kB free", s.p.locator("#logs-free").inner_text())
        s.assertTrue(s.p.locator("[aria-label='Delete… events.txt']").is_disabled())
        s.p.click("#logs-all")                                               # not the one in use
        s.assertIn("4 selected", s.p.locator("#logs-busy").inner_text())

    def test_download_and_delete_files(s):
        s.dev.files = {f"flight_{i:03d}.bin": dict(max_height_m=100., max_accel_ms2=75., accel_limited=False, landed=False) for i in range(1, 5)}
        s.connect()
        s.logs()
        with s.p.expect_download() as d:
            s.p.click("[aria-label='CSV flight_004.bin']")
        s.assertEqual(d.value.suggested_filename, "flight_004.csv")
        got = []
        s.p.on("download", lambda x: got.append((x.suggested_filename, os.path.getsize(x.path()))))
        s.p.check("[aria-label='select flight_001.bin']")
        s.p.check("[aria-label='select flight_002.bin']")
        s.p.click("#logs-get")
        s.p.wait_for_function("(document.querySelector('#logs-body').textContent.match(/✓ downloaded/g) || []).length === 2")  # a CSV is not the original
        for _ in range(50):                                                  # the browser reports a download a little later
            if len(got) >= 2:
                break
            s.p.wait_for_timeout(200)
        s.assertEqual(sorted(got), [("flight_001.bin", 200000), ("flight_002.bin", 200000)])
        s.p.check("[aria-label='select flight_003.bin']")
        s.p.click("#logs-delete")
        s.assertIn("1 of 3", s.dialog("Delete 3 files?", button="no"))
        s.assertEqual(len(s.dev.files), 4)
        s.p.click("#logs-delete")
        s.assertEqual(s.p.locator("#dlg-list li").all_inner_texts()[0], "flight_003.bin, 200 kB: NOT downloaded")
        s.dialog("Delete 3 files?")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("document.querySelectorAll('#logs-body tr').length === 1")
        s.assertEqual(list(s.dev.files), ["flight_004.bin"])
        s.p.click("#tab-post")
        s.p.wait_for_function("document.querySelector('#log-pick').options.length === 1 && document.querySelector('#log-pick').value === 'flight_004.bin'")

    def test_a_download_or_delete_that_fails(s):
        s.dev.files = {"flight_001.bin": None, "flight_002.bin": None}
        s.connect()
        s.logs()
        size, s.dev.sizes = s.dev.sizes, {"flight_002.bin": 5000}             # shorter than the list says
        s.p.click("[aria-label='Download flight_002.bin']")
        s.dialog("Not downloaded", button="no")
        s.assertNotIn("✓", s.p.locator("#logs-body").inner_text())
        s.dev.sizes = size
        s.dev.active = {"flight_002.bin"}
        s.p.click("[aria-label='Delete… flight_002.bin']")
        s.dialog("Delete flight_002.bin?")
        s.dialog("Log in to the craft", s.password)
        s.p.wait_for_function("dlg.open && document.querySelector('#dlg-title').textContent === 'Not deleted'")
        s.assertEqual(s.p.locator("#dlg-list").inner_text(), "flight_002.bin: log file is active")
        s.p.click("#dlg-no")
        s.assertEqual(len(s.dev.files), 2)

    # ---- the rocket in 3D
    def test_the_rocket_turns_with_the_craft(s):
        s.connect()
        s.p.click("#tab-flight")
        nose = lambda: s.p.evaluate("shown.nose")
        s.p.wait_for_function("shown && !shown.old && shown.nose[2] > 0.99")
        s.dev.sensors = dict(ax=.2, ay=9.8, az=0, gx=0, gy=0, gz=0, tilt=88)   # laid down
        s.p.wait_for_function("Math.abs(shown.nose[2]) < 0.05")
        s.assertIn("88°", s.p.locator("#attitude-note").inner_text())
        s.assertTrue(s.p.evaluate("(() => { const c = document.querySelector('#rocket'), d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 3; i < d.length; i += 4) n += d[i] > 200; return n; })()") > 800)
        s.dev.sensors = {}
        s.p.wait_for_function("shown.nose[2] > 0.99")
        s.dev.silent = True                                                  # and the radio takes over: only the tilt, from the frame
        s.dev.state = "ASCENT"
        fs = flight(boot=s.boot())[:35]                                      # still climbing
        for x in fs:
            x.tilt_deg = 30
        s.feed(fs)
        s.p.evaluate("wsAt = null; renderAttitude()")
        s.p.wait_for_function("Math.abs(shown.nose[2] - Math.cos(Math.PI / 6)) < 0.01")
        s.assertIn("Only the tilt", s.p.locator("#attitude-note").inner_text())
        s.assertGreater(nose()[0], 0)
        s.p.evaluate("lastGoodAt -= 60000")
        s.p.wait_for_function("shown.old && document.querySelector('#attitude-note').textContent.includes('OLD')")

    def test_the_rocket_turns_by_radio(s):                                  # TEL-22, frame version 2
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-flight")
        fs = flight()
        half = math.sqrt(.5)
        falling = next(i for i, x in enumerate(fs) if x.state == gslib.DROGUE)
        for x in fs:                                                         # after the highest point it hangs to the left
            x.flags |= telib.FLAG_ATTITUDE
            x.turn = telib.pack_turn([1, 0, 0, 0] if x.state <= gslib.ASCENT else [half, 0, -half, 0])
            x.tilt_deg = 0 if x.state <= gslib.ASCENT else 90
        s.feed(fs[:falling - 1])
        s.p.wait_for_function("shown && !shown.old && shown.nose[2] > .999")
        s.feed(fs[falling - 1:falling + 10])
        s.p.wait_for_function("shown.nose[0] < -.999")
        s.assertIn("by radio", s.p.locator("#attitude-note").inner_text())
        s.assertEqual(s.p.locator("#v-tilt").inner_text(), "90°")
        s.p.evaluate("lastGoodAt -= 60000")
        s.p.wait_for_function("shown.old")

    def test_the_rocket_follows_the_mouse_on_a_chart(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-flight")
        fs = flight()
        half = math.sqrt(.5)
        for x in fs:                                                         # climbs straight, hangs to the left from the highest point
            x.flags |= telib.FLAG_ATTITUDE
            x.turn = telib.pack_turn([1, 0, 0, 0] if x.state <= gslib.ASCENT else [half, 0, -half, 0])
            x.tilt_deg = 0 if x.state <= gslib.ASCENT else 90
        s.feed(fs)
        s.p.wait_for_function("shown && shown.nose[0] < -.999")
        at = lambda t, id="chart-h": s.p.hover("#" + id, position=s.p.evaluate("([id, t]) => { const p = $(id).span; return { x: p.l + (t + view.tr.steps.launch.t - p.x0) / (p.x1 - p.x0) * p.w, y: 20 }; }", [id, t]))
        for id in ("chart-h", "chart-v"):
            at(3, id)
            s.p.wait_for_function("shown.nose[2] > .999")
            s.assertRegex(s.p.locator("#attitude-note").inner_text(), r"^At (2\.9|3\.0|3\.1) s: 0° from vertical")
            at(20, id)
            s.p.wait_for_function("shown.nose[0] < -.999")
        at(3)
        s.p.wait_for_function("shown.nose[2] > .999")
        s.p.hover("#verdict")                                                # off the chart: back to now
        s.p.wait_for_function("shown.nose[0] < -.999 && !document.querySelector('#attitude-note').textContent.startsWith('At')")

    def test_an_older_craft_does_not_know_the_tilt_in_the_descent(s):
        s.p.goto("file://" + PAGE)
        s.p.click("#tab-flight")
        fs = flight()
        falling = next(i for i, x in enumerate(fs) if x.state == gslib.DROGUE)
        lines = lambda part: "".join(f"T D0CF1309B5C0 {r[:21].hex()} {r[21] | r[22] << 8:04x}\n" for r in map(telib.build_frame_v1, part))
        s.p.evaluate("(t) => feedText(t)", lines(fs[:falling]))
        s.p.wait_for_function("document.querySelector('#v-tilt').textContent === '5°'")
        s.p.evaluate("(t) => feedText(t)", lines(fs[falling:falling + 5]))
        s.p.wait_for_function("document.querySelector('#v-tilt').textContent === '–' && shown.old")
        s.assertIn("Not measured", s.p.locator("#attitude-note").inner_text())
        s.p.hover("#chart-t")

    def test_a_recording_with_both_versions_and_damage(s):
        s.p.goto("file://" + PAGE)
        fs = s.level(30)
        data = b"".join(map(telib.build_frame_v1, fs[:10])) + b"\x00\xa2\x07" + b"".join(map(telib.build_frame, fs[10:20])) + telib.build_frame(fs[20])[:11] + b"".join(map(telib.build_frame, fs[21:]))
        s.p.set_input_files("#rec-file", dict(name="both.bin", mimeType="application/octet-stream", buffer=data))
        s.p.wait_for_function("view !== live")
        s.assertEqual(s.p.evaluate("[view.recv.ok, view.recv.badcrc, view.recv.lost]"), [29, 2, 1])

    def every_tab_fits(s):
        with open(os.path.join(os.path.dirname(PAGE), "..", "components", "bean_flight", "bean_flight.c"), encoding="utf-8") as f:
            texts = [re.sub(r'"\s+"', "", t) for t in re.findall(r'\{ BEAN_(?:FAULT|WARN)_\w+,\s*"((?:[^"]|"\s+")+)" \}', f.read())]
        s.assertGreater(len(texts), 10)
        s.p.add_init_script("indexedDB.deleteDatabase('skybean_gs')")          # no question about the flight of the size before
        longest = "; ".join(texts)
        s.pyros(p0="drogue", p1="main", p2="backup:drogue", p3="backup:main", s0="free", s1="free")
        s.dev.config["signals"] = {"leds": False, "buzzer": False}
        s.dev.config["flight"]["main_altitude_m"] = 20
        s.dev.files = {f"flight_{i:03d}.bin": dict(max_height_m=3276.7, max_accel_ms2=235.4, accel_limited=True, landed=True, duration_s=1296., landing_speed_ms=13.1) for i in range(1, 30)}
        real = s.dev.status
        for size in ((1366, 650), (1366, 950), (1600, 780), (1920, 650), (1920, 950)):
            s.dev.status = real
            s.dev.state = "PRELAUNCH"
            s.p.set_viewport_size(dict(width=size[0], height=size[1]))
            s.connect()
            s.dev.status = lambda: dict(real(), ready=False, problems=longest, config_warnings="flight.launch_accel_g is not valid, back to 2; " * 12, slow_only=True, free_kb=12,
                                        telemetry_problem="telemetry: the frames are not sent: the radio is on channel 11, not on 13", ota_confirm_pending=True, usb_powered=True, charging=True)
            s.p.wait_for_function("document.querySelector('#p-problems').textContent.length > 50")
            s.p.click("#b-wifi")
            s.check(size, "connections panel")
            s.p.click("#conn-close")
            for g in ("Recovery", "Channels", "Logging", "Radio", "WiFi", "Signals", "Maintenance"):
                s.p.click("#tabgroup-" + g)
                s.p.evaluate("(g) => { for (const f of fields.values()) if (f.group === g) { f.error.textContent = 'must be a number from 1.5 to 5'; f.error.hidden = false; f.box.classList.add('wrong'); } }", g)
                s.check(size, g)
            s.p.click("#tab-arm")
            s.check(size, "arm")
            s.p.evaluate("port = {}; dongleInfo = { channel: 13 }")
            s.check(size, "wrong channel")
            s.p.evaluate("port = null")
            s.dev.state = "ARMED"
            fs = flight(drogue=P0, main=P1, backup=P2, drogue_fires=False, main_fires=False, boot=s.boot(), accel=140, burn=4)
            for f in fs:
                f.flags |= 0x3E
            fall = next(i for i, f in enumerate(fs) if f.state == gslib.DROGUE and f.height_dm < 1000)
            s.p.wait_for_function("document.querySelector('#go-word').textContent.includes('ARMED')", timeout=8000)
            s.check(size, "armed")
            s.feed(fs[:fall])
            s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('PROBLEM')")
            s.p.fill("#expected", "12345")
            s.p.set_input_files("#sim-file", os.path.join(OPENROCKET, "v24.12.csv"))
            s.p.wait_for_function("sim && sim.points.length > 100")
            s.p.evaluate("sim.name = 'The big rocket with the long name, 3 m rail and 5 m/s wind'; simWidth = 100; showSim()")
            s.check(size, "flight")
            s.p.evaluate("lastGoodAt -= 754000")
            s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('NO DATA')")
            s.check(size, "no data")
            s.feed(fs[fall:])
            s.dev.state = "LANDED"
            s.p.click("#tab-post")
            s.p.wait_for_function("document.querySelector('#log-head').textContent === 'flight_029.bin'", timeout=8000)
            s.check(size, "post")
            s.p.click("#tab-logs")
            s.p.wait_for_selector("#logs-body tr")
            s.p.click("#logs-all")
            s.check(size, "logs")
            s.p.evaluate("show(newView('a_very_long_name_of_a_recorded_flight_of_last_summer_with_the_big_rocket.bin'))")
            for tab in ("config", "arm", "flight", "post", "logs"):
                s.p.click("#tab-" + tab)
                s.check(size, "playback " + tab)
            s.p.evaluate("unsaved = 0; rec = lastRec = null")                                      # otherwise the page asks if it may close

    def check(s, size, what):
        s.p.wait_for_timeout(120)
        out = s.p.evaluate(s.OUTSIDE)
        if out and os.environ.get("GS_SHOTS"):
            s.p.screenshot(path=os.path.join(os.environ["GS_SHOTS"], f"bad_{what}_{size[0]}x{size[1]}.png".replace(" ", "_")))
        s.assertEqual(out, [], (size, what))


class PageFlight(unittest.TestCase):
    """The Flight and Post-flight tabs without WiFi."""
    setUpClass = classmethod(PagePlaywright.setUpClass.__func__)
    tearDownClass = classmethod(PagePlaywright.tearDownClass.__func__)
    tearDown = PagePlaywright.tearDown
    feed = PagePlaywright.feed

    def setUp(s):
        PagePlaywright.setUp(s)
        s.p.goto("file://" + PAGE)

    def tab(s):
        return s.p.evaluate("tab")

    def test_age_goes_on_without_frames(s):                                 # TEL-15
        s.p.click("#tab-flight")
        s.feed(flight()[:3])
        s.p.wait_for_function("document.querySelector('#age-word').textContent === 'ago: OK'")
        a = float(s.p.locator("#v-age").inner_text().split()[0])
        s.p.wait_for_timeout(700)
        s.assertGreater(float(s.p.locator("#v-age").inner_text().split()[0]), a)
        color = lambda: s.p.evaluate("getComputedStyle($('v-age')).color")
        fresh = color()
        s.p.evaluate("lastGoodAt -= 2500")
        s.p.wait_for_function("document.querySelector('#age-word').textContent === 'ago: LATE'")
        orange = color()
        s.assertIn("CHECK", s.p.locator("#verdict-word").inner_text())
        s.p.evaluate("lastGoodAt -= 7000")
        s.p.wait_for_function("document.querySelector('#age-word').textContent === 'ago: LOST'")
        s.assertEqual(len({fresh, orange, color()}), 3)
        s.assertIn("NO DATA", s.p.locator("#verdict-word").inner_text())
        s.assertIn("Before that", s.p.locator("#verdict-last").inner_text())
        s.assertIn("may be ARMED", s.p.locator("#b-armed").inner_text())

    def test_age_goes_on_behind_a_question(s):
        s.p.click("#tab-flight")
        s.feed(flight()[:3])
        s.p.evaluate("void ask('A question', '', [], 'Yes')")
        s.p.wait_for_function("dlg.open")
        a = s.p.locator("#v-age").inner_text()
        s.p.wait_for_timeout(600)
        s.assertNotEqual(s.p.locator("#v-age").inner_text(), a)

    def test_jump_once_and_again_after_a_false_start(s):                    # TEL-12
        fs = flight()
        up = next(i for i, f in enumerate(fs) if f.state == gslib.LAUNCH)
        s.feed(fs[:up])
        s.assertEqual(s.tab(), "config")
        s.feed(fs[up:up + 2])
        s.assertEqual(s.tab(), "flight")
        s.p.click("#tab-arm")
        s.feed(fs[up + 2:up + 4])
        s.assertEqual(s.tab(), "arm")
        last = fs[up + 3]                                                    # a false start: back to ARMED, the LAUNCH event stays on
        back = [telib.Frame(seq=last.seq + 1 + i, tboot_ms=last.tboot_ms + 200 * (i + 1), state=gslib.ARMED, flags=1, batt_mv=3950, accel_dm_s2=98,
                            events=telib.EVENT_LAUNCH | telib.EVENT_FALSE_START) for i in range(20)]
        s.feed(back)
        s.assertEqual((s.tab(), s.p.evaluate("live.tr.steps.launch")), ("arm", None))
        s.feed(flight(seq=last.seq + 21, boot=back[-1].tboot_ms + 200, pad=0)[:3])
        s.assertEqual(s.tab(), "flight")

    def test_no_data_means_live_charges(s):                                 # TEL-18
        s.p.click("#tab-post")
        s.assertEqual(s.p.locator("#charge-list .live").count(), 4)
        s.assertIn("function unknown", s.p.locator("#charge-list").inner_text())

    def test_download_without_a_recording(s):                               # 13.2.1: every frame stays in memory
        fs = flight()
        s.feed(fs)
        s.p.click("#tab-post")
        with s.p.expect_download() as d:
            s.p.click("#rec-bin")
        with open(d.value.path(), "rb") as f:
            s.assertEqual(f.read(), b"".join(telib.build_frame(x) for x in fs))

    def test_charges_after_ready_for_next_flight(s):                       # m16 of the review of 2026-12-26: new charges may be in it by now
        fs = flight()
        words = lambda: s.p.evaluate("(() => { renderNow(); return document.querySelector('#charge-list').textContent; })()")
        s.feed(fs)
        s.p.click("#tab-post")
        s.assertIn("pulse sent", words())
        s.assertNotIn("LAST flight", words())
        s.feed([telib.Frame(seq=fs[-1].seq + 1, tboot_ms=fs[-1].tboot_ms + 200, state=0, flags=0, batt_mv=4000, height_dm=0, vz_dm_s=0, accel_dm_s2=98, tilt_deg=0, channels=0, events=fs[-1].events)])
        s.assertIn("pulse sent in the LAST flight", words())

    def test_a_late_recording_has_the_whole_flight(s):
        fs = flight()
        s.feed(fs[:100])
        s.p.evaluate("rec = lastRec = null")
        s.p.evaluate(PagePlaywright.FOLDER)
        s.p.evaluate("startRecording()")
        s.p.wait_for_function("rec.handle")
        s.feed(fs[100:150])
        s.p.wait_for_function("disk.last().length === 150 * 29", timeout=8000)

    def test_a_reference_and_an_expected_height(s):
        with tempfile.NamedTemporaryFile(suffix=".bin") as f:
            f.write(b"".join(telib.build_frame(x) for x in flight()))
            f.flush()
            s.p.set_input_files("#ref-file", f.name)
            s.p.wait_for_function("reference && reference.points.length > 100")
        s.assertEqual(s.p.evaluate("[view === live, live.store.length]"), [True, 0])     # never mixed with the live frames
        s.feed(flight()[:100])
        s.p.fill("#expected", "900")
        s.assertEqual(s.p.evaluate("[expected, heightChart(live, span(live)).ref.length > 100, heightChart(live, span(live)).lines[0].name]"), [900, True, "expected 900 m"])

    def test_a_simulation_as_a_band(s):                                     # TEL-19
        s.p.click("#tab-flight")
        s.p.set_input_files("#sim-file", os.path.join(OPENROCKET, "v24.12_nl.ork"))
        s.p.wait_for_function("sim")                                         # one simulation with results: no question
        s.assertEqual(s.p.locator("#sim-name").inner_text(), "green: Simulation 2")
        s.p.reload()                                                        # it stays after a reload in the flight
        s.p.click("#tab-flight")
        s.p.evaluate("(c) => { live.tr.plan = planOf(c); live.tr.proven = true; }", settings(p0="drogue", p1="main"))
        good = gslib.from_simulation(s.rows())
        s.feed(good[:80])
        s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('NOMINAL')")
        s.assertEqual(s.p.evaluate("[heightChart(live, span(live)).band.points.length > 300, simFor(live.tr, span(live), 'tilt').points[50][0]]"), [True, 0])
        pixel = """() => { const c = $('chart-h'), g = c.getContext('2d'), d = g.getImageData(0, 0, c.width, c.height).data; let n = 0;
                       for (let i = 0; i < d.length; i += 4) if (d[i + 1] > d[i] + 40 && d[i + 1] > d[i + 2] + 5) n++; return n; }"""
        s.assertGreater(s.p.evaluate(pixel), 1000)                          # the green band is on the chart
        s.p.fill("#sim-width", "1")
        s.p.locator("#sim-width").blur()
        s.assertEqual(s.p.evaluate("JSON.parse(localStorage.getItem('skybean_gs_sim_width_v1'))"), 1)
        s.p.fill("#sim-width", "0")                                          # not a width: the last good one stays
        s.p.locator("#sim-width").blur()
        s.assertEqual(s.p.locator("#sim-width").input_value(), "1")
        s.p.fill("#sim-width", "15")
        s.p.locator("#sim-width").blur()
        s.feed(good[80:])
        s.p.click("#tab-post")
        s.p.wait_for_function("document.querySelector('#sim-head').textContent === 'simulation'")
        s.assertEqual(s.p.locator("#results-body tr:first-child td:last-child").inner_text(), f"{s.p.evaluate('sim.height'):.1f} m")
        s.p.click("#tab-flight")
        s.p.click("#sim-pick")                                              # remove
        s.assertEqual(s.p.evaluate("[sim, bandOf(live.tr), localStorage.getItem('skybean_gs_sim_v1')]"), [None, None, "null"])

    def test_a_flight_that_leaves_the_band_is_check(s):                      # B39: never a PROBLEM on its own
        s.p.click("#tab-flight")
        s.p.set_input_files("#sim-file", os.path.join(OPENROCKET, "v24.12.csv"))
        s.p.wait_for_function("sim")
        s.p.evaluate("(c) => { live.tr.plan = planOf(c); live.tr.proven = true; }", settings(p0="drogue", p1="main"))
        low = [(t, h * .6, v * .6, a, tilt) for t, h, v, a, tilt in s.rows()]
        s.feed(gslib.from_simulation(low)[:70])
        s.p.wait_for_function("document.querySelector('#verdict-word').textContent.includes('CHECK')")
        s.assertIn("the simulation expects", s.p.locator("#verdict-why").inner_text())

    def test_which_simulation(s):
        s.p.click("#tab-flight")
        s.p.set_input_files("#sim-file", os.path.join(OPENROCKET, "v26.11.ork"))
        s.p.wait_for_function("dlg.open && document.querySelector('#dlg-title').textContent === 'Which simulation?'")
        s.assertEqual(s.p.locator("#dlg-select option").all_inner_texts(), ["Simulation 2: 660 m, highest point after 11.3 s", "Simulation 6: 226 m, highest point after 7.3 s"])
        s.p.select_option("#dlg-select", "1")
        s.p.click("#dlg-yes")
        s.p.wait_for_function("sim && sim.name === 'Simulation 6'")
        s.p.click("#sim-pick")
        for name, data, title, words in (("empty.ork", b"<openrocket version='1.10'><simulations><simulation status='outdated'><name>A</name></simulation></simulations></openrocket>", "No results in this file", "run the simulation"),
                                         ("half.ork", b"PK\x03\x04" + bytes(5000), "Not a usable simulation", "damaged"),
                                         ("x.csv", b"seq,tboot_ms\n1,2\n", "Not a usable simulation", "names of the columns")):
            s.p.set_input_files("#sim-file", dict(name=name, mimeType="application/octet-stream", buffer=data))
            s.p.wait_for_function("(t) => dlg.open && document.querySelector('#dlg-title').textContent === t", arg=title)
            s.assertIn(words, s.p.locator("#dlg-text").inner_text())
            s.p.click("#dlg-no")
        s.assertIsNone(s.p.evaluate("sim"))

    def rows(s):
        return openrocket_rows()

    def test_own_descent_speeds(s):                                         # B38
        s.p.select_option("#class-select", "high")
        s.assertEqual(s.p.evaluate("bands()"), {"single": [4, 9], "drogue": [15, 30]})
        s.p.fill("#band-single-1", "7,5")
        s.p.locator("#band-single-1").blur()
        s.p.fill("#band-drogue-0", "40")
        s.p.locator("#band-drogue-0").blur()                                # lowest above highest: not used
        s.p.reload()
        s.assertEqual(s.p.evaluate("bands()"), {"single": [4, 7.5], "drogue": [15, 30]})

    def test_the_dongle_says_who_it_is(s):                                  # TEL-17, seen on the real dongle on 2026-12-26
        s.p.evaluate("""() => { window.sent = ''; let out;
          window.fake = { open: async () => {}, close: async () => {}, readable: new ReadableStream({ start(c) { out = c; } }),
            writable: new WritableStream({ write(b) { const t = new TextDecoder().decode(b); sent += t; if (sent.split('stats').length === 3 && t.includes('stats'))   // still starting at the first question
              out.enqueue(new TextEncoder().encode('# rx ok 0, bad length 0, bad crc 0, filtered 0, dropped 0, open refused 0\\r\\n# channel 1, key set, sender filter fixed\\r\\n# control off, it needs a key and the address of the craft (key, mac)\\r\\n')); } }) };
          Object.defineProperty(navigator, 'serial', { value: { requestPort: async (o) => { window.asked = o; return fake; } }, configurable: true }); }""")
        s.p.evaluate("connectSerial()")
        s.p.wait_for_function("dongleInfo && dongleInfo.channel === 1")
        s.p.wait_for_timeout(1300)
        s.assertEqual(s.p.evaluate("[asked, sent]"), [{"filters": [{"usbVendorId": 0x303a}]}, "\nstats\n" * 2])           # and then it is quiet

    def test_half_a_line_of_before_does_not_hide_the_control(s):            # B41, seen on the real dongle on 2026-12-29
        s.p.evaluate("""() => { window.asks = 0; let out;
          window.fake = { open: async () => {}, close: async () => {}, readable: new ReadableStream({ start(c) { out = c; } }),
            writable: new WritableStream({ write(b) { if (new TextDecoder().decode(b).includes('stats'))
              out.enqueue(new TextEncoder().encode((asks++ ? '' : 'T d0cf1309b5c0 a22405') + '# control ready\\n# channel 11, key set, sender filter fixed\\n')); } }) };
          Object.defineProperty(navigator, 'serial', { value: { requestPort: async () => fake }, configurable: true }); }""")
        s.p.evaluate("connectSerial()")
        s.p.wait_for_function("radioReady()")
        s.p.wait_for_timeout(1300)
        s.assertEqual(s.p.evaluate("[asks, dongleInfo.channel]"), [2, 11])

    def test_a_small_window_is_filled(s):
        for size in ((1280, 720), (1366, 640)):
            s.p.set_viewport_size(dict(width=size[0], height=size[1]))
            for tab in ("config", "arm", "flight", "post"):
                s.p.click("#tab-" + tab)
                s.assertGreater(s.p.evaluate("(t) => $('page-' + t).getBoundingClientRect().bottom", tab), size[1] - 20, (size, tab))

    def test_a_dongle_that_gives_an_error_goes_on(s):
        s.p.evaluate("""(text) => { let n = 0;
          const stream = () => new ReadableStream({ start(c) { if (n++ === 0) c.error(new Error('break')); else c.enqueue(new TextEncoder().encode(text)); } });
          window.fake = { opened: 0, open: async () => { fake.opened++; }, close: async () => {}, get readable() { return stream(); } };
          Object.defineProperty(navigator, 'serial', { value: { requestPort: async () => fake }, configurable: true }); }""", gslib.lines(flight()[:4]))
        s.p.evaluate("connectSerial()")
        s.p.wait_for_function("live.store.length === 4")
        s.assertEqual(s.p.evaluate("[!!port, fake.opened]"), [True, 1])


OPENROCKET = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "openrocket")


def openrocket_rows():
    """v24.12.csv as the craft would measure it: seconds since the liftoff, height, speed, acceleration, tilt"""
    with open(os.path.join(OPENROCKET, "v24.12.csv"), encoding="utf-8") as f:
        table = [[float(x) for x in line.split(",")] for line in f if line[0] != "#"]
    return [(t - .04, h, v, math.hypot(az + 9.80665, math.sqrt(max(0, a * a - az * az))), 90 - up) for t, h, v, az, a, up in table]


SIM_JS = r"""
const fs = require('fs'), c = require(process.argv[2]), jobs = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
(async () => {
  const out = [];
  for (const job of jobs) {
    try {
      const { sims, empty } = await c.readSimulations(new Uint8Array(job.hex ? Buffer.from(job.hex, 'hex') : fs.readFileSync(job.file)), 'file.csv');
      if (!job.frames) { out.push({ sims, empty }); continue; }
      const tr = c.newTracker(null), frames = [], seen = [], last = { t: null };
      let t0 = null, band = null;
      for (const h of job.frames) {
        const f = c.decodeFrame(c.hexToBytes(h));
        t0 ??= f.tboot_ms; f.t = (f.tboot_ms - t0) / 1000; f.lost = 0;
        frames.push(f); c.trackerAdd(tr, f);
        if (tr.steps.launch) band ??= c.simBand(sims[0], job.width || 15, Math.min(1.5, tr.steps.launch.gap));
        for (const r of c.simReasons(tr, frames, band)) seen.push([f.t - tr.steps.launch.t, r]);
      }
      out.push({ seen, v: c.judge(tr, c.ROCKET_CLASSES.none, 0, false, ['X']).level });
    } catch (e) { out.push({ error: e.message }); }
  }
  process.stdout.write(JSON.stringify(out));
})();
"""


class Simulation(unittest.TestCase):
    """TEL-19: the simulation is read as OpenRocket calculated it, and the band says CHECK for a flight that is really different."""

    @classmethod
    def setUpClass(c):
        CoreNode.setUpClass.__func__(c)
        with open(os.path.join(c.dir, "sim.js"), "w", encoding="utf-8") as f:
            f.write(SIM_JS)

    tearDownClass = classmethod(CoreNode.tearDownClass.__func__)

    def jobs(s, jobs):
        with open(os.path.join(s.dir, "jobs.json"), "w", encoding="utf-8") as f:
            json.dump(jobs, f)
        r = subprocess.run(["node", os.path.join(s.dir, "sim.js"), os.path.join(s.dir, "core.js"), os.path.join(s.dir, "jobs.json")], capture_output=True, text=True, timeout=120)
        s.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    # The highest height and vertical speed, from OpenRocket itself (FlightDataBranch.getMaximum), and its times
    REAL = {"v24.12.csv": (661.239295, 132.300209, 11.336 - .04, 68.493 - .04), "v24.12_nl_ft.csv": (661.796196, 132.338690, None, None), "v24.12_nl.ork": (661.796196, 132.338690, None, None), "v26.11.ork": (660.149464, None, None, None)}

    def test_the_values_are_those_of_openrocket(s):
        out = s.jobs([dict(file=os.path.join(OPENROCKET, n)) for n in s.REAL])
        for (name, (h, v, apogee, end)), got in zip(s.REAL.items(), out):
            sim = got["sims"][0]
            s.assertEqual(sim["name"], "Simulation 2", name)
            s.assertAlmostEqual(sim["height"], h, delta=.01, msg=name)
            if v: s.assertAlmostEqual(sim["speed"], v, delta=.01, msg=name)
            if apogee: s.assertAlmostEqual(sim["apogee"], apogee, delta=.06); s.assertAlmostEqual(sim["end"], end, delta=.001)
            p = sim["points"]
            s.assertAlmostEqual(p[0][3], 9.807, delta=.001)                     # at rest the craft measures gravity
            s.assertAlmostEqual(p[0][4], 0, delta=.02)                          # and it points up
            s.assertLess(min(x[3] for x in p if 2 < x[0] < 11), 1)              # free fall near the highest point
        s.assertEqual([got["empty"] for got in out], [[], [], ["Zonder data"], []])

    def test_csv_and_ork_agree(s):                                          # two exports of one calculation
        a, b = [g["sims"][0]["points"] for g in s.jobs([dict(file=os.path.join(OPENROCKET, n)) for n in ("v24.12_nl.ork", "v24.12_nl_ft.csv")])]
        s.assertEqual(len(a), len(b))
        # 3 decimals of a G: near free fall the root of (total² - vertical²) is then up to 0.44 m/s² off
        for x, y in zip(a, b):
            for i, delta in enumerate((.002, .002, .002, .5, .002)): s.assertAlmostEqual(x[i], y[i], delta=delta)

    def test_other_ways_to_write_it(s):
        with open(os.path.join(OPENROCKET, "v24.12.csv"), encoding="utf-8") as f: text = f.read()
        import zipfile
        with zipfile.ZipFile(os.path.join(OPENROCKET, "v24.12_nl.ork")) as z: xml = z.read("rocket.ork")
        short = "Time (s),Altitude (m)\n" + "".join(",".join(l.split(",")[:2]) + "\n" for l in text.splitlines() if l[0] != "#")
        variants = [text.replace(",", "\t").encode(), text.replace(",", " ").encode(), text.replace("\n", "\r\n").encode(), ("\ufeff" + text).encode(), xml, gzip.compress(xml), short.encode()]
        out = s.jobs([dict(hex=v.hex()) for v in variants])
        for i, got in enumerate(out):
            s.assertNotIn("error", got, i)
            s.assertGreater(got["sims"][0]["height"], 600, i)
        s.assertEqual([out[-1]["sims"][0]["points"][50][i] for i in (2, 3, 4)], [None] * 3)
        for i in range(4): s.assertEqual(len(out[i]["sims"][0]["points"]), sum(l[0] != "#" for l in text.splitlines()), i)

    def test_what_cannot_be_used(s):
        with open(os.path.join(OPENROCKET, "v24.12.csv"), encoding="utf-8") as f: text = f.read()
        bad = {"names of the columns": "".join(l + "\n" for l in text.splitlines() if l[0] != "#"), "altitude is missing": text.replace("Altitude", "Mach number"), "unit": text.replace("Altitude (m)", "Altitude (parsec)"),
               "no table": "hello", "not leave": "Time (s),Altitude (m)\n" + "0,0\n1,0\n" * 9, "not a file of OpenRocket": "<html></html>", "damaged": b"PK\x03\x04 not a zip at all, but long enough to look for its end", "damaged ": b"\x1f\x8b nothing"}
        for (want, data), got in zip(bad.items(), s.jobs([dict(hex=(d if isinstance(d, bytes) else d.encode()).hex()) for d in bad.values()])):
            s.assertIn(want.strip(), got.get("error", str(got)[:200]))

    # ---- the judgement
    def fly(s, change=lambda r: r, width=15, **kw):
        frames = gslib.from_simulation([change(r) for r in openrocket_rows()], noise=.5, **kw)
        return s.jobs([dict(file=os.path.join(OPENROCKET, "v24.12.csv"), width=width, frames=[telib.build_frame(f).hex() for f in frames])])[0]["seen"]

    def test_a_flight_as_simulated_is_quiet(s):
        for hz in (1, 5, 10):
            for seen in (0.05, 0.3): s.assertEqual(s.fly(hz=hz, seen=seen), [], (hz, seen))
        s.assertEqual(s.fly(lambda r: (r[0], r[1] * 1.1, r[2] * 1.1, r[3], r[4])), [])      # 10 % higher
        s.assertEqual(s.fly(lambda r: (r[0], r[1] * .9, r[2] * .9, r[3], r[4])), [])

    def test_a_different_flight_is_seen(s):
        for part in (.7, 1.35):
            seen = s.fly(lambda r: (r[0], r[1] * part, r[2] * part, r[3], r[4]))
            s.assertTrue(any(w.startswith("Height") for _, w in seen) and seen[0][0] < 9, (part, seen[:2]))
        brake = s.fly(lambda r: (r[0], r[1], r[2], r[3] + (25 if 3 < r[0] < 8 else 0), r[4]))        # something brakes it
        s.assertTrue(brake and all(w.startswith("Acceleration") for _, w in brake), brake[:3])
        weak = s.fly(lambda r: (r[0], r[1] * .7, r[2] * .7, r[3] * .6, r[4]))    # a weak motor shows in the speed
        s.assertTrue(any(w.startswith("Vertical speed") for _, w in weak), weak[:3])
        tilted = s.fly(lambda r: (r[0], r[1], r[2], r[3], r[4] + 40))
        s.assertTrue(tilted and all(w.startswith("Tilt") for _, w in tilted), tilted[:3])
        s.assertEqual(s.fly(lambda r: (r[0], r[1], r[2] + (60 if 5 < r[0] < 5.5 else 0), r[3], r[4])), [])     # shorter than 1 s is not enough
        s.assertGreater(len(s.fly(lambda r: (r[0], r[1] * .9, r[2] * .9, r[3], r[4]), width=3)), 20)          # the width counts

    def test_no_comparison_without_a_known_launch(s):
        frames = gslib.from_simulation(openrocket_rows())
        out = s.jobs([dict(file=os.path.join(OPENROCKET, "v24.12.csv"), frames=[telib.build_frame(f).hex() for f in fs]) for fs in (frames[60:], frames)])
        s.assertEqual([o["seen"] for o in out], [[], []])
        s.assertEqual(out[1]["v"], "CHECK")                                  # a reason of the simulation is never more than this

    def test_the_height_that_the_frame_cannot_hold(s):
        frames = gslib.from_simulation([(t, h * 6, v * 6, a, tilt) for t, h, v, a, tilt in openrocket_rows()])
        for f in frames: f.vz_dm_s = 0
        top = [telib.build_frame(f).hex() for f in frames if f.height_dm == 32767 or f.state < 3]
        s.assertGreater(len(top), 40)
        s.assertFalse([w for _, w in s.jobs([dict(file=os.path.join(OPENROCKET, "v24.12.csv"), frames=top)])[0]["seen"] if w.startswith("Height")])


RULES_JS = r"""
const fs = require('fs'), c = require(process.argv[2]);
const jobs = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
process.stdout.write(JSON.stringify(jobs.map((job) => {
  if (job.go) return c.goList(job.go);
  if (job.radio) return c.radioProof(job.radio);
  if (job.summary) return c.planSummary(job.summary);
  const plan = c.planOf(job.cfg), tr = c.newTracker(plan), cls = c.ROCKET_CLASSES[job.cls || 'none'], frames = [], seen = [];
  let t0 = null, last = null;
  for (const [i, h] of job.frames.entries()) {       // the times, as addFrame of the page
    const f = c.decodeFrame(c.hexToBytes(h));
    f.restart = !!last && f.tboot_ms + 1000 < last.tboot_ms;
    if (f.restart) t0 = f.tboot_ms - (last.t + 1) * 1000;
    t0 ??= f.tboot_ms;
    f.t = (f.tboot_ms - t0) / 1000;
    f.lost = last && !f.restart ? c.framesLost(last, f) : 0;
    frames.push(f); c.trackerAdd(tr, f); last = f;
    if (job.proven !== false && plan) tr.proven = true; // the page reads the settings at every arming
    const v = c.judge(tr, cls, 0, false);
    seen.push([f.t, f.state, v.level, v.reasons]);
  }
  return { seen, end: c.judge(tr, cls, job.age || 0, !!job.mixed), steps: tr.steps, phases: c.phaseSteps(tr), charges: c.charges(tr, plan, job.proven !== false), results: c.flightResults(frames, tr) };
})));
"""


ATTITUDE_JS = r"""
const c = require(process.argv[2]), jobs = JSON.parse(require('fs').readFileSync(process.argv[3], 'utf8'));
process.stdout.write(JSON.stringify(jobs.map((job) => { const at = c.newAttitude(); return job.map((s) => { c.attitudeAdd(at, s); return c.attitudePose(at); }); })));
"""


class Attitude(unittest.TestCase):
    """The orientation from acceleration and gyro, against a craft that is turned in a calculation."""

    @classmethod
    def setUpClass(c):
        CoreNode.setUpClass.__func__(c)
        with open(os.path.join(c.dir, "rules.js"), "w", encoding="utf-8") as f:
            f.write(ATTITUDE_JS)

    tearDownClass = classmethod(CoreNode.tearDownClass.__func__)

    def jobs(s, jobs):
        with open(os.path.join(s.dir, "jobs.json"), "w", encoding="utf-8") as f:
            json.dump(jobs, f)
        r = subprocess.run(["node", os.path.join(s.dir, "rules.js"), os.path.join(s.dir, "core.js"), os.path.join(s.dir, "jobs.json")], capture_output=True, text=True, timeout=60)
        s.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    @staticmethod
    def rotation(axis, angle):
        n = math.sqrt(sum(a * a for a in axis)); x, y, z = (a / n for a in axis); c, v, k = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
        return [[c + x*x*k, x*y*k - z*v, x*z*k + y*v], [y*x*k + z*v, c + y*y*k, y*z*k - x*v], [z*x*k - y*v, z*y*k + x*v, c + z*z*k]]

    def turn(s, start, w, seconds, g=9.80665, bias=0.):
        """A craft in orientation start (sensor to world) that turns with w rad/s in its own axes: samples, 5 per second, and the true nose"""
        mul = lambda a, b: [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        out, noses, R, speed = [], [], start, math.sqrt(sum(a * a for a in w))
        for i in range(int(seconds * 5) + 1):
            if i and speed:
                R = mul(R, s.rotation(w, speed * .2))
            out.append(dict(ms=1000 + 200 * i, accel=[R[2][k] * g for k in range(3)], gyro=[a + bias for a in w]))
            noses.append([R[k][0] for k in range(3)])
        return out, noses

    UP = [[0, 0, -1], [0, 1, 0], [1, 0, 0]]                                  # the x axis of the sensor straight up

    def test_the_nose_follows(s):
        for w in ((0, .5, 0), (0, 0, -.5), (0, .3, .4), (1, .2, 0)):
            samples, noses = s.turn(s.UP, w, 3)
            got = s.jobs([samples])[0]
            for pose, true in zip(got, noses):
                s.assertAlmostEqual(pose["nose"][2], true[2], delta=.02)     # the tilt
                s.assertAlmostEqual(sum(a * b for a, b in zip(pose["nose"], pose["side"])), 0, delta=1e-6)
            side = [p["side"] for p in got]
            if w[0] == 0:                                                    # it falls over to one side: the direction stays the same
                heads = [math.atan2(p["nose"][1], p["nose"][0]) for p in got if math.hypot(*p["nose"][:2]) > .3]
                s.assertLess(max(heads) - min(heads), .1)

    def test_a_turn_around_its_own_axis(s):
        samples, _ = s.turn(s.UP, (1.0, 0, 0), 1.6)                          # upright: gravity cannot see it, the gyro can
        got = s.jobs([samples])[0]
        a, b = got[0]["side"], got[-1]["side"]
        s.assertAlmostEqual(math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1]), 1.6, delta=.02)

    def test_a_craft_that_stands_still_stands_still(s):
        samples, _ = s.turn(s.UP, (0, 0, 0), 120, bias=.015)                 # the error of the sensor, seen on the real craft
        got = s.jobs([samples])[0]
        s.assertGreater(sum(a * b for a, b in zip(got[0]["side"], got[-1]["side"])), .9999)

    def test_mounted_upside_down_lying_and_restart(s):
        down = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
        samples, _ = s.turn(down, (0, 0, 0), 1)
        s.assertLess(s.jobs([samples])[0][-1]["nose"][2], -.999)              # FL-15: the nose is fixed, so it points down
        flat, _ = s.turn([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], (0, 0, 0), 1)
        s.assertGreater(s.jobs([flat])[0][0]["nose"][0], .999)                # lying down: to the right
        later, _ = s.turn(s.UP, (0, 0, 0), 1)
        for x in later:
            x["ms"] -= 900
        s.assertGreater(s.jobs([flat + later])[0][-1]["nose"][2], .999)       # the clock starts again
        s.assertEqual(s.jobs([s.turn(s.UP, (0, 0, 0), 1, g=60)[0]])[0][-1], None)  # accelerating: what is up is not known


class Rules(unittest.TestCase):
    """The rules of the ground station, without a browser: TEL-16, TEL-17, TEL-18."""
    DUAL = settings(p0="drogue", p1="main")
    LOGGER = settings()

    @classmethod
    def setUpClass(c):
        CoreNode.setUpClass.__func__(c)
        with open(os.path.join(c.dir, "rules.js"), "w", encoding="utf-8") as f:
            f.write(RULES_JS)

    tearDownClass = classmethod(CoreNode.tearDownClass.__func__)

    def jobs(s, jobs):
        with open(os.path.join(s.dir, "jobs.json"), "w", encoding="utf-8") as f:
            json.dump(jobs, f)
        r = subprocess.run(["node", os.path.join(s.dir, "rules.js"), os.path.join(s.dir, "core.js"), os.path.join(s.dir, "jobs.json")], capture_output=True, text=True, timeout=120)
        s.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout)

    def fly(s, frames, cfg=None, **kw):
        return s.jobs([dict(frames=[telib.build_frame(f).hex() for f in frames], cfg=cfg, **kw)])[0]

    def first(s, r, level, word=""):
        return next((t for t, _, lv, why in r["seen"] if lv == level and any(word in w for w in why)), None)

    def levels(s, r):
        return {lv for _, _, lv, _ in r["seen"]}

    # ---- the judgement
    def test_good_flights_are_nominal(s):
        cases = [(s.DUAL, {}), (settings(p0="drogue"), dict(main=0, dual=False)), (s.LOGGER, dict(drogue=0, main=0, dual=False)),
                 (settings(p0="drogue", p1="main", p2="backup:drogue"), dict(backup=P2)),                      # B24: a back-up is normal
                 (settings(p1="free"), dict(drogue=0, main=0, dual=False)), (settings(p2="drogue", p3="main"), dict(drogue=P2, main=P3))]
        for cfg, kw in cases:
            for hz in (1, 5, 10):
                r = s.fly(flight(hz=hz, **kw), cfg)
                s.assertEqual(s.levels(r), {"NOMINAL"}, (kw, hz, [x for x in r["seen"] if x[2] != "NOMINAL"][:3]))
                s.assertEqual([p["status"] for p in r["phases"]], ["done"] * len(r["phases"]), kw)

    def test_no_drogue(s):
        r = s.fly(flight(drogue_fires=False, main_fires=False), s.DUAL)
        s.assertAlmostEqual(s.first(r, "PROBLEM", "drogue has NOT fired") - r["steps"]["apogee"]["t"], 2.2, delta=.21)
        s.assertEqual(r["end"]["level"], "PROBLEM")                          # still there after the landing
        s.assertEqual({p["key"]: p["status"] for p in r["phases"]}["drogue"], "missing")

    def test_a_drogue_that_waits_is_not_late(s):                            # apogee_delay_s and apogee_lock_s
        cfg = settings(p0="drogue", p1="main")
        cfg["flight"]["apogee_delay_s"] = 5
        s.assertIsNone(s.first(s.fly(flight(delay=5), cfg), "PROBLEM"))
        s.assertIsNotNone(s.first(s.fly(flight(delay=5), s.DUAL), "PROBLEM", "drogue has NOT fired"))
        cfg = settings(p0="drogue", p1="main")
        cfg["flight"]["apogee_lock_s"] = 20
        r = s.fly(flight(drogue_fires=False), cfg)
        s.assertAlmostEqual(s.first(r, "PROBLEM", "drogue has NOT") - r["steps"]["launch"]["t"], 22.2, delta=.21)

    def test_no_main(s):
        r = s.fly(flight(main_fires=False), s.DUAL)
        low = next(x.tboot_ms for x in flight(main_fires=False) if x.state == gslib.DROGUE and x.height_dm < 1500) / 1000 - 10
        s.assertAlmostEqual(s.first(r, "PROBLEM", "main has NOT fired") - low, 3.2, delta=.41)
        s.assertEqual({p["key"]: p["status"] for p in r["phases"]}["main"], "missing")

    def test_a_low_flight_gives_the_main_its_time(s):
        r = s.fly(flight(accel=30, burn=1.2), s.DUAL)                        # the highest point is below the main altitude: 2 s after the drogue
        s.assertLess(r["results"]["height"], 150)
        s.assertIsNone(s.first(r, "PROBLEM"))

    def test_descent_speeds(s):
        for speeds, cls, level, word in (((18., 12.), "none", "CHECK", "Falling fast"), ((18., 16.), "none", "PROBLEM", "much too fast"), ((18., 2.), "none", "CHECK", "slowly"),
                                         ((36., 6.), "none", "CHECK", "Falling fast"), ((12., 6.), "high", "CHECK", "slowly"), ((18., 7.5), "low", "CHECK", "Falling fast"), ((18., 7.5), "high", None, "")):
            r = s.fly(flight(speeds=speeds), s.DUAL, cls=cls)
            if level: s.assertIsNotNone(s.first(r, level, word), speeds)
            else: s.assertEqual(s.levels(r), {"NOMINAL"}, r["seen"][-1])
        r = s.fly(flight(drogue=0, main=0, dual=False, chute=False), s.LOGGER)  # the motor did not eject
        s.assertAlmostEqual(s.first(r, "PROBLEM", "much too fast") - r["steps"]["apogee"]["t"], 5.1, delta=.21)

    def test_flags_tilt_and_restart(s):
        def change(f, **kw):
            for x in f:
                for k, v in kw.items(): setattr(x, k, v)
            return f
        good = flight()
        for flag, level in ((telib.FLAG_SENSOR_FAULT, "PROBLEM"), (telib.FLAG_STORAGE_FAULT, "CHECK"), (telib.FLAG_CONFIG_WARNING, "CHECK"), (telib.FLAG_USB_POWER, "NOMINAL")):
            s.assertEqual(s.fly(change(flight(), flags=1 | flag), s.DUAL)["end"]["level"], level)
        for part, level in (((gslib.LAUNCH, gslib.ASCENT), {"NOMINAL", "CHECK"}), ((gslib.DROGUE,), {"NOMINAL"})):
            fs = flight()
            change([f for f in fs if f.state in part], tilt_deg=45)
            s.assertEqual(s.levels(s.fly(fs, s.DUAL)), level)
        top = max(f.vz_dm_s for f in good)                                    # every rocket tips over near the highest point
        s.assertEqual(s.levels(s.fly([change([f], tilt_deg=80)[0] if f.state == gslib.ASCENT and f.vz_dm_s < .35 * top else f for f in flight()], s.DUAL)), {"NOMINAL"})
        fs = flight()
        cut = next(i for i, f in enumerate(fs) if f.state == gslib.DROGUE) + 20
        for i, f in enumerate(fs[cut:]): f.seq, f.tboot_ms = i, 700 + i * 200
        r = s.fly(fs, s.DUAL)
        s.assertIn("The craft restarted in flight.", r["end"]["reasons"])
        s.assertGreater(r["steps"]["landed"]["t"], r["steps"]["main"]["t"])

    def test_lost_packets(s):
        fs = flight()
        s.assertEqual(s.levels(s.fly([f for i, f in enumerate(fs) if i % 6], s.DUAL)), {"NOMINAL"})        # 17 %
        s.assertIsNotNone(s.first(s.fly([f for i, f in enumerate(fs) if i % 4], s.DUAL), "CHECK", "packets lost"))  # 25 %

    def test_age(s):                                                        # NO DATA above 10 s, with what was known before
        fs = flight()[:60]
        s.assertEqual(s.fly([], s.DUAL)["end"]["level"], "NO DATA")
        for age, level in ((2.9, "NOMINAL"), (3.1, "CHECK"), (10, "CHECK"), (10.1, "NO DATA")):
            s.assertEqual(s.fly(fs, s.DUAL, age=age)["end"]["level"], level, age)
        s.assertEqual(s.fly(fs, s.DUAL, age=11)["end"]["last"]["level"], "NOMINAL")
        s.assertEqual(s.fly(fs, s.DUAL, mixed=True)["end"]["level"], "CHECK")

    def test_unknown_settings(s):
        r = s.fly(flight(), None)
        s.assertEqual(s.levels(r), {"CHECK"})
        s.assertIsNotNone(r["steps"]["drogue"])                              # the events in the frames say it as well
        s.assertIsNotNone(r["steps"]["main"])
        r = s.fly(flight(drogue=0, main=0, dual=False, chute=False), None)
        s.assertIsNotNone(s.first(r, "PROBLEM", "much too fast"))

    def test_times(s):
        fs = flight()
        r = s.fly(fs, s.DUAL)
        s.assertAlmostEqual(r["steps"]["burnout"]["t"] - r["steps"]["launch"]["t"], 2, delta=.3)
        s.assertEqual([k for k, v in r["steps"].items() if v["est"]], ["burnout"])
        a = next(i for i, f in enumerate(fs) if f.state == gslib.DROGUE)
        r = s.fly(fs[:a - 10] + fs[a + 10:], s.DUAL)                          # the highest point fell in a hole
        s.assertTrue(r["steps"]["apogee"]["est"] and r["steps"]["drogue"]["est"] and not r["steps"]["main"]["est"])
        r = s.fly(fs[a + 20:], s.DUAL)                                       # joined during the descent
        s.assertTrue(r["steps"]["launch"]["est"])
        r = s.fly(fs[:a - 10] + fs[-10:], s.DUAL)                             # and nothing of the descent at all
        s.assertEqual({p["key"]: p["status"] for p in r["phases"]}["apogee"], "unseen")

    def test_results(s):
        fs = flight()
        r = s.fly(fs, s.DUAL)["results"]
        s.assertEqual((r["height"], r["speed"], r["lost"]), (max(f.height_dm for f in fs) / 10, max(f.vz_dm_s for f in fs) / 10, 0))
        for k, v in (("drogueSpeed", 18), ("mainSpeed", 6), ("landingSpeed", 6), ("accel", 69.8)): s.assertAlmostEqual(r[k], v, delta=.1, msg=k)
        fs = flight(accel=140, burn=4)
        s.assertTrue(s.fly(fs, s.DUAL)["results"]["above"])                  # the frame ends at 3276.7 m
        s.assertIsNone(s.fly(flight()[:-60], s.DUAL)["results"]["landingSpeed"])

    # ---- the 34 real logs
    def test_real_logs(s):
        import flightlib, test_flights
        frames = []
        class Recorder(flightlib.Flight):
            def __init__(f, *a, **k): super().__init__(*a, **k); f.n = 0
            def step(f, t, p, a, g=(0, 0, 0), flags=flightlib.ALL):
                e = super().step(t, p, a, g, flags); f.n += 1
                if f.n % 20 == 0:
                    x = f.get(); st = int(x["state"])
                    frames.append(telib.Frame(seq=len(frames) & 0xFFFF, tboot_ms=round(t * 1000), state=st, flags=1 if 1 <= st <= 6 else 0, batt_mv=3900, tilt_deg=min(255, round(x["tilt"])),
                                              height_dm=max(-32768, min(32767, round(x["h"] * 10))), vz_dm_s=0 if st <= 1 else round(x["v"] * 10), accel_dm_s2=round(10 * math.sqrt(sum(q * q for q in a)))))
                return e
        real = test_flights.Flight
        s.addCleanup(setattr, test_flights, "Flight", real)
        test_flights.Flight = Recorder
        jobs, heights = [], []
        for f in json.load(gzip.open(test_flights.DATA)):
            frames.clear(); test_flights.replay(f); heights.append((f["name"], f["height"]))
            jobs.append(dict(frames=[telib.build_frame(x).hex() for x in frames], cfg=s.LOGGER))
        out, tilted = s.jobs(jobs), 0
        s.assertEqual(len(out), 34)
        for r, (name, height) in zip(out, heights):
            before = [x for x in r["seen"] if x[1] < gslib.DESCENT]
            s.assertNotIn("PROBLEM", {x[2] for x in before}, name)            # nothing goes wrong before the highest point
            s.assertNotIn("NO DATA", s.levels(r), name)
            tilted += "CHECK" in {x[2] for x in before}
            s.assertTrue(r["results"]["above"] if height > 3277 else abs(r["results"]["height"] - height) < 25, (name, height, r["results"]))
            s.assertLess(r["steps"]["launch"]["t"], r["steps"]["burnout"]["t"], name); s.assertLess(r["steps"]["burnout"]["t"], r["steps"]["apogee"]["t"], name)
        s.assertLessEqual(tilted, 8)                                         # 29 when the last seconds before the highest point count too

    # ---- the review of 2026-12-26
    def test_a_parachute_that_did_not_fire_is_a_problem_after_the_landing(s):      # G5: the radio is often lost near the ground
        for kw, words in ((dict(main_fires=False), "main has NOT fired"), (dict(drogue_fires=False), "drogue has NOT fired"), (dict(main_fires=False, drogue_fires=False), "drogue has NOT fired")):
            fs = flight(**kw)
            low = next(i for i, f in enumerate(fs) if f.state == gslib.DROGUE and f.height_dm < 1600)
            r = s.fly(fs[:low] + [f for f in fs if f.state == gslib.LANDED], s.DUAL)
            s.assertEqual(r["end"]["level"], "PROBLEM", kw); s.assertIn(words, " ".join(r["end"]["reasons"]))
        fs = flight()
        low = next(i for i, f in enumerate(fs) if f.state == gslib.DROGUE and f.height_dm < 1600)       # it did fire in the hole: the events say so
        s.assertNotIn("PROBLEM", {x[2] for x in s.fly(fs[:low] + [f for f in fs if f.state == gslib.LANDED], s.DUAL)["seen"]})

    def test_falling_before_the_highest_point(s):                           # G6: the craft misses the highest point, or the launch
        fs = flight(drogue_fires=False, main_fires=False, chute=False)
        for state, before in ((gslib.ASCENT, {"NOMINAL"}), (gslib.ARMED, {"NOMINAL", "CHECK"})):
            for f in fs:
                if gslib.LAUNCH <= f.state <= gslib.DROGUE and (state == gslib.ARMED or f.state == gslib.DROGUE): f.state, f.events = state, 0
            air = [f for f in fs if f.state != gslib.LANDED and f.height_dm > 0 or f.tboot_ms < 14000]
            r = s.fly(air, s.DUAL)
            s.assertEqual(r["end"]["level"], "PROBLEM"); s.assertIn("did not see the highest point", " ".join(r["end"]["reasons"]))
            up = {x[2] for x, f in zip(r["seen"], air) if f.vz_dm_s >= -90}
            s.assertEqual(up, before, state)
        s.assertIsNotNone(s.first(r, "CHECK", "did not see a launch"))

    def test_settings_that_are_not_proven(s):                               # G3
        r = s.fly(flight(), s.DUAL, proven=False)
        s.assertEqual(s.levels(r), {"CHECK"})
        s.assertEqual([c["status"] for c in r["charges"]], ["fired", "fired", "live", "live"])

    # ---- TEL-18
    def test_charges(s):
        status = lambda r: [c["status"] for c in r["charges"]]
        cfg = settings(p0="drogue", p1="main", p2="backup:main")
        s.assertEqual(status(s.fly(flight(), s.DUAL)), ["fired", "fired", "none", "none"])
        s.assertEqual(status(s.fly(flight(), cfg)), ["fired", "fired", "live", "none"])
        s.assertEqual(status(s.fly(flight(drogue_fires=False, main_fires=False), s.DUAL)), ["live", "live", "none", "none"])
        s.assertEqual(status(s.fly([], s.DUAL)), ["live", "live", "none", "none"])
        s.assertEqual(status(s.fly([], None)), ["live"] * 4)
        s.assertEqual(status(s.fly(flight(), None)), ["fired", "fired", "live", "live"])                    # the bits of the channels need no settings
        fs = flight()
        fire = next(i for i, f in enumerate(fs) if f.channels & P1)
        s.assertEqual(status(s.fly(fs[:fire], s.DUAL)), ["fired", "live", "none", "none"])                  # the radio stopped before the main
        landed = [f for f in fs if f.state == gslib.LANDED]                    # joined after the landing: the channels are cleared, the events stay
        s.assertEqual({f.channels for f in landed}, {0})
        s.assertEqual(status(s.fly(landed, s.DUAL)), ["fired", "fired", "none", "none"])
        s.assertEqual(status(s.fly(landed, settings(p0="drogue", p1="main", p2="drogue"))), ["live", "fired", "live", "none"])   # which of the two?
        s.assertEqual(status(s.fly(landed, None)), ["live"] * 4)
        again = flight(seq=5000, boot=500000)[:10]                           # armed again: new charges
        s.assertEqual(status(s.fly(fs + again, s.DUAL)), ["live", "live", "none", "none"])

    def test_old_firmware_says_fired_at_every_landing(s):                  # m18: frame version 1
        def seen(frames): return s.jobs([dict(frames=[telib.build_frame_v1(f).hex() for f in frames], cfg=s.DUAL)])[0]
        fs = flight(drogue_fires=False, main_fires=False)
        for f in fs:
            if f.state == gslib.LANDED: f.events |= 4 | 8
        r = seen(fs)
        s.assertEqual([c["status"] for c in r["charges"]], ["live", "live", "none", "none"])
        s.assertFalse(r["steps"].get("drogue") or r["steps"].get("main"))
        s.assertEqual([c["status"] for c in seen(flight())["charges"]], ["fired", "fired", "none", "none"])

    # ---- TEL-17: each reason apart
    def test_go_list(s):
        st = dict(ready=True, problems="", battery_mv=3950, usb_powered=False, free_kb=1936, slow_only=False, config_needs_review=False, restart_needed=False, config_warnings="", telemetry_problem="")
        good = dict(status=st, tilt=3, telemetry=dict(enabled=True, hz=5, channel=1), unsaved=False, dongle=dict(channel=1), recording="file")
        cases = [({}, {}, []), (dict(ready=False, problems="barometer not working"), {}, ["craft"]), ({}, dict(tilt=20.5), ["tilt"]), ({}, dict(tilt=None), ["tilt"]),
                 (dict(battery_mv=3400), {}, ["battery"]), (dict(battery_mv=-1), {}, ["battery"]), (dict(usb_powered=True, battery_mv=4550), {}, ["battery"]),
                 (dict(free_kb=100), {}, ["memory"]), (dict(slow_only=True), {}, ["memory"]), (dict(restart_needed=True), {}, ["settings"]), (dict(config_needs_review=True), {}, ["settings"]),
                 (dict(config_warnings="x"), {}, ["settings"]), ({}, dict(unsaved=True), ["settings"]), ({}, dict(telemetry=dict(enabled=False, hz=5)), ["telemetry"]),
                 (dict(telemetry_problem="wrong channel"), {}, ["telemetry"]), ({}, dict(dongle=False), ["dongle"]), ({}, dict(dongle=None), ["dongle"]), ({}, dict(dongle=dict(channel=6)), ["dongle"]), ({}, dict(dongle={}), []), ({}, dict(recording=""), []),
                 ({}, dict(recording="auto", folder="Flights"), []), ({}, dict(recording="memory"), []), ({}, dict(recording="error"), ["recording"]), (dict(free_kb=1000, problems="less than 1.2 MB free"), {}, [])]
        for (a, b, want), got in zip(cases, s.jobs([dict(go={**good, "status": {**st, **a}, **b}) for a, b, _ in cases])):
            s.assertEqual([x["key"] for x in got if x["level"] == "no"], want, (a, b))
            s.assertTrue(all(x["text"] for x in got))
        got = s.jobs([dict(go={**good, "status": None})])[0]
        s.assertEqual([x["key"] for x in got if x["level"] != "no"], ["dongle", "recording"])

    def test_radio_proof(s):
        good = dict(same=True, recent=15, frameArmed=True, dongle=True, telemetryOff=False)
        for change, ok in (({}, True), (dict(same=False), False), (dict(same=None), False), (dict(recent=0), False), (dict(recent=2), False), (dict(frameArmed=False), False), (dict(recent=0, dongle=False), False)):
            s.assertEqual(s.jobs([dict(radio={**good, **change})])[0]["ok"], ok, change)

    def test_summary(s):
        cfg = settings(p0="drogue", p1="main", p2="backup:drogue", s0="free")
        cfg["act"]["s0"].update(trigger="landing", delay_s=2)
        s.assertEqual(s.jobs([dict(summary=cfg)])[0], ["P0 drogue at apogee", "P1 main at 150 m", "P2 back-up, 1 s after the drogue", "S0 free action after landing, 2 s later"])
        s.assertEqual(s.jobs([dict(summary=s.LOGGER)])[0], [])


if __name__ == "__main__":
    unittest.main()
