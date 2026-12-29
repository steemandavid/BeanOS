"""The settings page in a real browser (CFG-04 to CFG-10, CFG-14, WEB-03). Needs: pip install playwright, playwright install chromium"""
import json, os, tempfile, unittest
from fake_device import serve, cfg
try:
    from playwright.sync_api import sync_playwright, expect
    _PLAYWRIGHT = True
except ImportError:
    _PLAYWRIGHT = False
FLIGHT = dict(max_height_m=312.4, apogee_s=7.9, max_accel_ms2=98.1, accel_limited=False, landed=True, duration_s=68., landing_speed_ms=5.2)
I = lambda path: "#c-" + path.replace(".", "-")

@unittest.skipUnless(_PLAYWRIGHT, "playwright is not installed")
class Page(unittest.TestCase):
    @classmethod
    def setUpClass(c): c.pw = sync_playwright().start(); c.browser = c.pw.chromium.launch()
    @classmethod
    def tearDownClass(c): c.browser.close(); c.pw.stop()
    def setUp(s):
        s.dev, s.srv = serve(); s.addCleanup(s.srv.server_close); s.addCleanup(s.srv.shutdown); s.dev.files = {"flight_001.bin": FLIGHT}
        ctx = s.browser.new_context(viewport={"width": 360, "height": 740}, has_touch=True, accept_downloads=True); s.addCleanup(ctx.close); s.p = ctx.new_page(); s.p.set_default_timeout(5000); s.errors = []
        s.p.on("pageerror", lambda e: s.errors.append(str(e))); s.typed = []; s.shown = []; s.p.on("dialog", s.dialog); s.open()
    def dialog(s, d):                                                    # login, arm code, confirm and alert
        s.shown.append(d.message)
        if d.type != "prompt": d.accept()
        elif s.typed: d.accept(s.typed.pop(0))
        else: d.accept(s.dev.password() if "WiFi password" in d.message else d.message.split("\n")[-1])
    def tearDown(s): s.assertEqual(s.errors, [])
    def open(s): s.p.goto(f"http://127.0.0.1:{s.srv.server_port}/"); s.p.wait_for_selector("#cfg-form:not([hidden])"); expect(s.p.locator("#state-badge")).to_have_text(s.dev.state)
    def more(s): s.p.click("#cfg-more > summary")
    def save(s):
        with s.p.expect_response("**/api/config/rules"): s.p.click("#cfg-save")     # the page loads the saved settings again
        expect(s.p.locator("#cfg-save")).to_be_disabled(); expect(s.p.locator(".changed")).to_have_count(0)
    def upload(s, text):
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as f: f.write(text if isinstance(text, str) else json.dumps(text))
        s.addCleanup(os.unlink, f.name); s.p.set_input_files("#cfg-file", f.name); s.p.wait_for_selector("#dlg[open]")
    def put(s, c): s.assertEqual(s.dev.update(c, False)[0], 200); s.dev.posts.clear(); s.open()
    def test_every_setting(s):                                           # CFG-04, CFG-07
        new = {"flight.auto_arm_on_boot": True, "flight.launch_accel_g": 2.5, "flight.imu_fast_hz": 200, "flight.imu_slow_hz": 50, "flight.wifi_off_in_flight": False, "flight.main_altitude_m": 200, "flight.fl17": True, "flight.pulse_ms": 500, "flight.auto_arm_pyros": True, "flight.apogee_lock_s": 4, "flight.apogee_delay_s": 1,
               "act.p0.function": "drogue", "act.p0.backup_of": "drogue", "act.p0.trigger": "apogee", "act.p0.delay_s": 0, "act.p0.min_altitude_m": 0, "act.p1.function": "main", "act.p1.backup_of": "drogue", "act.p1.trigger": "altitude_down", "act.p1.delay_s": 0, "act.p1.min_altitude_m": 200,
               "act.p2.function": "backup", "act.p2.backup_of": "main", "act.p2.trigger": "apogee", "act.p2.delay_s": 3, "act.p2.min_altitude_m": 0, "act.p3.function": "free", "act.p3.backup_of": "drogue", "act.p3.trigger": "altitude_down", "act.p3.delay_s": 5, "act.p3.min_altitude_m": 10,
               "act.s0.function": "free", "act.s0.trigger": "landing", "act.s0.delay_s": 2, "act.s0.min_altitude_m": 0, "act.s1.function": "off", "act.s1.trigger": "landing", "act.s1.delay_s": 0, "act.s1.min_altitude_m": 0,
               "act.s0.rest_us": 900, "act.s0.active_us": 1600, "act.s0.motion_ms": 400, "act.s1.rest_us": 1100, "act.s1.active_us": 1400, "act.s1.motion_ms": 600,
               "bean_webui.enabled": False, "bean_webui.mdns_hostname": "falcon", "bean_webui.sensor_update_hz": 8,
               "bean_webui.wifi.mode": "sta", "bean_webui.wifi.ap.ssid": "Pad", "bean_webui.wifi.ap.password": "pad-password", "bean_webui.wifi.ap.channel": 11, "bean_webui.wifi.ap.max_connections": 3, "bean_webui.wifi.sta.ssid": "Home é", "bean_webui.wifi.sta.password": "home-password",
               "bean_battery.low_voltage_v": 3.7, "bean_battery.critical_voltage_v": 3.6, "bean_battery.shutdown_delay_s": 20,
               "telemetry.enabled": False, "telemetry.hz": 5, "telemetry.channel": 3, "telemetry.key": "tel-secret", "telemetry.dongle_mac": "d0:cf:13:09:b5:c0", "signals.leds": False, "signals.buzzer": False}
        s.assertEqual(set(new), {r["path"] for r in cfg.describe()}); s.more()
        for p, v in new.items():
            q = s.p.locator(I(p)); tag = q.evaluate("e => e.tagName")
            if isinstance(v, bool): q.set_checked(v)
            elif tag == "SELECT": q.select_option(str(v))
            else: q.fill(str(v).replace(".", ",") if isinstance(v, float) else str(v))     # comma as on a Dutch phone
        s.p.click("#cfg-save"); s.p.click("#dlg-yes"); expect(s.p.locator("#restart-note")).to_be_visible(); got = cfg.leaves(s.dev.config); got.pop("config_version"); s.assertEqual(got, new)
        s.open(); s.more(); s.assertEqual(s.p.locator(I("bean_webui.wifi.sta.password")).input_value(), ""); s.assertEqual(s.p.locator(I("flight.launch_accel_g")).input_value(), "2.5")
    def test_a_low_main_is_red(s):                                       # B43
        s.open(); q = s.p.locator(I("flight.main_altitude_m")); w = s.p.get_by_text("Lower than 40 m")
        for v, low in (("40", False), ("39", True), ("150", False)): q.fill(v); s.assertEqual(w.is_visible(), low, v)
    def test_only_changes_are_sent(s):
        expect(s.p.locator("#cfg-save")).to_be_disabled(); s.p.check(I("flight.auto_arm_on_boot")); s.save(); s.assertEqual([(a, json.loads(b)) for a, b in s.dev.posts], [("/api/config", {"config_version": 4, "flight": {"auto_arm_on_boot": True}})]); expect(s.p.locator("#restart-note")).to_be_hidden()
    def test_password_stays_or_is_removed(s):
        w = {"bean_webui": {"wifi": {"sta": {"ssid": "Home", "password": "home-secret"}}}}; s.put({"config_version": 4, **w}); s.p.fill(I("bean_webui.wifi.sta.ssid"), "Other"); s.save(); g = lambda: s.dev.config["bean_webui"]["wifi"]["sta"]
        s.assertEqual(g(), {"ssid": "Other", "password": "home-secret"}); s.assertNotIn("home-secret", s.p.content()); s.p.check(I("bean_webui.wifi.sta.password")+"-none"); s.save(); s.assertEqual(g()["password"], "")
    def test_bad_value_shows_at_the_field(s):
        s.more(); s.p.fill(I("flight.launch_accel_g"), "9"); s.p.click("#cfg-more > summary"); s.p.click("#cfg-save"); e = s.p.locator(".setting", has=s.p.locator(I("flight.launch_accel_g"))).locator("p.bad"); expect(e).to_be_visible(); expect(e).to_contain_text("1.5 to 5")
        s.assertEqual(s.dev.config, cfg.DEFAULTS); s.p.fill(I("flight.launch_accel_g"), "3"); expect(e).to_be_hidden(); s.save(); s.assertEqual(s.dev.config["flight"]["launch_accel_g"], 3)
        for t in ("", "abc"): s.p.fill(I("flight.launch_accel_g"), t); s.p.click("#cfg-save"); expect(e).to_be_visible(); s.assertEqual(s.dev.config["flight"]["launch_accel_g"], 3)
    def test_locked_unless_before_arming(s):                             # CFG-06
        s.p.check(I("flight.auto_arm_on_boot")); expect(s.p.locator("#cfg-save")).to_be_enabled()
        for st in ("ARMED", "ASCENT", "LANDED"): s.dev.state = st; expect(s.p.locator("#state-badge")).to_have_text(st); expect(s.p.locator("#cfg-save")).to_be_disabled(); expect(s.p.locator("#cfg-state")).to_be_visible()
        s.dev.state = "PRELAUNCH"; expect(s.p.locator("#cfg-save")).to_be_enabled(); s.save()
    def test_export_reset_import(s):                                     # CFG-08, CFG-10, CFG-14
        s.put({"config_version": 4, "flight": {"launch_accel_g": 3.5, "imu_slow_hz": 50}, "bean_webui": {"wifi": {"sta": {"ssid": "Home", "password": "home-secret"}}}}); mine = s.dev.config; s.more()
        with s.p.expect_download() as d: s.p.click("#cfg-export")
        s.assertEqual(d.value.suggested_filename, "skybean-settings.json")
        with open(d.value.path()) as f: text = f.read()
        s.assertNotIn("secret", text); s.p.click("#cfg-reset"); s.p.click("#dlg-no"); s.assertEqual(s.dev.config, mine); s.p.click("#cfg-reset"); s.p.click("#dlg-yes"); expect(s.p.locator(I("bean_webui.wifi.sta.ssid"))).to_have_value(""); s.assertEqual(s.dev.config, cfg.DEFAULTS)
        s.upload(text); expect(s.p.locator("#dlg-list li")).to_have_count(3); expect(s.p.locator("#dlg-list")).to_contain_text("Launch threshold: 2 g → 3.5 g"); s.p.click("#dlg-no"); s.assertEqual(s.dev.config, cfg.DEFAULTS)
        s.upload(text); s.p.click("#dlg-yes"); expect(s.p.locator(I("bean_webui.wifi.sta.ssid"))).to_have_value("Home"); s.assertEqual(cfg.public(s.dev.config), cfg.public(mine))
    def test_previous(s): s.put({"config_version": 4, "flight": {"launch_accel_g": 3}}); s.put({"config_version": 4, "flight": {"launch_accel_g": 4}}); s.more(); s.p.click("#cfg-restore"); expect(s.p.locator("#dlg-list")).to_contain_text("4 g → 3 g"); s.p.click("#dlg-yes"); expect(s.p.locator(I("flight.launch_accel_g"))).to_have_value("3")
    def test_bad_import(s):
        s.more(); s.upload({"config_version": 4, "flight": {"launch_accel_g": 99, "lunch": 1}}); expect(s.p.locator("#dlg-list li")).to_have_count(2); expect(s.p.locator("#dlg-yes")).to_be_hidden(); s.p.click("#dlg-no")
        s.upload("{ broken"); expect(s.p.locator("#dlg-title")).to_contain_text("cannot be read"); s.p.click("#dlg-no"); s.assertEqual(s.dev.config, cfg.DEFAULTS); s.upload("﻿" + json.dumps({"bean_battery": {"low_voltage": 3.8}})); expect(s.p.locator("#dlg-list")).to_contain_text("new name"); s.p.click("#dlg-yes"); expect(s.p.locator(I("bean_battery.low_voltage_v"))).to_have_value("3.8")
    def test_names_cannot_inject_html(s): s.upload({"config_version": 4, "bean_webui": {"wifi": {"sta": {"ssid": "<img src=x onerror=alert(1)>"}}}}); s.assertEqual(s.p.locator("#dlg-list img").count(), 0); s.p.click("#dlg-yes"); expect(s.p.locator(I("bean_webui.wifi.sta.ssid"))).to_have_value("<img src=x onerror=alert(1)>")
    def test_flight_result(s):                                           # WEB-03
        expect(s.p.locator("#f-height")).to_have_text("312 m"); expect(s.p.locator("#f-accel")).to_have_text("10.0 g"); expect(s.p.locator("#f-note")).to_be_hidden(); s.dev.state = "ASCENT"; expect(s.p.locator("#state-badge")).to_have_text("ASCENT")
        s.dev.files["flight_002.bin"] = {**FLIGHT, "landing_speed_ms": 13.1, "accel_limited": True}; s.dev.state = "LANDED"; expect(s.p.locator("#flight-name")).to_have_text("flight_002.bin"); expect(s.p.locator("#f-note")).to_contain_text("11 m/s"); expect(s.p.locator("#f-accel")).to_contain_text("more than")
        s.p.click("text=flight_001.bin"); expect(s.p.locator("#f-speed")).to_have_text("5.2 m/s")
    def test_arm_logger_and_disarm(s):
        s.p.click("#arm-btn"); expect(s.p.locator("#state-badge")).to_have_text("ARMED"); expect(s.p.locator("#log-table a[href]")).to_have_count(0); s.p.click("#arm-btn"); expect(s.p.locator("#state-badge")).to_have_text("PRELAUNCH"); expect(s.p.locator("#log-table a[href]")).to_have_count(2)
    def test_disarm_works_after_a_failed_status(s):
        s.dev.state = "ARMED"; expect(s.p.locator("#state-badge")).to_have_text("ARMED"); s.p.route("**/api/status", lambda r: r.abort()); s.p.evaluate("refreshStatus()"); expect(s.p.locator("#arm-btn")).to_be_enabled(); s.p.click("#arm-btn"); expect(s.p.locator("#state-badge")).to_have_text("PRELAUNCH")
    def test_no_answer_is_not_a_safe_state(s): s.open(); s.dev.silent = True; expect(s.p.locator("#state-badge")).to_have_text("unknown, last seen PRELAUNCH", timeout=12000); expect(s.p.locator("#arm-btn")).to_be_disabled(); s.dev.silent = False; expect(s.p.locator("#state-badge")).to_have_text("PRELAUNCH", timeout=12000)
    def test_arm_pyros_with_a_fresh_code_after_a_wrong_one(s):           # SAF-07, SAF-12
        s.put({"config_version": 4, "act": {"p0": {"function": "drogue"}}, "bean_webui": {"wifi": {"ap": {"password": "pad-password"}}}}); s.p.click("#arm-btn"); expect(s.p.locator("#arm-btn")).to_be_enabled(); s.assertIn("restart the device first", s.shown[-1]); s.assertEqual(s.dev.state, "PRELAUNCH")
        s.dev.running = "pad-password"; s.typed = ["99"]; s.p.click("#arm-btn"); expect(s.p.locator("#state-badge")).to_have_text("ARMED"); s.assertEqual(len({m for m in s.shown if "arm code shown" in m}), 2)
    def test_repaired_settings_block_arming(s): s.dev.review = True; s.open(); expect(s.p.locator("#arm-btn")).to_be_disabled(); expect(s.p.locator("#problems")).to_contain_text("check and save them first"); s.save_review()
    def save_review(s): s.p.click("#cfg-save"); expect(s.p.locator("#arm-btn")).to_be_enabled(); s.assertFalse(s.dev.review); s.assertEqual(s.dev.config, cfg.DEFAULTS)
    def test_fits_a_phone(s): s.more(); s.assertLessEqual(s.p.evaluate("document.documentElement.scrollWidth"), 360)

if __name__ == "__main__": unittest.main()
