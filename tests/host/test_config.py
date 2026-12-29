"""Settings: limits, import, older files and saving (CFG-02, CFG-03, CFG-08 to CFG-14)"""
import copy, json, os, tempfile, unittest
from pathlib import Path
from configlib import *
V = {"config_version": 4}; RULES = {r["path"]: r for r in describe()}
WIFI = "bean_webui.wifi."; MINE = update({**V, "bean_webui": {"wifi": {"ap": {"password": "ap-secret-1"}, "sta": {"ssid": "Home", "password": "home-secret-2"}}}})["config"]
paths = lambda r, k="errors": [e["path"] for e in r[k]]
read = lambda *p: Path(ROOT, *p).read_text(encoding="utf-8")

class Rules(unittest.TestCase):
    def test_every_setting_is_known_everywhere(s):
        s.assertEqual(set(RULES) | {"config_version"}, set(leaves(DEFAULTS))); page = read("components", "bean_webui", "web", "index.html"); text = read("components", "bean_storage", "conf_help.txt")
        for p in RULES: s.assertTrue("'%s'" % p in page, p); s.assertRegex(text, r"\b%s\b" % p.split(".")[-1] if ".ap." not in p and ".sta." not in p else r"wifi\.(ap|sta)")
        s.assertTrue(update(DEFAULTS)["ok"])
    def test_limits(s):                                                  # CFG-02
        for p, r in RULES.items():
            if r["type"] != "number": continue
            for v in r.get("options", [r["min"], r["max"]]): s.assertEqual([e for e in paths(update({**V, **at(p, v)})) if e == p and "voltage" not in p], [], (p, v))
            bad = [r["min"]-.01, r["max"]+.01, -1e300, 1e300, "3", None, True, [], {}] + ([r["min"]+.5] if r["whole"] else []) + ([x+1 for x in r["options"]] if "options" in r else [])
            for v in bad:
                u = update({**V, **at(p, v)}); s.assertFalse(u["ok"], (p, v)); s.assertIn(p, paths(u))
                f = update(at(p, v), fix=True); s.assertTrue(f["ok"]); s.assertEqual(leaves(f["config"]), leaves(DEFAULTS)); s.assertIn(p, paths(f))
    def test_other_types(s):
        good = {"flight.auto_arm_on_boot": [True, False], "act.p0.function": ["off", "drogue", "main", "backup", "free"], "act.s0.function": ["off", "free"], "bean_webui.mdns_hostname": ["a", "my-rocket2", "x"*31], WIFI+"mode": ["ap", "apsta", "sta"], WIFI+"ap.ssid": ["", "x"*32, "Café"],
                WIFI+"sta.ssid": ["", "é"*16], WIFI+"sta.password": ["", "12345678", "x"*63]}
        bad = {"flight.auto_arm_on_boot": [0, 1, "true", None], "act.p0.function": ["", "SINGLE", "drogues", 1], "act.s0.function": ["drogue", "main", "backup"], "bean_webui.mdns_hostname": ["", "-a", "a-", "a b", "a.b", "é", "x"*32, 5], WIFI+"mode": ["", "AP", 1], WIFI+"ap.ssid": ["x"*33, "a\nb", 1],
               WIFI+"sta.ssid": ["é"*17], WIFI+"sta.password": ["1234567", "x"*64, "passéword", "tab\t12345", 12345678]}
        for p, L in good.items():
            for v in L: u = update({**V, **at(p, v)}); s.assertTrue(u["ok"], (p, v, u["errors"])); s.assertEqual(leaves(u["config"])[p], v)
        for p, L in bad.items():
            for v in L: s.assertEqual(paths(update({**V, **at(p, v)})), [p], v)
    def test_dongle_mac(s):                                                # B29, TEL-08: empty, or a unicast MAC
        good = ["", "d0:cf:13:09:b5:c0", "44:1B:F6:D3:F9:DC", "02:00:00:00:00:00", "fe:fe:fe:fe:fe:fe"]
        bad = ["01:02:03:04:05:06", "03:02:03:04:05:06", "ff:ff:ff:ff:ff:ff", "00:00:00:00:00:00", "d0:cf:13:09:b5:c", "d0cf1309b5c0", "gg:cf:13:09:b5:c0", "d0:cf:13:09:b5:c0:x", "d0:cf:13:09:b5:c0 ", 12345, None, []]
        for v in good: u = update({**V, **at("telemetry.dongle_mac", v)}); s.assertTrue(u["ok"], (v, u["errors"])); s.assertEqual(leaves(u["config"])["telemetry.dongle_mac"], v)
        for v in bad: s.assertEqual(paths(update({**V, **at("telemetry.dongle_mac", v)})), ["telemetry.dongle_mac"], v)
        s.assertEqual(update(at("telemetry.dongle_mac", "ff:ff:ff:ff:ff:ff"), fix=True)["config"]["telemetry"]["dongle_mac"], "")   # fix resets to the default
    def test_key_without_dongle_mac_warns(s):                                 # B29: ESP-NOW cannot encrypt broadcast
        s.assertEqual(update({**V, "telemetry": {"key": "s0me-secret"}})["warnings"], ["a telemetry key without a dongle MAC sends open broadcast frames"])
        s.assertEqual(update({**V, "telemetry": {"key": "s0me-secret", "dongle_mac": "d0:cf:13:09:b5:c0"}})["warnings"], [])
        s.assertEqual(update({**V, "telemetry": {"dongle_mac": "d0:cf:13:09:b5:c0"}})["warnings"], [])
    def test_voltages_together(s):
        s.assertFalse(update({**V, "bean_battery": {"low_voltage_v": 3.4, "critical_voltage_v": 3.6}})["ok"]); s.assertEqual(paths(update({**V, "bean_battery": {"low_voltage_v": 3.6, "critical_voltage_v": 3.6}})), ["bean_battery.critical_voltage_v"]); s.assertTrue(update({**V, "bean_battery": {"low_voltage_v": 3.6, "critical_voltage_v": 3.59}})["ok"])   # FSD 7.2: lower
        s.assertEqual(update({"bean_battery": {"low_voltage_v": 3.1}}, fix=True)["config"], DEFAULTS)
    def test_arm_pyros_needs_a_parachute(s):                              # SAF-06
        s.assertFalse(update({**V, "flight": {"auto_arm_pyros": True}})["ok"]); s.assertTrue(update({**V, "flight": {"auto_arm_pyros": True}, "act": {"p0": {"function": "drogue"}}})["ok"])
        s.assertTrue(update({**V, "flight": {"auto_arm_pyros": True}, "act": {"p1": {"function": "main"}}})["ok"])
        s.assertEqual(update({**V, "flight": {"auto_arm_pyros": True}}, fix=True)["config"], DEFAULTS)
    def test_conflicting_but_allowed_combinations_warn(s):               # ACT-08
        two = lambda a, b: update({**V, "act": {"p0": {"function": a}, "p1": {"function": b}}})
        u = two("drogue", "drogue"); s.assertTrue(u["ok"]); s.assertEqual(u["errors"], []); s.assertEqual(u["warnings"], ["more than one drogue: only the first channel fires, make the other a back-up"])
        s.assertEqual(two("main", "main")["warnings"], ["more than one main parachute: only the first channel fires, make the other a back-up", "a main parachute without a drogue never fires"])
        u = update({**V, "act": {"p0": {"function": "backup"}}}); s.assertTrue(u["ok"]); s.assertEqual(u["warnings"], ["a back-up function without a drogue or main parachute to back up"])
        # ACT-08: a back-up of the drogue with a main but no drogue is the targeted case
        s.assertEqual(update({**V, "act": {"p0": {"function": "main"}, "p2": {"function": "backup", "backup_of": "drogue"}}})["warnings"], ["a main parachute without a drogue never fires", "a back-up of the drogue without a drogue never fires"])
        s.assertTrue(update({**V, "act": {"p0": {"function": "drogue"}, "p2": {"function": "backup", "backup_of": "drogue"}}})["warnings"] == [])
        u = update({**V, "act": {"p0": {"function": "drogue"}, "p1": {"function": "drogue"}, "p2": {"function": "backup"}}}); s.assertEqual(len(u["warnings"]), 1)   # a back-up does not make the second drogue fire
        s.assertEqual(two("drogue", "main")["warnings"], []); s.assertEqual(two("drogue", "free")["warnings"], [])
    def test_a_pyro_flight_without_a_drogue(s):                          # B25, SAF-03, ACT-08
        one = lambda a, **kw: update({**V, "act": {"p0": {"function": a, **kw}}})
        u = one("free"); s.assertTrue(u["ok"]); s.assertEqual(u["warnings"], [])   # a free action alone is a pyro flight
        s.assertEqual(one("backup")["warnings"], ["a back-up function without a drogue or main parachute to back up"])
        s.assertEqual(one("main")["warnings"], ["a main parachute without a drogue never fires"])   # FL-08: the main follows the drogue
        s.assertEqual(update({**V, "act": {"p0": {"function": "drogue"}, "p1": {"function": "main"}, "p2": {"function": "free"}}})["warnings"], [])
        s.assertEqual(update({**V, "act": {"s0": {"function": "free"}}})["warnings"], [])
    def test_no_pyro_trigger_at_landing(s):                              # B26, ACT-02
        for ch in ("p0", "p1", "p2", "p3"):
            s.assertEqual(paths(update({**V, "act": {ch: {"function": "free", "trigger": "landing"}}})), ["act.%s.trigger" % ch])
        for ch in ("s0", "s1"):
            s.assertTrue(update({**V, "act": {ch: {"function": "free", "trigger": "landing"}}})["ok"])
        for t in ("start", "burnout", "apogee", "altitude_up", "altitude_down"):
            s.assertTrue(update({**V, "act": {"p0": {"function": "free", "trigger": t}}})["ok"], t)
        u = update({"config_version": 4, "act": {"p2": {"function": "free", "trigger": "landing"}}}, fix=True); s.assertTrue(u["ok"], u["errors"]); s.assertTrue(u["review"]); s.assertEqual(u["config"]["act"]["p2"]["trigger"], "apogee")
    def test_back_up_of_needs_its_parachute(s):                         # ACT-10
        p = "act.p2.backup_of"; two = lambda a, b: update({**V, "act": {"p0": {"function": a}, "p2": {"function": b, "backup_of": "main"}}})
        s.assertEqual(DEFAULTS["act"]["p3"]["backup_of"], "drogue")     # a back-up follows the drogue by default
        s.assertEqual(paths(two("drogue", "backup")), [p])                 # no main anywhere: "needs a channel with the main parachute function"
        s.assertTrue(two("main", "backup")["ok"])
        s.assertTrue(update({**V, "act": {"p0": {"function": "main"}, "p1": {"function": "drogue"}, "p2": {"function": "backup", "backup_of": "main"}}})["ok"])
        s.assertTrue(two("main", "free")["ok"])                          # not a back-up: the value is free
        s.assertTrue(update({**V, "act": {"p0": {"function": "drogue"}, "p2": {"function": "backup", "backup_of": "drogue"}}})["ok"])
        for bad in ("both", "", 1, None, True): s.assertEqual(paths(update({**V, "act": {"p2": {"backup_of": bad}}})), [p], bad)
        u = update({"config_version": 4, "act": {"p0": {"function": "drogue"}, "p2": {"function": "backup", "backup_of": "both"}}}, fix=True); s.assertTrue(u["ok"], u["errors"]); s.assertTrue(u["review"]); s.assertEqual(u["config"]["act"]["p2"]["backup_of"], "drogue")
        s.assertEqual(update({**V, "act": {"p2": {"function": "backup", "backup_of": "main"}}}, fix=True)["config"]["act"]["p2"]["backup_of"], "drogue")
    def test_main_parachute_settings(s):                                  # FSD 256-265, CFG-05
        s.assertTrue(update({**V, "flight": {"main_altitude_m": 15}})["ok"]); s.assertTrue(update({**V, "flight": {"main_altitude_m": 500}})["ok"])
        s.assertEqual(paths(update({**V, "flight": {"main_altitude_m": 14}})), ["flight.main_altitude_m"])
        for alt, fn, warned in ((39, "main", True), (40, "main", False), (15, "off", False)):    # B43
            u = update({**V, "flight": {"main_altitude_m": alt}, "act": {"p0": {"function": "drogue"}, "p1": {"function": fn}}}); s.assertTrue(u["ok"]); s.assertEqual(any("below 40 m" in w for w in u["warnings"]), warned, (alt, fn, u["warnings"]))
        s.assertTrue(update({**V, "flight": {"main_altitude_m": 150}, "act": {"p1": {"function": "main"}}})["ok"])
    def test_fl17_fallback(s):                                           # FSD 265, CFG-05
        s.assertFalse(DEFAULTS["flight"]["fl17"])                        # default off
        s.assertTrue(update({**V, "flight": {"fl17": True}})["ok"])
        s.assertTrue(update({**V, "flight": {"fl17": True}, "act": {"p0": {"function": "drogue"}, "p1": {"function": "main"}}})["ok"])
        for bad in (0, 1, "true", None, "false"):
            s.assertEqual(paths(update({**V, "flight": {"fl17": bad}})), ["flight.fl17"], bad)
        s.assertFalse(update({**V, "flight": {"fl17": True}})["restart"])    # no restart needed
    def test_bad_pyro_values_need_a_review(s):                           # CFG-03
        for a in ({"p0": {"function": "Single"}}, {"p0": {"function": None}}, {"p1": {"function": 1}}, {"p2": {"function": "drogues"}}, 5):
            u = update({**V, "act": a}, fix=True); s.assertTrue(u["ok"]); s.assertTrue(u["review"], a)
        u = update({**V, "flight": {"main_altitude_m": "150"}}, fix=True); s.assertTrue(u["ok"]); s.assertTrue(u["review"])
        s.assertTrue(update({"bean_webui": 1, **{p.split(".")[0]: 1 for p in RULES}, "flight": {"launch_accel_g": 99}}, fix=True)["review"])
        for a in ({"p0": "drogue"}, {"P0": {"function": "drogue"}}, {"p0": {"fucntion": "drogue"}}, {"p2": {"delay_s": 61}}, {"p2": {"min_altitude_m": 5000}}, {"p0": {"trigger": "landing"}},
                  {"k%d" % i: {} for i in range(40)}): s.assertTrue(update({**V, "act": a}, fix=True)["review"], a)
        for c in ({"Act": {"p0": {"function": "drogue"}}}, {"flight": 5}, {"flight": {"main_altitude": 100}}, {"flight": {"apogee_delay_s": 9}}, {"flight": {"recovery": "dual"}}): s.assertTrue(update({**V, **c}, fix=True)["review"], c)
        for a in ({}, {"p0": {"function": "off"}}, {"p0": {"function": "backup"}}, {"p1": {"function": "free"}}, {"p0": {"trigger": "burnout"}}, {"s0": {"trigger": "landing"}}):   # "landing" is valid on a servo only
            s.assertFalse(update({**V, "act": a}, fix=True)["review"], a)
        # m1 of the review of 2026-12-26: a typing mistake in an older file is one too
        for c in ({"recovery": "dual", "apogee_chanel": 2}, {"recovry": "dual"}, {"main_altitude": 100}): u = update({"config_version": 3, "flight": c}, fix=True); s.assertTrue(u["ok"]); s.assertTrue(u["review"], c)
        for c in ({"config_version": 3, "Flight": {"recovery": "dual"}}, {"config_version": 2, "bean_core": {}}, {"flght": {}}): s.assertTrue(update(c, fix=True)["review"], c)
        s.assertFalse(update({"bean_core": {}, "bean_beep": {}, "bean_leds": {}, "bean_webui": {"wifi": {"disable_on_takeoff": True}}}, fix=True)["review"])   # version 1 had these
    def test_automatic_arming_for_a_free_action_alone(s):                # B25
        for fn, ok in (("off", False), ("free", True), ("drogue", True)): s.assertEqual(update({**V, "flight": {"auto_arm_pyros": True}, "act": {"p2": {"function": fn}}})["ok"], ok, fn)
    def test_a_free_action_below_the_descent_limit_warns(s):             # B36
        w = lambda h: [x for x in update({**V, "act": {"p2": {"function": "free", "trigger": "altitude_down", "min_altitude_m": h}}})["warnings"] if "15 m" in x]
        s.assertTrue(w(15)); s.assertFalse(w(16))
    def test_bad_text(s):                                                # CFG-03
        for b in (b"", b"{", b"[]", b"5", b"null", b"{} x", b"{}{}", b'{"a":1', b"\0", b"[" * 5000, b'{"a":' * 900 + b"1" + b"}" * 900, b'{"a":"' + b"\\"): s.assertIsNone(parse(b), b[:20])
        s.assertEqual(parse(b' {"a":"]}[{\\"["}\r\n'), {"a": ']}[{"['})

class Import(unittest.TestCase):
    def test_one_error_changes_nothing_and_all_are_listed(s):            # CFG-10
        bad = {**V, "flight": {"launch_accel_g": 9, "imu_fast_hz": 200, "lunch": 1}, "bean_webui": 5, "other": {}}
        u = update(bad, MINE); s.assertFalse(u["ok"]); s.assertEqual(sorted(paths(u)), ["bean_webui", "flight.launch_accel_g", "flight.lunch", "other"])
    def test_many_errors(s):
        many = lambda n: {**V, "x": 1, "flight": {"k%d" % i: 1 for i in range(n)}}; u = update(many(300)); s.assertFalse(u["ok"]); s.assertEqual((len(u["errors"]), u["errors"][-1]["path"]), (26, "")); s.assertIsNone(parse(json.dumps(many(500)).encode()))
        s.assertEqual(len(update({"flight": {"k%d" % i: 1 for i in range(300)}})["notes"]), 25)
    def test_missing_settings_stay(s):
        u = update({**V, "flight": {"imu_fast_hz": 200}}, MINE); want = copy.deepcopy(MINE); want["flight"]["imu_fast_hz"] = 200
        s.assertEqual(u["config"], want); s.assertEqual(u["changes"], [{"path": "flight.imu_fast_hz", "from": 400, "to": 200}]); s.assertFalse(u["restart"])
    def test_export_reset_import(s):                                     # CFG-08, CFG-10, CFG-14
        mine = update({**V, "flight": {"launch_accel_g": 3.25, "auto_arm_on_boot": True}, "bean_battery": {"low_voltage_v": 3.7}}, MINE)["config"]; out = public(mine)
        reset = update(DEFAULTS, mine)["config"]; s.assertEqual(reset, DEFAULTS); back = update(out, reset); s.assertTrue(back["ok"]); s.assertEqual(public(back["config"]), out)
        s.assertEqual(update(out, mine)["config"], mine); s.assertEqual(update(out, mine)["changes"], [])
    def test_passwords_never_leave(s):                                   # CFG-09
        u = update({"bean_webui": {"wifi": {"sta": {"password": "new-secret-3"}}}}, MINE)
        for t in (public(MINE), describe(MINE), u["changes"], u["errors"], update(at(WIFI+"sta.password", "short-4"), MINE)["errors"], update(at(WIFI+"sta.password", "short-4"), MINE)["changes"]): s.assertNotRegex(json.dumps(t), "secret|short-|password\":")
        s.assertEqual(u["changes"], [{"path": WIFI+"sta.password"}]); s.assertTrue(u["restart"]); d = {r["path"]: r for r in describe(MINE)}
        s.assertTrue(d[WIFI+"sta.password"]["set"]); s.assertFalse(RULES[WIFI+"sta.password"]["set"])
    def test_order_is_fixed(s):                                          # CFG-11
        u = update({"bean_battery": {"critical_voltage_v": 3.2}, **V, "flight": {"imu_slow_hz": 50, "launch_accel_g": 3}}); s.assertEqual(list(leaves(u["config"])), list(leaves(DEFAULTS)))

class OlderFiles(unittest.TestCase):                                     # CFG-13
    def test_first_version(s):
        old = json.loads(read("tests", "host", "data", "conf_v1.json")); old["bean_battery"] = {"low_voltage": 3.65, "critical_voltage": 3.45}; old["bean_webui"]["wifi"]["sta"] = {"ssid": "Home", "password": "home-secret-2"}
        for fix in (True, False):
            u = update(old, fix=fix); c = u["config"]; s.assertTrue(u["ok"]); s.assertEqual(c["bean_battery"], {"low_voltage_v": 3.65, "critical_voltage_v": 3.45, "shutdown_delay_s": 20}); s.assertEqual(c["bean_webui"]["wifi"]["sta"]["password"], "home-secret-2")
            s.assertEqual((c["config_version"], len(u["notes"]), u["errors"]), (4, 3 if fix else 2, [])); s.assertFalse(u["review"])
    def test_second_version(s):
        old = json.loads(read("tests", "host", "data", "conf_v2.json")); new = sorted(set(leaves(DEFAULTS))-set(leaves(old))); s.assertIn("act.p0.function", new)
        for fix in (True, False):
            u = update(old, fix=fix); c = leaves(u["config"]); s.assertTrue(u["ok"]); s.assertEqual((c["config_version"], c["flight.launch_accel_g"], c["bean_battery.low_voltage_v"]), (4, 2.5, 3.6)); s.assertFalse(u["review"])
            s.assertEqual(len(u["notes"]), 1); s.assertTrue(u["notes"][0].startswith("new settings: ")); s.assertIn("act.", u["notes"][0]); s.assertTrue(all(c[k] == leaves(DEFAULTS)[k] for k in new))
        s.assertEqual(update(u["config"], fix=True)["notes"], [])
    def test_third_version_becomes_functions(s):                          # v3 to v4, ACT-01
        for mode, want in (("single", {"act.p0.function": "drogue"}), ("dual", {"act.p0.function": "drogue", "act.p1.function": "main"}), ("logger", {})):
            u = update({"config_version": 3, "flight": {"recovery": mode}}); c = leaves(u["config"])
            s.assertTrue(u["ok"], u["errors"]); s.assertEqual(c["config_version"], 4); s.assertNotIn("flight.recovery", c); s.assertNotIn("flight.apogee_channel", c); s.assertNotIn("flight.main_channel", c)
            for p, v in want.items(): s.assertEqual(c[p], v)
            s.assertTrue(any("is now a function per channel in the act group" in n for n in u["notes"]), u["notes"])
        s.assertEqual(leaves(update({"config_version": 3, "flight": {"recovery": "single", "apogee_channel": 2}})["config"])["act.p2.function"], "drogue")
        c = leaves(update({"config_version": 3, "flight": {"recovery": "dual", "apogee_channel": 3, "main_channel": 1}})["config"]); s.assertEqual((c["act.p3.function"], c["act.p1.function"]), ("drogue", "main"))
        for f in ({"recovery": "dual", "apogee_channel": 9}, {"recovery": "single", "apogee_channel": 4}, {"recovery": "Dual"}, {"recovery": None},   # never another channel in silence
                  {"recovery": "dual", "apogee_channel": 1, "main_channel": 9}, {"recovery": "dual", "apogee_channel": 1}, {"recovery": "dual", "apogee_channel": 2, "main_channel": 2}):
            s.assertFalse(update({"config_version": 3, "flight": dict(f)})["ok"], f); u = update({"config_version": 3, "flight": dict(f)}, fix=True); s.assertTrue(u["review"], f)
    def test_third_version_leaves_nothing_of_the_current_channels(s):    # CFG-13
        mine = copy.deepcopy(DEFAULTS); mine["act"]["p1"]["function"] = "drogue"; mine["act"]["p2"]["function"] = "main"
        fns = lambda f: [update({"config_version": 3, "flight": f}, mine)["config"]["act"]["p%d" % i]["function"] for i in range(4)]
        s.assertEqual(fns({"recovery": "logger"}), ["off"] * 4); s.assertEqual(fns({"recovery": "single", "apogee_channel": 0}), ["drogue", "off", "off", "off"])
    def test_original_beanos(s):
        old = json.loads(read("tests", "host", "data", "conf_upstream.json")); old["bean_webui"]["wifi"]["sta"]["ssid"] = "Home"
        for fix in (True, False): u = update(old, fix=fix); s.assertTrue(u["ok"], u["errors"]); s.assertEqual(u["config"]["bean_webui"]["wifi"]["sta"]["ssid"], "Home"); s.assertTrue(any("bean_core" in n for n in u["notes"])); s.assertEqual(set(leaves(u["config"])), set(leaves(DEFAULTS)))
    def test_new_name_wins(s): s.assertEqual(update({"bean_battery": {"low_voltage_v": 3.8, "low_voltage": 3.6}})["config"]["bean_battery"]["low_voltage_v"], 3.8)
    def test_newer_or_strange_version(s):
        for v in (5, 0, 1.5, "2", None): s.assertFalse(update({"config_version": v})["ok"], v); u = update({"config_version": v, "flight": {"launch_accel_g": 3, "new": 1}}, fix=True); s.assertEqual((u["config"]["flight"]["launch_accel_g"], u["config"]["config_version"]), (3, 4))

class Saving(unittest.TestCase):                                         # CFG-12
    def setUp(s): t = tempfile.TemporaryDirectory(); s.addCleanup(t.cleanup); s.d = t.name; s.f = lambda n: os.path.join(s.d, n)
    def put(s, n, b): Path(s.f(n)).write_bytes(b)
    def test_save_load_and_previous(s):
        s.assertEqual(load(s.d), (MISSING, None)); s.assertEqual(save(s.d, DEFAULTS)[0], 1); s.assertIsNone(previous(s.d)); s.assertEqual(save(s.d, MINE)[0], 1)
        s.assertEqual(load(s.d), (OK, MINE)); s.assertEqual(previous(s.d), DEFAULTS); s.assertEqual(sorted(os.listdir(s.d)), ["conf.bak", "conf.json"]); s.assertIn("\n\t", Path(s.f("conf.json")).read_text())
    def test_power_loss_at_every_step(s):
        n = None
        for cut in range(1, 99):
            for x in os.listdir(s.d): os.unlink(s.f(x))
            save(s.d, MINE); save(s.d, DEFAULTS); r, ops = save(s.d, MINE, cut)
            if r == 1: n = cut; break
            got, c = load(s.d); s.assertEqual(got, OK, cut); s.assertIn(c, (DEFAULTS, MINE), cut); s.assertNotIn("conf.tmp", os.listdir(s.d))
            s.assertEqual(save(s.d, MINE)[0], 1); s.assertEqual(load(s.d), (OK, MINE)); s.assertIsNotNone(previous(s.d))
        s.assertGreater(n, 5)
    def test_damaged_file_is_kept(s):                                    # CFG-03
        for b in (b"", b'{"flight": {', b"x"*20000):
            save(s.d, MINE); s.put("conf.json", b); s.assertEqual(load(s.d), (DAMAGED, None)); s.assertEqual(Path(s.f("conf.bad")).read_bytes(), b); s.assertEqual(load(s.d), (MISSING, None))
    def test_review_mark(s):                                             # CFG-03
        save(s.d, MINE); s.assertFalse(review(s.d)); s.put("conf.json", b"{"); load(s.d); s.assertTrue(review(s.d))
        save(s.d, DEFAULTS); s.assertEqual(load(s.d), (OK, DEFAULTS)); s.assertTrue(review(s.d)); s.assertFalse(review(s.d, clear=True)); s.assertFalse(review(s.d))
    def test_review_mark_survives_power_loss(s):
        for cut in range(1, 99):
            for x in os.listdir(s.d): os.unlink(s.f(x))
            save(s.d, MINE); s.put("conf.json", b"{"); done = load_cut(s.d, cut); got = load(s.d)[0]; s.assertTrue(review(s.d), (cut, got))
            if done: break
        s.assertGreater(cut, 3)
    def test_reading_changes_nothing(s):                                 # m2: firmware that is rejected at its first start must leave the settings
        save(s.d, MINE); s.put("conf.json", b"{"); before = sorted(os.listdir(s.d)); s.assertEqual(load(s.d, keep=False), (DAMAGED, None)); s.assertEqual(sorted(os.listdir(s.d)), before); s.assertFalse(review(s.d)); s.assertEqual(Path(s.f("conf.json")).read_bytes(), b"{")
    def test_removed_file_gives_defaults(s): save(s.d, MINE); save(s.d, MINE); os.unlink(s.f("conf.json")); s.assertEqual(load(s.d), (MISSING, None))
    def test_windows_editor(s): s.put("conf.json", b"\xef\xbb\xbf" + json.dumps(MINE, indent=1).replace("\n", "\r\n").encode()); s.assertEqual(load(s.d), (OK, MINE))
    def test_a_file_that_cannot_be_opened_is_not_missing(s):             # CFG-03: the defaults may not replace it without a review
        save(s.d, MINE); os.chmod(s.f("conf.json"), 0)
        if os.access(s.f("conf.json"), os.R_OK): s.skipTest("runs as root")
        s.assertEqual(load(s.d), (DAMAGED, None)); os.chmod(s.f("conf.bad"), 0o600); s.assertGreater(os.path.getsize(s.f("conf.bad")), 100)
    def test_no_space(s): s.assertEqual(save(s.f("missing"), MINE)[0], 0)

if __name__ == "__main__": unittest.main()
