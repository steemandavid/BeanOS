"""The web login (C1, M6, N1, N10, N11). The device code needs ESP-IDF, so this checks two things: the behaviour of the fake device
that the page is tested against, and in the C source that every command stops after a refusal."""
import http.client, json, os, re, unittest
from fake_device import serve, cfg
SOURCE = os.path.join(cfg.ROOT, "components", "bean_webui", "bean_webui_http.c")

class Commands(unittest.TestCase):
    def setUp(s): s.dev, s.srv = serve(); s.addCleanup(s.srv.server_close); s.addCleanup(s.srv.shutdown); s.dev.files = {"flight_001.bin": dict(max_height_m=1)}; s.token = None
    def call(s, method, path, body=None, **headers):
        c = http.client.HTTPConnection("127.0.0.1", s.srv.server_port, timeout=5); s.addCleanup(c.close)
        if s.token: headers["X-Bean-Session"] = s.token
        c.request(method, path, json.dumps(body) if body is not None else None, headers); r = c.getresponse(); b = r.read(); return r.status, json.loads(b) if b[:1] in (b"{", b"[") else b
    def login(s, password=None): code, b = s.call("POST", "/api/login", {"password": s.dev.password() if password is None else password}); s.token = b.get("session"); return code
    def pyros(s): s.assertEqual(s.dev.update({"config_version": 4, "act": {"p0": {"function": "drogue"}}, "bean_webui": {"wifi": {"ap": {"password": "pad-password"}}}}, False)[0], 200)
    def test_refused_commands_have_no_effect(s):                         # C1
        before = s.dev.config; new = {"config_version": 4, "flight": {"launch_accel_g": 3}}
        def all_refused(code, **h):
            for m, p, b in (("POST", "/api/arm", None), ("GET", "/api/armcode", None), ("POST", "/api/config", new), ("POST", "/api/config/reset", None), ("POST", "/api/config/restore", None), ("POST", "/api/reboot", None), ("DELETE", "/api/logs?name=flight_001.bin", None)): s.assertEqual(s.call(m, p, b, **h)[0], code, p)
            s.assertEqual((s.dev.state, s.dev.config, s.dev.reboots, list(s.dev.files), s.dev.code), ("PRELAUNCH", before, 0, ["flight_001.bin"], None))
        all_refused(401); s.assertEqual(s.login(), 200); all_refused(403, Origin="http://elsewhere"); all_refused(403, Origin="http://" + "a" * 200)
        s.assertEqual(s.call("POST", "/api/config", new)[0], 200); s.assertEqual(s.call("POST", "/api/arm")[0], 200); s.token = None; s.assertEqual(s.call("POST", "/api/disarm")[0], 200)
    def test_login_limit_and_empty_password(s):                          # N10
        for _ in range(5): s.assertEqual(s.login("wrong"), 401)
        s.assertEqual(s.login(), 429); s.dev.closed = 0; s.assertEqual(s.login(), 200); s.dev.update({"config_version": 4, "bean_webui": {"wifi": {"ap": {"password": ""}}}}, False); s.assertEqual(s.login(""), 401)
    def test_pyro_arm(s):                                                # N1, SAF-09, SAF-12
        s.pyros(); s.login(); arm = lambda **b: s.call("POST", "/api/arm", b)[1].get("error"); s.assertIn("restart", arm()); s.dev.running = "pad-password"; s.assertEqual(arm(), "arm code required")
        code = s.call("GET", "/api/armcode")[1]["code"]; s.assertIn("switch", arm(code=code)); s.assertEqual(arm(code=1, switch_confirmed=True), "arm code wrong or expired"); s.assertIsNone(arm(code=code, switch_confirmed=True)); s.assertEqual(s.dev.state, "ARMED")
        s.call("POST", "/api/disarm"); s.assertEqual(arm(code=code, switch_confirmed=True), "arm code wrong or expired")
    def test_no_log_reading_while_armed(s):                              # F10
        for path in ("/api/logs/summary", "/api/logs/download"): s.dev.state = "ARMED"; s.assertEqual(s.call("GET", path + "?name=flight_001.bin")[0], 409); s.dev.state = "LANDED"; s.assertEqual(s.call("GET", path + "?name=flight_001.bin")[0], 200)

    def test_a_page_from_a_file_can_read_the_answers(s):                 # B27: the ground station has the Origin "null"
        def allow(method, path, body=None, **h):
            c = http.client.HTTPConnection("127.0.0.1", s.srv.server_port, timeout=5); s.addCleanup(c.close); c.request(method, path, json.dumps(body) if body is not None else None, h); r = c.getresponse(); r.read(); return r.getheader("Access-Control-Allow-Origin")
        s.login(); t = {"X-Bean-Session": s.token}
        for m, p, b, h in (("POST", "/api/login", {"password": s.dev.password()}, {}), ("POST", "/api/login", {"password": "wrong"}, {}), ("POST", "/api/arm", None, {}), ("GET", "/api/armcode", None, t)):
            s.assertEqual(allow(m, p, b, Origin="null", **h), "null", p); s.assertIsNone(allow(m, p, b, Origin="http://elsewhere", **h), p); s.login(); t["X-Bean-Session"] = s.token
        s.assertEqual(allow("GET", "/api/status", Origin="null"), "*")
    def test_disarm_not_in_flight(s):
        for state, code in (("LAUNCH", 200), ("LANDED", 200), ("ASCENT", 409), ("MAIN", 409)): s.dev.state = state; s.assertEqual(s.call("POST", "/api/disarm")[0], code); s.assertEqual(s.dev.state, "PRELAUNCH" if code == 200 else state)
    def test_any_pyro_function_needs_the_code(s):                        # B25
        s.dev.update({"config_version": 4, "act": {"p2": {"function": "free"}}, "bean_webui": {"wifi": {"ap": {"password": "pad-password"}}}}, False); s.dev.running = "pad-password"; s.login(); s.assertEqual(s.call("POST", "/api/arm")[1]["error"], "arm code required")

class Source(unittest.TestCase):
    def test_live_data_and_eviction_cannot_starve_the_server(s):         # found on the device 2026-12-25: lost queue items leaked memory, and the purge of ESP-IDF closed new connections
        with open(SOURCE, encoding="utf-8") as f: t = f.read()
        with open(os.path.join(os.path.dirname(SOURCE), "bean_webui_ws.c"), encoding="utf-8") as f: w = f.read()
        s.assertIn("lru_purge_enable  = false", t); s.assertIn("= session_opened;", t); s.assertNotIn("malloc(", w); s.assertNotIn("httpd_sess_trigger_close(server", t + w)
    def test_an_unread_body_never_holds_up_the_server(s):                # SAF-05: a refused upload blocked a disarm for its whole duration
        with open(SOURCE, encoding="utf-8") as f: t = f.read()
        s.assertEqual(t.count("httpd_req_recv(req,"), 1); s.assertIn("uri.handler     = dispatch;", t); s.assertEqual(t.count("httpd_register_uri_handler(server, &uri)"), 1)
        d = t[t.index("static esp_err_t handle_whole("):]; d = d[:d.index("\n}\n")]; s.assertTrue(d.rstrip().endswith("return ESP_FAIL; // closes the connection"))
        for call in re.findall(r"set_cors(?:_private)?\(req\);\n(.*)", t): s.assertNotIn("set_cors", call)
    def test_every_command_stops_after_a_refusal(s):                     # C1 in the device code itself
        with open(SOURCE, encoding="utf-8") as f: t = f.read()
        s.assertIn("static bool require_privilege(httpd_req_t *req)", t); s.assertEqual(t.count("require_privilege(req)"), 9)
        for h in ("h_arm", "h_armcode", "h_config_post", "h_config_reset", "h_config_restore", "h_reboot", "h_ota_upload", "h_servo_test", "h_log_delete"): s.assertRegex(t, rf"static esp_err_t {h}\(httpd_req_t \*req\)\n{{\n(    //.*\n)*    if \(!require_privilege\(req\)\)\n        return ESP_OK;\n", h)

if __name__ == "__main__": unittest.main()
