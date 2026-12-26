"""The web page without a device: the real page and the real settings code, with calculated flights.
Usage: python3 fake_device.py [port]      then open http://localhost:8000"""
import base64, hashlib, http.server, json, math, os, re, secrets, struct, sys, tempfile, threading, time
from urllib.parse import parse_qs, urlparse
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils
import configlib as cfg
PAGE = os.path.join(cfg.ROOT, "components", "bean_webui", "web", "index.html")
OTA_PUBKEY_HEADER = os.path.join(cfg.ROOT, "components", "bean_ota", "include", "ota_public_key.h")
IN_FLIGHT = ("ASCENT", "DESCENT", "DROGUE", "MAIN")                        # bean_flight_in_flight: TEL-09

def ota_public_key():
    """The ECDSA P-256 key the craft firmware accepts, read from the committed header."""
    with open(OTA_PUBKEY_HEADER, encoding="utf8") as f:
        der = bytes(int(b, 16) for b in re.findall(r"0x([0-9A-Fa-f]{2})", f.read()))
    return serialization.load_der_public_key(der)

class Device:
    """State of the device. Tests change it directly"""
    def __init__(s):
        s.dir = tempfile.mkdtemp(); s.config = cfg.DEFAULTS; cfg.save(s.dir, s.config); s.state = "PRELAUNCH"; s.restart = False; s.warnings = ""; s.posts = []; s.boot = time.time(); s.files = {}; s.reboots = 0
        s.session = None; s.expiry = 0; s.wrong = 0; s.closed = 0; s.running = s.password(); s.code = None; s.code_until = 0; s.attempts = 0; s.review = False
        s.ota_pending = False; s.ota_pub = None; s.ota_accepted = 0; s.battery = 3950; s.telemetry_problem = ""; s.silent = False; s.sensors = {}; s.sizes = {}; s.active = set()                 # V7 OTA (B31/B32)
    def password(s): return s.config["bean_webui"]["wifi"]["ap"]["password"]
    def recovery(s): return any(v.get("function") != "off" for k, v in s.config.get("act", {}).items() if k[0] == "p")      # B25: any pyro function
    def ground(s): return s.state in ("PRELAUNCH", "LANDED")
    def login(s, body):                                                  # SAF-11, N10
        if time.time() < s.closed: return 429, {"error": "too many wrong passwords, try again in 30 seconds"}
        try: pw = json.loads(body)["password"]
        except (ValueError, KeyError, TypeError): pw = None
        if not s.password() or pw != s.password():
            s.wrong += 1
            if s.wrong >= 5: s.wrong = 0; s.closed = time.time() + 30
            return 401, {"error": "wrong password"}
        s.wrong = 0; s.session = secrets.token_hex(16); s.expiry = time.time() + 300; return 200, {"session": s.session, "valid_ms": 300000}
    def new_code(s): s.code = 1000 + secrets.randbelow(9000); s.code_until = time.time() + 60; s.attempts = 0; return {"code": s.code, "valid_ms": 60000}
    def code_ok(s, code):                                                # SAF-12: once, 60 s, 5 attempts
        if s.code is None or time.time() >= s.code_until: return False
        ok = code == s.code; s.attempts += 1
        if ok or s.attempts >= 5: s.code = None
        return ok
    def arm(s, body):                                                    # the order of h_arm
        no = lambda text: (409, {"error": text})
        try: b = json.loads(body or "{}")
        except ValueError: b = {}
        code = b.get("code")
        if s.recovery():
            if s.password() in ("", "skybean123"): return no("change the public WiFi password before arming the pyros")
            if s.running in ("", "skybean123"): return no("restart the device first, the WiFi still uses the old password")
            if code is None: return no("arm code required")
            if b.get("switch_confirmed") is not True: return no("confirm the mechanical safety switch is in place before arming the pyros")
            if not s.code_ok(code): return no("arm code wrong or expired")
        if s.state != "PRELAUNCH": return no("not possible in this flight state")
        if s.review: return no("settings were damaged or repaired, check and save them first")
        s.state = "ARMED"; return 200, s.status()
    def status(s):
        return dict(armed=s.state == "ARMED", flight_state=s.state, ready=not s.review, problems="settings were damaged or repaired, check and save them first" if s.review else "", config_warnings=s.warnings, config_needs_review=s.review, restart_needed=s.restart, slow_only=False, free_kb=1936, max_height_m=0, longest_gap_us=3000,
                    missed_samples=0, dropped_records=0, battery_mv=s.battery, usb_powered=False, charging=False, uptime_ms=int((time.time()-s.boot)*1000), fw_version="fake", idf_version="-", free_heap=90000,
                    ota_confirm_pending=s.ota_pending, telemetry_problem=s.telemetry_problem)
    def disarm(s):                                                       # bean_flight_disarm: not in flight; LAUNCH is not confirmed yet
        if s.state in IN_FLIGHT: return 409, {"error": "not possible in this flight state"}
        s.state = "PRELAUNCH"; return 200, s.status()
    def update(s, incoming, check):
        u = cfg.update(incoming, s.config); ok = u["ok"]
        if ok and not check: cfg.save(s.dir, u["config"]); s.config = u["config"]; s.restart |= u["restart"]; s.warnings = ""; s.review = False; s.ota_pending = False  # save_and_use clears the OTA confirm flag (B32)
        return 200 if ok else 400, dict(ok=ok, saved=ok and not check, restart=u["restart"], errors=u["errors"], changes=u["changes"], notes=u["notes"], warnings=u["warnings"])
    def verify_ota(s, image, sig):
        """The real check: raw r||s -> DER, ECDSA P-256 SHA-256 verify with the committed key."""
        if s.ota_pub is None: s.ota_pub = ota_public_key()
        try:
            s.ota_pub.verify(utils.encode_dss_signature(int.from_bytes(sig[:32], "big"), int.from_bytes(sig[32:], "big")), image, ec.ECDSA(hashes.SHA256()))
            return True
        except Exception:
            return False
    def ota(s, body, check=False):                                       # V7 OTA (B31): [image][64-byte r||s]
        if s.state != "PRELAUNCH": return 409, {"error": "settings can only change before arming"}
        if s.battery < 3700: return 409, {"error": "battery too low for an update, charge above 3.7 V first"}
        if check: return 200, {"ready": True}
        if len(body) <= 64: return 400, {"error": "empty upload, or too small to hold a signature"}
        if not s.verify_ota(body[:-64], body[-64:]): return 400, {"error": "the signature does not match the firmware key"}
        s.ota_pending = True; s.ota_accepted += 1; s.reboots += 1; return 200, {"updated": True, "rebooting": True}

class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"; dev = None
    def log_message(s, *a): pass
    def send(s, code, body, typ="application/json", extra={}, private=False):
        """private: set_cors_private, for the login, the arm code and a refused command. Otherwise set_cors"""
        cors = ({"Access-Control-Allow-Origin": "null"} if s.headers.get("Origin") == "null" else {}) if private else {"Access-Control-Allow-Origin": "*"}
        b = body.encode() if isinstance(body, str) else json.dumps(body).encode(); s.send_response(code)
        for k, v in {"Content-Type": typ, "Content-Length": len(b), **cors, **extra}.items(): s.send_header(k, str(v))
        s.end_headers(); s.wfile.write(b)
    def error(s, code, text): s.send(code, text, "text/html")
    def allowed(s):                                                      # require_privilege. Sends the refusal itself
        d = s.dev; origin = s.headers.get("Origin")
        if origin is not None and origin != "null" and (len(origin) >= 127 or origin.lower() not in ("http://" + s.headers["Host"].lower(), "https://" + s.headers["Host"].lower())): s.send(403, {"error": "commands from another page are refused"}, private=True); return False
        if not d.session or s.headers.get("X-Bean-Session") != d.session or time.time() >= d.expiry: s.send(401, {"error": "login required"}, private=True); return False
        if d.state in IN_FLIGHT: s.send(409, {"error": "the craft is in flight; commands wait for the landing"}, private=True); return False  # TEL-09
        return True
    def do_OPTIONS(s): s.send(200, "", extra={"Access-Control-Allow-Methods": "GET, POST, DELETE, OPTIONS", "Access-Control-Allow-Headers": "Content-Type, X-Bean-Session"})
    def do_GET(s):
        d = s.dev; u = urlparse(s.path); q = parse_qs(u.query); name = q.get("name", [""])[0]
        if d.silent: s.close_connection = True; return                     # out of range
        if u.path == "/":
            with open(PAGE, encoding="utf-8") as f: s.send(200, f.read(), "text/html")
        elif u.path == "/ws": s.live()
        elif u.path == "/api/status": s.send(200, d.status())
        elif u.path == "/api/armcode":
            if s.allowed(): s.send(200, d.new_code(), private=True)
        elif u.path in ("/api/logs/summary", "/api/logs/download") and not d.ground(): s.send(409, {"error": "logs can be read before arming or after landing"})
        elif u.path == "/api/logs/download": s.send(200, "log" if "format" in q else "x" * d.sizes.get(name, 200000), "application/octet-stream", {"Content-Disposition": f'attachment; filename="{name}"'}) if name in d.files else s.error(404, "no such log")
        elif u.path == "/api/logs": s.send(200, {"files": [dict(name=n, size=d.sizes.get(n, 200000), active=n in d.active) for n in d.files]})
        elif u.path == "/api/logs/summary": r = d.files.get(name); s.send(200, r) if r else s.error(500, "no flight in this file")
        elif u.path == "/api/config": s.send(200, json.dumps(cfg.public(d.config), indent=1), extra={"Content-Disposition": 'attachment; filename="skybean-settings.json"'} if "download" in q else {})
        elif u.path == "/api/config/rules": s.send(200, cfg.describe(d.config))
        else: s.error(404, "not found")
    def do_POST(s):
        d = s.dev; u = urlparse(s.path); body = s.rfile.read(int(s.headers.get("Content-Length") or 0)); check = "check=1" in u.query
        if u.path == "/api/disarm": s.send(*d.disarm()); return
        if u.path == "/api/login": s.send(*d.login(body), private=True); return
        if not s.allowed(): return
        d.posts.append((s.path, body.decode("utf-8", "replace")))          # only the commands that passed the login; an OTA upload is binary
        if u.path == "/api/arm": s.send(*d.arm(body))
        elif u.path == "/api/reboot": d.restart = False; d.session = None; d.running = d.password(); d.reboots += 1; s.send(200, {"rebooting": True})
        elif u.path == "/api/ota": s.send(*d.ota(body, check))
        elif not u.path.startswith("/api/config"): s.error(404, "not found")
        elif d.state != "PRELAUNCH": s.send(409, {"error": "settings can only change before arming"})
        elif u.path == "/api/config": j = cfg.parse(body); s.error(400, "this is not a readable JSON file") if j is None else s.send(*d.update(body, check))
        elif u.path == "/api/config/reset": s.send(*d.update(cfg.DEFAULTS, False))
        elif u.path == "/api/config/restore": p = cfg.previous(d.dir); s.error(404, "there are no previous settings") if p is None else s.send(*d.update(p, check))
    def do_DELETE(s):
        if not s.allowed(): return
        name = parse_qs(urlparse(s.path).query)["name"][0]
        if name in s.dev.active: s.send(409, {"error": "log file is active"})
        elif name not in s.dev.files: s.error(404, "no such log")
        else: del s.dev.files[name]; s.send(200, {"deleted": True})
    def live(s):
        key = base64.b64encode(hashlib.sha1((s.headers["Sec-WebSocket-Key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        s.send_response(101); s.send_header("Upgrade", "websocket"); s.send_header("Connection", "Upgrade"); s.send_header("Sec-WebSocket-Accept", key); s.end_headers(); s.close_connection = True
        try:
            while not s.dev.silent:
                t = time.time(); m = json.dumps(dict(dict(t=int((t-s.dev.boot)*1000), p=101325, tc=21.5, ax=9.8, ay=.05, az=.1*math.sin(t), gx=0, gy=0, gz=0, h=.2*math.sin(t), tilt=2, vbat=3950, armed=s.dev.state == "ARMED", state=s.dev.state), **s.dev.sensors)).encode()
                s.wfile.write(b"\x81\x7e" + struct.pack(">H", len(m)) + m); s.wfile.flush(); time.sleep(.2)
        except OSError: pass

def serve(port=0):
    dev = Device(); srv = http.server.ThreadingHTTPServer(("127.0.0.1", port), type("H", (Handler,), {"dev": dev})); srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start(); return dev, srv

if __name__ == "__main__":
    dev, srv = serve(int(sys.argv[1]) if len(sys.argv) > 1 else 8000)
    dev.files = {"flight_001.bin": dict(max_height_m=312.4, apogee_s=7.9, max_accel_ms2=98.1, accel_limited=False, landed=True, duration_s=68., landing_speed_ms=5.2),
                 "flight_002.bin": dict(max_height_m=1304.5, apogee_s=16., max_accel_ms2=235.4, accel_limited=True, landed=True, duration_s=96., landing_speed_ms=13.1), "events.txt": None}
    print(f"http://localhost:{srv.server_port}"); threading.Event().wait()
