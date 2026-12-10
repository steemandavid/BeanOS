"""The web page without a device: the real page and the real settings code, with calculated flights.
Usage: python3 fake_device.py [port]      then open http://localhost:8000"""
import base64, hashlib, http.server, json, math, os, struct, sys, tempfile, threading, time
from urllib.parse import parse_qs, urlparse
import configlib as cfg
PAGE = os.path.join(cfg.ROOT, "components", "bean_webui", "web", "index.html")

class Device:
    """State of the device. Tests change it directly"""
    def __init__(s):
        s.dir = tempfile.mkdtemp(); s.config = cfg.DEFAULTS; cfg.save(s.dir, s.config); s.state = "PRELAUNCH"; s.restart = False; s.warnings = ""; s.posts = []; s.boot = time.time(); s.files = {}; s.reboots = 0
    def status(s):
        return dict(armed=s.state == "ARMED", flight_state=s.state, ready=True, problems="", config_warnings=s.warnings, restart_needed=s.restart, slow_only=False, free_kb=1936, max_height_m=0, longest_gap_us=3000,
                    missed_samples=0, dropped_records=0, battery_mv=3950, usb_powered=False, charging=False, uptime_ms=int((time.time()-s.boot)*1000), fw_version="fake", idf_version="-", free_heap=90000)
    def update(s, incoming, check):
        u = cfg.update(incoming, s.config); ok = u["ok"]
        if ok and not check: cfg.save(s.dir, u["config"]); s.config = u["config"]; s.restart |= u["restart"]; s.warnings = ""
        return 200 if ok else 400, dict(ok=ok, saved=ok and not check, restart=u["restart"], errors=u["errors"], changes=u["changes"], notes=u["notes"])

class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"; dev = None
    def log_message(s, *a): pass
    def send(s, code, body, typ="application/json", extra={}):
        b = body.encode() if isinstance(body, str) else json.dumps(body).encode(); s.send_response(code)
        for k, v in {"Content-Type": typ, "Content-Length": len(b), **extra}.items(): s.send_header(k, str(v))
        s.end_headers(); s.wfile.write(b)
    def error(s, code, text): s.send(code, text, "text/html")
    def do_GET(s):
        d = s.dev; u = urlparse(s.path); q = parse_qs(u.query); name = q.get("name", [""])[0]
        if u.path == "/":
            with open(PAGE, encoding="utf-8") as f: s.send(200, f.read(), "text/html")
        elif u.path == "/ws": s.live()
        elif u.path == "/api/status": s.send(200, d.status())
        elif u.path == "/api/logs": s.send(200, {"files": [dict(name=n, size=200000, active=False) for n in d.files]})
        elif u.path == "/api/logs/summary": r = d.files.get(name); s.send(200, r) if r else s.error(500, "no flight in this file")
        elif u.path == "/api/config": s.send(200, json.dumps(cfg.public(d.config), indent=1), extra={"Content-Disposition": 'attachment; filename="skybean-settings.json"'} if "download" in q else {})
        elif u.path == "/api/config/rules": s.send(200, cfg.describe(d.config))
        else: s.error(404, "not found")
    def do_POST(s):
        d = s.dev; u = urlparse(s.path); body = s.rfile.read(int(s.headers.get("Content-Length") or 0)); check = "check=1" in u.query; d.posts.append((s.path, body.decode()))
        if u.path == "/api/arm": d.state = "ARMED"; s.send(200, d.status())
        elif u.path == "/api/disarm": d.state = "PRELAUNCH"; s.send(200, d.status())
        elif u.path == "/api/reboot": d.restart = False; d.reboots += 1; s.send(200, {"rebooting": True})
        elif not u.path.startswith("/api/config"): s.error(404, "not found")
        elif d.state != "PRELAUNCH": s.send(409, {"error": "settings can only change before arming"})
        elif u.path == "/api/config": j = cfg.parse(body); s.error(400, "this is not a readable JSON file") if j is None else s.send(*d.update(body, check))
        elif u.path == "/api/config/reset": s.send(*d.update(cfg.DEFAULTS, False))
        elif u.path == "/api/config/restore": p = cfg.previous(d.dir); s.error(404, "there are no previous settings") if p is None else s.send(*d.update(p, check))
    def do_DELETE(s): s.dev.files.pop(parse_qs(urlparse(s.path).query)["name"][0], None); s.send(200, {"deleted": True})
    def live(s):
        key = base64.b64encode(hashlib.sha1((s.headers["Sec-WebSocket-Key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        s.send_response(101); s.send_header("Upgrade", "websocket"); s.send_header("Connection", "Upgrade"); s.send_header("Sec-WebSocket-Accept", key); s.end_headers(); s.close_connection = True
        try:
            while True:
                t = time.time(); m = json.dumps(dict(t=0, p=101325, tc=21.5, ax=9.8, ay=.05, az=.1*math.sin(t), gx=0, gy=0, gz=0, h=.2*math.sin(t), tilt=2, vbat=3950, armed=s.dev.state == "ARMED", state=s.dev.state)).encode()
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
