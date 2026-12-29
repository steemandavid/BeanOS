"""Control of the craft over the radio (B41, tel_link.h): the same C code as in the craft and the dongle."""
import ctypes, hashlib, hmac, os, random, subprocess, tempfile, unittest
import telib
HELLO, WELCOME, REQUEST, STALE, ANSWER = range(1, 6)
IGNORE, MORE, READY, AGAIN, TOO_LONG = range(5)
LAST, DATA, FRAME, REQUEST_MAX = 1, 226, 250, 6144

class Msg(ctypes.Structure): _fields_ = [("type", ctypes.c_uint8), ("nonce", ctypes.c_uint8 * 8), ("counter", ctypes.c_uint32), ("part", ctypes.c_uint8), ("flags", ctypes.c_uint8), ("data", ctypes.c_void_p), ("len", ctypes.c_size_t)]
class Receiver(ctypes.Structure): _fields_ = [("nonce", ctypes.c_uint8 * 8), ("last", ctypes.c_uint32), ("next", ctypes.c_int), ("text", ctypes.c_void_p), ("used", ctypes.c_size_t)]
class Request(ctypes.Structure): _fields_ = [(k, ctypes.c_char_p) for k in ("method", "path", "session", "body")]
class Http(ctypes.Structure): _fields_ = [("status", ctypes.c_int), ("in_body", ctypes.c_bool), ("left", ctypes.c_long), ("line", ctypes.c_char * 40), ("used", ctypes.c_size_t)]

def build():
    so = os.path.join(tempfile.mkdtemp(), "link.so"); inc = os.path.join(telib.TEL, "include")
    subprocess.check_call(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-parentheses", "-O2", "-shared", "-fPIC", "-I" + inc, *(os.path.join(telib.TEL, f) for f in ("tel_link.c", "tel_sha256.c")), "-o", so])
    L = ctypes.CDLL(so); L.link_build.restype = ctypes.c_size_t
    for f in ("link_key", "link_parse", "link_split", "link_http_feed", "link_http_done"): getattr(L, f).restype = ctypes.c_bool
    L.link_http_feed.argtypes = [ctypes.c_void_p, ctypes.c_char]
    return L
L = build()

def key(text):
    out = ctypes.create_string_buffer(32); return out.raw if L.link_key(text.encode(), out) else None
K = None
def frame(type, nonce=b"n" * 8, counter=1, part=0, flags=0, data=b"", k=None):
    m = Msg(type, (ctypes.c_uint8 * 8)(*nonce), counter, part, flags, ctypes.cast(ctypes.c_char_p(data), ctypes.c_void_p), len(data)); out = ctypes.create_string_buffer(FRAME); n = L.link_build(k or K, ctypes.byref(m), out); return out.raw[:n]
def parse(b, k=None):
    m = Msg(); return m if L.link_parse(k or K, b, len(b), ctypes.byref(m)) else None
K = key("a good radio key")

class Craft:
    """link_receive with real frames"""
    def __init__(s, nonce=b"n" * 8): s.buf = ctypes.create_string_buffer(REQUEST_MAX + 1); s.r = Receiver((ctypes.c_uint8 * 8)(*nonce), 0, -1, ctypes.addressof(s.buf), 0)
    def get(s, b): return L.link_receive(ctypes.byref(s.r), ctypes.byref(parse(b)))
    def text(s): return s.buf.value

def request(text, counter=1, nonce=b"n" * 8):
    parts = [text[i:i + DATA] for i in range(0, len(text), DATA)]; return [frame(REQUEST, nonce, counter + i, i, LAST if i == len(parts) - 1 else 0, p) for i, p in enumerate(parts)]

class Link(unittest.TestCase):
    def test_the_mac_is_hmac_sha256(s):
        want = hashlib.sha256(b"BeanOS control" + b"a good radio key").digest(); s.assertEqual(K, want)
        s.assertNotEqual(K[:16], hashlib.sha256(b"a good radio key").digest()[:16])      # not the key of ESP-NOW itself
        for n in (0, 1, 39, 40, 48, 103, 226): b = frame(REQUEST, data=bytes(range(n))); s.assertEqual(len(b), 24 + n); s.assertEqual(b[-8:], hmac.new(K, b[:-8], hashlib.sha256).digest()[:8])
        s.assertEqual(frame(REQUEST, data=bytes(227)), b""); s.assertIsNone(key("")); s.assertIsNone(key("x" * 65)); s.assertIsNotNone(key("x" * 63))
    def test_every_changed_byte_is_refused(s):
        b = frame(REQUEST, counter=0x01020304, part=2, flags=1, data=b"POST /api/arm\n\n"); m = parse(b)
        s.assertEqual((m.type, bytes(m.nonce), m.counter, m.part, m.flags, ctypes.string_at(m.data, m.len)), (REQUEST, b"n" * 8, 0x01020304, 2, 1, b"POST /api/arm\n\n"))
        for i in range(len(b)):
            for bit in (1, 0x80): x = bytearray(b); x[i] ^= bit; s.assertIsNone(parse(bytes(x)), i)
        for n in range(len(b)): s.assertIsNone(parse(b[:n]))
        s.assertIsNone(parse(b + b"\0")); s.assertIsNone(parse(b, key("another radio key"))); s.assertIsNone(parse(bytes(251)))
    def test_a_request_in_parts(s):
        for n in (1, 226, 227, 452, 3000, REQUEST_MAX):
            text = bytes(random.Random(n).randrange(32, 127) for _ in range(n)); c = Craft(); f = request(text)
            s.assertEqual([c.get(b) for b in f], [MORE] * (len(f) - 1) + [READY]); s.assertEqual(c.text(), text)
        c = Craft(); s.assertEqual([c.get(b) for b in request(b"x" * (REQUEST_MAX + 1))][-1], TOO_LONG); s.assertEqual(c.get(request(b"ok", 100)[0]), READY)
    def test_replay(s):                                                   # TEL-08: what was heard once cannot be sent again
        c = Craft(); f = request(b"POST /api/disarm\n\n"); s.assertEqual(c.get(f[0]), READY); s.assertEqual(c.get(f[0]), IGNORE)
        s.assertEqual(c.get(request(b"new", 50)[0]), READY); s.assertEqual([c.get(b) for b in request(b"y" * 500, 48)], [IGNORE] * 3)      # an older counter
        s.assertEqual(Craft(b"another!").get(f[0]), AGAIN)                 # after a restart of the craft
    def test_a_missing_or_repeated_part(s):
        text = b"z" * 700; c = Craft(); f = request(text); s.assertEqual([c.get(f[0]), c.get(f[0]), c.get(f[1]), c.get(f[1]), c.get(f[2]), c.get(f[3])], [MORE, IGNORE, MORE, IGNORE, MORE, READY]); s.assertEqual(c.text(), text)      # the confirmation got lost
        c = Craft(); s.assertEqual([c.get(f[0]), c.get(f[2]), c.get(f[3])], [MORE, AGAIN, AGAIN]); s.assertEqual([c.get(b) for b in request(b"short", 9)], [READY])
        c = Craft(); s.assertEqual(c.get(f[1]), AGAIN)
        c = Craft(); s.assertEqual([c.get(f[0]), c.get(request(b"disarm", 2)[0])], [MORE, READY]); s.assertEqual(c.text(), b"disarm")      # a newer question
    def split(s, text):
        b = ctypes.create_string_buffer(text); q = Request(); status = ctypes.c_int(); why = ctypes.c_char_p()
        return (q.method, q.path, q.session, q.body) if L.link_split(b, ctypes.byref(q), ctypes.byref(status), ctypes.byref(why)) else (status.value, why.value.decode())
    def test_only_questions_for_the_api(s):
        s.assertEqual(s.split(b"POST /api/config?check=1\n0a1b\n{\"a\":\n1}"), (b"POST", b"/api/config?check=1", b"0a1b", b"{\"a\":\n1}")); s.assertEqual(s.split(b"GET /api/status\n\n"), (b"GET", b"/api/status", b"", b""))
        for bad in (b"", b"GET /api/status", b"GET /api/status\n", b"GET /\n\n", b"GET /ws\n\n", b"PUT /api/x\n\n", b"GET /api/x y\n\n", b"GET /api/x\r\n\n", b"GET /api/x\na\rb\n", b"GET /api/x\nabc: 1\n", b"GET /api/" + b"x" * 200 + b"\n\n", b"GET /api/x\n" + b"a" * 65 + b"\n", b"\xff /api/\n\n"): s.assertEqual(s.split(bad)[0], 400, bad)
        for big in (b"POST /api/ota\n\n", b"POST /api/ota?check=1\n\n", b"GET /api/logs/download?name=a.bin\n\n"): s.assertEqual(s.split(big), (403, "too large for the radio, use WiFi or USB"))
        s.assertEqual(s.split(b"GET /api/logs/summary?name=flight_001.bin\n\n")[1], b"/api/logs/summary?name=flight_001.bin")
    def http(s, text):
        h = Http(); L.link_http_start(ctypes.byref(h)); body = bytes(c for c in text if L.link_http_feed(ctypes.byref(h), bytes([c]))); return h.status, body, L.link_http_done(ctypes.byref(h))
    def test_the_answer_of_the_web_server(s):
        head = b"HTTP/1.1 409 Conflict\r\nContent-Type: application/json\r\nContent-Length: 5\r\nAccess-Control-Allow-Origin: " + b"x" * 300 + b"\r\n\r\n"
        s.assertEqual(s.http(head + b"a\r\nbcMORE"), (409, b"a\r\nbc", True)); s.assertEqual(s.http(head + b"abc"), (409, b"abc", False)); s.assertEqual(s.http(head[:-2]), (409, b"", False))
        s.assertEqual(s.http(b"HTTP/1.1 200 OK\r\ncontent-length: 0\r\n\r\n"), (200, b"", True)); s.assertEqual(s.http(b"rubbish\r\n\r\nabc")[:2], (0, b""))
    def test_noise_never_gets_through(s):
        r = random.Random(7)
        for _ in range(3000): n = r.randrange(0, 251); s.assertIsNone(parse(bytes([0xB1]) + bytes(r.randrange(256) for _ in range(n))))

if __name__ == "__main__": unittest.main()
