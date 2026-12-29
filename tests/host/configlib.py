"""Builds the settings code for the PC. Uses cJSON from managed_components (after idf.py build) or libcjson-dev."""
import ctypes, json, os, subprocess, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..", ".."); CTX = os.path.join(ROOT, "components", "bean_context")
with open(os.path.join(CTX, "default.json")) as f: DEFAULTS = json.load(f)
OK, MISSING, DAMAGED = range(3)
_lib = None

def build():
    global _lib
    if _lib: return _lib
    cj = os.path.join(ROOT, "managed_components", "espressif__cjson", "cJSON"); local = os.path.exists(os.path.join(cj, "cJSON.c"))
    so = os.path.join(tempfile.mkdtemp(), "config.so")
    subprocess.check_call(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", "-fPIC", "-I" + os.path.join(CTX, "include"), "-I" + CTX, *(["-isystem", cj] if local else ["-isystem", "/usr/include/cjson"]),
                           os.path.join(CTX, "config_rules.c"), os.path.join(HERE, "shim_config.c"), *([os.path.join(cj, "cJSON.c")] if local else []), "-o", so, *([] if local else ["-lcjson"]), "-lm"])
    L = _lib = ctypes.CDLL(so); L.cfg_free.argtypes = [ctypes.c_void_p]
    for n in "parse update public for_log describe load previous".split(): getattr(L, "cfg_"+n).restype = ctypes.c_void_p
    return L

def _take(p): t = ctypes.string_at(p); build().cfg_free(p); return json.loads(t)
_j = lambda x: x if isinstance(x, bytes) else json.dumps(x).encode()
def parse(b): return _take(build().cfg_parse(b, len(b)))
def update(incoming, current=DEFAULTS, fix=False): return _take(build().cfg_update(_j(current), _j(DEFAULTS), _j(incoming), fix))
def public(c): return _take(build().cfg_public(_j(c)))
def for_log(c): return _take(build().cfg_for_log(_j(c)))
def describe(c=DEFAULTS): return _take(build().cfg_describe(_j(c), _j(DEFAULTS)))
def save(d, c, cut=0): n = ctypes.c_int(); r = build().cfg_save(d.encode(), _j(c), cut, ctypes.byref(n)); return r, n.value
def load(d, keep=True): r = ctypes.c_int(); c = _take(build().cfg_load(d.encode(), ctypes.byref(r), int(keep))); return r.value, c
def previous(d): return _take(build().cfg_previous(d.encode()))
def leaves(c, pre=""): return {k: v for n, x in c.items() for k, v in (leaves(x, pre+n+".") if isinstance(x, dict) else {pre+n: x}).items()}
def at(path, v):
    for n in reversed(path.split(".")): v = {n: v}
    return v
def review(d, clear=False): return bool(build().cfg_review(d.encode(), clear))
def load_cut(d, cut): return bool(build().cfg_load_cut(d.encode(), cut))
