"""Builds flight_logic.c for the PC and wraps it. Standard library only."""
import ctypes, os, subprocess, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); FL = os.path.join(HERE, "..", "..", "components", "bean_flight"); ST = os.path.join(HERE, "..", "..", "components", "bean_storage")
PRELAUNCH, ARMED, LAUNCH, ASCENT, DESCENT, DROGUE, MAIN, LANDED = range(8)
STATE, BURNOUT, RELIGHT = 1, 2, 3
R_HEIGHT, R_FAST_DESCENT = 3, 14
ACC, SAT, GYR, BAR = 1, 2, 4, 8
ALL = ACC | GYR | BAR
_lib = None

def build():
    global _lib
    if _lib: return _lib
    so = os.path.join(tempfile.mkdtemp(), "flight.so")
    subprocess.check_call(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", "-fPIC", "-I" + os.path.join(FL, "include"), "-I" + os.path.join(ST, "include"),
                           os.path.join(FL, "flight_logic.c"), os.path.join(FL, "flight_log.c"), os.path.join(ST, "safe_sector.c"), os.path.join(HERE, "shim.c"), "-lm", "-o", so])
    L = ctypes.CDLL(so); d, i, v = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
    L.shim_new.restype = v; L.shim_new.argtypes = [i, i, i, i]; L.shim_pad_tilt.restype = d; L.shim_pad_tilt.argtypes = [v, d, d, d]; L.shim_baro_ok.argtypes = [v]; L.shim_free.argtypes = [v]
    L.shim_step.argtypes = [v] + [d]*8 + [i]; L.shim_arm.argtypes = [v, i]; L.shim_resume.argtypes = [v, d, d]
    L.shim_dual.argtypes = [v, i]; L.shim_enter_main.argtypes = [v, i]
    L.shim_get.argtypes = L.shim_event.argtypes = [v, ctypes.POINTER(d)]; L.shim_reason.restype = ctypes.c_char_p
    _lib = L; return L

class Flight:
    """events = [(time, type, from, to, reason)]. imu_stuck is off by default: test data without noise is legitimately constant"""
    F = "state h v vi bv tilt hmax vmax timer sat burnout ground unusable".split()
    def __init__(s, axis=0, stuck=8, imu_stuck=0, sign=1): s.L = build(); s.p = s.L.shim_new(axis, stuck, imu_stuck, sign); s.events = []; s.o = (ctypes.c_double*16)()
    def __del__(s): s.L.shim_free(s.p)
    def get(s): s.L.shim_get(s.p, s.o); return dict(zip(s.F, s.o))
    def _ev(s, t): s.L.shim_event(s.p, s.o); e = (t, int(s.o[0]), int(s.o[1]), int(s.o[2]), s.L.shim_reason(int(s.o[3])).decode()); s.events.append(e); return e
    def arm(s, t=0., on=True): ok = bool(s.L.shim_arm(s.p, on)); ok and s._ev(t); return ok
    def dual(s, on=True): s.L.shim_dual(s.p, 1 if on else 0)
    def pad_tilt(s, a): return s.L.shim_pad_tilt(s.p, *a)
    def baro_ok(s): return bool(s.L.shim_baro_ok(s.p))
    def enter_main(s, t, reason=R_HEIGHT): ok = bool(s.L.shim_enter_main(s.p, reason)); ok and s._ev(t); return ok
    def step(s, t, p, a, g=(0, 0, 0), flags=ALL): return s._ev(t) if s.L.shim_step(s.p, t, p, *a, *g, flags) else None
    def resume(s, now, outage): ok = bool(s.L.shim_resume(s.p, now, outage)); ok and s._ev(now); return ok
    def at(s, to, typ=STATE): return next((e for e in s.events if e[1] == typ and (typ != STATE or e[3] == to)), None)
