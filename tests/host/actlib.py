"""Per-channel decisions (FSD 13.1 V5 part 2: ACT-01..ACT-04, ACT-09), loaded
from the same C code as the device."""

import ctypes
import os
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ACT = os.path.join(HERE, "..", "..", "components", "bean_act")

# FSD 13.1 (ACT-01 / ACT-09): the channel functions; no "motor" function.
FN_OFF, FN_DROGUE, FN_MAIN, FN_BACKUP, FN_FREE = range(5)

# FSD 13.1 (ACT-02): the six triggers of a free action.
TRIG_START, TRIG_BURNOUT, TRIG_APOGEE, TRIG_ALT_UP, TRIG_ALT_DOWN, TRIG_LANDED = range(6)

# The events the glue feeds (0..2 line up with the same-named triggers).
EV_START, EV_BURNOUT, EV_APOGEE, EV_LANDED = range(4)
EV_DROGUE_FIRED, EV_MAIN_FIRED, EV_FALSE_LAUNCH, EV_DISARM = range(4, 8)

# ACT-10 (B24): which parachute a back-up backs up, and how long it waits.
BACKUP_DROGUE, BACKUP_MAIN = 0, 1
BACKUP_DELAY_MS = 1000

# The flight phase as seen by the act layer.
PHASE_GROUND, PHASE_ASCENT, PHASE_DESCENT, PHASE_LANDED = range(4)

# The channel statuses.
ST_IDLE, ST_LATCHED, ST_DUE, ST_DONE, ST_CANCELLED = range(5)

# FSD 13.1 (ACT-02): delay 0..60 s, minimum altitude 0..1000 m.
DELAY_MIN, DELAY_MAX = 0, 60000
MIN_ALT_MIN, MIN_ALT_MAX = 0.0, 1000.0

# The six channels: P0..P3 pyro, S0/S1 servo.
CH_P0, CH_P1, CH_P2, CH_P3, CH_S0, CH_S1 = range(6)

_lib = None


class Cfg(ctypes.Structure):
    _fields_ = [
        ("fn", ctypes.c_int),
        ("trig", ctypes.c_int),
        ("delay_ms", ctypes.c_uint32),
        ("min_alt_m", ctypes.c_float),
        ("backup_of", ctypes.c_int),
    ]


class Ctx(ctypes.Structure):
    _fields_ = [
        ("time_us", ctypes.c_uint64),
        ("height_m", ctypes.c_float),
        ("phase", ctypes.c_int),
        ("confirmed", ctypes.c_bool),
        ("recovery_active", ctypes.c_bool),
        ("height_ok", ctypes.c_bool),
    ]


class Action(ctypes.Structure):
    _fields_ = [
        ("ch", ctypes.c_int),
        ("is_backup", ctypes.c_bool),
    ]


class Channel(ctypes.Structure):
    _fields_ = [
        ("cfg", Cfg),
        ("status", ctypes.c_int),
        ("latch_us", ctypes.c_uint64),
        ("was_confirmed", ctypes.c_bool),
    ]


class Act(ctypes.Structure):
    _fields_ = [
        ("ch", Channel * 6),
    ]


class Deploy(ctypes.Structure):
    _fields_ = [
        ("has_pyros", ctypes.c_bool),
        ("dual", ctypes.c_bool),
        ("drogue_ch", ctypes.c_int),
        ("main_ch", ctypes.c_int),
        ("backup_ch", ctypes.c_int),
    ]


def act_prototypes(L):
    """The C signatures of the module (shared with the other test libraries)."""
    L.act_cfg_ok.argtypes = [ctypes.POINTER(Cfg)]
    L.act_cfg_ok.restype = ctypes.c_bool
    L.act_delay_in_range.argtypes = [ctypes.c_uint32]
    L.act_delay_in_range.restype = ctypes.c_bool
    L.act_min_alt_in_range.argtypes = [ctypes.c_float]
    L.act_min_alt_in_range.restype = ctypes.c_bool
    L.act_channel_ok.argtypes = [ctypes.c_int, ctypes.POINTER(Cfg)]
    L.act_channel_ok.restype = ctypes.c_bool
    L.act_cfgs_ok.argtypes = [ctypes.POINTER(Cfg * 6)]
    L.act_cfgs_ok.restype = ctypes.c_bool
    L.act_find.argtypes = [ctypes.POINTER(Act), ctypes.c_int]
    L.act_find.restype = ctypes.c_int
    L.act_deploy.argtypes = [ctypes.POINTER(Cfg * 6)]
    L.act_deploy.restype = Deploy
    L.act_is_pyro.argtypes = [ctypes.c_int]
    L.act_is_pyro.restype = ctypes.c_bool
    L.act_cfg_of.argtypes = [ctypes.POINTER(Act), ctypes.c_int]
    L.act_cfg_of.restype = ctypes.POINTER(Cfg)
    L.act_status.argtypes = [ctypes.POINTER(Act), ctypes.c_int]
    L.act_status.restype = ctypes.c_int
    L.act_backup_pending.argtypes = [ctypes.POINTER(Act)]
    L.act_backup_pending.restype = ctypes.c_bool
    L.act_init.argtypes = [ctypes.POINTER(Act), ctypes.POINTER(Cfg * 6)]
    L.act_init.restype = None
    L.act_reset.argtypes = [ctypes.POINTER(Act)]
    L.act_reset.restype = None
    L.act_event.argtypes = [ctypes.POINTER(Act), ctypes.POINTER(Ctx), ctypes.c_int]
    L.act_event.restype = None
    L.act_step.argtypes = [ctypes.POINTER(Act), ctypes.POINTER(Ctx), ctypes.POINTER(Action), ctypes.c_int]
    L.act_step.restype = ctypes.c_int
    L.act_settled.argtypes = [ctypes.POINTER(Act), ctypes.c_int, ctypes.c_bool]
    L.act_settled.restype = None
    L.act_abandon.argtypes = [ctypes.POINTER(Act), ctypes.c_int]
    L.act_abandon.restype = None
    L.act_used_pyros.argtypes = [ctypes.POINTER(Cfg * 6), ctypes.POINTER(ctypes.c_bool * 4)]
    L.act_used_pyros.restype = ctypes.c_int

def build():
    """Compile act_logic.c once and return the module."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "act.so")
    subprocess.check_call(
        [
            "gcc",
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            "-shared",
            "-fPIC",
            "-I" + os.path.join(ACT, "include"),
            os.path.join(ACT, "act_logic.c"),
            "-o",
            so,
        ]
    )
    L = ctypes.CDLL(so)
    L = ctypes.CDLL(so)
    act_prototypes(L)
    _lib = L
    return L


def mkcfg(fn=FN_OFF, trig=TRIG_START, delay_ms=0, min_alt_m=0.0, backup_of=BACKUP_DROGUE):
    """One channel config (ACT-01: the five functions; ACT-10: which parachute a back-up backs up)."""
    return Cfg(fn, trig, delay_ms, float(min_alt_m), backup_of)


def backups(cfgs, *pairs):
    """Six configs with backup_of set: backups(cfg6(...), (CH_P2, BACKUP_MAIN), ...)."""
    cfgs = list(cfgs)
    for ch, which in pairs:
        c = cfgs[ch]
        cfgs[ch] = mkcfg(fn=c.fn, trig=c.trig, delay_ms=c.delay_ms, min_alt_m=c.min_alt_m, backup_of=which)
    return cfgs


def macts(cfgs):
    """Six channel configs into one C array (ACT-01: P0..P3, S0/S1)."""
    assert len(cfgs) == 6
    arr = (Cfg * 6)(*cfgs)
    return arr


def deploy(cfgs):
    """The drogue/main/backup channels the six configs name (ACT-01, V5 part 4)."""
    L = build()
    return L.act_deploy(macts(cfgs))


def used_pyros(cfgs):
    """The pyro channels the six configs let fire (V5 part 5): four booleans for P0..P3."""
    L = build()
    used = (ctypes.c_bool * 4)()
    L.act_used_pyros(None if cfgs is None else macts(cfgs), ctypes.byref(used))
    return [bool(u) for u in used]


class ActCtl:
    """One launch-attempt session over the act layer. Name kept distinct from the
    ctypes.Structure types (Cfg/Ctx/Act) so it cannot shadow their storage."""

    def __init__(s, cfgs):
        s.L = build()
        s.cfgs = macts(cfgs)
        s.a = Act()
        s.L.act_init(ctypes.byref(s.a), ctypes.byref(s.cfgs))

    def reset(s):
        s.L.act_reset(ctypes.byref(s.a))

    def event(s, ev, t_us=0, h=0.0, phase=PHASE_GROUND, confirmed=False, recovery_active=False, height_ok=True):
        ctx = Ctx(t_us, float(h), phase, bool(confirmed), bool(recovery_active), bool(height_ok))
        s.L.act_event(ctypes.byref(s.a), ctypes.byref(ctx), ev)

    def step(s, t_us=0, h=0.0, phase=PHASE_GROUND, confirmed=False, recovery_active=False, height_ok=True, maxn=6):
        """Tick the session and return the list of due actions."""
        ctx = Ctx(t_us, float(h), phase, bool(confirmed), bool(recovery_active), bool(height_ok))
        out = (Action * maxn)()
        n = s.L.act_step(ctypes.byref(s.a), ctypes.byref(ctx), out, maxn)
        return [Action(out[i].ch, out[i].is_backup) for i in range(n)]

    def settled(s, ch, ok):
        s.L.act_settled(ctypes.byref(s.a), ch, ok)

    def abandon(s, ch):
        s.L.act_abandon(ctypes.byref(s.a), ch)

    def status(s, ch):
        return s.L.act_status(ctypes.byref(s.a), ch)

    def backup_pending(s):
        return bool(s.L.act_backup_pending(ctypes.byref(s.a)))

    def find(s, fn):
        return s.L.act_find(ctypes.byref(s.a), fn)
