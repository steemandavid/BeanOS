"""Pyro decisions (SAF-02..SAF-05), loaded from the same C code as the device."""

import ctypes
import os
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.join(HERE, "..", "..", "components", "bean_pyro")

STATE_SAFE, STATE_ARMED, STATE_FIRED = 0, 1, 2
(FIRED, NOT_ARMED, BAD_CONFIG, NO_RECOVERY, NOT_CONFIRMED, NOT_APOGEE, ALREADY_FIRED, USB, PENDING, BUSY,
 CANCELLED) = range(11)

PULSE_MIN, PULSE_MAX, PULSE_DEFAULT = 100, 2000, 1000
CHANNELS = 4
HOLD_MS = 30000  # SAF-06: still-and-upright hold before the pyro auto-arms (FSD 480)
DISARM_HOLD_MS = 5000  # SAF-10: laid-down still hold before a pyro-armed craft self-disarms (FSD 484)
MAX_ARM_TILT_DEG = 20.0  # FL-16: a pyro flight may only arm within this of vertical (FSD 264)
DISARM_TILT_DEG = 45.0  # SAF-10: laid down means more than this from vertical (FSD 484)
ARM_CODE_TTL_MS = 60000  # SAF-12: a displayed arm code is valid for 60 s (FSD 486)
ARM_CODE_MIN = 1000  # SAF-12: 4-digit codes are 1000..9999
ARM_CODE_RANGE = 9000
AP_PASSWORD_DEFAULT = "skybean123"  # SAF-07: the factory AP password that must be changed (FSD 481)
DUAL_MAIN_ALT_MIN = 50.0  # FSD 461: main parachute altitude range
DUAL_MAIN_ALT_MAX = 500.0
DUAL_MAIN_ALT_DEFAULT = 150.0
DUAL_MAIN_DELAY_MS = 2000  # FL-09 (FSD 257): the main follows >= 2 s after the drogue
DUAL_BELOW_MS = 300  # FL-08 (FSD 256): below the set altitude for 300 ms
DUAL_FL17_RATE = 50.0  # FL-17 (FSD 265): descending faster than this
DUAL_FL17_HOLD_MS = 3000  # FL-17 (FSD 265): 3 s after the drogue

_lib = None


class Context(ctypes.Structure):
    _fields_ = [
        ("recovery_set", ctypes.c_bool),
        ("flight_confirmed", ctypes.c_bool),
        ("usb_powered", ctypes.c_bool),
        ("at_apogee", ctypes.c_bool),
    ]


class Logic(ctypes.Structure):
    _fields_ = [
        ("armed", ctypes.c_bool),
        ("fired", ctypes.c_bool),
        ("channel", ctypes.c_int),
        ("pulse_ms", ctypes.c_int),
        ("session", ctypes.c_uint32),
    ]


class Set(ctypes.Structure):
    """V5: one slot per pyro channel (pyro_set_t), slot i belonging to channel i."""
    _fields_ = [
        ("ch", Logic * CHANNELS),
    ]


class FireT(ctypes.Structure):
    _fields_ = [
        ("session", ctypes.c_uint32),
        ("due_us", ctypes.c_uint64),
    ]


class AutoArm(ctypes.Structure):
    _fields_ = [
        ("still_us", ctypes.c_uint32),
    ]


class DisarmHoldT(ctypes.Structure):
    _fields_ = [
        ("tilted_us", ctypes.c_uint32),
    ]


class ArmCode(ctypes.Structure):
    _fields_ = [
        ("have", ctypes.c_bool),
        ("code", ctypes.c_uint16),
        ("issued_ms", ctypes.c_int64),
        ("wrong", ctypes.c_uint8),
    ]


class Dual(ctypes.Structure):
    _fields_ = [
        ("drogue_fired", ctypes.c_bool),
        ("drogue_us", ctypes.c_uint64),
        ("main_requested", ctypes.c_bool),
        ("main_ended", ctypes.c_bool),
        ("main_fired", ctypes.c_bool),
        ("fast_descent", ctypes.c_bool),
        ("baro_lost", ctypes.c_bool),
        ("lost_us", ctypes.c_uint32),
        ("fast_us", ctypes.c_uint32),
        ("below_us", ctypes.c_uint32),
        ("last_us", ctypes.c_uint64),
        ("main_alt_m", ctypes.c_float),
        ("fl17", ctypes.c_bool),
    ]


def pyro_prototypes(L):
    """The C signatures of the module (shared with the other test libraries)."""
    L.pyro_logic_init.argtypes = [ctypes.POINTER(Logic)]
    L.pyro_logic_arm.argtypes = [ctypes.POINTER(Logic), ctypes.c_int, ctypes.c_int]
    L.pyro_logic_arm.restype = ctypes.c_bool
    L.pyro_logic_disarm.argtypes = [ctypes.POINTER(Logic)]
    L.pyro_logic_event.argtypes = [ctypes.POINTER(Logic), ctypes.POINTER(Context)]
    L.pyro_logic_event.restype = ctypes.c_int
    L.pyro_logic_event_main.argtypes = [ctypes.POINTER(Logic), ctypes.POINTER(Context)]
    L.pyro_logic_event_main.restype = ctypes.c_int
    L.pyro_logic_state.argtypes = [ctypes.POINTER(Logic)]
    L.pyro_logic_state.restype = ctypes.c_int
    L.pyro_state_name.argtypes = [ctypes.c_int]
    L.pyro_state_name.restype = ctypes.c_char_p
    L.pyro_reason_name.argtypes = [ctypes.c_int]
    L.pyro_reason_name.restype = ctypes.c_char_p
    L.pyro_auto_arm_reset.argtypes = [ctypes.POINTER(AutoArm)]
    L.pyro_auto_arm_sample.argtypes = [ctypes.POINTER(AutoArm), ctypes.c_bool, ctypes.c_uint32]
    L.pyro_auto_arm_sample.restype = ctypes.c_bool
    L.pyro_disarm_hold_reset.argtypes = [ctypes.POINTER(DisarmHoldT)]
    L.pyro_disarm_hold_sample.argtypes = [ctypes.POINTER(DisarmHoldT), ctypes.c_bool, ctypes.c_uint32]
    L.pyro_disarm_hold_sample.restype = ctypes.c_bool
    L.pyro_arm_tilt_refused.argtypes = [ctypes.c_bool, ctypes.c_float]
    L.pyro_arm_tilt_refused.restype = ctypes.c_bool
    L.pyro_arm_code_seed.argtypes = [ctypes.c_uint32]
    L.pyro_arm_code_request.argtypes = [ctypes.POINTER(ArmCode), ctypes.c_int64]
    L.pyro_arm_code_ok.argtypes = [ctypes.POINTER(ArmCode), ctypes.c_uint16, ctypes.c_int64]
    L.pyro_arm_code_ok.restype = ctypes.c_bool
    L.pyro_web_arm_refused_password.argtypes = [ctypes.c_char_p]
    L.pyro_web_arm_refused_password.restype = ctypes.c_bool
    L.pyro_web_arm_refused_switch.argtypes = [ctypes.c_bool, ctypes.c_bool]
    L.pyro_web_arm_refused_switch.restype = ctypes.c_bool
    L.pyro_web_origin_allowed.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
    L.pyro_web_origin_allowed.restype = ctypes.c_bool
    L.pyro_web_session_valid.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int64, ctypes.c_int64]
    L.pyro_web_session_valid.restype = ctypes.c_bool
    L.pyro_dual_init.argtypes = [ctypes.POINTER(Dual), ctypes.c_float, ctypes.c_bool]
    L.pyro_dual_drogue_fired.argtypes = [ctypes.POINTER(Dual), ctypes.c_uint64]
    L.pyro_dual_sample.argtypes = [
    ctypes.POINTER(Dual),
    ctypes.c_uint64,
    ctypes.c_float,
    ctypes.c_float,
    ctypes.c_bool,
    ]
    L.pyro_dual_sample.restype = ctypes.c_bool
    L.pyro_dual_main_fired.argtypes = [ctypes.POINTER(Dual)]
    L.pyro_dual_main_fired.restype = ctypes.c_bool
    L.pyro_dual_reset.argtypes = [ctypes.POINTER(Dual)]
    L.pyro_dual_main_requested.argtypes = [ctypes.POINTER(Dual)]
    L.pyro_dual_main_result.argtypes = [ctypes.POINTER(Dual), ctypes.c_bool]
    L.pyro_dual_log_fast.argtypes = [ctypes.POINTER(Dual), ctypes.c_float, ctypes.c_float]
    L.pyro_dual_log_fast.restype = ctypes.c_bool
    L.pyro_arm_code_use.argtypes = [ctypes.POINTER(ArmCode), ctypes.c_uint16, ctypes.c_int64]
    L.pyro_arm_code_use.restype = ctypes.c_bool
    L.pyro_set_init.argtypes = [ctypes.POINTER(Set)]
    L.pyro_set_can_arm.argtypes = [ctypes.POINTER(Set), ctypes.POINTER(ctypes.c_bool * CHANNELS), ctypes.c_int]
    L.pyro_set_can_arm.restype = ctypes.c_bool
    L.pyro_set_arm.argtypes = [ctypes.POINTER(Set), ctypes.POINTER(ctypes.c_bool * CHANNELS), ctypes.c_int]
    L.pyro_set_arm.restype = ctypes.c_bool
    L.pyro_set_disarm.argtypes = [ctypes.POINTER(Set)]
    L.pyro_set_slot_fired.argtypes = [ctypes.POINTER(Set), ctypes.c_int]
    L.pyro_set_slot_fired.restype = ctypes.c_bool
    L.pyro_set_any_fired.argtypes = [ctypes.POINTER(Set)]
    L.pyro_set_any_fired.restype = ctypes.c_bool
    L.pyro_set_state.argtypes = [ctypes.POINTER(Set)]
    L.pyro_set_state.restype = ctypes.c_int
    L.pyro_set_resume.argtypes = [ctypes.POINTER(Set), ctypes.POINTER(Set), ctypes.c_float]
    L.pyro_fire_request.argtypes = [ctypes.POINTER(FireT), ctypes.POINTER(Logic), ctypes.POINTER(Context),
                                ctypes.c_bool, ctypes.c_uint64, ctypes.c_uint32]
    L.pyro_fire_request.restype = ctypes.c_int
    L.pyro_fire_step.argtypes = [ctypes.POINTER(FireT), ctypes.POINTER(Logic), ctypes.c_bool, ctypes.c_uint64]
    L.pyro_fire_step.restype = ctypes.c_int
    L.pyro_logic_resume.argtypes = [ctypes.POINTER(Logic), ctypes.POINTER(Logic), ctypes.c_float]
    L.pyro_resume_may_fire.argtypes = [ctypes.c_bool, ctypes.c_bool, ctypes.c_uint64, ctypes.c_float]
    L.pyro_resume_may_fire.restype = ctypes.c_bool

def build():
    """Compile pyro_logic.c once and return the module."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "pyro.so")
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
            "-I" + os.path.join(PY, "include"),
            os.path.join(PY, "pyro_logic.c"),
            "-o",
            so,
        ]
    )
    L = ctypes.CDLL(so)
    L = ctypes.CDLL(so)
    pyro_prototypes(L)
    _lib = L
    return L


class Pyro:
    """One pyro in one session. A fresh instance is safe (B20: armed lives in RAM only)."""

    def __init__(s, channel=0, pulse=PULSE_DEFAULT):
        s.L = build()
        s.p = Logic()
        s.L.pyro_logic_init(s.p)
        s.channel = channel
        s.pulse = pulse

    def arm(s, channel=None, pulse=None):
        if channel is None:
            channel = s.channel
        if pulse is None:
            pulse = s.pulse
        return bool(s.L.pyro_logic_arm(s.p, channel, pulse))

    def disarm(s):
        s.L.pyro_logic_disarm(s.p)

    def event(s, recovery=True, confirmed=True, usb=False, apogee=False):
        ctx = Context(recovery, confirmed, usb, apogee)
        return s.L.pyro_logic_event(s.p, ctx)

    def event_main(s, dual=True, confirmed=True, usb=False):
        """The dual-deploy main parachute gate: like event() but the apogee gate does
        not apply (at_apogee is always false) and recovery_set means dual deploy."""
        ctx = Context(dual, confirmed, usb, False)
        return s.L.pyro_logic_event_main(s.p, ctx)

    def state(s):
        return s.L.pyro_logic_state(s.p)

    def request(s, now_us=0, delay_ms=0, main=False, recovery=True):
        """Ask for a fire like the device does; returns (reason, fire)."""
        f = FireT()
        ctx = Context(recovery, True, False, not main)
        # The drogue slot has the apogee gate; every other slot (the main, a back-up, a free
        # action) decides its own moment and does not.
        return s.L.pyro_fire_request(f, s.p, ctx, not main, now_us, delay_ms), f

    def step(s, f, now_us, usb=False):
        return s.L.pyro_fire_step(f, s.p, usb, now_us)

    def run(s, f, start_us, usb=lambda t: False, limit_us=60_000_000):
        """Step every 10 ms until the fire ends; returns (reason, time)."""
        t = start_us
        while t < start_us + limit_us:
            r = s.step(f, t, usb(t))
            if r != PENDING:
                return r, t
            t += 10_000
        return PENDING, t

    def after_reset(s, outage_s=1.0):
        """The same slot after a reset in flight."""
        p = Pyro(s.channel, s.pulse)
        s.L.pyro_logic_resume(p.p, s.p, outage_s)
        return p

    def state_name(s):
        return s.L.pyro_state_name(s.state()).decode()

    def reason_name(s, r):
        return s.L.pyro_reason_name(r).decode()


class Hold:
    """The SAF-06 still-and-upright auto-arm hold. One instance per arm session (B20)."""

    def __init__(s):
        s.L = build()
        s.p = AutoArm()
        s.L.pyro_auto_arm_reset(s.p)

    def sample(s, still_upright, dt_us):
        """Feed one sample (dt_us of still-and-upright, or False for movement/tilt)."""
        return bool(s.L.pyro_auto_arm_sample(s.p, bool(still_upright), dt_us))

    @property
    def complete(s):
        return s.p.still_us >= HOLD_MS * 1000


class DisarmHold:
    """The SAF-10 laid-down self-disarm hold. One instance per arm session (B20)."""

    def __init__(s):
        s.L = build()
        s.p = DisarmHoldT()
        s.L.pyro_disarm_hold_reset(s.p)

    def sample(s, tilted_still, dt_us):
        """Feed one sample (dt_us of laid-down-still, or False for upright/moving)."""
        return bool(s.L.pyro_disarm_hold_sample(s.p, bool(tilted_still), dt_us))

    @property
    def complete(s):
        return s.p.tilted_us >= DISARM_HOLD_MS * 1000


def resume_may_fire(baro_ok, settled, since_ms, altitude_m):
    """May a parachute fire after a reset in flight?"""
    return bool(build().pyro_resume_may_fire(baro_ok, settled, since_ms * 1000, altitude_m))


class PyroSet:
    """V5 (FSD 13.1): one slot per pyro channel, slot i belonging to channel i. The drogue, the
    main parachute, the back-up and the free actions each use the slot of their own channel.
    A fresh instance is safe (B20)."""

    def __init__(s):
        s.L = build()
        s.s = Set()
        s.L.pyro_set_init(ctypes.byref(s.s))

    @staticmethod
    def _used(used):
        assert len(used) == CHANNELS
        return (ctypes.c_bool * CHANNELS)(*[bool(u) for u in used])

    def can_arm(s, used, pulse=PULSE_DEFAULT):
        return bool(s.L.pyro_set_can_arm(ctypes.byref(s.s), s._used(used), pulse))

    def arm(s, used, pulse=PULSE_DEFAULT):
        return bool(s.L.pyro_set_arm(ctypes.byref(s.s), s._used(used), pulse))

    def disarm(s):
        s.L.pyro_set_disarm(ctypes.byref(s.s))

    def slot(s, channel):
        """A Pyro view of one slot: it shares the memory of the set."""
        p = Pyro()
        p.p = s.s.ch[channel]
        return p

    def state(s, channel=None):
        return s.L.pyro_set_state(ctypes.byref(s.s)) if channel is None else s.slot(channel).state()

    def fired(s, channel=None):
        if channel is None:
            return bool(s.L.pyro_set_any_fired(ctypes.byref(s.s)))
        return bool(s.L.pyro_set_slot_fired(ctypes.byref(s.s), channel))

    def resume(s, outage_s=1.0):
        """The same set after a reset in flight."""
        q = PyroSet()
        s.L.pyro_set_resume(ctypes.byref(q.s), ctypes.byref(s.s), outage_s)
        return q


def arm_tilt_refused(recovery_single, tilt_deg):
    """FL-16 (FSD 264): is arming refused for tilt? Pyro flights yes beyond 20 deg; loggers never."""
    L = build()
    return bool(L.pyro_arm_tilt_refused(bool(recovery_single), tilt_deg))


def web_arm_refused_password(ap_password):
    """SAF-07 (FSD 481): is a web arm refused for the AP password? Default skybean123 (or
    empty/None) refused; a changed password allowed."""
    L = build()
    c_bytes = None if ap_password is None else ap_password.encode("utf-8")
    return bool(L.pyro_web_arm_refused_password(c_bytes))


def web_arm_refused_switch(recovery_single, switch_confirmed):
    """SAF-09 (FSD 483): is a web arm refused for a missing switch confirmation? A pyro flight
    (recovery_single=True) without switch_confirmed is refused; a logger flight (False) never is."""
    L = build()
    return bool(L.pyro_web_arm_refused_switch(bool(recovery_single), bool(switch_confirmed)))


def web_origin_allowed(origin, host):
    """SAF-11 (FSD 485): may a command with this Origin proceed? origin=None means "no Origin
    header" (curl, ground station) and is allowed. Otherwise the Origin must point at the same
    host and port as host (the request's own Host header), case-insensitive."""
    L = build()
    o = None if origin is None else origin.encode("utf-8")
    h = host.encode("utf-8")
    return bool(L.pyro_web_origin_allowed(o, h))


def web_session_valid(stored, presented, now_ms=0, expiry_ms=1000):
    """SAF-11 (FSD 485): does the presented session match the stored one and is it not expired?
    stored=None/"" or presented=None/"" is refused, as is now_ms >= expiry_ms."""
    L = build()
    s = None if stored is None else stored.encode("utf-8")
    p = None if presented is None else presented.encode("utf-8")
    return bool(L.pyro_web_session_valid(s, p, int(now_ms), int(expiry_ms)))


class ArmCodeCtl:
    """SAF-12 (FSD 486): the displayed 4-digit arm code and its 60 s window.

    Name kept distinct from the ArmCode ctypes.Structure (a later definition of the
    same name would shadow the struct and break its storage info)."""

    def __init__(s, seed=0):
        s.L = build()
        s.L.pyro_arm_code_seed(seed)
        s.p = ArmCode()

    def request(s, now_ms=0):
        """Display a fresh code; returns it (supersedes any pending code)."""
        s.L.pyro_arm_code_request(s.p, now_ms)
        return s.p.code

    def ok(s, entered, now_ms=0):
        return bool(s.L.pyro_arm_code_ok(s.p, entered, now_ms))

    def use(s, entered, now_ms=0):
        return bool(s.L.pyro_arm_code_use(s.p, entered, now_ms))

    @property
    def have(s):
        return bool(s.p.have)


class DualCtl:
    """V4 dual deploy (FSD 256-265): the main parachute decision after the drogue fired.

    Name kept distinct from the Dual ctypes.Structure (a later definition of the
    same name would shadow the struct and break its storage info).

    Feed sample() once per flight run while descending after the drogue. It returns True
    from the moment the main parachute must fire until requested()."""

    def __init__(s, main_alt_m=DUAL_MAIN_ALT_DEFAULT, fl17=False):
        s.L = build()
        s.p = Dual()
        s.L.pyro_dual_init(s.p, float(main_alt_m), bool(fl17))

    def drogue_fired(s, now_us=0):
        """Mark the drogue charge as fired; starts the FL-09 / FL-17 clocks."""
        s.L.pyro_dual_drogue_fired(s.p, int(now_us))

    def sample(s, now_us, altitude_m, v_down_m_s, baro_ok=True):
        """One sample: altitude_m in m, v_down_m_s positive while descending."""
        return bool(s.L.pyro_dual_sample(s.p, int(now_us), float(altitude_m), float(v_down_m_s), baro_ok))

    def requested(s):
        s.L.pyro_dual_main_requested(s.p)

    def result(s, fired):
        s.L.pyro_dual_main_result(s.p, fired)

    def log_fast(s, altitude_m, v_down_m_s):
        return bool(s.L.pyro_dual_log_fast(s.p, altitude_m, v_down_m_s))

    @property
    def main_fired(s):
        return bool(s.L.pyro_dual_main_fired(s.p))

    def reset(s):
        s.L.pyro_dual_reset(s.p)
