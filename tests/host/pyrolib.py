"""Pyro decisions (SAF-02..SAF-05), loaded from the same C code as the device."""

import ctypes
import os
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.join(HERE, "..", "..", "components", "bean_pyro")

STATE_SAFE, STATE_ARMED, STATE_FIRED = 0, 1, 2
FIRED, NOT_ARMED, BAD_CONFIG, NO_RECOVERY, NOT_CONFIRMED, NOT_APOGEE, ALREADY_FIRED, USB = (
    0, 1, 2, 3, 4, 5, 6, 7)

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
    ]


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
    L.pyro_logic_init.argtypes = [ctypes.POINTER(Logic)]
    L.pyro_logic_arm.argtypes = [ctypes.POINTER(Logic), ctypes.c_int, ctypes.c_int]
    L.pyro_logic_arm.restype = ctypes.c_bool
    L.pyro_logic_disarm.argtypes = [ctypes.POINTER(Logic)]
    L.pyro_logic_event.argtypes = [ctypes.POINTER(Logic), ctypes.POINTER(Context)]
    L.pyro_logic_event.restype = ctypes.c_int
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

    def state(s):
        return s.L.pyro_logic_state(s.p)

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

    @property
    def have(s):
        return bool(s.p.have)
