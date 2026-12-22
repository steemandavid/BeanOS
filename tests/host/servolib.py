"""Servo decisions (ACT-05, ACT-06, ACT-07, and the servo half of ACT-03), loaded
from the same C code as the device."""

import ctypes
import os
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRV = os.path.join(HERE, "..", "..", "components", "bean_servo")

# FSD 13.1 (ACT-05): pulse window and motion-time window.
PULSE_MIN, PULSE_MAX = 500, 2500
MOTION_MIN, MOTION_MAX, MOTION_DEFAULT = 50, 10000, 500
REST_DEFAULT, ACTIVE_DEFAULT = 1000, 1500

# FSD 13.1 (ACT-06): leave the line alone.
NO_DRIVE = 0

# Flight phases (FSD 13.1, ACT-03 / ACT-07).
PRELAUNCH, INFLIGHT, LANDED = 0, 1, 2

_lib = None


class Cfg(ctypes.Structure):
    _fields_ = [
        ("rest_us", ctypes.c_uint16),
        ("active_us", ctypes.c_uint16),
        ("motion_ms", ctypes.c_uint16),
    ]


class State(ctypes.Structure):
    _fields_ = [
        ("moved", ctypes.c_bool),
    ]


class Boot(ctypes.Structure):
    _fields_ = [
        ("fresh_boot", ctypes.c_bool),
    ]


def build():
    """Compile servo_logic.c once and return the module."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "servo.so")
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
            "-I" + os.path.join(SRV, "include"),
            os.path.join(SRV, "servo_logic.c"),
            "-o",
            so,
        ]
    )
    L = ctypes.CDLL(so)
    L.servo_pulse_in_range.argtypes = [ctypes.c_int32]
    L.servo_pulse_in_range.restype = ctypes.c_bool
    L.servo_clamp_pulse.argtypes = [ctypes.c_int32]
    L.servo_clamp_pulse.restype = ctypes.c_uint16
    L.servo_clamp_motion_ms.argtypes = [ctypes.c_uint32]
    L.servo_clamp_motion_ms.restype = ctypes.c_uint16
    L.servo_config_in_range.argtypes = [ctypes.POINTER(Cfg)]
    L.servo_config_in_range.restype = ctypes.c_bool
    L.servo_session_init.argtypes = [ctypes.POINTER(State)]
    L.servo_session_begin.argtypes = [
        ctypes.POINTER(State),
        ctypes.c_size_t,
        ctypes.POINTER(Boot),
    ]
    L.servo_session_begin.restype = None
    L.servo_test_position.argtypes = [
        ctypes.POINTER(Cfg),
        ctypes.POINTER(State),
        ctypes.c_uint32,
    ]
    L.servo_test_position.restype = ctypes.c_uint16
    L.servo_test_allowed.argtypes = [ctypes.c_int]
    L.servo_test_allowed.restype = ctypes.c_bool
    L.servo_move_allowed.argtypes = [
        ctypes.c_int,
        ctypes.POINTER(State),
        ctypes.POINTER(Boot),
    ]
    L.servo_move_allowed.restype = ctypes.c_bool
    L.servo_mark_moved.argtypes = [ctypes.POINTER(State)]
    L.servo_has_moved.argtypes = [ctypes.POINTER(State)]
    L.servo_has_moved.restype = ctypes.c_bool
    L.servo_position.argtypes = [
        ctypes.POINTER(Cfg),
        ctypes.POINTER(State),
        ctypes.POINTER(Boot),
    ]
    L.servo_position.restype = ctypes.c_uint16
    _lib = L
    return L


class ServoCtl:
    """One servo's ACT-05/06/07 decisions, one session. Name kept distinct from the
    ctypes.Structure types (Cfg/State/Boot) so it cannot shadow their storage."""

    def __init__(s, rest_us=REST_DEFAULT, active_us=ACTIVE_DEFAULT, motion_ms=MOTION_DEFAULT):
        s.L = build()
        s.cfg = Cfg(rest_us, active_us, motion_ms)
        s.state = State(False)
        s.L.servo_session_init(s.state)

    def clamp_pulse(s, us):
        """ACT-05: clamp a pulse width (us) to 500..2500."""
        return s.L.servo_clamp_pulse(us)

    def pulse_in_range(s, us):
        """ACT-05/ACT-08: check a setting before it becomes a 16-bit value."""
        return bool(s.L.servo_pulse_in_range(us))

    def clamp_motion_ms(s, ms):
        """ACT-05: clamp the motion time (ms) to 50..10000."""
        return s.L.servo_clamp_motion_ms(ms & 0xFFFFFFFF)

    def config_in_range(s):
        """ACT-05/ACT-08: true when the config is already in range (no clamp needed)."""
        return bool(s.L.servo_config_in_range(s.cfg))

    def test_allowed(s, phase=PRELAUNCH):
        """ACT-07: a web-UI servo test is allowed only in PRELAUNCH."""
        return bool(s.L.servo_test_allowed(phase))

    def move_allowed(s, phase=INFLIGHT, fresh_boot=True):
        """ACT-03: a free action is allowed only in a confirmed flight, at most once;
        after landing the servo may move again."""
        return bool(s.L.servo_move_allowed(phase, s.state, Boot(bool(fresh_boot))))

    def mark_moved(s):
        """Record that the servo moved (the ACT-03 / ACT-06 latch)."""
        s.L.servo_mark_moved(s.state)

    @property
    def has_moved(s):
        return bool(s.L.servo_has_moved(s.state))

    def position(s, fresh_boot=True):
        """The pulse width to command now, or NO_DRIVE to leave the line alone.
        fresh_boot=False models a mid-flight restart (the ACT-06 no-return safe default)."""
        boot = Boot(bool(fresh_boot))
        return s.L.servo_position(s.cfg, s.state, boot)

    def new_session(s, fresh_boot=True):
        """A new session on the ground; returns the restart flag after it."""
        boot = Boot(bool(fresh_boot))
        s.L.servo_session_begin(s.state, 1, boot)
        return bool(boot.fresh_boot)

    def test_position(s, elapsed_ms):
        """ACT-07: the position during a test that started elapsed_ms ago."""
        return s.L.servo_test_position(s.cfg, s.state, elapsed_ms)
