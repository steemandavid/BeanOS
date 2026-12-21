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
