"""Builds battery_logic.c for the PC and wraps it. Standard library only."""
import ctypes, os, subprocess, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); BT = os.path.join(HERE, "..", "..", "components", "bean_battery")
NORMAL, LOW, CRITICAL = 0, 1, 2
_lib = None

class Limits(ctypes.Structure):
    _fields_ = [("low_mv", ctypes.c_int), ("critical_mv", ctypes.c_int), ("shutdown_ms", ctypes.c_int64)]

class Logic(ctypes.Structure):
    _fields_ = [("state", ctypes.c_int), ("below_low_ms", ctypes.c_int64), ("remaining_ms", ctypes.c_int64)]

def build():
    global _lib
    if _lib: return _lib
    so = os.path.join(tempfile.mkdtemp(), "battery.so")
    subprocess.check_call(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", "-fPIC",
                           "-I" + os.path.join(BT, "include"), os.path.join(BT, "battery_logic.c"), "-o", so])
    L = ctypes.CDLL(so)
    L.battery_logic_init.argtypes = [ctypes.POINTER(Logic)]
    L.battery_logic_step.argtypes = [ctypes.POINTER(Logic), ctypes.c_int, ctypes.c_bool, ctypes.c_bool, ctypes.c_int64, ctypes.POINTER(Limits)]
    L.battery_logic_step.restype = ctypes.c_int64
    L.battery_state_name.argtypes = [ctypes.c_int]; L.battery_state_name.restype = ctypes.c_char_p
    _lib = L; return L

class Battery:
    """1 s steps on the smoothed average, as the device task does it."""
    def __init__(s, low=3500, critical=3300, shutdown=20000):
        s.L = build(); s.p = Logic(); s.L.battery_logic_init(s.p)
        s.lim = Limits(low, critical, shutdown)
    def step(s, mv, usb=False, flight=False, dt=1000):
        s.L.battery_logic_step(s.p, mv, usb, flight, dt, s.lim)
        return s.p.state, s.p.remaining_ms
    @property
    def state(s): return s.p.state
    @property
    def remaining(s): return s.p.remaining_ms
