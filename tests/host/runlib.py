"""Whole flights over the real decisions of V5 part 5 (FSD 13.1): the act layer (act_logic.c),
the glue to the pyro executor (act_run.c) and the pyro slots (pyro_logic.c) in one library,
plus the servo slots (servo_logic.c) the way bean_flight.c drives them, loaded from the same C
code as the device."""

import ctypes
import os
import subprocess
import tempfile

from actlib import *  # noqa: F401,F403 (the act types, constants and helpers)
from pyrolib import *  # noqa: F401,F403 (the pyro types, constants and PyroSet)
# servolib defines Cfg/State/Boot with the same names as actlib: import it by name only.
from servolib import ServoCtl  # noqa: F401
from servolib import PRELAUNCH as SERVO_PRE  # noqa: F401
from servolib import INFLIGHT as SERVO_IF  # noqa: F401
from servolib import LANDED as SERVO_LANDED  # noqa: F401

HERE = os.path.dirname(os.path.abspath(__file__))
ACT = os.path.join(HERE, "..", "..", "components", "bean_act")
PYRO = os.path.join(HERE, "..", "..", "components", "bean_pyro")

# The commands of one run, and the answers of the executor.
OP_ASK, OP_POLL, OP_MOVE = 0, 1, 2
# Named ANS_* so they can never shadow a pyro reason of pyrolib (FIRED, BUSY, ...) in a star import.
(ANS_QUIET, ANS_ACCEPTED, ANS_FIRED, ANS_BENCH, ANS_ALREADY, ANS_ENDED, ANS_BUSY, ANS_REFUSED) = range(8)


class Run(ctypes.Structure):
    _fields_ = [
        ("waiting", ctypes.c_uint8 * 4),
    ]


class Cmd(ctypes.Structure):
    _fields_ = [
        ("channel", ctypes.c_int),
        ("op", ctypes.c_int),
        ("backup", ctypes.c_bool),
    ]


_lib = None


def build3():
    """Compile act_logic.c, act_run.c and pyro_logic.c together once and return the module."""
    global _lib
    if _lib:
        return _lib
    so = os.path.join(tempfile.mkdtemp(), "act_run.so")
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
            "-I" + os.path.join(PYRO, "include"),
            os.path.join(ACT, "act_logic.c"),
            os.path.join(ACT, "act_run.c"),
            os.path.join(PYRO, "pyro_logic.c"),
            "-o",
            so,
        ]
    )
    L = ctypes.CDLL(so)
    act_prototypes(L)
    pyro_prototypes(L)
    L.act_run_init.argtypes = [ctypes.POINTER(Run)]
    L.act_run_waiting.argtypes = [ctypes.POINTER(Run), ctypes.c_int]
    L.act_run_waiting.restype = ctypes.c_bool
    L.act_run_step.argtypes = [ctypes.POINTER(Run), ctypes.POINTER(Act), ctypes.POINTER(Ctx),
                               ctypes.c_bool, ctypes.c_bool, ctypes.POINTER(Cmd), ctypes.c_int]
    L.act_run_step.restype = ctypes.c_int
    L.act_run_asked.argtypes = [ctypes.POINTER(Run), ctypes.POINTER(Act), ctypes.c_int, ctypes.c_int]
    L.act_run_asked.restype = ctypes.c_int
    L.act_run_polled.argtypes = [ctypes.POINTER(Run), ctypes.POINTER(Act), ctypes.c_int, ctypes.c_int]
    L.act_run_polled.restype = ctypes.c_int
    _lib = L
    return L


def servo_phase_of(phase):
    """servo_phase_of() of bean_flight.c: the servo phase of an act flight phase - LANDED stays
    LANDED, an in-flight phase is INFLIGHT, anything else (the ground) is PRELAUNCH."""
    if phase == PHASE_LANDED:
        return SERVO_LANDED
    return SERVO_IF if phase in (PHASE_ASCENT, PHASE_DESCENT) else SERVO_PRE


class Board:
    """The pure half of one flight: the act decisions, the glue and the pyro slots, driven the way
    the flight task and the fire task drive them on the device, plus the servo slots the way
    poll_actions() drives them.

    A test plays the flight task: it feeds the flight events with event() and the flight situation
    with tick(), exactly as bean_flight.c derives them from the flight state. This class plays the
    pyro executor over the real pyro slots: _fire() is bean_pyro_fire(), _advance() is the fire task
    (a pulse that is due starts before anything else in that run), disarm() is bean_pyro_disarm().
    The servo slots play bean_servo_free_action(): a MOVE command is carried out by the real servo
    decisions (servo_logic.c), and the act layer settles or abandons the channel the same way
    bean_flight.c does.
    """

    def __init__(s, cfgs):
        s.L = build3()
        s.cfgs = macts(cfgs)
        s.used = used_pyros(cfgs)
        s.a = Act()
        s.r = Run()
        s.fires = []  # (time_us, channel) of every pulse that started
        s.pending = {}  # channel -> (Pyro view, FireT) of the requests the executor took
        s.results = {}  # channel -> the last answer of the executor
        s.busy = set()  # channels whose request the executor still has on its way (PYRO_BUSY)
        s.fire_delay_ms = 0  # what a test lets bean_pyro_fire() wait inside the executor
        s.servos = [ServoCtl(), ServoCtl()]  # the servo slots S0/S1 (ACT-05/ACT-06)
        s.servo_fresh = True  # this boot is fresh: a servo may move once in flight (ACT-06)
        s.moves = []  # (slot, phase) of every free action the servo layer let through
        s.new_session()

    def new_session(s, arm=True):
        """The flight arms on the ground: fresh decisions, every used pyro slot armed."""
        s.L.act_init(ctypes.byref(s.a), ctypes.byref(s.cfgs))
        s.L.act_run_init(ctypes.byref(s.r))
        s.set = PyroSet()
        s.pending, s.results = {}, {}
        s.recovery = any(s.used)  # what the flight task passes: has_pyros()
        if arm:
            assert s.set.arm(s.used), s.used
            for sv in s.servos:
                sv.new_session(fresh_boot=True)  # ACT-06: the servo rests again before start
            s.servo_fresh = True
        else:
            # A restart in flight (FL-12): the latches are gone, but this boot is not fresh, so the
            # servo layer refuses a move in flight (ACT-06: a moved servo does not return).
            for sv in s.servos:
                sv.L.servo_session_init(sv.state)
            s.servo_fresh = False

    def event(s, ev, t_us=0, h=0.0, phase=PHASE_GROUND, confirmed=False):
        """A flight event, as act_on_event() of bean_flight.c feeds it."""
        ctx = Ctx(t_us, float(h), phase, bool(confirmed), False, True)
        s.L.act_event(ctypes.byref(s.a), ctypes.byref(ctx), ev)

    def _fire(s, ch, t_us):
        """bean_pyro_fire(): the executor's answer on an ask."""
        if ch in s.pending or ch in s.busy:
            return BUSY  # a request of this channel is already on its way
        p = s.set.slot(ch)
        r, f = p.request(now_us=t_us, delay_ms=s.fire_delay_ms, main=True, recovery=s.recovery)
        if r == PENDING:
            s.pending[ch] = (p, f)
        s.results[ch] = r
        return r

    def _advance(s, t_us):
        """The fire task: every request that is due now starts its pulse."""
        for ch, (p, f) in list(s.pending.items()):
            r = p.step(f, t_us)
            if r != PENDING:
                del s.pending[ch]
                s.results[ch] = r
                if r == FIRED:
                    s.fires.append((t_us, ch))

    def tick(s, t_us, h=0.0, phase=PHASE_ASCENT, confirmed=True, recovery_active=False, allowed=True,
             servo_allowed=False, height_ok=True):
        """One flight run (100 Hz on the device). allowed is what the flight task decides: in a
        flight, and after a restart with a fresh height. servo_allowed is the servo gate of
        poll_actions(): allowed, or the flight has landed. Returns [(channel, op, answer)]."""
        s._advance(t_us)
        ctx = Ctx(t_us, float(h), phase, bool(confirmed), bool(recovery_active), bool(height_ok))
        out = (Cmd * 10)()  # 2 * ACT_RUN_CHANNELS plus the servo channels (act_run.h)
        n = s.L.act_run_step(ctypes.byref(s.r), ctypes.byref(s.a), ctypes.byref(ctx), bool(allowed),
                             bool(servo_allowed), out, 10)
        done = []
        for i in range(n):
            ch = out[i].channel
            if out[i].op == OP_ASK:
                answer = s.L.act_run_asked(ctypes.byref(s.r), ctypes.byref(s.a), ch, s._fire(ch, t_us))
            elif out[i].op == OP_MOVE:
                moved = s._servo_move(ch, servo_phase_of(phase))
                if moved:
                    s.L.act_settled(ctypes.byref(s.a), ch, True)  # moved: spent for this flight
                else:
                    s.L.act_abandon(ctypes.byref(s.a), ch)  # every refusal is final (SAF-03)
                answer = moved
            else:
                answer = s.L.act_run_polled(ctypes.byref(s.r), ctypes.byref(s.a), ch, s.results.get(ch, PENDING))
            done.append((ch, out[i].op, answer))
        return done

    def _servo_move(s, ch, phase):
        """bean_servo_free_action() over the real servo decisions (ACT-03/ACT-06): the servo layer
        decides, the way the pyro executor decides for a fire. Returns True when the servo moved."""
        slot = ch - 4  # the servo slot of an act channel (ACT_PYRO_CHANNELS)
        sv = s.servos[slot]
        if sv.move_allowed(phase, fresh_boot=s.servo_fresh):
            sv.mark_moved()
            s.moves.append((slot, phase))
            return True
        return False

    def waiting(s, ch):
        return bool(s.L.act_run_waiting(ctypes.byref(s.r), ch))

    def status(s, ch):
        return s.L.act_status(ctypes.byref(s.a), ch)

    def recovery_active(s):
        """What the flight task passes while no drogue or main fire is pending: a back-up that still
        has to fire (its second, or a pending request) keeps the free actions waiting (ACT-04).
        The device counts waiting requests only on back-up channels (poll_actions()); match that."""
        return s.L.act_backup_pending(ctypes.byref(s.a)) or any(
            s.waiting(ch) for ch in range(4) if s.L.act_cfg_of(ctypes.byref(s.a), ch).contents.fn == FN_BACKUP
        )

    def fired(s, ch):
        return s.set.fired(ch)

    def disarm(s):
        """bean_pyro_disarm(): the landing ends the pyro session."""
        s.set.disarm()


def cfg6(*fns):
    """Six channel configs (P0..P3, S0/S1) from one function number each."""
    assert len(fns) == 6
    return [mkcfg(fn=fn) for fn in fns]


def with_free(*fns, **kw):
    """Six configs from one function each, where the free actions get one shared trigger setting.
    kw: trig, delay_ms, min_alt_m (see mkcfg)."""
    return [mkcfg(fn=fn, **(kw if fn == FN_FREE else {})) for fn in fns]
