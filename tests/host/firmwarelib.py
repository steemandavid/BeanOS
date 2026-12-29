"""Flies the real bean_flight.c and bean_pyro.c on the PC (firmware/board.c): the code between the decisions and the pins."""
import json, os, subprocess, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); C = os.path.join(HERE, "..", "..", "components"); CJ = os.path.join(HERE, "..", "..", "managed_components", "espressif__cjson", "cJSON")
PRELAUNCH, ARMED, LAUNCH, ASCENT, DESCENT, DROGUE, MAIN, LANDED = range(8)
_exe = None

def build():
    global _exe
    if _exe: return _exe
    local = os.path.exists(os.path.join(CJ, "cJSON.c")); exe = os.path.join(tempfile.mkdtemp(), "board"); inc = "bean_flight/include bean_flight bean_pyro/include bean_act/include bean_servo/include bean_context/include bean_battery/include".split()
    src = "bean_flight/bean_flight bean_flight/attitude bean_flight/flight_logic bean_flight/flight_log bean_pyro/bean_pyro bean_pyro/pyro_logic bean_act/act_logic bean_act/act_run bean_servo/bean_servo bean_servo/servo_logic bean_context/config_rules".split()
    subprocess.check_call(["gcc", "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Wshadow", "-Werror", "-Wno-unused-parameter", "-Wno-sign-compare", "-Wno-unused-variable", "-Wno-unused-const-variable", "-Wno-unused-function", "-Wno-old-style-declaration", "-Wno-missing-field-initializers", "-I" + os.path.join(HERE, "firmware", "stub"), "-I" + (CJ if local else "/usr/include/cjson"), *("-I" + os.path.join(C, i) for i in inc),
                           os.path.join(HERE, "firmware", "board.c"), *(os.path.join(C, s + ".c") for s in src), *([os.path.join(CJ, "cJSON.c")] if local else []), "-o", exe, "-lm", *([] if local else ["-lcjson"])])
    _exe = exe; return exe

_signals = None
def tones(*a, **kw): return [f for _, f in sounds(*a, **kw)[0]]

def sounds(state, *steps, buzzer=True, battery=0, fault=False, pyros=False, saved=False):
    """The real bean_signals.c for 40 s on a fake clock: [(ms, frequency)] of the tones and [(ms, number, start)] of what it announces.
    battery: 0 normal, 1 low, 2 critical. steps: (state, ms, channels that fire then)"""
    global _signals
    if not _signals:
        exe = os.path.join(tempfile.mkdtemp(), "signals")
        subprocess.check_call(["gcc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-parameter", "-I" + os.path.join(HERE, "firmware", "stub"), "-I" + (CJ if os.path.exists(os.path.join(CJ, "cJSON.c")) else "/usr/include/cjson"), "-I" + os.path.join(C, "bean_flight"), *("-I" + os.path.join(C, i, "include") for i in "bean_flight bean_pyro bean_act bean_servo bean_context bean_battery bean_beep bean_LED".split()), os.path.join(HERE, "firmware", "signals.c"), "-o", exe])
        _signals = exe
    out = subprocess.run([_signals, *(str(int(x)) for x in (buzzer, battery, fault, pyros, saved, state)), *("%d@%d:%d" % x for x in steps)], capture_output=True, text=True, check=True).stdout
    rows = [l.split() for l in out.splitlines()]
    return [(int(r[1]), int(r[2])) for r in rows if r[0] == "T"], [tuple(map(int, r[1:])) for r in rows if r[0] == "A"]

def act(**channels):
    """act(p0="drogue", p2=("altitude_down", 65)): a tuple is a free action (trigger, minimum altitude, delay)"""
    one = lambda v: {"function": v} if isinstance(v, str) else dict(zip(("trigger", "min_altitude_m", "delay_s"), v), function="free")
    return {k: one(v) if not isinstance(v, dict) else v for k, v in channels.items()}

class Flight:
    """One flight. reset: seconds after launch of a reset in flight. again: resets while the device is still starting"""
    def __init__(s, act, flight={}, reset=None, again=0, **env):
        s.pins = []; s.states = []; s.log = []; s.notes = []; s.down = None; s.refused = False; s.why = ""; s.pyros = []; s.attitude = []; s.disarm = None
        rtc = os.path.join(tempfile.mkdtemp(), "rtc"); cfg = json.dumps({"flight": flight, "act": act}); env = {k.upper(): v for k, v in env.items()}
        s._run(cfg, rtc, {**env, **({"STOP": reset} if reset is not None else {"STOP": 1e9})})
        for _ in range(again): s._run(cfg, rtc, {**env, "RESUME": 1, "START_ONLY": 1})
        if reset is not None: s._run(cfg, rtc, {**env, "RESUME": 1})
    def _run(s, cfg, rtc, env):
        out = subprocess.run([build(), cfg, rtc], env={**os.environ, **{k: str(v) for k, v in env.items()}}, capture_output=True, text=True, check=True, timeout=120).stdout
        for line in out.splitlines():
            t, what, *rest = line.split(" ", 2); t = float(t); rest = rest[0] if rest else ""
            if what == "pin": c, level, h = rest.split(); s.pins.append((t, int(c), int(level), float(h)))
            elif what == "state": s.states.append((t, int(rest.split()[0])))
            elif what == "log": s.log.append(tuple(map(int, rest.split())))
            elif what == "note": s.notes.append(rest)
            elif what == "touchdown": s.down = s.down or t
            elif what == "refused": s.refused = tuple(map(int, rest.split()))       # (state, pyros) one second later
            elif what == "why": s.why = rest
            elif what == "pyros": s.pyros.append((t, int(rest)))                    # 0 safe, 1 armed, 2 fired: the worst of the channels
            elif what == "attitude": s.attitude.append((t, int(rest)))
            elif what == "disarm": s.disarm = int(rest)
    def fires(s): return [(t, c) for t, c, level, h in s.pins if level]
    def fire(s, c): f = [t for t, ch in s.fires() if ch == c]; return f[0] if len(f) == 1 else None      # None: never, or more than once
    def height(s, c): return next(h for t, ch, level, h in s.pins if ch == c and level)
    def pulse(s, c): t = [t for t, ch, level, h in s.pins if ch == c]; return t[1] - t[0]
    def reached(s, state): return next((t for t, x in s.states if x == state), None)
