"""Flights for the ground station tests (FSD 13.2.1): the frames the craft sends in a simple dual or single deploy flight."""
import telib

PRELAUNCH, ARMED, LAUNCH, ASCENT, DESCENT, DROGUE, MAIN, LANDED = range(8)
P0, P1, P2, P3 = 1, 2, 4, 8


def settings(**functions):
    """The settings of the craft with these channel functions: settings(p0="drogue", p1="main")."""
    import configlib
    import copy
    cfg = copy.deepcopy(configlib.DEFAULTS)
    for ch, f in functions.items():
        f, _, of = f.partition(":")
        cfg["act"][ch]["function"] = f
        if of:
            cfg["act"][ch]["backup_of"] = of
    return cfg


def flight(drogue=P0, main=P1, backup=0, dual=True, drogue_fires=True, main_fires=True, chute=True, speeds=(18.0, 6.0), pad=4.0,
           accel=60.0, burn=2.0, main_alt=150, hz=5, seq=0, boot=10000, after=5.0, delay=0.0):
    """-> [telib.Frame]. Up at accel m/s2, down at speeds (first and second stage), without a parachute in free fall.

    The channels are cleared at the landing and the events stay, as on the craft."""
    out, t, h, v, dt = [], -pad, 0.0, 0.0, 1.0 / hz / 10
    state, fired, events, apogee, landed, k = ARMED, 0, 0, None, None, 0
    while landed is None or t < landed + after:
        if k % 10 == 0:
            a = accel + 9.8 if 0 <= t < burn else 0.5 if state == ASCENT else 9.8
            out.append(telib.Frame(seq=(seq + len(out)) & 0xFFFF, tboot_ms=boot + round((t + pad) * 1000), state=state, flags=0 if state in (PRELAUNCH, LANDED) else 1,
                                   batt_mv=3950, height_dm=max(-32768, min(32767, round(h * 10))), vz_dm_s=round(v * 10), accel_dm_s2=round(a * 10),
                                   tilt_deg=5 if state <= ASCENT else 90, channels=0 if state == LANDED else fired, events=events))
        k += 1
        t = -pad + k * dt
        if t < 0:
            continue
        if landed is None:
            if state < DESCENT:
                v += (accel if t < burn else -9.8) * dt
            else:
                on_main = main and fired & main or backup and fired & backup and not dual
                goal = (speeds[1] if on_main or not dual else speeds[0]) if chute and (fired or not (drogue or main)) else 1000
                v = max(v - 9.8 * dt, -goal) if v > -goal else min(v + 30 * dt, -goal)
            h += v * dt
        if state == ARMED:
            state, events = LAUNCH, events | telib.EVENT_LAUNCH
        elif state == LAUNCH and t > 0.8:
            state = ASCENT
        elif state == ASCENT and v <= 0:
            state, apogee, events = DROGUE if dual else DESCENT, t, events | telib.EVENT_APOGEE
        if apogee is not None and landed is None:
            if drogue and drogue_fires and t >= apogee + delay and not fired & drogue:
                fired, events = fired | drogue, events | telib.EVENT_DROGUE
            if backup and t >= apogee + delay + 1 and not fired & backup:
                fired, events = fired | backup, events | telib.EVENT_BACKUP
            if main and main_fires and h < main_alt and t >= apogee + 2 and not fired & main:
                fired, events, state = fired | main, events | telib.EVENT_MAIN, MAIN
            if h <= 0:
                h, v, landed = 0.0, 0.0, t
        elif landed is not None and t > landed + 2 and state != LANDED:
            state, events = LANDED, events | telib.EVENT_LANDED
    return out


def lines(frames, mac="D0CF1309B5C0"):
    """What the dongle prints for these frames."""
    out = []
    for f in frames:
        raw = telib.build_frame(f)
        out.append(f"T {mac} {raw[:21].hex()} {raw[21] | raw[22] << 8:04x}\n")
    return "".join(out)


def from_simulation(rows, hz=5, seq=0, boot=10000, pad=4.0, seen=0.15, main_alt=150, dual=True, logger=False, noise=0.0, seed=1):
    """A flight that follows a simulation: rows of (seconds since the liftoff, height, speed, measured acceleration, tilt).

    seen: how long after the liftoff the craft sees the launch."""
    import bisect, random
    rng, times, out = random.Random(seed), [r[0] for r in rows], []
    apogee, end = max(rows, key=lambda r: r[1])[0], rows[-1][0]
    fired, events, k = 0, 0, 0
    while (t := k / hz - pad) < end + 6:
        k += 1
        if t <= rows[0][0]: r = (t, 0.0, 0.0, 9.8, 2.0)
        elif t >= end: r = (t, 0.0, 0.0, 9.8, 90.0)
        else:
            i = bisect.bisect_right(times, t); a, b = rows[i - 1], rows[i]
            f = (t - a[0]) / (b[0] - a[0]); r = [x + (y - x) * f for x, y in zip(a, b)]
        state = ARMED if t < seen else LAUNCH if t < 1 else ASCENT if t < apogee else (DROGUE if dual else DESCENT) if t < end + 2 else LANDED
        if state >= LAUNCH: events |= telib.EVENT_LAUNCH
        if state in (DROGUE, DESCENT, MAIN):
            events |= telib.EVENT_APOGEE
            if not logger: fired, events = fired | P0, events | telib.EVENT_DROGUE
            if dual and t > apogee + 2 and r[1] < main_alt: fired, events, state = fired | P1, events | telib.EVENT_MAIN, MAIN
        if state == LANDED: events |= telib.EVENT_LANDED
        g = lambda s: rng.gauss(0, noise * s)
        out.append(telib.Frame(seq=(seq + len(out)) & 0xFFFF, tboot_ms=boot + round((t + pad) * 1000), state=state, flags=0 if state == LANDED else 1, batt_mv=3950,
                               height_dm=max(-32768, min(32767, round((r[1] + g(1)) * 10))), vz_dm_s=round((r[2] + g(1)) * 10), accel_dm_s2=round(abs(r[3] + g(1)) * 10),
                               tilt_deg=max(0, min(180, round(r[4]))), channels=0 if state == LANDED else fired, events=events))
    return out
