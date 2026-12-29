#!/usr/bin/env python3
"""Converts flight_NNN.bin files from the SkyBean stick to CSV. Gives the same file as the download in the web page.
Usage: flightlog.py flight_001.bin [more.bin ...]      writes flight_001.csv next to each file and prints a summary.
The settings of the flight go to flight_001.settings.json, when they are in the log"""
import json, math, os, struct, sys
SIZE = {ord("I"): 18, ord("B"): 12, ord("E"): 19, ord("V"): 25, ord("P"): 8, ord("D"): 10, ord("C"): 64}
STATES = ["PRELAUNCH", "ARMED", "LAUNCH", "ASCENT", "DESCENT", "DROGUE", "MAIN", "LANDED"]
REASONS = ["none", "user", "accel", "height", "false_launch", "decel", "time_limit", "relight", "velocity", "velocity_unconfirmed",
           "baro_descent", "backup_timer", "still", "restart", "fast_descent", "sensor_failed"]
FUNCTIONS = ["off", "drogue", "main", "backup", "free"]
PYRO = ["fired", "not_armed", "bad_config", "no_recovery", "not_confirmed", "not_apogee", "already_fired", "usb", "pending", "busy", "cancelled"]
HEAD = "tijd_s,fase,druk_pa,temp_c,hoogte_m,ax_ms2,ay_ms2,az_ms2,gx_rads,gy_rads,gz_rads,batterij_v,begrensd\n"

def name(names, k): return names[k] if k < len(names) else "UNKNOWN" if names is STATES else "unknown"      # a damaged record can hold any number

def crc8(b):
    c = 0xFF
    for x in b:
        c ^= x
        for _ in range(8): c = ((c << 1) ^ 0x31) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c

def header(b):
    if len(b) < 80 or b[:4] != b"SKYB" or crc8(b[:79]) != b[79]: raise ValueError("no SkyBean flight log")
    v, size = struct.unpack_from("<HH", b, 4)
    if v != 1: raise ValueError(f"format version {v} is not supported")
    k = "mounting flags accel_lsb gyro_lsb ground launch fast_hz slow_hz launch_g".split()
    return dict(zip(k, struct.unpack_from("<bBfffIHHf", b, 46)), firmware=b[8:40].split(b"\0")[0].decode(errors="replace"), device=b[40:46].hex(), size=size)

def records(b, start=80):
    """-> (type, time ticks, record). Damaged bytes come out as (None, None, byte)"""
    i = start
    while i < len(b):
        n = SIZE.get(b[i], 0)
        if n and i+n > len(b): return
        if n and crc8(b[i:i+n-1]) == b[i+n-1]: yield chr(b[i]), struct.unpack_from("<I", b, i+1)[0], b[i:i+n]; i += n
        else: yield None, None, b[i:i+1]; i += 1

def settings(b):
    """The settings this flight flew with, or None: not in the log (older firmware) or damaged"""
    parts, n = {}, 0
    for typ, t, r in records(b):
        if typ == "C": parts[r[5]] = r[7:63]; n = r[6]
    if not n or set(parts) != set(range(n)): return None
    try: return json.loads(b"".join(parts[i] for i in range(n)).rstrip(b"\0"))
    except ValueError: return None

def convert(b, out):
    h = header(b); state = "ARMED"; baro = ",,"; bat = ""; s = dict(h, events=[], imu=0, baro=0, bad=0, dropped=0, top=None); out.write(HEAD)
    for typ, t, r in records(b):
        if typ is None: s["bad"] += 1; continue
        dt = (t-h["launch"]+2**31) % 2**32 - 2**31
        if typ == "I":
            v = struct.unpack_from("<6h", r, 5); s["imu"] += 1; u = abs(dt)
            out.write(f"{'-' if dt < 0 else ''}{u//10000}.{u%10000:04d},{state},{baro}," + ",".join("%.4f" % (x*(h["accel_lsb"] if i < 3 else h["gyro_lsb"])) for i, x in enumerate(v))
                      + f",{bat},{int(any(abs(x) >= 32100 for x in v))}\n")
        elif typ == "B":
            p, c = struct.unpack_from("<Ih", r, 5); p /= 100.; z = 44330.8*((h["ground"]/101325.)**.190263 - (p/101325.)**.190263); s["baro"] += 1; baro = "%.2f,%.2f,%.2f" % (p, c/100., z)
        elif typ == "P": bat = "%.3f" % (struct.unpack_from("<h", r, 5)[0]/1000.)
        elif typ == "D": s["dropped"] = struct.unpack_from("<I", r, 5)[0]
        elif typ == "V":
            k, a, z, why = r[5:9]; hgt, v, vi, bv, tilt, timer, fl = struct.unpack_from("<i5hB", r, 9)
            if k == 1: state = name(STATES, z)
            pyro = k == 4      # channel, function and result instead of phases and reason
            s["events"].append(dict(t=dt/1e4, type=f"pyro P{a}" if pyro else name(["", "state", "burnout", "relight"], k), to=name(FUNCTIONS if pyro else STATES, z), reason=name(PYRO if pyro else REASONS, why), height=hgt/100, v=v/10, vi=vi/10, bv=bv/10, tilt=tilt/10, timer=timer/10, flags=fl))
    return s

def summary(b):
    """Same values as the web page. None without a launch. Height until the detected apogee, acceleration while the motor burns"""
    h = header(b); state = 1; thrust = True; top = (0., 0.); a2 = 0.; limited = False; blocks = {}; apogee = None
    for typ, t, r in records(b):
        if typ is None: continue
        dt = (t-h["launch"]+2**31) % 2**32 - 2**31; up = state in (2, 3)
        if typ == "I" and dt >= 0 and thrust: v = struct.unpack_from("<3h", r, 5); a2 = max(a2, sum((x*h["accel_lsb"])**2 for x in v)); limited |= any(abs(x) >= 32100 for x in v)
        elif typ == "E" and up: top = max(top, (struct.unpack_from("<i", r, 5)[0]/100, -dt))
        elif typ == "B" and dt >= 0: blocks.setdefault(dt//2500, []).append(44330.8*((h["ground"]/101325.)**.190263 - (struct.unpack_from("<I", r, 5)[0]/100./101325.)**.190263))
        elif typ == "V":
            if r[5] in (2, 3): thrust = r[5] == 3
            elif r[5] == 1:
                state = r[7]
                if state in (4, 5) and up: top = max(top, (struct.unpack_from("<i", r, 9)[0]/100, -dt)); apogee = dt//2500+1 if dt > 0 else None; thrust = False
    if state < 2: return None
    s = dict(max_height_m=top[0], apogee_s=-top[1]/1e4, max_accel_ms2=math.sqrt(a2), accel_limited=limited, landed=False); end = max(blocks, default=0); z = {k: sum(v)/len(v) for k, v in blocks.items()}
    rest = [z[k] for k in range(end-32, end) if k in z]
    if not apogee or end < apogee+32 or len(rest) < 16: return s
    ground = sum(rest)/len(rest)
    air = {k: v for k, v in z.items() if apogee <= k < end and v > ground+2}      # nothing flies below the place where it lands: that is the pulse of a charge or of the impact
    last = max(air, default=end)+1
    if last > end-32: return s
    p = [((k-last+1)/4, air[k]) for k in range(max(apogee, last-16), last) if k in air]; v, more = fall(p, last-apogee <= 24, air[last-1]-ground)
    if v: s.update(landed=True, landing_speed_ms=v, duration_s=(last-.5)/4+more)
    return s

def fall(p, short, height):
    """Speed at the touchdown and the time until then. p: (seconds before the last value, height in the air), height: of the last value above the
    ground. A short fall can still go faster and faster: then it counts with its acceleration"""
    n = len(p); S = [sum(x**i for x, _ in p) for i in range(5)]; T = [sum(y*x**i for x, y in p) for i in range(3)]
    if short and n >= 6:
        det = lambda a, b, c: a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
        A, B, C = S[0:3], S[1:4], S[2:5]; d = det(A, B, C)
        if d > 0:
            v = -det(A, T, C)/d; a = -2*det(A, B, T)/d
            if v > .5 and a > 1: end = math.sqrt(v*v+2*a*height); return end, 2*height/(v+end)
    d = n*S[2]-S[1]**2
    if n < 4 or d <= 0: return 0, 0
    v = -(n*T[1]-S[1]*T[0])/d
    return (v, height/v) if v > .5 else (0, 0)

if __name__ == "__main__":
    if len(sys.argv) < 2: sys.exit(__doc__)
    failed = 0
    for f in sys.argv[1:]:
        dst = os.path.splitext(f)[0] + ".csv"
        try:
            with open(f, "rb") as i, open(dst, "w", newline="") as o: b = i.read(); s = convert(b, o); q = summary(b)
        except Exception as e:      # one unreadable file must not stop the others
            failed += 1; os.path.exists(dst) and os.remove(dst); print(f"{f}: {e or type(e).__name__}"); continue
        print(f"{dst}: {s['imu']} IMU, {s['baro']} baro, {s['dropped']} lost, {s['bad']} damaged bytes, firmware {s['firmware']}")
        if q: print(f"  highest point {q['max_height_m']:.1f} m after {q['apogee_s']:.1f} s, {'at least ' if q['accel_limited'] else ''}{q['max_accel_ms2']/9.80665:.1f} g"
                    + (f", landed after {q['duration_s']:.0f} s at {q['landing_speed_ms']:.1f} m/s" + (", FASTER THAN 11 m/s" if q["landing_speed_ms"] > 11 else "") if q["landed"] else ", landing not in the log"))
        c = settings(b)
        if c:
            with open(os.path.splitext(f)[0] + ".settings.json", "w") as o: json.dump(c, o, indent=1)
        for e in s["events"]: print("  %8.2f s  %-8s %-8s %-20s h %7.1f m  v %6.1f  imu %6.1f  baro %6.1f m/s  tilt %5.1f" % tuple(e[k] for k in "t type to reason height v vi bv tilt".split()))
    sys.exit(1 if failed else 0)
