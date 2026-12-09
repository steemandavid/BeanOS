#!/usr/bin/env python3
"""Converts flight_NNN.bin files from the SkyBean stick to CSV. Gives the same file as the download in the web page.
Usage: flightlog.py flight_001.bin [more.bin ...]      writes flight_001.csv next to each file and prints a summary"""
import os, struct, sys
SIZE = {ord("I"): 18, ord("B"): 12, ord("E"): 19, ord("V"): 25, ord("P"): 8, ord("D"): 10}
STATES = ["PRELAUNCH", "ARMED", "LAUNCH", "ASCENT", "DESCENT", "LANDED"]
REASONS = ["none", "user", "accel", "height", "false_launch", "decel", "time_limit", "relight", "velocity", "velocity_unconfirmed",
           "baro_descent", "backup_timer", "still", "restart"]
HEAD = "tijd_s,fase,druk_pa,temp_c,hoogte_m,ax_ms2,ay_ms2,az_ms2,gx_rads,gy_rads,gz_rads,batterij_v,begrensd\n"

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
            if k == 1: state = STATES[z]
            s["events"].append(dict(t=dt/1e4, type=["", "state", "burnout", "relight"][k], to=STATES[z], reason=REASONS[why], height=hgt/100, v=v/10, vi=vi/10, bv=bv/10, tilt=tilt/10, timer=timer/10, flags=fl))
    return s

if __name__ == "__main__":
    if len(sys.argv) < 2: sys.exit(__doc__)
    for f in sys.argv[1:]:
        dst = os.path.splitext(f)[0] + ".csv"
        try:
            with open(f, "rb") as i, open(dst, "w", newline="") as o: s = convert(i.read(), o)
        except ValueError as e: os.path.exists(dst) and os.remove(dst); print(f"{f}: {e}"); continue
        print(f"{dst}: {s['imu']} IMU, {s['baro']} baro, {s['dropped']} lost, {s['bad']} damaged bytes, firmware {s['firmware']}")
        for e in s["events"]: print("  %8.2f s  %-8s %-8s %-20s h %7.1f m  v %6.1f  imu %6.1f  baro %6.1f m/s  tilt %5.1f" % tuple(e[k] for k in "t type to reason height v vi bv tilt".split()))
