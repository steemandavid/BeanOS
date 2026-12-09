"""Makes tests/host/data/flights.json.gz from a clone of github.com/AerospaceNU/rocket-flight-data (GPL-3.0).
Usage: export_flights.py <clone>/flight-data <project>/sim   (sim holds replay_flights.py, which loads and references the logs)
Until 15 s after apogee the data is kept at 100 Hz, after that at 10 Hz."""
import gzip, json, math, os, glob, sys
root, sim = sys.argv[1:3]; sys.path.insert(0, sim); sys.argv = sys.argv[:1]
import replay_flights as R
R.ROOT = root
class Rec(R.D):
    """Records what the Python reference was fed"""
    last = None
    def __init__(s, g0, p0, lim): super().__init__(g0, p0, lim); s.rows = []; s.g0 = g0; s.p0 = p0; s.rawlim = lim; Rec.last = s
    def step(s, t, p, a, g):
        if t: s.rows.append((t, p, *a, *g))
        return super().step(t, p, a, g)
R.D = Rec; out = []
for d in sorted(glob.glob(os.path.join(root, "*", "*"))):
    if not os.path.basename(d).startswith(("FCB FCB", "Silly", "Serious")) or "Ground" in d: continue
    for f in sorted(glob.glob(os.path.join(glob.escape(d), "*.[tc][xs][tv]"))):
        if os.path.basename(f) == "attributes.csv": continue
        r = R.replay(f)
        if isinstance(r, str): continue
        L = Rec.last; rows = L.rows; t0 = rows[0][0]; tap = rows[-1][0] - r["err"]
        raw = [x for x in R.load(f) if x[0] > rows[-1][0]]; nxt = rows[-1][0]
        gb = [0, 0, 0]
        for x in raw:          # continue after the reference stopped
            if x[0] >= nxt + (.0099 if x[0] < tap+15 else .099): rows.append(tuple(x)); nxt = x[0]
            if x[0] > tap + 900: break
        ax = max(range(3), key=lambda i: abs(L.g0[i]))
        out.append(dict(name=os.path.relpath(f, root), axis=ax, g0=[round(x, 3) for x in L.g0], p0=round(L.p0, 1), lim=round(L.rawlim, 1) if L.rawlim < 1e6 else None,
                        apogee=round(tap-t0, 3), height=round(r["h"], 1), ref_err=round(r["err"], 2),
                        rows=[[round(x[0]-t0, 3), round(x[1], 1)] + [round(v, 2) for v in x[2:5]] + [round(v, 3) for v in x[5:8]] for x in rows]))
        print(out[-1]["name"], len(rows), out[-1]["ref_err"])
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data"); os.makedirs(p, exist_ok=True)
with gzip.GzipFile(os.path.join(p, "flights.json.gz"), "wb", 9, mtime=0) as z: z.write(json.dumps(out, separators=(",", ":")).encode())
print(len(out), "logs", os.path.getsize(os.path.join(p, "flights.json.gz"))//1024, "kB")
