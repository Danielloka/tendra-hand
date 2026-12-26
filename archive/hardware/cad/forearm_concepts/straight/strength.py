"""Hand calculation of the loaded parts at stall (118 N strand) and at the 75 % cap (88 N). -> printed table"""
import json, math
import numpy as np
R = json.load(open("routes.json")); pi = math.pi
def turn(v, k):
    p = np.array(v["pts"]); a = p[k] - p[k - 1]; b = p[k + 1] - p[k]
    return math.acos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1))
for F in (118, 88):
    out = {}
    for n, v in R.items():
        p = np.array(v["pts"]); a, b = p[1] - p[0], p[3] - p[2]
        th = math.acos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1)); N = 2 * F * math.sin(th / 2)
        L = 8.2; x = {"A": 1.25, "B": 7.95}[v["layer"]]  # strand height over the wall face
        if v["layer"] == "A": M = N * x; Rw = N; e = x + L / 2; br = N / (3 * L) * (1 + 6 * e / L)
        else: s = 33.3 - 22.6; M = N * x * (s - x) / s; Rw = N * (s - x) / s; br = max(Rw / (3 * L) * (1 + 6 * (M / max(Rw, 1e-6)) / L) if False else Rw / (3 * 4), N * x / s / (3 * 2.0))
        k = v["layer"] + (" bearing" if v["bearing"] else " pin"); o = out.setdefault(k, [0, 0, 0]); o[0] = max(o[0], N); o[1] = max(o[1], M / (pi * 27 / 32)); o[2] = max(o[2], br)
    print(f"{F} N:", {k: dict(load_N=round(o[0]), dowel_MPa=round(o[1]), plastic_bearing_MPa=round(o[2], 1)) for k, o in out.items()})
    for face in "PN":
        for lay in "AB":
            q = [(v["pts"][3], 2 * F * math.sin(turn(v, 3) / 2)) for v in R.values() if v["face"] == face and v["layer"] == lay]
            # simply supported 22.4 between lugs, all 8 strands at full pull (cannot all happen: flexors and extensors oppose)
            s = 22.4; xs = np.linspace(0, s, 200); M = sum(w * np.where(xs < (a := p[0] + s / 2), xs * (s - a) / s, a * (s - xs) / s) for p, w in q)
            tot = sum(w for _, w in q); h = max(sum(w * (p[0] + s / 2) / s for p, w in q), sum(w * (s / 2 - p[0]) / s for p, w in q))
            if face == "P": print(f"   rod {lay}: all 8 at once {tot:.0f} N, steel {M.max() / (pi * 64 / 32):.0f} MPa, lug hole {h / (4 * 3.6):.1f} MPa")
