"""Both faces together -> routes.json (wrist frame relative to W), with 3D checks above the rods and the efficiency."""
import glob, json, math, sys
import numpy as np
sys.argv = ["x", "1", "1", "9"]
import solve as S, slayout as Y
from slayout import P, STR
from scipy.optimize import minimize_scalar  # noqa: F401
col = json.load(open("columns.json"))["joints"]; cc = Y.comb(); out = {}; segs = []; names = []; rows = []
R_ROD = 2.0 + STR
for fi, F in enumerate("PN"):
    d = min((json.load(open(f)) for f in glob.glob(f"study/col_{F}_*.json") if json.load(open(f))["pen"] < 1e-3), key=lambda d: d["cost"])
    v = np.array(d["v"]); turn, g, (p, q, w, a1, a2) = S.clear(v)
    L2W = (lambda a: np.array([-a[1], a[0], a[2]])) if fi == 0 else (lambda a: np.array([a[1], -a[0], a[2]]))
    for j, o in col.items():
        if o["face"] != fi: continue
        for k in range(2):
            i = o["slot"] * 2 + k; x, sg = float(S.X[i]), float(S.SG[i]); f3 = lambda a: L2W(np.array([x, sg * a[0], a[1]]))
            nm = j + ("_flex", "_ext")[k ^ o["flip"]]; e = f3([v[i, 2], S.ze]); c = np.array([*cc[nm], Y.ZC])
            pts = [f3(p[i]), f3(q[i]), f3(w[i]), e, c]
            u = (e - pts[2]) / np.linalg.norm(e - pts[2]); t = (c - e) / np.linalg.norm(c - e)
            rod = math.degrees(math.acos(u @ t)); comb = math.degrees(math.acos(t[2])); dv = t - u
            rows.append((nm, F + str(o["slot"]) + "AB"[k], turn[i], rod, comb, abs(dv[0]) / np.linalg.norm(dv), bool(S.ID[i])))
            segs.append((e, c)); names.append(nm)
            out[nm] = dict(face=F, slot=o["slot"], layer="AB"[k], idler=f3(v[i, :2]).tolist(), bearing=bool(S.ID[i]), rid=float(S.RID[i] - STR), pts=[a.tolist() for a in pts])
a, b = np.array([s[0] for s in segs]), np.array([s[1] for s in segs])
D = np.array([Y.seg_seg(a[i][None], b[i][None], a, b) for i in range(32)]) - 2 * STR + np.eye(32) * 99
ij = np.dstack(np.unravel_index(np.argsort(D.ravel())[:16:2], D.shape))[0]
print("closest pairs above the rods (surface gap):", [(names[i], names[k], D[i, k].round(2)) for i, k in ij])
A = np.array([r[2:6] for r in rows]); B = np.array([r[6] for r in rows])
print("turn pin/idler, rod, comb, side share: mean", A.mean(0).round(2), "max", A.max(0).round(2), "| total mean/max", A[:, :3].sum(1).mean().round(1), A[:, :3].sum(1).max().round(1))
for mu in (.075, .1, .15):
    e = np.where(B, .98, np.exp(-mu * np.radians(A[:, 0]))) * np.exp(-mu * np.radians(A[:, 1])); f = e * np.exp(-mu * np.radians(A[:, 2]))
    print("mu", mu, "at the comb mean/worst", e.mean().round(3), e.min().round(3), "| after the comb bend", f.mean().round(3), f.min().round(3))
boxes = [(-8, 8, -6, 6, -160, -105.9), (14, 40.4, -15, 15, -160, -12), (8.2, 25.5, -6, 6, -129.5, -102)]
m = 9
for bx in boxes:
    for sg in (1, -1):
        lo, hi = np.array(bx[::2], float), np.array(bx[1::2], float)
        if sg < 0: lo[0], hi[0] = -hi[0], -lo[0]
        for e, c in segs:
            q = e + np.linspace(0, 1, 300)[:, None] * (c - e); m = min(m, np.linalg.norm(np.maximum(0, np.maximum(lo - q, q - hi)), axis=1).min() - STR)
print("wrist modules clear by", round(float(m), 2)); json.dump(out, open("routes.json", "w"), indent=1)
