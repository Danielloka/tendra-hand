"""3D tube paths from the solved layers -> routes.json (face's own frame), with 3D checks and efficiency.  python paths.py"""
import glob, json, math, sys
import numpy as np
import solve as S
RT, RK, ZK = 15.0, 15.0, -72.0


def fillet(p, c, q, R):
    """Arc of radius R tangent to p-c and c-q: (start, middle, end, angle)."""
    u, w = (c - p) / np.linalg.norm(c - p), (q - c) / np.linalg.norm(q - c); th = math.acos(min(1, max(-1, u @ w)))
    if th < 1e-3: return c, c, c, 0.0
    t = R * math.tan(th / 2); b = (w - u) / np.linalg.norm(w - u); o = c + b * R / math.cos(th / 2)
    return c - u * t, o - b * R, c + w * t, th


def arc(a, m, b, R, n=12):
    if np.linalg.norm(b - a) < 1e-6: return [a]
    ch = np.linalg.norm(b - a); th = 2 * math.asin(min(1, ch / 2 / R)); mid = (a + b) / 2; d = m - mid; h = np.linalg.norm(d); o = m - d / h * R; e1 = (a - o) / R; e2 = b - o - ((b - o) @ e1) * e1; e2 /= np.linalg.norm(e2)
    return [o + R * (math.cos(f * th) * e1 + math.sin(f * th) * e2) for f in np.linspace(0, 1, n)]


def build(lift=None):
    lift = lift or {}; out = {}
    for F in "PN":
        for L, lay in enumerate("AB"):
            d = min((json.load(open(f)) for f in glob.glob(str(S.HERE / "study" / f"sol_{F}{lay}_*.json"))), key=lambda d: d["cost"] + 1e3 * (d["pen"] > 1e-3))
            nm, cell = S.items(F, lay); assert nm == d["names"] and d["pen"] < 1e-3, (F, lay, d["pen"]); X = S.G[lay]; v = np.array(d["v"])
            pts, info, bare = np.zeros((8, 28, 2)), np.zeros((8, 5)), np.zeros((8, 6)); S.geom(v, X, L, cell, S.ZS, S.COL, d["zt"], pts, info, bare)
            for j in range(8):
                f3 = lambda y, z: np.array([X, y, z]); cy, cz, ty, up = v[j]; zt = d["zt"] + (min(14, max(0, up)) if j >= 6 else 0)
                P0, st, C, T = f3(bare[j, 0], bare[j, 1]), f3(bare[j, 2], bare[j, 3]), f3(cy, cz), f3(ty, zt); T = T + (T - C) / np.linalg.norm(T - C) * lift.get(nm[j], 0.0); K = np.array([*cell[j][:2], ZK]); E = np.array([*cell[j][:2], -64.0])
                R = info[j, 3]; c1, c2, c3 = fillet(P0, C, T, R), fillet(C, T, K, RT), fillet(T, K, E, RK)
                poly = [st] + arc(*c1[:3], R) + arc(*c2[:3], RT) + arc(*c3[:3], RK) + [E]
                out[nm[j]] = dict(face=F, layer=lay, slot=j, drum=P0, stop=st, corners=[C, T, K], R=R, arcs=[c1[:3], c2[:3], c3[:3]], angles=[math.degrees(c[3]) for c in (c1, c2, c3)], poly=np.array(poly))
    return out


def dense(p, h=.4):
    q = [p[:1]]
    for a, b in zip(p[:-1], p[1:]): n = max(1, int(np.linalg.norm(b - a) / h)); q.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(q)


if __name__ == "__main__":
    from scipy.spatial import cKDTree
    from scipy.spatial import cKDTree as KD
    lift = {}; sgn = {"P": np.array([1, 1, 1]), "N": np.array([-1, -1, 1])}
    for it in range(80):
        r = build(lift); tb = {n: dense(d["poly"], .5) * sgn[d["face"]] for n, d in r.items()}; tr = {n: KD(t) for n, t in tb.items()}; N = list(r); bad = []
        for i, a in enumerate(N):
            for b in N[i + 1:]:
                if (q := float(tr[a].query(tb[b])[0].min())) < 2.09: bad.append((q, a, b))
        if not bad: break
        up = {a if r[a]["corners"][2][0] > r[b]["corners"][2][0] else b for _, a, b in bad}
        for n in up: lift[n] = lift.get(n, 0) + .5
    print("lifted dives (mm):", lift, "steps", it, "left", bad)
    A = np.array([d["angles"] for d in r.values()]); tot = A.sum(1); fl = np.array([n.endswith("_flex") for n in r])
    print("bend deg: mean %.0f worst %.0f | flexors mean %.0f worst %.0f" % (tot.mean(), tot.max(), tot[fl].mean(), tot[fl].max()))
    for mu in (.075, .15): e = np.exp(-mu * np.radians(tot)); print("mu", mu, "pull left mean %.3f worst %.3f, flexors mean %.3f | old box at 130 deg %.3f" % (e.mean(), e.min(), e[fl].mean(), math.exp(-mu * math.radians(130))))
    sg = {"P": np.array([1, 1, 1]), "N": np.array([-1, -1, 1])}; tube = {n: dense(d["poly"]) * sg[d["face"]] for n, d in r.items()}; bare = {n: dense(np.array([d["drum"], d["stop"]])) * sg[d["face"]] for n, d in r.items()}
    N = list(r); tr = {n: cKDTree(tube[n]) for n in N}; g = sorted((float(tr[a].query(tube[b])[0].min()), a, b) for i, a in enumerate(N) for b in N[i + 1:]); print("tube centre distances (need 2.0):", [(round(q[0], 2), q[1], q[2]) for q in g[:6]])
    g = sorted((float(tr[a].query(bare[b])[0].min()), b, a) for a in N for b in N if a != b); print("bare strand to other tube (need 1.25):", [(round(q[0], 2), q[1], q[2]) for q in g[:4]])
    boxes = {"post": (-6, 6, -8, 8, -160, -105.9), "module": (-15, 15, 14, 40.4, -160, -12), "wrist servo": (-6, 6, 8.2, 25.5, -129.5, -102)}
    for k, b in boxes.items():
        m = (99, "")
        for s in (1, -1):
            lo, hi = np.array(b[::2], float), np.array(b[1::2], float)
            if s < 0: lo[1], hi[1] = -hi[1], -lo[1]
            for n in N: m = min(m, (float(np.linalg.norm(np.maximum(0, np.maximum(lo - tube[n], tube[n] - hi)), axis=1).min()) - 1, n))
        print(k, "tube surface clearance", round(m[0], 2), m[1])
    L = {n: float(np.linalg.norm(np.diff(tube[n], axis=0), axis=1).sum()) for n in N}; print("tube length in the forearm mm: %.0f..%.0f" % (min(L.values()), max(L.values())), "min R", round(min(d["R"] for d in r.values()), 1))
    for F in "PN":  # free spots for the lane plate's screws: both layers and the spools' pull-off
        pt = np.vstack([np.vstack([dense(d["poly"]), dense(np.array([d["drum"], d["stop"]]))])[:, 1:] for n, d in r.items() if d["face"] == F]); t = cKDTree(pt); c = []
        for y in np.arange(-9, 9.1, .5):
            for z in np.arange(-235, -131, 1.0):
                q = t.query((y, z))[0]; s = min(math.hypot(y - S.COL[m], z - S.ZS[m]) for m in range(8)) - 10.7
                if q > 3.3 and s > 2.4: c.append((round(float(z)), round(float(y), 1), round(float(q), 1), round(s, 1)))
        z0 = min(d["stop"][2] for d in r.values() if d["face"] == F); print(F, "lowest stop z %.0f" % z0, "free above it:", [q for q in c if q[0] > z0 - 6][:14], len(c))
    json.dump({n: {k: (np.array(q).tolist() if not isinstance(q, (str, int, float)) else q) for k, q in d.items()} for n, d in r.items()}, open(S.HERE / "routes.json", "w"))
