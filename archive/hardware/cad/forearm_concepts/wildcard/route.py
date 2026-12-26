"""Strand router (numbers only). Every strand is a polyline: spool -> up to a few guides -> comb cell. Each guide is one
alumina eyelet (OD 3); the corridor of every strand is so wide that an eyelet has room ANYWHERE on it, so a linear program
(least total bend, scipy HiGHS) can put the bends where it likes. Side L = side R turned 180 deg about Z."""
import json, math, sys, itertools, time
import numpy as np
from scipy.optimize import linprog
from scipy.sparse import coo_matrix
import params as P

FA, Z = P.FA, P.Z
JR = ["index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "middle_mcp_flex", "middle_mcp_abd"]
JL = ["little_pip", "little_mcp_flex", "little_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd", "thumb_cmc_rot", "middle_pip"]
SPLIT = {"R": JR, "L": JL}
CELLS = json.loads((P.HERE / "cells.json").read_text())
T = {"hub": FA.FLEX_GROOVE_Z, "ten": 14.2}  # tooth_spool/spool.py; the cup spool has 16.8
RK = 7.0 + 1.9          # flange 7.0 + eyelet radius 1.5 + 0.4: how far strands pass from a neighbour's spool axis
RC = 6.0 + 1.9          # half case + the same
KW, KM, KX = 6.0 + 1.9, 14.7 + 1.9, 14.3 - 0.75   # wrist servo |y|, module |y|, module |x| for a strand that stays inside
YM = P.HALF_Y - P.WALL - 1.9
SEP = 2.1               # strand to strand in one plane: an eyelet of one beside the bare other
DZ = 5.0
WEXT = 0.45
Z_SAD = -100.0


def lanes(sl):
    return [dict(sv=v, kind=k, sg=g * v["m"], x0=T[k] - P.E, y0=v["y"] + g * v["m"] * 5.0, z0=v["z"]) for v in sl if v["s"] > 0 for k, g in (("hub", 1), ("ten", -1))]


def xat(L, cx, z):
    return np.where(z <= P.Z_CROWN, L["x0"], L["x0"] + (cx - L["x0"]) * (z - P.Z_CROWN) / (P.Z_COMB - P.Z_CROWN))


def corridor(L, zz, xx, sl):
    lo, hi = -YM, YM; yc, sg = L["sv"]["y"], L["sg"]
    for o in sl:
        if o["name"] == L["sv"]["name"]: continue
        d = abs(zz - o["z"])
        if o["s"] > 0:
            if d >= RK: continue
            w = math.sqrt(RK * RK - d * d); right = sg < 0 if o["col"] == L["sv"]["col"] else o["y"] > yc
        else:
            if not o["z"] - P.TAB_DN - 1.9 < zz < o["z"] + P.TAB_UP + 1.9: continue
            w = RC; right = o["y"] > yc
        if right: hi = min(hi, o["y"] - w)
        else: lo = max(lo, o["y"] + w)
    m = 0
    if P.WSERVO[4] - 1.9 < zz < P.WSERVO[5] + 1.9 and xx > P.WSERVO[0] - .8: m = KW
    if zz > P.MOD[4] and xx > KX: m = KM
    if m:
        if L["y0"] > 0: lo = max(lo, m)
        else: hi = min(hi, -m)
    return lo, hi


def solve(ln, cells, sl, wt, bw=None):
    n = len(ln); zc = P.Z_COMB; nodes, idx, N = [], [], 0
    for L in ln:
        m1 = max(1, round((P.Z_CROWN - L["z0"]) / DZ)); m2 = 13
        z = np.r_[np.linspace(L["z0"], P.Z_CROWN, m1 + 1), np.linspace(P.Z_CROWN, zc, m2 + 1)[1:]]
        nodes.append(z); idx.append(N); N += len(z)
    lo, hi = np.zeros(N), np.zeros(N); xs = []
    for i, L in enumerate(ln):
        x = xat(L, cells[i][0], nodes[i]); xs.append(x)
        for q, zz in enumerate(nodes[i]): lo[idx[i] + q], hi[idx[i] + q] = corridor(L, zz, float(x[q]), sl)
        lo[idx[i]] = hi[idx[i]] = L["y0"]; e = idx[i] + len(x) - 1; lo[e] = hi[e] = cells[i][1]
    k = np.nonzero(lo > hi)[0]; bad = float((lo - hi)[k].sum()); mid = (lo + hi)[k] / 2; lo[k] = mid; hi[k] = mid
    nb = N - 2 * n; F = N + nb; nv = F + n + 1; sl_ = nv - 1
    R, C, V, B = [], [], [], []; row = 0; kb = N; own = []
    def add(c, v, b):
        nonlocal row
        R.extend([row] * len(c)); C.extend(c); V.extend(v); B.append(b); row += 1
    for i in range(n):
        z = nodes[i]; a = []
        for q in range(1, len(z) - 1):
            h1, h2 = z[q] - z[q - 1], z[q + 1] - z[q]; j = idx[i] + q
            for s in (1, -1): add([j - 1, j, j + 1, kb], [s / h1, -s / h1 - s / h2, s / h2, -1], 0)
            a.append(kb); kb += 1
        own.append(np.array(a)); e = idx[i] + len(z) - 1; h = z[-1] - z[-2]
        for s in (1, -1): add([e, e - 1, F + i], [s / h, -s / h, -1], 0)
    for i, j in itertools.combinations(range(n), 2):
        a, b = ln[i], ln[j]; same = a["sv"]["col"] == b["sv"]["col"] and a["sg"] == b["sg"]
        if same: low = i if a["z0"] < b["z0"] else j; sg = a["sg"] if low == i else -a["sg"]
        else: sg = 1 if a["y0"] > b["y0"] else -1
        z = np.arange(max(a["z0"], b["z0"]), zc - 2, DZ); dx = np.abs(xat(a, cells[i][0], z) - xat(b, cells[j][0], z))
        fr = (zc - z) / (zc - P.Z_CROWN); need = np.where(fr > .5, SEP, 1.6); dc = cells[i][1] - cells[j][1]
        for q in np.nonzero(dx < need)[0]:
            s2 = sg if fr[q] > .3 or abs(dc) < .1 else math.copysign(1, dc); c, v = [], []
            for k, w in ((i, -s2), (j, s2)):
                m = min(np.searchsorted(nodes[k], z[q], "right") - 1, len(nodes[k]) - 2); u = (z[q] - nodes[k][m]) / (nodes[k][m + 1] - nodes[k][m])
                c += [idx[k] + m, idx[k] + m + 1]; v += [w * (1 - u), w * u]
            add(c + [sl_], v + [-1], -math.sqrt(need[q] ** 2 - dx[q] ** 2))
    c = np.zeros(nv); c[sl_] = 200
    for i, k in enumerate(own): c[k] = wt[i] * (bw[i] if bw else 1)
    c[F:F + n] = wt
    r = linprog(c, A_ub=coo_matrix((V, (R, C)), shape=(row, nv)), b_ub=B, bounds=[(l, h) for l, h in zip(lo, hi)] + [(0, None)] * (nv - N), method="highs")
    if r.status: return None
    paths, turn = [], []
    for i in range(n):
        p = np.c_[xs[i], r.x[idx[i]:idx[i] + len(xs[i])], nodes[i]]; d = np.diff(p, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]
        a = np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1))); e = math.degrees(math.acos(min(1, d[-1][2])))
        paths.append(p); turn.append(dict(ang=a, comb=e, total=float(a.sum() + e)))
    return dict(paths=paths, turn=turn, slack=float(r.x[sl_]), bad=bad, cost=float(r.fun))


def weights(assign):
    w = []
    for j, fl in assign:
        e = .8 if j.endswith(("abd", "rot")) else WEXT; w += [e, 1.] if fl else [1., e]
    return np.array(w)


def cells_of(assign, f):
    c = []
    for j, fl in assign:
        a, b = np.array(CELLS[j + "_flex"]) * f, np.array(CELLS[j + "_ext"]) * f; c += [b, a] if fl else [a, b]
    return np.array(c)


def setup(side, mir=None):
    sv = P.servos(); sv = P.turned(sv) if side == "L" else sv
    return [dict(q, m=(mir or {}).get(q["name"], 1)) for q in sv], (-1 if side == "L" else 1)


def evalu(assign, mir, side, bw=None):
    sv, f = setup(side, mir); w = weights(assign); r = solve(lanes(sv), cells_of(assign, f), sv, w, bw)
    if not r: return 1e9, None
    mx = max(t["total"] * q for t, q in zip(r["turn"], w))
    return r["cost"] + 200 * max(0, r["slack"] - .1) + 5 * r["bad"] + mx / 30, r


def sparsify(assign, mir, side, rounds=4):
    """reweighted L1: few real bends instead of many small ones. Above the crown only the two eyelet plates are cheap."""
    sv, f = setup(side, mir); ln = lanes(sv); w = weights(assign); r = solve(ln, cells_of(assign, f), sv, w)
    for _ in range(rounds):
        bw = []
        for p, t in zip(r["paths"], r["turn"]):
            z = p[1:-1, 2]; off = (z > P.Z_CROWN + 1) & (np.abs(z - Z_SAD) > 2.6); b = 4 / (t["ang"] + 2) * np.where(off, 4, 1); bw.append(b)
        q = solve(ln, cells_of(assign, f), sv, w, bw)
        if not q: break
        r = q
    return r


def guides(r, tol=1.0):
    return [[(q + 1, float(a)) for q, a in enumerate(t["ang"]) if a > tol] for t in r["turn"]]


def report(r, assign):
    t = np.array([q["total"] for q in r["turn"]]); f = np.array([(k == 1) == bool(fl) for _, fl in assign for k in (0, 1)]); e = lambda m, x: float(np.exp(-m * np.radians(x)).mean())
    return dict(flex=round(float(t[f].mean()), 1), flexmax=round(t[f].max()), ext=round(float(t[~f].mean()), 1), max=round(t.max()), slack=round(r["slack"], 2), bad=round(r["bad"], 2),
                eff=[round(e(m, t[g]), 3) for g in (f, ~f) for m in (.075, .15)])


def search(side, iters, seed=0, start=None, T0=12.0):
    rng = np.random.default_rng(seed); names = [q["name"] for q in setup(side)[0] if q["s"] > 0]; n = len(names)
    if start: cur, mir = [tuple(a) for a in start[0]], dict(start[1])
    else: cur = [(j, int(rng.integers(2))) for j in rng.permutation(SPLIT[side])]; mir = {k: 1 for k in names}
    v0, r0 = evalu(cur, mir, side); top = (v0, r0, cur, mir)
    for it in range(iters):
        nw, nm = list(cur), dict(mir); u = rng.random(); i = rng.integers(n)
        if u < .25: nw[i] = (nw[i][0], 1 - nw[i][1])
        elif u < .4: nm[names[i]] *= -1
        elif u < .5: nm[names[i]] *= -1; nw[i] = (nw[i][0], 1 - nw[i][1])
        else: k = rng.integers(n); nw[i], nw[k] = nw[k], nw[i]
        v, r = evalu(nw, nm, side); T = T0 * (1 - it / iters) ** 2 + .01
        if v < v0 or rng.random() < math.exp(-(v - v0) / T): v0, cur, mir = v, nw, nm
        if v < top[0]: top = (v, r, list(nw), dict(nm))
    return top


def show(r, assign):
    for (j, k), p, t in zip([(a[0], ("ext" if (q == 0) == bool(a[1]) else "flex")) for a in assign for q in (0, 1)], r["paths"], r["turn"]):
        print(f"  {j+'_'+k:22s} {t['total']:4.0f}  comb {t['comb']:.0f}", [(round(p[q + 1, 2]), round(float(p[q + 1, 1]), 1), round(a)) for q, a in enumerate(t["ang"]) if a > .5])


if __name__ == "__main__":
    out = {}; t0 = time.time(); it, seeds = int(sys.argv[1]), int(sys.argv[2])
    for side in "RL":
        b = min((search(side, it, s) for s in range(seeds)), key=lambda q: q[0])
        print(side, round(b[0], 1), report(b[1], b[2]), round(time.time() - t0), flush=True)
        r = sparsify(b[2], b[3], side); g = guides(r); print("  sparse", report(r, b[2]), "guides", sum(map(len, g)), flush=True); show(r, b[2])
        out[side] = dict(assign=b[2], mir=b[3], paths=[p.tolist() for p in r["paths"]], turn=[t["total"] for t in r["turn"]], guides=g, rep=report(r, b[2]))
        (P.HERE / "out" / "route.json").write_text(json.dumps(out, default=float))
