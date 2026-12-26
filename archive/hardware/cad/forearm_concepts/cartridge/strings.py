"""Numbers-only layout tool: 32 bare strands from the spools to the wrist-comb cells, at most two guide pins each.

Wrist frame (mm): origin = wrist centre, +Z to the fingers, -Y palm, +X thumb.
A strand = spool tangent -> lane pin L (only when another spool sits above it) -> exit pin Q (cartridge top)
-> comb cell. L and Q are searched on a grid; every straight piece must clear all spools, cases, wrist modules.
The best joint <-> servo assignment is the Hungarian optimum, then annealed with a strand-strand gap penalty.
"""
from __future__ import annotations
import math, sys
from pathlib import Path
import numpy as np
from scipy.optimize import linear_sum_assignment

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "forearm"))
import layout as FL  # noqa: E402
import params as P  # noqa: E402

CELLS = FL.comb_cells()
JOINTS = FL.JOINTS
CN = list(CELLS)
CI = {n: i for i, n in enumerate(CN)}
Z_COMB = P.WP.Z_COMB - P.WP.COMB_T  # -68: underside of the comb plate
CXYZ = np.array([[*CELLS[n], Z_COMB] for n in CN])
CL = 0.45  # strand centre -> anything it must not touch (0.2 line radius + 0.25)
R = P.SPOOL_R
G = {"hub": P.FLEX_GROOVE_Z, "ten": P.EXT_GROOVE_Z}
SM = P.WP.SERVO_TOP_Z
MODULE = [(14.0, 40.4, -15.0, 15.0, -131.0, -12.0), (25.5 - 17.29, 31.3, -6, 6, SM - 27.5, SM)]
MODULE += [(-b[1], -b[0], *b[2:]) for b in MODULE]
MODULE += [(29.2, 45.0, -27.0, 27.0, -260.0, -124.0), (-45.0, -29.2, -27.0, 27.0, -260.0, -124.0)]  # cartridge side rails
# spool outline (radius by height above the case top)
PROF = [(0.0, 5.8, 9.0), (5.8, 11.7, 8.5), (11.7, 15.1, 10.5), (15.1, 18.4, 8.5), (18.4, 23.5, 8.2)]
W = {j: (1.5 if ("mcp_flex" in j or "cmc_flex" in j) else 0.6 if "abd" in j else 1.0) for j in JOINTS}


def servo(face, x, z, tilt, up=-1, y_top=P.CASE_HALF, level=0):
    """face +1 (back) / -1 (palm); tilt deg: the shaft tip leans toward the wrist; ex = long end of the case."""
    a = math.radians(tilt)
    ez = np.array([0, face * math.cos(a), math.sin(a)])
    v = np.array([0, -face * math.sin(a), math.cos(a)])
    return dict(face=face, o=np.array([x, face * y_top, z]), ez=ez, v=v, ex=v * up, level=level, tilt=tilt)


def rot180(s):
    m = np.array([-1.0, -1.0, 1.0])
    return dict(s, face=-s["face"], o=s["o"] * m, ez=s["ez"] * m, v=s["v"] * m, ex=s["ex"] * m)


def tangent(s, kind, p):
    """Tangent point on the groove toward p (n,3). Hub strand leaves on x = -5*face, tensioner on +5*face
    (the ratchet's sense of rotation, the same for every servo)."""
    c = s["o"] + s["ez"] * G[kind]
    side = -s["face"] if kind == "hub" else s["face"]
    d = p - c
    a, b = d[..., 0], d @ s["v"]
    L = np.hypot(a, b)
    ph = np.arctan2(a, b) + side * np.arccos(np.clip(R / L, -1, 1))
    return c + R * (np.sin(ph)[..., None] * np.array([1.0, 0, 0]) + np.cos(ph)[..., None] * s["v"])


def clearance(A, B, sv, own, n=18):
    """Smallest clearance (mm, radial) of straight pieces A->B (m,3) to every other servo and the wrist modules."""
    t = np.linspace(0, 1, n)[None, :, None]
    X = A[:, None] * (1 - t) + B[:, None] * t
    out = np.full(len(A), 9.0)
    for i, s in enumerate(sv):
        d = X - s["o"]
        h, b, a = d @ s["ez"], d @ s["v"], d[..., 0]
        if i != own:
            rr = np.hypot(a, b)
            for z0, z1, r in PROF:
                q = np.maximum(np.maximum(z0 - h, h - z1), rr - r)
                out = np.minimum(out, q.min(1))
        c = d @ s["ex"]
        q = np.maximum.reduce([np.abs(np.where(abs(s["ex"][0]) > .5, b, a)) - 6, P.HLS_TAB_X[0] - c, c - P.HLS_TAB_X[1], h, -27.5 - h])
        out = np.minimum(out, q.min(1))
    for m in MODULE:
        q = np.maximum.reduce([m[0] - X[..., 0], X[..., 0] - m[1], m[2] - X[..., 1], X[..., 1] - m[3], m[4] - X[..., 2], X[..., 2] - m[5]])
        out = np.minimum(out, q.min(1))
    return out


def ang(u, v):
    return np.degrees(np.arccos(np.clip((u * v).sum(-1), -1, 1)))


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


class Net:
    """All candidate paths of a servo layout: tangent -> [lane pin L] -> exit Q at zq -> [corner pin E] -> comb cell."""

    def __init__(self, sv, zq=-133.0, lane=(9.0, 9.8, 10.6, 11.4), dys=(0.0, -2.5, -5.0), qx=np.arange(-30, 30.1, 1.5),
                 qy=np.arange(14, 31.1, 1.25), ex=(6.0, 8.0, 10.0, 12.0, 13.5, 16.0), ey=(16.4, 18.0, 20.0), ez=(-121.0, -110.0, -99.0)):
        self.sv = sv
        self.starts = [(i, k) for i in range(len(sv)) for k in ("hub", "ten")]
        g = np.stack(np.meshgrid(qx, qy, [zq], indexing="ij"), -1).reshape(-1, 3)
        exs = np.r_[-np.array(ex)[::-1], 0.0, ex]
        e = np.stack(np.meshgrid(exs, ey, ez, indexing="ij"), -1).reshape(-1, 3)
        zv = np.array([0, 0, 1.0])
        nq, nc = len(g), len(CN)
        self.Q, self.E, self.up, self.rest = {}, {}, {}, {}
        for f in (1, -1):
            m = np.array([1, f, 1])
            Q, E = g * m, e * m
            ne = len(E)
            self.Q[f], self.E[f] = Q, E
            A = np.repeat(Q, nc, 0); B = np.tile(CXYZ, (nq, 1))
            ok0 = (clearance(A, B, [], -1) > CL).reshape(nq, nc)
            u0 = unit(B - A).reshape(nq, nc, 3)
            A = np.repeat(E, nc, 0); B = np.tile(CXYZ, (ne, 1))
            okE = (clearance(A, B, [], -1) > CL).reshape(ne, nc)
            uE = unit(B - A).reshape(ne, nc, 3)
            A = np.repeat(Q, ne, 0); B = np.tile(E, (nq, 1))
            okQ = (clearance(A, B, [], -1) > CL).reshape(nq, ne)
            uQ = unit(B - A).reshape(nq, ne, 3)
            up = np.empty((nq, ne + 1, nc, 3), np.float32); up[:, 0] = u0; up[:, 1:] = uQ[:, :, None]
            rest = np.empty((nq, ne + 1, nc), np.float32)
            rest[:, 0] = np.where(ok0, ang(u0, zv), np.inf)
            t = ang(uQ[:, :, None], uE[None]) + ang(uE, zv)[None] + 1.0  # +1: one more pin to print and thread
            rest[:, 1:] = np.where(okQ[:, :, None] & okE[None], t, np.inf)
            self.up[f], self.rest[f] = up, rest
        self.best = {}
        for si, (i, k) in enumerate(self.starts):
            s = sv[i]; f = s["face"]; Q = self.Q[f]
            side = -f if k == "hub" else f
            opts = [(tangent(s, k, Q), None)]
            above = [o for o in sv if o["face"] == f and abs(o["o"][0] - s["o"][0]) < 6 and o["o"][2] > s["o"][2] + 5]
            if above:
                n = min(above, key=lambda o: o["o"][2])
                zl = n["o"][2] + n["ez"][2] * G[k] - 7.0
                for off in lane:
                    for dy in dys:
                        L = np.array([n["o"][0] + side * off, s["o"][1] + f * (abs(s["ez"][1]) * G[k] + dy), zl])
                        opts.append((tangent(s, k, L[None]), L))
            cost = np.full((nq, nc), np.inf); arg = np.zeros((nq, nc, 2), int)
            for oi, (T, L) in enumerate(opts):
                if L is None:
                    ok = clearance(T, Q, sv, i) > CL
                    u0 = unit(Q - T); u1 = u0; t1 = 0
                else:
                    if clearance(T, L[None], sv, i)[0] < CL:
                        continue
                    u0 = np.repeat(unit(L[None] - T), nq, 0)
                    ok = clearance(np.repeat(L[None], nq, 0), Q, sv, -2) > CL
                    u1 = unit(Q - L); t1 = ang(u0, u1)
                qi = np.nonzero(ok)[0]
                if len(qi) == 0:
                    continue
                fl = np.abs(np.degrees(np.arcsin(np.clip(u0 @ s["ez"], -1, 1))))
                c = np.broadcast_to(t1 + 3 * np.maximum(fl - 4.5, 0), (nq,))[qi][:, None, None]
                c = c + ang(u1[qi][:, None, None].astype(np.float32), self.up[f][qi]) + self.rest[f][qi]
                e_ = c.argmin(1); c = c.min(1)
                bt = c < cost[qi]
                cost[qi] = np.where(bt, c, cost[qi])
                arg[qi] = np.where(bt[..., None], np.stack([np.full_like(e_, oi), e_], -1), arg[qi])
            self.best[si] = (cost, arg, opts)

    def path(self, si, cell, q):
        c, arg, opts = self.best[si]
        oi, e = arg[q, cell]
        T, L = opts[oi]
        f = self.sv[self.starts[si][0]]["face"]
        pts = [T[q] if L is None else T[0]] + ([] if L is None else [L]) + [self.Q[f][q]]
        pts += ([] if e == 0 else [self.E[f][e - 1]]) + [CXYZ[cell]]
        return np.array(pts)


def resample(p, zg):
    x = np.interp(zg, p[:, 2], p[:, 0]); y = np.interp(zg, p[:, 2], p[:, 1])
    x = np.where(zg < p[0, 2], 1e3 + p[0, 0] * 50, x)
    return np.stack([x, y], -1)


ZG = np.linspace(-260, Z_COMB - 0.5, 150)


def want_z(zq, want=1.0, want_q=2.5):
    """Wanted centre distance by height: bare strands `want`, steel eyelets in the exit plate `want_q`."""
    return np.where(np.abs(ZG - zq) < 2.5, want_q, want)


def solve(sv, seed=0, iters=2500, want=1.0, net=None, qtop=14, **kw):
    N = net or Net(sv, **kw)
    m, S = len(CN), len(N.starts)
    want = want_z(N.Q[1][0, 2], want)
    # keep the qtop best exits per (start, cell), spread out
    K = {}
    base = np.full((S, m), np.inf)
    for si in range(S):
        c = N.best[si][0]
        for ce in range(m):
            o = np.argsort(c[:, ce])[:120]
            o = o[np.isfinite(c[o, ce])]
            if len(o) == 0: continue
            base[si, ce] = c[o[0], ce]
            pick = np.unique(np.r_[o[:4], o[np.linspace(0, len(o) - 1, qtop).astype(int)]])
            pick = pick[np.argsort(c[pick, ce])]
            K[si, ce] = [(c[q, ce], q, None) for q in pick]
    cache = {}

    def cand(si, ce):
        if (si, ce) not in cache:
            L = [(c, N.path(si, ce, q)) for c, q, _ in K[si, ce]]
            cache[si, ce] = [(c, p, resample(p, ZG)) for c, p in L]
        return cache[si, ce]
    big = 500.0
    b = np.where(np.isfinite(base), base, big)
    C, F = np.zeros((16, 16)), np.zeros((16, 16), int)
    for a, j in enumerate(JOINTS):
        f, e = CI[j + "_flex"], CI[j + "_ext"]
        for s in range(16):
            c = [b[2 * s, f] + .4 * b[2 * s + 1, e], .4 * b[2 * s, e] + b[2 * s + 1, f]]
            F[a, s] = int(np.argmin(c)); C[a, s] = W[j] * min(c)
    ja, sa = linear_sum_assignment(C)
    asg = {JOINTS[a]: [int(s), int(F[a, s])] for a, s in zip(ja, sa)}
    wt = lambda ce: W[CN[ce].rsplit("_", 1)[0]] * (1.0 if CN[ce].endswith("_flex") else .4)

    def cells(asg):
        cc = [0] * S
        for j, (s, fl) in asg.items():
            f, e = CI[j + "_flex"], CI[j + "_ext"]
            cc[2 * s], cc[2 * s + 1] = (e, f) if fl else (f, e)
        return cc

    def evalu(cc, ch, only=None):
        """greedy: re-choose the exit of the strands in `only`, given the others."""
        tot = 0
        for si in (range(S) if only is None else only):
            if (si, cc[si]) not in K: return None
        for _ in range(2):
            for si in (range(S) if only is None else only):
                oth = np.stack([cand(o, cc[o])[ch[o]][2] for o in range(S) if o != si])
                bb = (1e9, 0)
                for q, (c, p, X) in enumerate(cand(si, cc[si])):
                    g = (np.linalg.norm(oth - X[None], axis=2) - want).min(1)
                    v = wt(cc[si]) * c + 80 * np.maximum(-g, 0).sum()
                    if v < bb[0]: bb = (v, q)
                ch[si] = bb[1]
        return ch

    def total(cc, ch):
        X = np.stack([cand(o, cc[o])[ch[o]][2] for o in range(S)])
        D0 = np.linalg.norm(X[:, None] - X[None], axis=3); D = (D0 - want).min(2); D[np.arange(S), np.arange(S)] = 99
        c = sum(wt(cc[o]) * cand(o, cc[o])[ch[o]][0] for o in range(S))
        return c + 80 * np.maximum(-D[np.triu_indices(S, 1)], 0).sum(), D.min()
    rg = np.random.default_rng(seed)
    cc = cells(asg)
    if any((si, cc[si]) not in K for si in range(S)):
        return None
    ch = evalu(cc, [0] * S)
    cur, g = total(cc, ch); best = (cur, g, {k: list(v) for k, v in asg.items()}, cc, list(ch))
    T = 20.0
    for it in range(iters):
        a2 = {k: list(v) for k, v in asg.items()}
        if rg.random() < .35:
            p = JOINTS[rg.integers(16)]; a2[p][1] ^= 1; sl = [a2[p][0]]
        else:
            p, q = [JOINTS[i] for i in rg.choice(16, 2, replace=False)]
            a2[p][0], a2[q][0] = a2[q][0], a2[p][0]
            if rg.random() < .5: a2[p][1] ^= 1
            sl = [a2[p][0], a2[q][0]]
        c2 = cells(a2); only = [2 * s + d for s in sl for d in (0, 1)]
        if sum(b[o, c2[o]] * wt(c2[o]) for o in range(S)) > cur + 60: continue
        h2 = list(ch)
        for o in only: h2[o] = 0
        h2 = evalu(c2, h2, only)
        if h2 is None: continue
        c, g = total(c2, h2)
        if c < cur or rg.random() < math.exp((cur - c) / T):
            asg, cur, cc, ch = a2, c, c2, h2
            if c < best[0]: best = (c, g, a2, c2, list(h2))
        T = max(.5, T * .998)
    _, _, asg, cc, ch = best
    ch = evalu(cc, list(ch)); tot, g = total(cc, ch)
    out = []
    for si in range(S):
        c, p, _ = cand(si, cc[si])[ch[si]]
        i, k = N.starts[si]
        u = unit(np.diff(p, axis=0)); uu = np.vstack([u, [0, 0, 1.0]])
        turns = ang(uu[1:], uu[:-1])
        out.append(dict(servo=i, kind=k, name=CN[cc[si]], path=p, turns=turns, turn=float(turns.sum()),
                        fleet=float(np.degrees(np.arcsin(u[0] @ sv[i]["ez"])))))
    return dict(strands=out, asg=asg, gap=float(g), cost=float(tot), net=N)


def report(r, tag=""):
    if r is None:
        print(tag, ": no solution"); return
    s = r["strands"]
    tt = np.array([a["turn"] for a in s]); nm = [a["name"] for a in s]
    fx = np.array([n.endswith("_flex") for n in nm]); kn = np.array(["mcp_flex_flex" in n or "cmc_flex_flex" in n for n in nm])
    e = lambda mu, t=tt: np.exp(-mu * np.radians(t))
    print(f"{tag}: turn mean {tt.mean():.1f} max {tt.max():.1f} | flexors {tt[fx].mean():.1f} knuckle {tt[kn].mean():.1f} max {tt[kn].max():.1f}"
          f" | eff .15 mean {e(.15).mean():.3f} min {e(.15).min():.3f} knuckle {e(.15, tt[kn]).mean():.3f} .075 {e(.075).mean():.3f}/{e(.075).min():.3f}"
          f" | fleet max {max(abs(a['fleet']) for a in s):.1f} | gap {r['gap']:.2f} cost {r['cost']:.0f}", flush=True)


def inline(cols=(-18.75, 6.25), z0=-142.0, pitch=28.0, tilt=(12, 9, 7, 6), y=P.CASE_HALF, dy=(0, 0, 0, 0)):
    """Two identical cartridges: the back one (face +1), and the same turned 180 deg about Z (palm side)."""
    back = [servo(+1, x, z0 - pitch * k, tilt[k], y_top=y + dy[k], level=k) for k in range(4) for x in cols]
    return back + [rot180(s) for s in back]


def refine(r, sv, zq, iters=350, seed=0):
    """Move every pin freely (x, y; L and E also z) while the turn drops and nothing is hit."""
    rg = np.random.default_rng(seed)
    S = r["strands"]; want = want_z(zq)
    Xs = np.stack([resample(a["path"], ZG) for a in S])

    def score(a, p, k):
        i = a["servo"]
        c = np.r_[clearance(p[:1], p[1:2], sv, i), clearance(p[1:-1], p[2:], sv, -2),
                  clearance(p[1:-1], p[1:-1] + 0.01, [], -1) - 0.9]  # an eyelet needs 0.9 more: its tube and a wall
        u = unit(np.diff(p, axis=0)); uu = np.vstack([u, [0, 0, 1.0]]); t = ang(uu[1:], uu[:-1])
        fl = float(np.degrees(np.arcsin(u[0] @ sv[i]["ez"])))
        X = resample(p, ZG); g = (np.linalg.norm(np.delete(Xs, k, 0) - X[None], axis=2) - want).min(1)
        w = W[a["name"].rsplit("_", 1)[0]] * (1.0 if a["name"].endswith("_flex") else .4)
        v = w * (t.sum() + 3 * max(abs(fl) - 4.5, 0)) + 80 * np.maximum(-g, 0).sum() + 60 * np.maximum(CL - c, 0).sum()
        return v, t, fl, X, g.min(), c.min()
    for sweep in range(3):
        for k, a in enumerate(S):
            p = a["path"].copy(); b = score(a, p, k)
            for it in range(iters // 3):
                q = p.copy(); j = rg.integers(1, len(p) - 1)
                st = np.array([1, 1, 0.0 if abs(q[j, 2] - zq) < 1e-6 else 1.0]) * rg.choice([.2, .6, 1.8])
                q[j] += rg.normal(size=3) * st
                q[0] = tangent(sv[a["servo"]], a["kind"], q[1][None])[0]
                if not np.all(np.diff(q[:, 2]) > 3): continue
                n = score(a, q, k)
                if n[0] < b[0]: p, b = q, n
            a.update(path=p, turns=b[1], turn=float(b[1].sum()), fleet=b[2], clear=float(b[5])); Xs[k] = b[3]
    r["gap"] = float(min(score(a, a["path"], k)[4] for k, a in enumerate(S)))
    r["clear"] = min(a["clear"] for a in S); r["cost"] = float(sum(score(a, a["path"], k)[0] for k, a in enumerate(S)))
    return r
