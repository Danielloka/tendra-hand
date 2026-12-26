"""Places every idler (B strands), pin (A strands) and exit point of a face freely (annealing). All clearances are
penalties that must reach zero. -> face.json      python solve.py SEED SECONDS [ZEXIT]"""
import json, math, sys, time
import numpy as np
import slayout as Y
from slayout import P, STR, R_DRUM, US, seg_seg

seed, secs = int(sys.argv[1]), float(sys.argv[2])
zx = float(sys.argv[3]) if len(sys.argv) > 3 else 9.0
c = dict(Y.CFG, zexit=zx)
zs, top = Y.heights(c)
ze = top + zx
J = np.repeat(np.arange(8), 2); SIDE = np.tile([0, 1], 8)  # 0 = A, 1 = B
SG = np.where(J % 2 == 0, 1.0, -1.0)
ZJ = np.array(zs)[J]
X = np.where(SIDE == 0, P.G["A"], P.G["B"])
# ratchet sense (all spools are turned copies): A leaves every drum on its +y side, B on -y. So in the +y column A is the
# outer strand, in the -y column B. The outer strand turns more: it gets the bearing, the inner one a plain pin.
ID = (SIDE == 0) == (J % 2 == 0)
RID = np.where(ID, Y.R_ID, Y.R_PIN)
S0 = np.where(ID, -1.0, 1.0)
IU = np.triu_indices(32, 1)
_ra = np.where(SIDE == 0, np.where(ID, 3.6, 2.5), np.where(ID, 2.0, 1.5))  # what each one is in the A plane (pins: cap)
_rb = np.where(SIDE == 1, np.where(ID, 3.6, 1.5), -9.0)  # ... in the B plane (A dowels end below it)
NEED = np.maximum(4.2, np.maximum(_ra[:, None] + _ra[None], _rb[:, None] + _rb[None]) + 0.4)
OWN = np.r_[np.arange(16), np.arange(16)]
KEEP = OWN[IU[0]] != OWN[IU[1]]
rng = np.random.default_rng(seed)


def tan2(c0, r0, s0, c1, r1, s1):
    d = c1 - c0; L = np.linalg.norm(d, axis=1, keepdims=True); u = d / L
    n = np.c_[u[:, 1], -u[:, 0]]
    k = ((s1 * r1 - s0 * r0)[:, None] / L).clip(-0.999, 0.999)
    m = k * u + np.sqrt(1 - k * k) * n
    return c0 - (s0 * r0)[:, None] * m, c1 - (s1 * r1)[:, None] * m


def paths(v):
    """v (16, 3): idler centre (toward its own column = +), height, exit y. Own-column coordinates."""
    cs = np.c_[np.full(16, US), ZJ]
    p, q = tan2(cs, np.full(16, R_DRUM), S0, v[:, :2], RID, np.ones(16))
    w, _ = tan2(v[:, :2], RID, np.ones(16), np.c_[v[:, 2], np.full(16, ze)], np.zeros(16), np.ones(16))
    return p, q, w


def to3(a):
    return np.c_[X, SG * a[:, 0], a[:, 1]]


def clear(v):
    p, q, w = paths(v)
    d1, d2 = q - p, np.c_[v[:, 2], np.full(16, ze)] - w
    a1, a2 = np.degrees(np.arctan2(-d1[:, 0], d1[:, 1])), np.degrees(np.arctan2(-d2[:, 0], d2[:, 1]))
    turn = np.abs(a1 - a2)
    e3 = to3(np.c_[v[:, 2], np.full(16, ze)])
    A0, A1 = np.vstack([to3(p), to3(w)]), np.vstack([to3(q), e3])
    g = {}
    D = seg_seg(A0[IU[0]], A1[IU[0]], A0[IU[1]], A1[IU[1]]) - 2 * STR
    g["strand-strand"] = (D[KEEP], 0.6)
    c3 = to3(v[:, :2])
    lo, hi = c3.copy(), c3.copy()
    lo[:, 0] = 20.0; hi[:, 0] = X + 1.6
    Dd = seg_seg(A0[:, None], A1[:, None], lo[None], hi[None]) - np.where((SIDE == 1) & ID, 2.0, 1.5)[None] - STR  # B: brass tube 4 x 3 round the dowel
    g["strand-dowel"] = (Dd[OWN[:, None] != np.arange(16)[None]], 0.4)
    B = ID
    lo2, hi2 = c3[B].copy(), c3[B].copy(); lo2[:, 0] -= 1.4; hi2[:, 0] += 1.4
    Dr = seg_seg(A0[:, None], A1[:, None], lo2[None], hi2[None]) - 3.6 - STR  # flange of an MF63ZZ
    g["strand-idler"] = (Dr[OWN[:, None] != np.where(B)[0][None]], 0.4)
    # dowels from the wall: any two need 1.2 of plastic between them; idlers must not touch other dowels that reach them
    yz = c3[:, 1:]
    Q = np.linalg.norm(yz[:, None] - yz[None], axis=2)
    i, k = np.triu_indices(16, 1)
    need = NEED[i, k]
    g["dowel-dowel"] = (Q[i, k] - need, 0.0)
    # spools: strands miss the other spools; nothing (idler, dowel) in any spool's pull-off path
    sp = np.array([[US if j % 2 == 0 else -US, z] for j, z in enumerate(zs)])
    s2 = lambda a: a[:, 1:]  # noqa: E731
    for nm, b0_, b1_ in (("s1", to3(p), to3(q)), ("s2", to3(w), e3)):
        a, b = s2(b0_), s2(b1_); d = b - a
        t = (((sp[None] - a[:, None]) * d[:, None]).sum(-1) / (d * d).sum(-1)[:, None]).clip(0, 1)
        dist = np.linalg.norm(a[:, None] + t[..., None] * d[:, None] - sp[None], axis=2)
        own = np.arange(8)[None] == J[:, None]
        lim = np.where(SIDE == 0, P.FLANGE_R + STR + 0.4, P.CUP_R + STR + 0.4)[:, None]
        m = dist - lim
        g["strand-spool " + nm] = (m[~own], 0.0)
        if nm == "s2":
            g["strand-own"] = ((dist - (P.CUP_R + STR + 0.3))[own], 0.0)
    r_out = np.where(B, 3.5, 1.5)
    g["idler-pulloff"] = ((np.linalg.norm(yz[:, None] - sp[None], axis=2) - P.CUP_R - 0.5 - r_out[:, None]).ravel(), 0.0)
    g["order"] = (np.r_[q[:, 1] - p[:, 1] - 1.0, ze - 6.0 - v[:, 1], a1 - a2 + 0.5], 0.0)
    g["exit"] = (np.r_[9.5 - np.abs(v[:, 2]), 7.6 - v[:, 0]], 0.0)  # rods' lugs, dowel rib between the horns
    return turn, g, (p, q, w, a1, a2)


def cost(v):
    turn, g, _ = clear(v)
    pen = sum(float((np.maximum(0, lim - np.nan_to_num(x, nan=-9)) ** 2).sum() + 0.3 * np.maximum(0, lim - np.nan_to_num(x, nan=-9)).sum()) for x, lim in g.values())
    return turn.sum() + 0.004 * (turn ** 2).sum() + 1.5 * np.abs(v[:, 2]).sum() + 60 * pen, pen


def start():
    from pathlib import Path
    if seed >= 10 and Path("face_3.json").exists():
        return np.array(json.load(open("face_3.json"))["v"])
    v = np.zeros((16, 3))
    for i in range(16):
        k = J[i] // 2
        v[i] = [k * 1.5 + 0.8 + RID[i], min(ZJ[i] + (24 if SIDE[i] else 40), ze - 6), k * 1.5 + 0.8]
    return v


if __name__ == "__main__":
    t0 = time.time(); best = None; n = 0
    RUN = max(secs / 2, 25)
    while time.time() - t0 < secs:
        t1 = time.time(); v = start() + rng.normal(0, 0.8, (16, 3)); e, pn = cost(v)
        while (f := (time.time() - t1) / RUN) < 1 and time.time() - t0 < secs:
            T = (60 if seed < 10 else 15) * (1 - f) ** 3 + 0.05
            w = v.copy(); i = rng.integers(16); s = 0.15 + 3 * (1 - f)
            if rng.random() < 0.15:
                k = (i + 2 * rng.integers(1, 8)) % 16
                w[[i, k], 2] = w[[k, i], 2]
            else:
                w[i, rng.integers(3)] += rng.normal(0, s)
                if rng.random() < 0.4: w[i] += rng.normal(0, s, 3) * [0.6, 1.5, 0.6]
            e2, p2 = cost(w); n += 1
            if e2 < e or rng.random() < math.exp((e - e2) / T):
                v, e, pn = w, e2, p2
                if best is None or e < best[0]: best = (e, v.copy(), pn)
    e, v, pn = best
    turn, g, (p, q, w, a1, a2) = clear(v)
    print("seed", seed, "zexit", zx, "moves", n, "cost", round(e, 1), "penalty", round(pn, 4), "turn mean", turn.mean().round(1),
          "A", turn[SIDE == 0].mean().round(1), "B", turn[SIDE == 1].mean().round(1), "max", turn.max().round(1), "exit max", np.abs(v[:, 2]).max().round(1))
    print({k: round(float(np.nanmin(x) - 0), 2) for k, (x, _) in g.items()})
    json.dump(dict(cost=e, pen=pn, zexit=zx, v=v.tolist(), turn=turn.tolist()), open(f"face_{seed}.json", "w"))
