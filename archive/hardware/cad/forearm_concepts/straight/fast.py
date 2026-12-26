"""Compiled search for solve2's problem (all limits inside a layer are 2D). Judge = solve.clear (3D, independent).
python fast.py P|N SEED SECONDS -> study/col_<face>_<seed>.json"""
import json, math, sys, time
import numpy as np
from numba import njit
FACE, SEED, SECS = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
sys.argv = ["solve2", FACE, str(SEED), "0", "0"]
_a = sys.argv; import os; sys.argv = ["x", str(SEED), "1", os.environ.get("ZX", "12")]
import solve as S
from slayout import P, ZC, STR, R_DRUM, US
H = ZC - S.ze; ROW = np.zeros(16); ze = float(S.ze); zs = np.array(S.zs, float); LAT = float(os.environ.get("LAT", "0.003"))  # allowed step of the direction along the rod (0 = the strand stays put on a smooth rod)
import slayout as Y
CC = Y.comb(); T = np.zeros(16)
for j, o in json.load(open("columns.json"))["joints"].items():
    if o["face"] == "PN".index(FACE):
        for k in range(2):
            i = o["slot"] * 2 + k; T[i] = S.SG[i] * o["target"][k]; ROW[i] = (1 if FACE == "P" else -1) * CC[j + ("_flex", "_ext")[k ^ o["flip"]]][1]
SX = (ROW - S.X) / H  # inward slope above the rod
ID, NEED, S0 = S.ID.copy(), S.NEED.astype(float), S.S0.astype(float)
SG, ZJ, RID = S.SG.astype(float), S.ZJ.astype(float), S.RID.astype(float)
CUP, FL = float(P.CUP_R), float(P.FLANGE_R)


@njit(cache=True)
def tan2(ax, az, r0, s0, bx, bz, r1):
    dx, dz = bx - ax, bz - az; L = math.hypot(dx, dz) + 1e-9; ux, uz = dx / L, dz / L
    k = min(0.999, max(-0.999, (r1 - s0 * r0) / L)); c = math.sqrt(1 - k * k)
    mx, mz = k * ux + c * uz, k * uz - c * ux
    return ax - s0 * r0 * mx, az - s0 * r0 * mz, bx - r1 * mx, bz - r1 * mz


@njit(cache=True)
def pseg(px, pz, ax, az, bx, bz):
    dx, dz = bx - ax, bz - az; t = ((px - ax) * dx + (pz - az) * dz) / (dx * dx + dz * dz + 1e-12)
    t = min(1.0, max(0.0, t)); return math.hypot(ax + t * dx - px, az + t * dz - pz)


@njit(cache=True)
def sseg(a, b):
    def cr(ox, oz, px, pz, qx, qz): return (px - ox) * (qz - oz) - (pz - oz) * (qx - ox)
    c1 = cr(a[0], a[1], a[2], a[3], b[0], b[1]) * cr(a[0], a[1], a[2], a[3], b[2], b[3])
    c2 = cr(b[0], b[1], b[2], b[3], a[0], a[1]) * cr(b[0], b[1], b[2], b[3], a[2], a[3])
    d = min(pseg(a[0], a[1], b[0], b[1], b[2], b[3]), pseg(a[2], a[3], b[0], b[1], b[2], b[3]),
            pseg(b[0], b[1], a[0], a[1], a[2], a[3]), pseg(b[2], b[3], a[0], a[1], a[2], a[3]))
    if c1 < 0 and c2 < 0:  # crossed: deeper = worse, so the search can pull them apart
        return -d
    return d


@njit(cache=True)
def h(d):
    return d * d + 0.3 * d if d > 0 else 0.0


@njit(cache=True)
def cost(v, SG, ZJ, RID, T, zs, ze, H, CUP, FL, STR, RD, US, LAT, ID, NEED, S0, SX, M):
    seg = np.zeros((16, 2, 4)); pen = 0.0; tot = 0.0; c = np.zeros((16, 2))
    for i in range(16):
        s0 = S0[i]
        px, pz, qx, qz = tan2(US, ZJ[i], RD, s0, v[i, 0], v[i, 1], RID[i])
        wx, wz, _, _ = tan2(v[i, 0], v[i, 1], RID[i], 1.0, v[i, 2], ze, 0.0)
        a1 = math.degrees(math.atan2(-(qx - px), qz - pz)); a2 = math.degrees(math.atan2(-(v[i, 2] - wx), ze - wz))
        t = abs(a1 - a2); tot += t + 0.004 * t * t
        g = SG[i]; c[i, 0] = g * v[i, 0]; c[i, 1] = v[i, 1]
        seg[i, 0, 0], seg[i, 0, 1], seg[i, 0, 2], seg[i, 0, 3] = g * px, pz, g * qx, qz
        seg[i, 1, 0], seg[i, 1, 1], seg[i, 1, 2], seg[i, 1, 3] = g * wx, wz, g * v[i, 2], ze
        B = i % 2 == 1; I = ID[i]
        pen += h(1.0 + M - (qz - pz)) + h(6.0 + M - (ze - v[i, 1])) + h(M - 0.5 - (a1 - a2))
        pen += h(abs(v[i, 2]) - 10.3 + M) + h(abs(v[i, 0]) - 7.6 + M)
        s1 = (v[i, 2] - wx) / (ze - wz + 1e-9); s2 = (T[i] - v[i, 2]) / H
        pen += h(100 * (abs(s1 / math.sqrt(1 + s1 * s1) - s2 / math.sqrt(1 + s2 * s2 + SX[i] ** 2)) - LAT))
        lim = (CUP if B else FL) + STR + 0.4; ro = 3.5 if I else 1.5; j = i // 2
        for k in range(8):
            sy = US if k % 2 == 0 else -US
            pen += h(CUP + 0.5 + ro + M - math.hypot(c[i, 0] - sy, c[i, 1] - zs[k]))
            if k != j: pen += h(lim + M - pseg(sy, zs[k], seg[i, 0, 0], seg[i, 0, 1], seg[i, 0, 2], seg[i, 0, 3]))
            pen += h((lim if k != j else CUP + STR + 0.3) + M - pseg(sy, zs[k], seg[i, 1, 0], seg[i, 1, 1], seg[i, 1, 2], seg[i, 1, 3]))
    for i in range(16):
        for k in range(16):
            if k > i:
                need = NEED[i, k]
                pen += h(need + M - math.hypot(c[i, 0] - c[k, 0], c[i, 1] - c[k, 1]))
                if i % 2 == k % 2:
                    for a in range(2):
                        for b in range(2): pen += h(0.6 + 2 * STR + M - sseg(seg[i, a], seg[k, b]))
            if k != i and not (i % 2 == 1 and k % 2 == 0):  # A pins end under the B layer
                need = STR + 0.4 + ((3.6 if i % 2 == k % 2 else 2.0) if ID[k] else 1.5)
                for a in range(2): pen += h(need + M - pseg(c[k, 0], c[k, 1], seg[i, a, 0], seg[i, a, 1], seg[i, a, 2], seg[i, a, 3]))
    return tot, pen


@njit(cache=True)
def anneal(v, n, seed, T0, W0, W1, s1, SG, ZJ, RID, T, zs, ze, H, CUP, FL, STR, RD, US, LAT, ID, NEED, S0, SX):
    np.random.seed(seed); a = (SG, ZJ, RID, T, zs, ze, H, CUP, FL, STR, RD, US, LAT, ID, NEED, S0, SX, 0.01)
    t, p = cost(v, *a); b = v.copy(); be = 1e18
    for it in range(n):
        f = it / n; W = W0 * (W1 / W0) ** f; Tm = T0 * (1 - f) ** 2 + 0.02; s = s1 * (1 - f) ** 1.5 + 0.02
        i = np.random.randint(16); o0, o1, o2 = v[i, 0], v[i, 1], v[i, 2]
        r = np.random.random()
        if r < .45: k = np.random.randint(3); v[i, k] += np.random.normal() * s * (2.5 if k == 1 else 1)
        elif r < .97: v[i, 0] += np.random.normal() * s * .6; v[i, 1] += np.random.normal() * s * 1.8; v[i, 2] += np.random.normal() * s * .5
        else: v[i, 0] = np.random.uniform(-7.5, 7.5); v[i, 1] = np.random.uniform(ZJ[i] + 2, min(ze - 4, ZJ[i] + 60))
        t2, p2 = cost(v, *a)
        if t2 + W * p2 < t + W * p or np.random.random() < math.exp((t + W * p - t2 - W * p2) / Tm): t, p = t2, p2
        else: v[i, 0], v[i, 1], v[i, 2] = o0, o1, o2
        if f > .6 and t + W1 * p < be: be = t + W1 * p; b = v.copy()
    return b


A = (SG, ZJ, RID, T, zs, ze, float(H), CUP, FL, float(STR), float(R_DRUM), float(US), LAT, ID, NEED, S0, SX)
rng = np.random.default_rng(SEED); t0 = time.time(); best = None; runs = 0; N = 400_000; log = []
while time.time() - t0 < SECS:
    v = np.zeros((16, 3))
    for i in range(16): v[i] = [np.clip(0.55 * T[i] + RID[i], -7, 7.4), min(ZJ[i] + (24 if ID[i] else 40), ze - 7), 0.85 * T[i]]
    v += rng.normal(0, 1.0, v.shape); v = anneal(v, N, int(rng.integers(1 << 30)), 150.0, 20.0, 3000.0, 4.0, *A)
    t, p = cost(v, *A, 0.0); runs += 1; log.append((round(t + 3000 * p, 1), round(p, 4)))
    if best is None or t + 3000 * p < best[0]: best = (t + 3000 * p, v.copy(), t, p)
_, v, t, p = best
turn, g, aux = S.clear(v); g.pop("exit")
B = S.ID
print(FACE, SEED, "runs", runs, "turn mean/max", turn.mean().round(1), turn.max().round(1), "pins", turn[~B].mean().round(1), "bearings", turn[B].mean().round(1), "penalty", round(p, 5), "| best runs", sorted(log)[:4])
print("  3D judge, margins:", {k: round(float(np.nanmin(a - l)), 2) for k, (a, l) in g.items()})
q = S.to3
if p > 1e-3:
    A0 = np.vstack([q(aux[0]), q(aux[2])]); A1 = np.vstack([q(aux[1]), q(np.c_[v[:, 2], np.full(16, ze)])]); D = Y.seg_seg(A0[:, None], A1[:, None], A0[None], A1[None]) - .5
    bad = [(f"{S.J[i % 16]}{'AB'[i % 2]}", f"{S.J[k % 16]}{'AB'[k % 2]}", round(float(D[i, k]), 2)) for i in range(32) for k in range(i + 1, 32) if i % 16 != k % 16 and D[i, k] < .55]
    print("  tight:", bad)
json.dump(dict(face=FACE, seed=SEED, cost=t, pen=p, v=v.tolist(), turn=turn.tolist()), open(f"study/col_{FACE}_{SEED}.json", "w"))
