"""Tube paths of one layer of one face, up the lane between the two spool columns.  python solve.py P|N A|B SEED SECS
A path is a polyline drum -> C (into the lane) -> T (dives in to the wrist) -> K (upright at the comb), rounded with R.
The tube starts at the stop, as soon as it is outside every spool's pull-off cylinder."""
import json, math, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; ST = HERE.parent / "straight"
sys.path.insert(0, str(HERE.parents[1] / "forearm_outside"))
import params as P
import numba as nb
R_PULL = P.CUP_R + .2; DR = P.SPOOL_R + .2; US = P.SHAFT_Y; G = P.G
ZTOP = P.WP.MODULE_CUT[4] + 1.0; ZS = np.array([ZTOP - 10.5 - (7 - j) * 12.5 for j in range(8)])
COL = np.array([US if j % 2 == 0 else -US for j in range(8)])
TUBE = 2.1; WALL = .6; RMIN, RMAX = 12.0, 25.0; ZCOMB = -68.0; SHOULDER = 1.5
BENDW = 2.1  # at a sideways bend: tube centre to the spool's pull-off cylinder, so a 0.95 wall fits for the tube to press on
STRAIGHT = 5.5  # straight tube from the stop: the length of the hole that grips it
RT = json.loads((ST / "routes.json").read_text())


def own(w, F): return np.array([w[1], -w[0], w[2]]) if F == "P" else np.array([-w[1], w[0], w[2]])


def items(F, lay):
    d = sorted((v["slot"], n, own(v["pts"][-1], F)) for n, v in RT.items() if v["face"] == F and v["layer"] == lay)
    return [q[1] for q in d], np.array([q[2] for q in d])


@nb.njit(cache=True, fastmath=True)
def geom(v, X, lay, cell, ZS, COL, zt0, pts, info, bare):
    """v (8,3): C.y, C.z, T.y. Fills pts (8,N,2) in-plane tube samples; info (8,6): bends C, T, K, R, stop dist, penalty."""
    N = pts.shape[1]; pen = 0.0; th_ = np.zeros(8)
    for j in range(8):
        sg = 1.0 if COL[j] > 0 else -1.0; cy, cz, ty, up = v[j]
        pen += 5 * max(0.0, -up) + 5 * max(0.0, up - 14.0); zt = zt0 + (min(14.0, max(0.0, up)) if j >= 6 else 0.0)
        pen += 5 * max(0.0, abs(cy) - 19.0) + 5 * max(0.0, cz - zt + 1.5) + 5 * max(0.0, ZS[j] + 3 - cz)
        cy = min(19.0, max(-19.0, cy)); cz = min(zt - 1.0, max(ZS[j] + 3, cz))
        # drum tangent: strand A on +y of its drum, B on -y (fixed by the ratchet), seen in the face's own frame
        s = 1.0 if lay == 0 else -1.0
        dy, dz = cy - COL[j], cz - ZS[j]; L2 = dy * dy + dz * dz; L = math.sqrt(L2)
        if L < 8.0 or dz <= 1.0: pen += 50.0 + 10 * max(0.0, 8 - L); L = max(L, 8.0); 
        b = math.acos(5.2 / L); a = math.atan2(dz, dy) - s * b
        py, pz = COL[j] + 5.2 * math.cos(a), ZS[j] + 5.2 * math.sin(a)
        ly, lz = cy - py, cz - pz; l = math.sqrt(ly * ly + lz * lz); uy, uz = ly / l, lz / l
        wy, wz = ty - cy, zt - cz; w = math.sqrt(wy * wy + wz * wz); wy /= w; wz /= w
        c = min(1.0, max(-1.0, uy * wy + uz * wz)); th = math.acos(c)
        k = -68.0 - 4.0; gx, gy, gz = cell[j, 0] - X, cell[j, 1] - ty, k - zt; g = math.sqrt(gx * gx + gy * gy + gz * gz)
        t2 = math.acos((gy * wy + gz * wz) / g); t3 = math.acos(gz / g)
        s0 = 0.0  # stop: first point clear of all pull-off cylinders for good
        for q in range(41):
            d = l * q / 40; y, z = py + uy * d, pz + uz * d; ok = True
            for m in range(8):
                r = math.hypot(y - COL[m], z - ZS[m])
                if r < 10.7 + 1.65: ok = False
                if m != j:
                    lim = (10.5 if lay == 1 else 8.5) + .25 + .4
                    if r < lim: pen += (lim - r) * 3
            if not ok: s0 = d + l / 40
        room = l - s0 - 1.5 - STRAIGHT; tt = 15.0 * math.tan(t2 / 2)
        tn = math.tan(th / 2) + 1e-6; R = min(25.0, room / tn, (w - tt) / tn)
        if R < 12.0: pen += (12.0 - R) * 2 + 1; 
        if room < 0: pen += -room * 3
        R = max(R, 1.0); tl = R * tn
        info[j, 0], info[j, 1], info[j, 2], info[j, 3], info[j, 4] = th, t2, t3, R, s0; th_[j] = th
        # samples: stop -> arc -> T
        ay, az = cy - uy * tl, cz - uz * tl; n1, n2 = 5, 9
        s1 = min(s0 + 1.5, l); ff = (X - 16.5) / (X - cell[j, 0]); pen += 3 * max(0.0, abs(ty + ff * (cell[j, 1] - ty)) - 12.2) + 3 * max(0.0, abs(ty) - 16.0)
        bare[j, 0], bare[j, 1], bare[j, 2], bare[j, 3], bare[j, 4], bare[j, 5] = py, pz, py + uy * s1, pz + uz * s1, py + uy * (s1 + 6), pz + uz * (s1 + 6)
        for q in range(n1): f = q / n1; pts[j, q, 0] = py + uy * s1 + (ay - py - uy * s1) * f; pts[j, q, 1] = pz + uz * s1 + (az - pz - uz * s1) * f
        for q in range(n2):
            f = q / n2; e = (1 - f); pts[j, n1 + q, 0] = e * e * ay + 2 * f * e * cy + f * f * (cy + wy * tl); pts[j, n1 + q, 1] = e * e * az + 2 * f * e * cz + f * f * (cz + wz * tl)
        n3 = N - n1 - n2
        for q in range(n3): f = q / (n3 - 1); pts[j, n1 + n2 + q, 0] = cy + wy * tl + (ty - cy - wy * tl) * f; pts[j, n1 + n2 + q, 1] = cz + wz * tl + (zt - cz - wz * tl) * f
        for q in range(N):
            for m in range(8):
                r = math.hypot(pts[j, q, 0] - COL[m], pts[j, q, 1] - ZS[m]); lim = 10.7 + (BENDW if n1 - 1 < q <= n1 + n2 and th_[j] > .08 else 1.6 if q >= n1 else 1.65)
                if r < lim: pen += (lim - r) * 1.5
    for j in range(8):
        for m in range(j + 1, 8):
            best = 1e9
            if min(pts[j, :, 0].max(), pts[m, :, 0].max()) + 2.2 < max(pts[j, :, 0].min(), pts[m, :, 0].min()): continue
            for q in range(N):
                for r in range(N - 1):
                    for (a_, b_) in ((j, m), (m, j)):
                        y, z = pts[a_, q]; y0, z0 = pts[b_, r]; y1, z1 = pts[b_, r + 1]; ey, ez = y1 - y0, z1 - z0; ee = ey * ey + ez * ez + 1e-12
                        t = min(1.0, max(0.0, ((y - y0) * ey + (z - z0) * ez) / ee)); dd = (y - y0 - t * ey) ** 2 + (z - z0 - t * ez) ** 2
                        if dd < best: best = dd
            best = math.sqrt(best)
            if best < 2.1: pen += (2.1 - best) * 6 + .3
    for j in range(8):
        for m in range(8):
            if m == j: continue
            by0, by1 = min(bare[j, 0], bare[j, 4]) - 2.8, max(bare[j, 0], bare[j, 4]) + 2.8; bz0, bz1 = min(bare[j, 1], bare[j, 5]) - 2.8, max(bare[j, 1], bare[j, 5]) + 2.8
            if (pts[m, :, 0].min() > by1 or pts[m, :, 0].max() < by0 or pts[m, 0, 1] > bz1) and (min(bare[m, 0], bare[m, 2]) > by1 or max(bare[m, 0], bare[m, 2]) < by0 or bare[m, 1] > bz1 or bare[m, 3] < bz0): continue
            for q in range(13):
                f = q / 12; y, z = bare[j, 0] + (bare[j, 2] - bare[j, 0]) * f, bare[j, 1] + (bare[j, 3] - bare[j, 1]) * f; d1 = 1e9
                yb, zb = bare[j, 2] + (bare[j, 4] - bare[j, 2]) * f - (bare[j, 2] - bare[j, 0]) * 0, bare[j, 3] + (bare[j, 5] - bare[j, 3]) * f; d2 = 1e9
                for r in range(N):
                    d1 = min(d1, (pts[m, r, 0] - y) ** 2 + (pts[m, r, 1] - z) ** 2); d2 = min(d2, (pts[m, r, 0] - yb) ** 2 + (pts[m, r, 1] - zb) ** 2)
                d1 = math.sqrt(d1); d2 = math.sqrt(d2)
                if d1 < 1.65: pen += (1.65 - d1) * 2 + .05
                if d2 < 2.8: pen += (2.8 - d2) * 1.0 + .02
                g_y, g_z = bare[m, 2] - bare[m, 0], bare[m, 3] - bare[m, 1]; t = ((y - bare[m, 0]) * g_y + (z - bare[m, 1]) * g_z) / (g_y * g_y + g_z * g_z); t = min(1.0, max(0.0, t))
                d3 = math.hypot(y - bare[m, 0] - t * g_y, z - bare[m, 1] - t * g_z)
                if d3 < 1.0: pen += (1.0 - d3) * 2 + .05
    return pen


@nb.njit(cache=True, fastmath=True)
def anneal(v, X, lay, cell, ZS, COL, zt, w8, n, seed):
    np.random.seed(seed); pts = np.zeros((8, 28, 2)); info = np.zeros((8, 5)); bare = np.zeros((8, 6)); best = v.copy(); be = 1e18; e = 1e18; bp = 0.0
    for it in range(n):
        f = it / n; T = 1.5 * (1 - f) ** 2 + .002; K = 1 + 12 * f; nv = v.copy(); j = np.random.randint(8); st = 3.0 * (1 - f) + .05
        for d in range(4):
            if np.random.random() < .6: nv[j, d] += np.random.normal() * st
        pen = geom(nv, X, lay, cell, ZS, COL, zt, pts, info, bare); c = 0.0
        for m in range(8): c += w8[m] * (info[m, 0] + info[m, 1] + info[m, 2])
        c += K * pen
        if c < e or np.random.random() < math.exp(-(c - e) / T): v = nv; e = c
        else: continue
        if f > .6 and c - K * pen + 13 * pen < be: be = c - K * pen + 13 * pen; best = nv.copy(); bp = pen
    return best, be, bp


if __name__ == "__main__":
    F, lay, seed, secs = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]); zt = float(sys.argv[5]) if len(sys.argv) > 5 else -125.0
    nm, cell = items(F, lay); L = "AB".index(lay); X = G[lay]
    w8 = np.array([2.0 if n.endswith("_flex") else 1.0 for n in nm])
    rng = np.random.default_rng(seed); t0 = time.time(); best = None; k = 0
    lane = np.zeros(8); order = np.argsort(cell[:, 1]); lane[order] = (np.arange(8) - 3.5) * 2.12
    while time.time() - t0 < secs:
        lane[6], lane[7] = 11.0, -11.0
        v = np.c_[lane, np.minimum(ZS + 14, zt - 3), lane, np.where(np.arange(8) == 7, 9.0 * L, 1.0)] + rng.normal(size=(8, 4)) * [.5, 3, .5, .5]
        o = anneal(v, X, L, cell, ZS, COL, zt, w8, 50000, int(rng.integers(1 << 30))); k += 1
        if best is None or o[1] < best[1]: best = o
    pts = np.zeros((8, 28, 2)); info = np.zeros((8, 5)); pen = geom(best[0], X, L, cell, ZS, COL, zt, pts, info, np.zeros((8, 6)))
    print(F, lay, "runs", k, "cost", round(best[1], 3), "penalty", round(pen, 4))
    for j in range(8): print(f"  {j} {nm[j]:22s} C {best[0][j].round(2)} comb y {cell[j, 1]:5.1f} bends {np.degrees(info[j, :3]).round(0)} sum {np.degrees(info[j, :3].sum()):.0f} R {info[j, 3]:.1f} stop {info[j, 4]:.1f}")
    json.dump(dict(cost=best[1], pen=pen, zt=zt, names=nm, v=best[0].tolist()), open(HERE / "study" / f"sol_{F}{lay}_{seed}.json", "w"))
