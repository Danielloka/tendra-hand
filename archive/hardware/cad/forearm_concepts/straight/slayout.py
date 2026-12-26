"""Straight-tendon box (2026-12-23), numbers only: spools on the palm and back faces as in ../../forearm_outside, but
every strand runs BARE up a centre lane between the two spool columns. No tube carries load; the frame does.

Face frame (local): x = depth out of the face, y = across, z = along the forearm (wrist frame heights, relative to W).
Strand A (hub groove) leaves the inner side of its drum, strand B (tensioner groove) the outer side and passes between
its own spool and the next one up. A ball-bearing idler turns each one straight up into its lane; one polished rod per
layer at the top bends all of them toward the wrist comb. Face -x = face +x turned 180 deg.
"""
from __future__ import annotations
import itertools, json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "forearm_outside"))
import params as P  # noqa: E402

R_DRUM, R_FL, R_CUP = P.SPOOL_R + 0.2, P.FLANGE_R, P.CUP_R
US, PITCH, SUB = P.SHAFT_Y, P.PITCH, P.SUB_PITCH
R_ID, STR = 3.75, 0.25  # strand centre on the idler (MR63ZZ, r 3), strand radius (0.5 mm line)
R_PIN = 1.5 + STR  # A strands turn < 30 deg: a plain polished 3 mm dowel
R_ROD = 2.0 + STR  # exit rods, polished 4 mm steel
CFG = dict(drop=0.0, lane=1.5, lane0=0.75, clr_a=0.4, clr_b=0.4, zexit=9.0)


def heights(c):
    top = P.WP.MODULE_CUT[4] + 1.0 - c["drop"]  # top plate's upper face
    zs = [top - 4.0 - 6.5 - (P.N_SUB - 1 - j) * SUB for j in range(P.N_SUB)]
    return zs, top


def tangent(c0, r0, s0, c1, r1, s1):
    """Line tangent to two circles, passing circle i on side s_i (+1: circle on the right of the travel direction).
    Returns the two tangent points."""
    c0, c1 = np.asarray(c0, float), np.asarray(c1, float)
    d = c1 - c0
    L = np.linalg.norm(d)
    u = d / L
    n = np.array([u[1], -u[0]])  # right of u
    k = (s1 * r1 - s0 * r0) / L
    # direction t with right-normal m: (c - line) . m = s r  =>  d . m = s1 r1 - s0 r0
    m = k * u + math.sqrt(1 - k * k) * n
    return c0 - s0 * r0 * m, c1 - s1 * r1 * m


def face_strands(c):
    """Strands of the +x face: list of dicts with 3D corner points up to the exit rod (y, z in the face, x = layer)."""
    zs, top = heights(c)
    ze = top + c["zexit"]
    out = []
    for j, z in enumerate(zs):
        sg = 1 if j % 2 == 0 else -1  # column
        k = j // 2  # level in the column, 0 = lowest
        lane = c["lane0"] + k * c["lane"]
        for side in "AB":
            rid = R_ID if side == "B" else R_PIN
            cs = np.array([US, z])
            # B's spool passes on the ... travel is upward; A leaves the inner side: drum to the right (outside)
            s0 = 1 if side == "A" else -1
            best = None
            idy = lane + rid
            clear_r = (R_FL + STR + c["clr_a"]) if side == "A" else (R_CUP + STR + c["clr_b"])
            for zi in np.arange(z - 4, min(z + 60, ze - 1), 0.25):
                ci = np.array([idy, zi])
                p, q = tangent(cs, R_DRUM, s0, ci, rid, 1)
                if q[1] <= p[1] + 1:
                    continue
                v = q - p
                ang = math.degrees(math.atan2(-v[0], v[1]))
                if ang < -1 or ang > 88:
                    continue
                ok = True
                for o in (z + PITCH, z - PITCH):  # neighbours in the column that exist
                    if not (zs[0] - 1 <= o <= zs[-1] + 1):
                        continue
                    co = np.array([US, o])
                    t = np.clip(np.dot(co - p, v) / np.dot(v, v), 0, 1)
                    if np.linalg.norm(p + t * v - co) < clear_r:
                        ok = False
                    if np.linalg.norm(ci - co) < R_CUP + 0.5 + rid - STR:  # idler outside the spool's pull-off path
                        ok = False
                if np.linalg.norm(ci - cs) < R_CUP + 0.5 + rid - STR:
                    ok = False
                if ok and (best is None or ang < best[0]):
                    best = (ang, p, q, ci)
            if best is None:
                return None
            ang, p, q, ci = best
            x = P.G[side]
            f = lambda a: np.array([x, sg * a[0], a[1]])  # noqa: E731
            corner = np.array([lane, ci[1] - rid * math.tan(math.radians(ang) / 2)])
            out.append(dict(j=j, side=side, lane=sg * lane, turn=ang, idler=f(ci), rid=rid - STR, k=k, pts=[f(p), f(corner), np.array([x, sg * lane, ze])]))
    return out


def comb():
    d = json.loads((Path(P.PALM.__file__).parent / "out" / "routes.json").read_text())
    return {s["name"]: np.array(s["cell"][:2]) - np.array(P.W[:2]) for s in d["strands"]}


JOINTS = ["index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex",
          "thumb_cmc_rot", "middle_pip", "middle_mcp_flex", "middle_mcp_abd", "ring_pip", "ring_mcp_flex",
          "ring_mcp_abd", "little_pip", "little_mcp_flex", "little_mcp_abd"]  # fmt: skip


def seg_seg(a0, a1, b0, b1):
    """Vectorised minimum distance between segments (arrays (..., 3))."""
    u, v, w = a1 - a0, b1 - b0, a0 - b0
    A, B, C = (u * u).sum(-1), (u * v).sum(-1), (v * v).sum(-1)
    D, E = (u * w).sum(-1), (v * w).sum(-1)
    den = A * C - B * B
    s = np.where(den > 1e-9, (B * E - C * D) / np.where(den > 1e-9, den, 1), 0.0).clip(0, 1)
    t = ((B * s + E) / C).clip(0, 1)
    s = ((B * t - D) / A).clip(0, 1)
    return np.linalg.norm(w + s[..., None] * u - t[..., None] * v, axis=-1)


ZC = -68.0


def face_clear(fs):
    """Smallest gaps on a face: strand to strand, strand to every idler, pin and dowel it does not ride on."""
    segs = [(i, s["pts"][n], s["pts"][n + 1]) for i, s in enumerate(fs) for n in range(2)]
    out = {"strands": (9.0, ""), "dowels": (9.0, ""), "rollers": (9.0, "")}
    nm = lambda s: f"{s['j']}{s['side']}"  # noqa: E731
    for i, a0, a1 in segs:
        for k, b0, b1 in segs:
            if k > i:
                d = float(seg_seg(a0, a1, b0, b1)) - 2 * STR
                if d < out["strands"][0]:
                    out["strands"] = (round(d, 2), nm(fs[i]) + "/" + nm(fs[k]))
        for k, o in enumerate(fs):
            x, y, z = o["idler"]
            w0, w1 = np.array([20.0, y, z]), np.array([x + 1.6, y, z])  # dowel from the wall out to past the strand
            d = float(seg_seg(a0, a1, w0, w1)) - 1.5 - STR
            if k != i and d < out["dowels"][0]:
                out["dowels"] = (round(d, 2), nm(fs[i]) + "/" + nm(o))
            if k != i and o["side"] == "B":
                d = float(seg_seg(a0, a1, np.array([x - 1.4, y, z]), np.array([x + 1.4, y, z]))) - 3.0 - STR
                if d < out["rollers"][0]:
                    out["rollers"] = (round(d, 2), nm(fs[i]) + "/" + nm(o))
    ids = [o["idler"] for o in fs]
    rad = [o["rid"] for o in fs]
    g = min((np.hypot(*(a[1:] - b[1:])) - ra - rb, i, k) for i, (a, ra) in enumerate(zip(ids, rad))
            for k, (b, rb) in enumerate(zip(ids, rad)) if k > i)
    out["roller_roller"] = (round(float(g[0]), 2), nm(fs[g[1]]) + "/" + nm(fs[g[2]]))
    return out


def ends(c, fs):
    """Exit points of all 16 slots x 2 strands in the wrist frame: [slot][A/B]."""
    out = []
    for f in range(2):
        for j in range(P.N_SUB):
            e = [s for s in fs if s["j"] == j]
            row = []
            for side in "AB":
                p = [s for s in e if s["side"] == side][0]["pts"][-1].copy()
                if f:
                    p[:2] *= -1
                row.append(np.array([-p[1], p[0], p[2]]))  # local -> wrist frame
            out.append(row)
    return np.array(out)


def assign(c, fs, secs=20.0, seed=0, gap=1.0):
    """Joint -> slot (+ flip) with the least turn at rod and comb and every pair of strands >= gap apart."""
    import time
    E = ends(c, fs)
    cc = comb()
    cell = np.array([[[*cc[j + "_flex"], ZC], [*cc[j + "_ext"], ZC]] for j in JOINTS])
    n = 16
    # states: joint i, slot s, flip f -> two segments
    A = np.zeros((n, n, 2, 2, 3)); Bp = np.zeros_like(A)
    for i, s, f, k in itertools.product(range(n), range(n), range(2), range(2)):
        A[i, s, f, k] = E[s, k]; Bp[i, s, f, k] = cell[i, k ^ f]
    v = Bp - A
    tilt = np.degrees(np.arccos(v[..., 2] / np.linalg.norm(v, axis=-1)))  # each strand turns this twice (rod, comb)
    single = tilt.sum(-1)
    S = A.reshape(-1, 3); T = Bp.reshape(-1, 3)
    D = np.zeros((len(S), len(S)), np.float32)
    for r in range(len(S)):
        D[r] = seg_seg(S[r][None], T[r][None], S, T)
    pen = np.maximum(0, gap + 0.1 - D)
    pen = pen.reshape(n * n * 2, 2, n * n * 2, 2).sum((1, 3)) * 40
    own = np.array([pen[q, q] / 2 - 40 * (gap + 0.1) for q in range(len(pen))])  # the two strands of one joint
    idx = lambda i, s, f: (i * n + s) * 2 + f  # noqa: E731
    rng = np.random.default_rng(seed)
    best = None
    t0 = time.time()
    while time.time() - t0 < secs:
        st = np.array([idx(i, s, rng.integers(2)) for i, s in enumerate(rng.permutation(n))])
        sg = single.reshape(-1)
        cost = lambda q: sg[q].sum() + own[q].sum() + (pen[np.ix_(q, q)].sum() - np.trace(pen[np.ix_(q, q)])) / 2  # noqa: E731
        e = cost(st)
        N = 12000
        for it in range(N):
            Tm = 12 * (1 - it / N) ** 2 + 0.05
            q = st.copy()
            if rng.random() < 0.3:
                i = rng.integers(n); q[i] ^= 1
            else:
                a, b = rng.choice(n, 2, replace=False)
                sa, sb = (q[a] // 2) % n, (q[b] // 2) % n
                q[a], q[b] = idx(a, sb, q[a] & 1), idx(b, sa, q[b] & 1)
            e2 = cost(q)
            if e2 < e or rng.random() < math.exp((e - e2) / Tm):
                st, e = q, e2
            if best is None or e < best[0] - 1e-9:
                best = (e, st.copy())
    st = best[1]
    sel = [2 * q + k for q in st for k in range(2)]
    d = D[np.ix_(sel, sel)] + np.eye(32) * 99
    res = {JOINTS[i]: ((q // 2) % n, int(q & 1)) for i, q in enumerate(st)}
    return res, dict(cost=best[0], gap=float(d.min()), tilt_mean=float(single.reshape(-1)[st].sum() / 32),
                     tilt_max=float(tilt.reshape(-1, 2)[st].max()))


def turns(c, fs, res):
    """(joint, strand, idler turn, rod turn, comb turn)."""
    E = ends(c, fs); cc = comb(); rows = []
    for j, (s, f) in res.items():
        for k, side in enumerate("AB"):
            nm = j + ("_flex", "_ext")[k ^ f]
            v = np.array([*cc[nm], ZC]) - E[s, k]
            t = math.degrees(math.acos(v[2] / np.linalg.norm(v)))
            ti = [x for x in fs if x["j"] == s % 8 and x["side"] == side][0]["turn"]
            rows.append((nm, side, ti, t, t))
    return rows


if __name__ == "__main__":
    import sys as _s
    rows = []
    for lane0, lane, clr_b, zx in itertools.product((0.6, 0.75, 0.9), (1.2, 1.35, 1.5, 1.7), (0.3, 0.5), (6.0, 9.0, 12.0)):
        c = dict(CFG, lane0=lane0, lane=lane, clr_b=clr_b, zexit=zx)
        fs = face_strands(c)
        if fs is None:
            continue
        g = face_clear(fs)
        rows.append((min(g["strands"][0], g["dowels"][0], g["rollers"][0], g["roller_roller"][0]),
                     round(float(np.mean([f["turn"] for f in fs])), 1), round(max(f["turn"] for f in fs), 1),
                     (lane0, lane, clr_b, zx), g))
    rows.sort(key=lambda r: -r[0])
    for r in rows[:14]:
        print(r)
