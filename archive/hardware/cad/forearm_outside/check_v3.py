"""All checks of the box forearm (2026-12-23), in groups that run at the same time:

    python check_v3.py clash | service | screws        -> out/check_<group>.json, exit code 1 on a failure

- clash:   every bought and printed part of the +x face against every other part (the assembly is two-fold symmetric).
- service: with the cover off each spool slides off along its shaft; with it on the tension key goes in and turns; the
           cover goes straight on; tubes and strands miss every part; the wrist servos fit.
- screws:  a straight driver reaches every screw at its assembly step; every pilot sits in plastic; no two screws meet.
Big parts are cropped round the small one first, which makes the booleans fast. A failed boolean is an error.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402

import build as B  # noqa: E402

P, L = B.P, B.L
S, SY = P.SKIN, P.SIDE_Y
TOL = 0.02  # mm3
bad, info = [], {}


def bb(s, g=0.0):
    b = s.BoundingBox()
    return np.array([b.xmin - g, b.ymin - g, b.zmin - g]), np.array([b.xmax + g, b.ymax + g, b.zmax + g])


def apart(a, b):
    return bool(np.any(a[0] > b[1]) or np.any(b[0] > a[1]))


def crop(big, bbig, small_bb):
    lo, hi = np.maximum(small_bb[0], bbig[0] - 1), np.minimum(small_bb[1], bbig[1] + 1)
    return big.intersect(cq.Solid.makeBox(*map(float, hi - lo), cq.Vector(*map(float, lo))))


def vol(s):
    v = s.Volume()
    if s.wrapped is None or v < -1e-6:
        raise RuntimeError("boolean failed")
    return v


def overlap(small, big, bs=None, bg=None):
    bs, bg = bs or bb(small), bg or bb(big)
    if apart(bs, bg):
        return 0.0
    c = crop(big, bg, (bs[0] - 0.5, bs[1] + 0.5))
    return vol(small.intersect(c)) if vol(c) > 1e-9 else 0.0


def printed():
    out = {}
    for n, _, _ in B.PARTS:
        s = B.load_local(n)
        out[n + ("+" if n in B.COPIES else "")] = s
        if n in B.COPIES:
            out[n + "-"] = B.rz(s, 180)
    return out


def tube_cyls(t, r):
    p = np.asarray(t, float)
    p = L.dense(np.c_[p[:, 1], -p[:, 0], p[:, 2]], 2.0)
    return [B.cyl(a, b - a, r) for a, b in zip(p[:-1], p[1:]) if np.linalg.norm(b - a) > 1e-6]


def fail(msg):
    bad.append(msg)
    print("FAIL", msg, flush=True)


# contacts by design, largest volume accepted (mm3)
OK = {("tip_bearing", "tensioner"): 0.05}


def clash():
    pr = printed()
    pbb = {k: bb(v) for k, v in pr.items()}
    su = [(n.split("_", 1)[1], s) for n, s in B.spool_unit_s0()]
    n = 0
    for j in range(P.N_SUB):
        for name, s0 in su:
            s = B.place_servo(s0, j, 0)
            sb = bb(s)
            for pn, p in pr.items():
                v = overlap(s, p, sb, pbb[pn])
                n += 1
                if v > TOL:
                    fail(f"S{j} {name} x {pn}: {v:.2f} mm3")
        a = B.place_servo(su[0][1], j, 0)
        for jj, d in ((j, 1), (j + 1, 0), (j + 1, 1), (j + 2, 0)):
            if jj < P.N_SUB:
                for nm, o in su[:4]:
                    v = overlap(B.place_servo(o, jj, d), a)
                    n += 1
                    if v > TOL:
                        fail(f"servo S{j}P x S{jj}{'PN'[d]} {nm}: {v:.2f}")
    for d in range(2):  # neighbouring spools of the two columns
        for j in range(P.N_SUB - 1):
            for a in (2, 3):
                for b in (2, 3):
                    n += 1
                    v = overlap(B.place_servo(su[a][1], j, d), B.place_servo(su[b][1], j + 1, d))
                    if v > TOL:
                        fail(f"spool {j} x {j + 1}: {v:.2f}")
    names = list(pr)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            if apart(pbb[a], pbb[b]):
                continue
            n += 1
            v = vol(pr[a].intersect(pr[b]))
            if v > TOL:
                fail(f"{a} x {b}: {v:.2f} mm3")
    info["pairs"] = n


def service():
    face, cov = B.load_local("face"), B.load_local("cover_P")
    tr, top, comb = B.load_local("transition"), B.load_local("top_plate"), B.load_local("comb_plate")
    fb, cb = bb(face), bb(cov)
    su = {n.split("_", 1)[1]: s for n, s in B.spool_unit_s0()}
    key = B.FPT.tension_key().val().moved(B.servo_loc())
    n = 0
    for j in range(P.N_SUB):
        for nm in ("hub", "tensioner"):
            s0 = B.place_servo(su[nm], j, 0)
            for dx in (0, 1, 3, 6, 10, 15, 20):
                v = overlap(s0.translate(cq.Vector(dx, 0, 0)), face, None, fb)
                n += 1
                if v > TOL:
                    fail(f"S{j} {nm} slid out {dx}: {v:.2f}")
        ten = B.place_servo(su["tensioner"], j, 0)
        for dx in (0.5, 2, 4):  # cover (with its bearings) going on
            v = overlap(ten, cov.translate(cq.Vector(dx, 0, 0)))
            n += 1
            if v > TOL:
                fail(f"S{j} cover at {dx}: {v:.2f}")
        k = B.place_servo(key, j, 0)
        for o, on in ((cov, "cover"), (ten, "tensioner")):
            v = overlap(k, o)
            n += 1
            if v > TOL:
                fail(f"S{j} key x {on}: {v:.2f}")
    strands, tubes = B.tubes_strands_world()
    others = {"transition": tr, "top_plate": top, "comb_plate": comb, "face+": face, "face-": B.rz(face, 180),
              "cover_P": cov, "cover_N": B.load_local("cover_N"), "side+": B.load_local("side"),
              "side-": B.rz(B.load_local("side"), 180)}
    wr = wrist_servos()
    others.update(wr)
    ob = {k: bb(v) for k, v in others.items()}
    for i, t in enumerate(tubes):
        for c in tube_cyls(t, P.TUBE_OD / 2):
            c_b = bb(c)
            for k, o in others.items():
                if not apart(c_b, ob[k]):
                    n += 1
                    v = overlap(c, o, c_b, ob[k])
                    if v > TOL:
                        fail(f"tube {i} x {k}: {v:.3f} at z {c_b[0][2]:.1f}")
    for i, s in enumerate(strands):
        for c in tube_cyls(s, 0.2):
            c_b = bb(c)
            for k in ("face+", "face-", "cover_P", "cover_N"):
                if not apart(c_b, ob[k]):
                    n += 1
                    v = overlap(c, others[k], c_b, ob[k])
                    if v > 0.001:
                        fail(f"strand {i} x {k}: {v:.3f}")
    for k, w in wr.items():
        for on in ("top_plate", "comb_plate", "transition"):
            n += 1
            v = overlap(w, others[on])
            if v > TOL:
                fail(f"{k} x {on}: {v:.2f}")
    info["pairs"] = n


def wrist_servos():
    W = P.WP
    sx, hw, zt = W.SCREW_XY[0], P.CASE_W / 2, W.SERVO_TOP_Z
    case = B.box(sx - W.HLS_X1, sx - W.HLS_X0, -hw, hw, zt - P.CASE_H, zt)
    tabs = B.box(sx - W.HLS_TAB_X[1], sx - W.HLS_TAB_X[0], -hw, hw, zt + W.HLS_TAB_Z[0], zt + W.HLS_TAB_Z[1])
    s = B.rz(case.fuse(tabs), -90)  # wrist frame -> local
    return {"wrist servo R": s, "wrist servo L": B.rz(s, 180)}


def screw_list():
    """(label, step, head point, outward axis, driver r, own servo, through mm, screw length, mating part)."""
    out = []
    hx = P.SPINE[0]
    _, yo = B.tab_holes_y(0)
    for j, z in enumerate(L.SUB_Z):
        for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
            for sx in (-1, 1):
                out.append((f"tab->spine {j}", 1, (sx * (hx + 1.5), 0, z + zz), (sx, 0, 0), 1.5, f"servo{j}", 1.5, 6, "spine"))
            sx = 1 if j % 2 == 0 else -1
            for sy, m in ((1, "beam+"), (-1, "beam-")):
                p = np.array([sx * (P.TAB_X[0] + 1.5), yo, z + zz]) * [sy, sy, 1]
                out.append((f"tab->beam {j}", 1, p, (sx * sy, 0, 0), 1.5, f"servo{j}", 1.5, 6, m))
    z1 = L.TOP_PLATE[1]
    yb = sum(P.BEAM_Y) / 2
    out.append(("top->rail", 2, (0, 0, z1 + B.POST_FLOOR), (0, 0, 1), 2.0, None, B.POST_FLOOR, 8, "spine"))
    for x, y, m in [(sy * B.BEAM_END_X[1], sy * yb, "beam" + "+-"[sy < 0]) for sy in (1, -1)]:
        out.append(("top->rail", 2, (x, y, z1), (0, 0, 1), 2.0, None, P.TOP_PLATE_T, 8, m))
    for x, y, m in [(0, 0, "spine")] + [(sy * B.BEAM_END_X[0], sy * yb, "beam" + "+-"[sy < 0]) for sy in (1, -1)]:
        out.append(("cap->rail", 2, (x, y, B.ZB - 4 + B.CBORE_DEPTH), (0, 0, -1), 2.0, None, 4 - B.CBORE_DEPTH, 8, m))
    for sy in (-1, 1):
        for (zz, xs), m in zip(B.SIDE_SCREWS, ("bottom_cap", "top_plate")):
            for x in (-xs, xs):
                out.append(("side->" + m, 3, (x, sy * SY[1], zz), (0, sy, 0), 2.0, None, SY[1] - SY[0], 8, m))
    for row, m in (("top_plate", "top_plate"), ("bottom_rim", "bottom_cap"), ("side_pads", None)):
        for sx, y, z in B.both_faces(B.face_screws(row)):
            out.append((f"face->{row}", 4, (sx * S[1], y, z), (sx, 0, 0), 2.0, None, S[1] - S[0], 8,
                        m or ("side+" if y > 0 else "side-")))
    for x, y in B.POST_TOP_XY:
        out.append(("comb->side", 6, (x, y, B.ZC), (0, 0, 1), 2.0, None, B.ZC - B.ZW, 8, "side" + "+-"[y < 0]))
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append(("transition->comb", 7, (sx * sum(B.TBLOCK["x"]) / 2, sy * P.HALF_Y, B.TSCREW_Z), (0, sy, 0), 2.0,
                        None, L.TRANS_BASE_T, 8, "comb_plate"))
        for y, z in B.pillars():
            out.append(("cover->pillar", 8, (sx * P.HALF_X, sx * y, z), (sx, 0, 0), 2.0, None, P.COVER_T, 8,
                        "face" + "+-"[sx < 0]))
    return out


def seg_dist(a0, a1, b0, b1):
    t = np.linspace(0, 1, 41)[:, None]
    A, Q = a0 + t * (a1 - a0), b0 + t * (b1 - b0)
    return float(np.linalg.norm(A[:, None] - Q[None], axis=2).min())


def screws():
    steps = {"spine": 1, "beam": 1, "top_plate": 2, "bottom_cap": 2, "side": 3, "face": 4, "comb_plate": 6,
             "transition": 7, "cover_P": 8, "cover_N": 8}
    pr = printed()
    placed = [(steps[k.rstrip("+-")], k, v, bb(v)) for k, v in pr.items()]
    for n, s in B.spool_unit_s0():
        st = 1 if n[0] in "12" else 5 if n[0] in "34" else 8
        for j in range(P.N_SUB):
            for d in range(2):
                q = B.place_servo(s, j, d)
                placed.append((st, f"servo{j}{'+-'[d]} {n}", q, bb(q)))
    sc = screw_list()
    axes, least = [], 9.0
    for lab, st, p, d, r, own, thr, ln, mate in sc:
        p, d = np.asarray(p, float), np.asarray(d, float)
        drv = B.cyl(p + 1.7 * d, 50 * d, r)
        db = bb(drv)
        for s2, nm, sh, b2 in placed:
            if s2 <= st and not (own and nm.startswith(own)) and not apart(db, b2):
                v = overlap(sh, drv, b2, db) if own is None and "servo" in nm else overlap(drv, sh, db, b2)
                if v > TOL:
                    fail(f"driver {lab} at {np.round(p, 1).tolist()} x {nm}: {v:.2f}")
        a, b = p - thr * d, p - ln * d  # thread in the mating part
        axes.append((lab, p, b))
        least = min(least, ln - thr)
        m, mb = pr[mate], bb(pr[mate])
        core = B.cyl(a - 0.1 * d, (b - a) * 0.98, 0.85)  # the hole itself must be empty all the way to the tip
        v = overlap(core, m, bb(core), mb)
        if v > TOL:
            fail(f"screw bottoms out: {lab} at {np.round(p, 1).tolist()} in {mate}: {v:.2f}")
        ring = B.cyl(a - 0.3 * d, (b - a) * 0.85, 1.6).cut(B.cyl(a + d, (b - a) * 1.2 - d, 0.91))
        f = overlap(ring, m, bb(ring), mb) / ring.Volume()
        if f < 0.97:
            fail(f"pilot wall < 0.7 mm: {lab} at {np.round(p, 1).tolist()} in {mate}: {f:.2f}")
    near = 99.0
    for i in range(len(axes)):
        for k in range(i + 1, len(axes)):
            g = seg_dist(axes[i][1], axes[i][2], axes[k][1], axes[k][2]) - 2.0
            near = min(near, g)
            if g < 0.4:
                fail(f"screws meet: {axes[i][0]} {np.round(axes[i][1], 1).tolist()} / {axes[k][0]} "
                     f"{np.round(axes[k][1], 1).tolist()}: {g:.2f}")
    info.update(screws=len(sc), least_thread_mm=round(least, 2), closest_screws_mm=round(near, 2))


if __name__ == "__main__":
    t0 = time.time()
    g = sys.argv[1]
    {"clash": clash, "service": service, "screws": screws}[g]()
    info["seconds"] = round(time.time() - t0, 1)
    (B.OUT / f"check_{g}.json").write_text(json.dumps({"failures": bad, "info": info}, indent=1))
    print(g, "FAILED" if bad else "OK", len(bad), info)
    sys.exit(bool(bad))
