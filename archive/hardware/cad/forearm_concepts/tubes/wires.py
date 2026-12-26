"""Motor cables: flat 5 x 2 mm (3 wires), 150 mm (owner's measurement), from each grommet down the side channel and out
through the window at the bottom of the side wall.  python wires.py check|export"""
import math, sys, time
import numpy as np
import cadquery as cq
import cad as C
from cad import B, L, P, ZB, box, cyl, rz
R_W, PITCH, LEN, PLUG = .8, 1.65, 150.0, (8.5, 5.0, 9.0)  # wire radius, wire pitch, cable length, plug x/y/z (approx.)
XG, XL = 6.75, 11.1  # outlet centre (from the motor model), lane beside the rail (clear of tab blocks and their screw heads)
LANE = {7: 36.1, 5: 34.4, 3: 32.7, 1: 31.0, 6: 36.1, 4: 34.4, 2: 32.7}  # y
OUT_Z = {7: -221.6, 5: -223.3, 3: -225.0, 1: -226.7, 6: -221.6, 4: -223.3, 2: -225.0}
OUT_Y = {7: 58.4, 5: 53.1, 3: 47.8, 1: 42.5, 6: 58.4, 4: 53.1, 2: 47.8, 0: 42.5}


def round_poly(p, r=2.4):
    """Edges of a polyline with rounded corners."""
    p = [np.array(q, float) for q in p]; e = []; a = p[0]
    for i in range(1, len(p) - 1):
        u, w = p[i] - p[i - 1], p[i + 1] - p[i]; lu, lw = np.linalg.norm(u), np.linalg.norm(w); u, w = u / lu, w / lw; th = math.acos(np.clip(u @ w, -1, 1))
        t = min(r * math.tan(th / 2), (.9 if i == 1 else .45) * lu, (.9 if i == len(p) - 2 else .45) * lw); R = t / math.tan(th / 2); b = (w - u) / np.linalg.norm(w - u); s, f = p[i] - u * t, p[i] + w * t; m = p[i] + b * (R / math.cos(th / 2) - R)
        e += [cq.Edge.makeLine(C.vec(a), C.vec(s)), cq.Edge.makeThreePointArc(C.vec(s), C.vec(m), C.vec(f))]; a = f
    return e + [cq.Edge.makeLine(C.vec(a), C.vec(p[-1]))]


def cable(j):
    """Cable of the motor at sub-level j on the +y side: 3 wires and the plug. The outlet is 4 (x) x 6 (z), so the flat cable
    leaves on edge; it folds sideways, then down (wires nested, never crossing), then out through the window."""
    s = -1 if j % 2 == 0 else 1; z = L.SUB_Z[j]; w = []
    zend = None
    for k in (0, -1, 1):
        o = k * PITCH
        if j == 0: p = [(s * XG, 29.5, z + o), (s * XG, OUT_Y[0] + o, z + o)]
        else: p = [(s * XG, 29.5, z + o), (s * XG, LANE[j], z + o), (s * (XL + o), LANE[j], z + o), (s * (XL + o), LANE[j], OUT_Z[j]), (s * (XL + o), OUT_Y[j], OUT_Z[j])]
        x, y, zz = p[-1]
        if zend is None: zend = zz - (LEN - (sum(e.Length() for e in round_poly(p + [(x, y, zz - 20)])) - 20)); q = (x, y, zend)
        e = round_poly(p + [(x, y, zend)]); w.append((k, cq.Solid.sweep(cq.Wire.makeCircle(R_W, e[0].startPoint(), e[0].tangentAt(0)), [], cq.Wire.assembleEdges(e), True, True)))
    px, py = PLUG[:2] if j else PLUG[1::-1]
    return [v for _, v in sorted(w, key=lambda t: t[0])], box(q[0] - px / 2, q[0] + px / 2, q[1] - py / 2, q[1] + py / 2, q[2] - PLUG[2], q[2])


def all_cables():
    o = {}
    for j in range(8):
        for d in (0, 180):
            w, p = cable(j); f = lambda q: rz(q, d); o[f"{j}{'ab'[d // 180]}"] = ([f(q) for q in w], f(p))
    return o


if __name__ == "__main__":
    t0 = time.time(); A = all_cables()
    if sys.argv[1] == "export":
        G = {"red": [q[0][1] for q in A.values()], "black": [q[0][0] for q in A.values()], "white": [q[0][2] for q in A.values()], "plugs": [q[1] for q in A.values()]}
        for k, v in G.items(): assert len(v) == 16 and all(q.isValid() for q in v); cq.exporters.export(cq.Workplane(obj=cq.Compound.makeCompound([B.to_world(q) for q in v])), str(C.OUT / f"wires_{k}.step"))
    else:
        import itertools
        rest = {}
        for n in C.PARTS:
            if n == "tab_block": continue
            rest[n] = C.load(n)
            if n in ("beam", "side"): rest[n + "2"] = rz(rest[n], 180)
        rest.update({"block" + k: s for k, s in C.V.blocks().items()}); rest.update({f"{nm[2:]}{j}{d}": B.place_servo(s, j, d) for j in range(8) for d in range(2) for nm, s in B.spool_unit_s0()})
        for j in range(8):
            for d in range(2):
                for q in (-1, 1):
                    rest[f"blockscrew{j}{d}{q}"] = B.place_servo(cyl((P.TAB_X[0], C.V.BLK_Y, 3.25 * q), (1.6, 0, 0), 2.0), j, d); rest[f"tabscrew{j}{d}{q}"] = B.place_servo(cyl((P.TAB_X[1], B.tab_holes_y(0)[1], P.TAB_HOLE_Z * q), (1.6, 0, 0), 2.0), j, d)
        for F, d in (("P", 1), ("N", -1)):  # a face comes off with the cables in place
            for x in (.5, 3, 7, 14): rest[f"face_{F} moved {x}"] = rest[f"face_{F}"].translate(cq.Vector(d * x, 0, 0))
        bx = lambda s: (lambda b: np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]]))(s.BoundingBox()); bb = {k: bx(s) for k, s in rest.items()}; bad = []; n = 0
        W = {k: w + [p] for k, (w, p) in A.items()}; wb = {k: [bx(s) for s in v] for k, v in W.items()}
        for k, v in W.items():
            for i, s in enumerate(v):
                for m, r in rest.items():
                    n += 1
                    if (wb[k][i][0] > bb[m][1]).any() or (bb[m][0] > wb[k][i][1]).any(): continue
                    x = s.intersect(r).Volume()
                    if x > .02: bad.append((round(x, 2), f"cable {k} part {i}", m))
        for a, b in itertools.combinations(W, 2):
            for (i, s), (h, r) in itertools.product(enumerate(W[a]), enumerate(W[b])):
                n += 1
                if (wb[a][i][0] > wb[b][h][1]).any() or (wb[b][h][0] > wb[a][i][1]).any(): continue
                x = s.intersect(r).Volume()
                if x > .02: bad.append((round(x, 2), f"cable {a} part {i}", f"cable {b} part {h}"))
        print("pairs", n, "bad", len(bad), round(time.time() - t0), "s"); [print("  ", b) for b in sorted(bad, reverse=True)[:30]]; print("wires valid", all(q.isValid() and q.Volume() > 0 for v in W.values() for q in v))
        for j in range(8): b = wb[f"{j}a"][3]; print("motor level", j, "cable outside the wall ends at z %.0f" % b[0][2], end=";")
