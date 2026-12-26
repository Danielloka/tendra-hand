"""Interlock forearm: every part, wrist frame. Side L = side R's servos turned 180 deg about Z. See params.py, plates.json."""
import json, math, sys
import cadquery as cq
import numpy as np
import params as P
sys.path.insert(0, str(P.HERE / "tooth_spool"))
_p = sys.modules.pop("params")  # the forearm has a params.py too
import spool as S  # noqa: E402
sys.modules["params"] = _p
A, F, OUT = S.A, S.P, P.HERE / "out"
SV = P.servos(); ZB = min(q["z"] for q in SV) - P.TAB_DN - 4.0   # bottom of the deck
TOP = max(P.Z_TOP.values()) + 1.5
HX, HY, R_BAY = P.E + F.HLS["H"] + P.SHINGLE + 0.4 + P.WALL, P.HALF_Y, 9.0
D = json.load(open(OUT / "plates.json"))
bx = lambda x0, x1, y0, y1, z0, z1: A.box(min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), z0, z1)


def rod(p, d, r, h): return cq.Workplane(obj=cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d)))


def place(w, q, deep=True):
    """servo frame (shaft z, short end +x) -> slot: short end up, shaft along +-X."""
    w = w.rotate((0, 0, 0), (0, 1, 0), 90)
    w = w.translate((-P.E - (q["deep"] if deep else 0), 0, 0))
    if q["s"] < 0: w = w.rotate((0, 0, 0), (0, 0, 1), 180)
    return w.translate((0, q["y"], q["z"]))


def strands():
    """-> [(name, side, pts Nx3 without the straight nodes, bend angles)]"""
    o = []
    for s in "RL":
        d = D[s]; f = -1 if s == "L" else 1; i = 0
        for j, fl in d["assign"]:
            for k in ("flex", "ext") if not fl else ("ext", "flex"):
                p = np.array(d["paths"][i]) * [f, f, 1]; a = np.array(d["kinks"][i]); keep = [0] + [q + 1 for q, v in enumerate(a) if v > .4] + [len(p) - 1]
                o.append((f"{j}_{k}", s, p[keep], a[[q - 1 for q in keep[1:-1]]])); i += 1
    return o


def guides():
    """below the crown: a 3 mm dowel on the inside of each bend; on the crown and saddle plates: an eyelet (OD 3, bore 1)."""
    pins, eyes = [], []
    for n, s, p, a in strands():
        for q in range(1, len(p) - 1):
            if p[q][2] > P.Z_CROWN - .5: eyes.append((n, s, p[q])); continue
            u, v = p[q - 1] - p[q], p[q + 1] - p[q]; b = u / np.linalg.norm(u) + v / np.linalg.norm(v); b[0] = 0; b /= np.linalg.norm(b)
            pins.append((n, s, p[q] + b * (P.PIN_R + P.LINE_D / 2) / math.cos(math.radians(a[q - 1] / 2)), a[q - 1]))
    return pins, eyes


def pin_solids(): return [rod((-3.2 * np.sign(c[0]), c[1], c[2]), (np.sign(c[0]), 0, 0), P.PIN_R, abs(c[0]) + 4.4) for _, _, c, _ in guides()[0]]


def eye(p): return A.ring(.55, 1.5, p[2] - 1.5, p[2] + 1.5).translate((p[0], p[1], 0))


def deck():
    b = bx(-P.E, P.E, -HY + P.WALL + .3, HY - P.WALL - .3, ZB, TOP)
    for q in SV:  # tab seats, on the case side
        s, y, z, t = -q["s"], q["y"], q["z"], P.E + 5.5 + q["deep"]
        c0, c1 = z - F.HLS_X0 + .25, z + P.TAB_UP
        if q["k"] == 0: b = b.union(bx(0, s * t, y - 6, y + 6, c0, TOP))
        lo = z - F.HLS_X1 - .25; hi = lo - 4.9 if q["k"] < 3 else ZB
        t = P.E + 5.5 + (0 if q["k"] < 3 else q["deep"])
        b = b.union(bx(0, s * t, y - 6, y + 6, min(lo, hi), max(lo, hi)))
    for q in SV:
        s, y, z, e = q["s"], q["y"], q["z"], P.E + q["deep"]
        b = b.cut(rod((-s * (e + .1), y, z), (s, 0, 0), 5.2, 20)).cut(rod((s * (3.5 - e), y, z), (s, 0, 0), 9.5, 20))
        for zz in ([z + 8.21] if q["k"] == 0 else []) + [z - 19.79]:
            for yy in (-3.25, 3.25): b = b.cut(rod((-s * 12, y + yy, zz), (s, 0, 0), .85, 9.5))
    for c in guides()[0]: b = b.cut(rod((-3.25 * np.sign(c[2][0]), c[2][1], c[2][2]), (np.sign(c[2][0]), 0, 0), P.PIN_R, 14))  # 0.15 mm skin left
    return b


def neck_outline(z, off=0.0):
    """half sizes and corner radius of the outer skin at height z."""
    u = np.clip((z - P.Z_COMB) / (-133 - P.Z_COMB), 0, 1); return 39.4 + 1.9 * u - off, 25.0 + (HY - 25.0) * u - off, 9 + 15 * u - off


def rr(hx, hy, r, z): return cq.Workplane("XY", origin=(0, 0, z)).rect(2 * hx, 2 * hy).extrude(.01).edges("|Z").fillet(r).faces(">Z").wires().val()


def loft(zs, off): return cq.Workplane(obj=cq.Solid.makeLoft([rr(*neck_outline(z, off), z) for z in zs], True))


def neck():
    z0, z1 = -139.0, P.Z_COMB - .1
    b = loft((z0, -133.0, z1), 0).cut(loft((z0 - .02, -133.0, z1 + .02), 2.0))
    b = b.union(loft((z0, -133.0, z1), .5).intersect(bx(-60, 60, -60, 60, -136.2, -132.8)))              # crown plate
    b = b.union(loft((z0, -133.0, z1), .5).intersect(bx(-13.6, 13.6, -60, 60, -99.7, -96.3)))            # saddle plate
    b = b.union(loft((z0, -133.0, z1), .5).intersect(bx(-60, 60, -60, 60, z1 - 4, z1)))                  # wrist flange
    for s in (1, -1): b = b.cut(bx(s * (P.MOD[0] - .3), s * 60, -15, 15, -131, 0)).cut(bx(s * 3.3, s * 32, -6.4, 6.4, -131, -101))
    b = b.cut(bx(-12.5, 12.5, -6.5, 6.5, z1 - 5, z1 + 1))
    for n, s, p, a in strands():                                                                          # a slot per strand, an eyelet seat per bend
        for z, t in ((-134.5, 2.2), (-98, 2.2), (z1 - 2, 2.6)):
            q = [np.interp(z, p[:, 2], p[:, k]) for k in (0, 1)]
            d = [np.interp(z + 1, p[:, 2], p[:, k]) - np.interp(z - 1, p[:, 2], p[:, k]) for k in (0, 1)]
            if p[0, 2] < z: b = b.cut(rod((q[0] - 2 * d[0], q[1] - 2 * d[1], z - 4), (d[0], d[1], 2), .8, 8.5 * math.hypot(1, *(np.array(d) / 2))))
    for n, s, p in guides()[1]: b = b.cut(A.cyl(1.52, p[2] - 1.5, p[2] + 6, p[0], p[1]))
    for sx in (1, -1):
        for sy in (1, -1): b = b.cut(A.cyl(1.7, z1 - 6, z1 + 1, sx * 9.5, sy * 19.5))
    return b


def cover(side):
    """a U-shell over one face: tip bearing seats, key holes, slots over the case bottoms. Two pieces, both the same outline."""
    s = 1 if side == "R" else -1; z0, z1 = ZB - 2, -139.2
    b = bx(-HX, HX, -HY, HY, z0, z1).edges("|Z").fillet(R_BAY).cut(bx(-HX + P.WALL, HX - P.WALL, -HY + P.WALL, HY - P.WALL, z0 - 1, z1 + 1).edges("|Z").fillet(R_BAY - P.WALL))
    b = b.intersect(bx(.05 * s, s * 60, -60, 60, z0, z1))
    for q in SV:
        y, z = q["y"], q["z"]
        if q["s"] == s:
            x0, x1 = S.z["bearing"][0] - P.E, HX
            b = b.union(rod((s * x0, y, z), (s, 0, 0), 7.6, x1 - x0 - .5)).cut(rod((s * (x0 - 1), y, z), (s, 0, 0), 6.05, 1 + P.FA.TIP_BEARING["B"] + .1)).cut(rod((s * x0, y, z), (s, 0, 0), 5.0, 40))
        else:
            for k in range(4): b = b.cut(bx(s * (HX - 5), s * (HX + 1), y - 4.5, y + 4.5, z - 14 + 5.2 * k, z - 11.6 + 5.2 * k))
    return b


def unit(q):
    h = S.hub()
    if q["deep"]: h = h.translate((0, 0, P.SHINGLE)).union(A.cyl(8.5, S.z["hub0"], S.z["hub0"] + P.SHINGLE + .1))
    up = lambda w: w.translate((0, 0, q["deep"]))
    o = dict(servo=A.hls3606m(), horn=A.horn(), hub=h, tensioner=up(S.tensioner()), bearing=up(A.tip_bearing()))
    if q["m"] < 0: o = {k: (w.mirror("XZ") if k in ("hub", "tensioner") else w) for k, w in o.items()}
    return {k: place(w, q) for k, w in o.items()}


for s in "RL":  # the ratchet sense chosen by the router
    for q in SV:
        if (q["s"] > 0) == (s == "R"): q["m"] = D[s]["mir"].get(q["name"], 1)


def lines():
    o = []
    for n, s, p, a in strands():
        w = None
        for u, v in zip(p[:-1], p[1:]): c = rod(u, v - u, P.LINE_D / 2, float(np.linalg.norm(v - u))); w = c if w is None else w.add(c)
        o.append((n, cq.Workplane(obj=cq.Compound.makeCompound(w.vals()))))
    return o


PARTS = {"deck": deck, "neck": neck, "cover_R": lambda: cover("R"), "cover_L": lambda: cover("L")}
if __name__ == "__main__":
    for n in sys.argv[1:] or PARTS:
        w = PARTS[n](); so = w.val() if len(w.vals()) == 1 else cq.Compound.makeCompound(w.vals()); bb = so.BoundingBox()
        print(n, "valid", so.isValid(), "solids", len(so.Solids()), "cm3", round(so.Volume() / 1000, 1), "box", [round(v, 1) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)], flush=True)
        cq.exporters.export(cq.Workplane(obj=so), str(OUT / "parts" / f"{n if n.startswith('tooth') else 'study_' + n}.step"))
