"""Box forearm with the tubes up the middle: CAD. Frame and helpers from ../straight/cad.py (checked there).
python cad.py NAME ...   -> out/parts/NAME.step/.stl (world frame)
New here: face wall, `tray` (inner tubes), `lane` (outer tubes), `guide` (upper bend)."""
from __future__ import annotations
import importlib.util, json, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
_s = importlib.util.spec_from_file_location("straight_cad", HERE.parent / "straight" / "cad.py"); V = importlib.util.module_from_spec(_s); sys.modules["straight_cad"] = V; _s.loader.exec_module(V)
import cadquery as cq  # noqa: E402
import shapely.geometry as SH  # noqa: E402
from shapely.ops import unary_union  # noqa: E402
B, L, P, box, cyl, union, csk, pilot, rz, S, ZB, ZTP, ZJ = V.B, V.L, V.P, V.box, V.cyl, V.union, V.csk, V.pilot, V.rz, V.S, V.ZB, V.ZTP, V.ZJ
OUT = HERE / __import__("os").environ.get("OUTDIR", "out"); RT = json.loads((HERE / "routes.json").read_text()); vec = lambda p: cq.Vector(*map(float, p))
BORE, HOLE, WEB = 2.15, 1.2, .38  # tube grooves / strand hole / thinnest wall worth printing (0.2 nozzle)
V.SCREWS["top_plate"] = [(float(np.sign(y)) * (30.4 if abs(y) > 25 else 24.4), z) for y, z in V.SCREWS["top_plate"]]  # clear of the top stops
ZF = -129.0  # lane plate below, fan block above
ZT = -118.5  # top of the tube plate
X0, X1 = S[1], 34.0  # trays: back, front (0.45 mm behind the cover, so the cover keeps the tubes in: no lid)
ZL = -207.0
LANE_SCREWS = [(-6.0, ZL + 3.5), (4.8, ZL + 3.5)]  # right one clear of a tendon
EAR_Y, EAR_Z = (17.2, 23.6), (-121.6, -114.6)
EARS = [(-20.8, -117.6), (20.8, -117.6)]  # 0.8 mm of wall to the tube beside it
RIB_X, RIB_Y = V.RIB_X, V.RIB_Y


def T(F, lay=None): return [dict(v, name=n) for n, v in RT.items() if v["face"] == F and lay in (None, v["layer"])]


def edges(t, end=True):
    """Tube centre line as line/arc edges, from its stop."""
    p, e = np.array(t["stop"]), []
    for a, m, b in t["arcs"]:
        a, m, b = map(np.array, (a, m, b))
        if np.linalg.norm(a - p) > 1e-3: e.append(cq.Edge.makeLine(vec(p), vec(a)))
        if np.linalg.norm(b - a) > 1e-2: e.append(cq.Edge.makeThreePointArc(vec(a), vec(m), vec(b))); p = b
        else: p = a
    q = np.array([*t["corners"][2][:2], -64.0]); e.append(cq.Edge.makeLine(vec(p), vec(q)))
    return e


def pipe(t, r, z_from=None):
    """Round solid along the whole tube."""
    w = cq.Wire.assembleEdges(edges(t)); d = np.array(t["arcs"][0][0]) - np.array(t["stop"]); d = d / np.linalg.norm(d)
    return cq.Solid.sweep(cq.Wire.makeCircle(r, vec(t["stop"]), vec(d)), [], w, True, True)


SEAT = (1.75, 2.15, 5.0)  # tube end hole: narrow end, wide end, length. A 2.0 tube wedges in it; the tendon's push tightens it
MOUTH = (2.9, 2.5)  # funnel in front of it: width, length


def funnel(s, d):
    """Stop shoulder at s: grip taper, then the mouth."""
    return cq.Solid.makeCone(SEAT[0] / 2, SEAT[1] / 2, SEAT[2], vec(s), vec(d)).fuse(cq.Solid.makeCone(SEAT[1] / 2, MOUTH[0] / 2, MOUTH[1], vec(s + d * SEAT[2]), vec(d)))


def boss(t, w, x0, x1):
    """Block round an inner tube's hole that sinks into a pocket of the face wall, so the hole is closed all round."""
    d, s = seat_dir(t), np.array(t["stop"]); a, b = s - d * (1.5 + w - 2), s + d * (SEAT[2] + MOUTH[1] + w - 2); f = lambda p, k: (float(p[1] - k * d[2]), float(p[2] + k * d[1]))
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([f(a, w), f(b, w), f(b, -w), f(a, -w)]).close().extrude(x1 - x0).val()


def seat_dir(t): d = np.array(t["arcs"][0][0]) - np.array(t["drum"]); return d / np.linalg.norm(d)


def stop_cuts(t):
    """Tapered hole that grips the tube's end, its 1.5 shoulder with the strand hole, and an open square slot for the bare strand."""
    d, s, A = seat_dir(t), np.array(t["stop"]), t["layer"] == "A"; e = s - d * 1.5; q = np.array(t["drum"]); f = lambda p, w: (float(p[1] - w * d[2]), float(p[2] + w * d[1])); w = 1.0
    x0, x1 = (X0 - 2, P.G["A"] + 1.0) if A else (P.G["B"] - 1.0, X1 + 1)
    slot = cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([f(q, w), f(e, w), f(e, -w), f(q, -w)]).close().extrude(x1 - x0).val()
    return [funnel(s, d), cyl(s - d * 2, d * 2.5, HOLE / 2), slot]


def pull(F_):
    return [cyl((S[1] - 2, L.col_y(j), L.SUB_Z[j]), (30, 0, 0), P.CUP_R + .22) for j in range(P.N_SUB)]


def cutall(o, cuts):
    """Cut one by one; a cut that breaks the solid is repeated with the tool moved a few hundredths."""
    assert all(c.Volume() > 0 for c in cuts), "empty tool"
    if len(cuts) > 12:  # fast way: groups of tools at once, scraps dropped (check.py clash is the check that nothing was left uncut)
        for i in range(0, len(cuts), 12):
            g = cuts[i:i + 12]; n = o.cut(*g); q = [k for k in n.Solids() if k.Volume() > 5]
            good = n.isValid() and len(q) == 1 and q[0].Volume() > .8 * o.Volume() and all(sum(k.Volume() for k in q[0].intersect(c).Solids()) < .3 for c in g)
            o = q[0] if good else one(o, g)
        return o
    return one(o, cuts)


def one(o, cuts):
    ok = lambda n: n.isValid() and max(q.Volume() for q in n.Solids()) > .6 * o.Volume()
    for c in cuts:
        assert c.isValid() and c.Volume() > 0, "empty tool"
        n = o.cut(c)
        for d in ((.0, .0, .02), (.02, .01, .0), (-.02, -.015, .01), (.01, -.03, -.03), (0, .04, 0), (.05, .05, .02), (-.05, .03, .04)):
            if n.Solids() and ok(n) and n.intersect(c).Volume() < .3: break
            n = o.cut(c.translate(cq.Vector(*d)))
        assert n.Solids() and ok(n) and n.intersect(c).Volume() < .3, "cut failed"
        o = max(n.Solids(), key=lambda q: q.Volume())
    return o


def spike(o):
    """How far the mesh sticks out of the solid's own box: a degenerate face makes a spike in the STL. Must be ~0."""
    V, F = o.tessellate(.05, .2); v = np.array([q.toTuple() for q in V])[np.unique(np.array(F))]; b = o.BoundingBox()
    return float(max(np.abs(v.min(0) - [b.xmin, b.ymin, b.zmin]).max(), np.abs(v.max(0) - [b.xmax, b.ymax, b.zmax]).max()))


def below(): return box(0, 60, -40, 40, -300, ZF)


def lowbend(t):
    """Centre line points of the lower bend (from just before it to 1.5 mm past it)."""
    from paths import dense
    p = dense(np.array(t["poly"]), .5); z0, z1 = t["arcs"][1][0][2] - 1.0, t["arcs"][1][2][2] + 1.5; p = p[(p[:, 2] >= z0) & (p[:, 2] <= z1)][::2]
    return p[np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > .05]]  # a double point gives an empty tool


def xz(pts, y0, y1): return cq.Workplane("XZ", origin=(0, y1, 0)).polyline([(float(x), float(z)) for x, z in pts]).close().extrude(y1 - y0).val()


HW, FL = 1.15, 1.05  # half width of a tube's room (2.3 for a 2.0 tube), centre line to floor


def prof(t, off, past=0.0):
    """Lower bend's centre line in the x-z plane, moved outwards by off."""
    p = lowbend(t)[:, [0, 2]]; u = np.gradient(p, axis=0); u /= np.linalg.norm(u, axis=1)[:, None]; q = p + np.c_[u[:, 1], -u[:, 0]] * off
    return [tuple(k) for k in q] + ([tuple(q[-1] + u[-1] * past)] if past else [])


def channel(t, side, past=17.0):
    """Square channel along the lower bend, open to the outside (1) or the inside (-1)."""
    p = lowbend(t); h = HW if side > 0 else HW + .04; u = p[-1] - p[-2]; p = np.vstack([p, p[-1] + u / np.linalg.norm(u) * past]); q = prof(t, -side * FL, past); far = 60.0 if side > 0 else -20.0
    band = cq.Workplane("YZ", origin=(-25, 0, 0)).polyline([(float(k[1] + h), float(k[2])) for k in p] + [(float(k[1] - h), float(k[2])) for k in p[::-1]]).close().extrude(90).val()
    return band.intersect(xz(q + [(far, q[-1][1]), (far, q[0][1])], -40, 40))


def ramp(t, back, z0, y0, y1, off=-FL):
    """Plain block with a rounded top edge (the bend's radius) that the tube lies on."""
    q = prof(t, off); return xz(q + [(min(back, q[-1][0] - .9), q[-1][1]), (back, q[-1][1] - 2.5), (back, z0), (q[0][0], z0)], y0, y1)


def widths(F, lay):
    """Every inner tube's own strip of the ramp: halfway to its neighbours."""
    ts = sorted((t for t in T(F, lay) if t["slot"] < 6), key=lambda t: np.median(lowbend(t)[:, 1])); y = [float(np.median(lowbend(t)[:, 1])) for t in ts]; m = [y[0] - 1.8] + [(a + b) / 2 for a, b in zip(y, y[1:])] + [y[-1] + 1.8]
    return [(t, m[i], m[i + 1]) for i, t in enumerate(ts)]


def ranges(z, ok):
    """Runs of True in ok -> (first z, last z)."""
    i = np.flatnonzero(np.diff(np.concatenate([[0], ok.astype(int), [0]]))); return [(a, b - 1) for a, b in zip(i[::2], i[1::2]) if b - a > 1]


SPLIT = 26.0  # the tube plate is two trays, back to back: both print on this plane with their room facing up


def half(F, lay): return rz(plate(F, lay), 0 if F == "P" else 180)


def lane(F): return half(F, "B")  # outer tubes
def tray(F): return half(F, "A")  # inner tubes


ZM = -119.4  # the middle of both trays ends here; only the screw blocks and slot 7's ramp go higher
HEAD_X = 29.4  # screw head's seat: 3.4 mm of the outer tray under it (M2 x 12)
MINW = .85  # no wall thinner than this, except right round a tube hole


def poly2(p): return SH.Polygon([(float(a), float(b)) for a, b in p])


def boss2(t, w=2.4):
    """Outline of the block round a tube hole. It ends flush with the tube's stop, so the tendon slot leaves no prongs."""
    d, s = seat_dir(t), np.array(t["stop"]); a, b = s - d * 1.5, s + d * (SEAT[2] + MOUTH[1] + w - 2); f = lambda p, k: (p[1] - k * d[2], p[2] + k * d[1])
    return poly2([f(a, w), f(b, w), f(b, -w), f(a, -w)]).intersection(SH.box(-21.8, -300, 21.8, 0))


def corridor(t):
    """Outline of the room one tube needs, from its funnel to past the lower bend."""
    from paths import arc
    d = seat_dir(t); p0 = np.array(t["stop"]); p0 = p0 + d * min(SEAT[2] + MOUTH[1], (np.array(t["arcs"][0][0]) - p0) @ d); C, Tt = np.array(t["corners"][0]), np.array(t["corners"][1]); e = (Tt - C) / np.linalg.norm(Tt - C); q = [p0]
    if (np.array(t["arcs"][0][0]) - p0) @ d > .05: q.append(np.array(t["arcs"][0][0]))
    q += [k for k in arc(*(np.array(k) for k in t["arcs"][0]), t["R"], 10) if (k - q[-1]) @ d > .05] + [Tt + e * 6]
    return SH.LineString([(k[1], k[2]) for k in q]).buffer(HW, cap_style="flat", join_style="mitre")


def opened(g, r): return g.buffer(-r, join_style="mitre").buffer(r, quad_segs=3)
def closed(g, r): return g.buffer(r, quad_segs=3).buffer(-r, join_style="mitre")


def slab(g, x0, x1):
    """Outline (y, z) -> plain plate from x0 to x1."""
    o = []
    for p in getattr(g, "geoms", [g]):
        if p.area < 1.0: continue
        p = p.simplify(.03); w = lambda r: cq.Wire.makePolygon([cq.Vector(x0, *c) for c in list(r.coords)[:-1]], close=True)
        o.append(cq.Solid.extrudeLinear(w(p.exterior), [w(r) for r in p.interiors], cq.Vector(x1 - x0, 0, 0)))
    return o


def outline(F, lay):
    """Both trays share one simple outline; each adds only the blocks round its own tube holes."""
    t7 = next(t for t in T(F, "B") if t["slot"] == 7)
    g = [SH.box(-11.5, ZL, 11.5, ZM), SH.box(-21.8, -141.0, 21.8, ZM)] + [boss2(t) for t in T(F, lay)]
    for s in (-1, 1): g.append(poly2([(s * 15.2, ZM - 5), (s * 21.8, -125.4), (s * 24.0, -123.2), (s * 24.0, EAR_Z[1]), (s * 15.2, EAR_Z[1])]))  # screw blocks
    if lay == "B": q = lowbend(t7); g.append(SH.box(-19.6, ZM - 5, float(q[-1][1]) + 1.25, float(q[-1][2]) - 1.2))  # slot 7 turns in higher up
    hole = unary_union([SH.Point(L.col_y(j), L.SUB_Z[j]).buffer(P.CUP_R + .12, quad_segs=24) for j in range(P.N_SUB)])
    return opened(closed(unary_union(g), 1.5).difference(hole), MINW / 2 + .1)


def plate(F, lay):
    """One tube tray: a plain plate with one open room for its 8 loose tubes, a funnel hole at every tube end and (outer tray) the ramp the tubes bend over."""
    A = lay == "A"; ts = T(F, lay); O = outline(F, lay); cor = unary_union([corridor(t) for t in ts]); bs = unary_union([boss2(t) for t in ts])
    R = closed(cor, 2.3).difference(bs).union(cor); W = O.difference(R)
    W = unary_union([k for k in getattr(opened(W, MINW / 2), "geoms", [opened(W, MINW / 2)]) if k.area > 8] + [bs.intersection(O).difference(cor)])  # thin walls go, the holes' blocks stay
    x0, xf, x1 = (X0, P.G["A"] + FL, SPLIT) if A else (SPLIT, P.G["B"] - FL, X1)
    parts = slab(O, xf, x1) + slab(W, x0, xf + .01) if A else slab(O, x0, xf) + slab(W, xf - .01, x1)
    if A: parts += [k for t in ts for k in slab(boss2(t).intersection(O), X0 - .6, X0 + .01)]
    cuts = pull(F) + [c for t in ts for c in stop_cuts(t)]
    if not A:
        for t, y0, y1 in widths(F, "B"):  # the ramp: every tube's strip is cut down to its own bend, no walls between
            q = prof(t, -FL); low = np.interp(ZM, [k[1] for k in q], [k[0] for k in q]) - SPLIT < .8; cuts.append(xz(q + [(q[-1][0] - .4 * 1.5, q[-1][1] + 1.5), (60.0, q[-1][1] + 1.5), (60.0, q[0][1])], y0, y1))
            if low: cuts.append(box(SPLIT - 1, 60, y0, y1, ZM - 1.1, ZM + 5))
        cuts.append(box(29.7, 60, -30, 0, ZJ - .15, -100))  # passes under the transition's edge when the tray comes out
        t7 = next(t for t in ts if t["slot"] == 7); p = lowbend(t7); q = prof(t7, -FL, 17.0); up = [k for k in p if k[2] > ZM - 1]
        cuts.append(cq.Workplane("YZ", origin=(-25, 0, 0)).polyline([(float(k[1]), float(k[2])) for k in up] + [(float(up[-1][1] + 9), float(up[-1][2])), (float(up[0][1] + 9), float(up[0][2]))]).close().extrude(90).val().intersect(xz(q + [(60, q[-1][1]), (60, q[0][1])], -40, 0)))
    cuts += [channel(t, -1 if t["layer"] == "A" else 1) for t in T(F) if t["slot"] >= 6 or t["layer"] == lay]
    for y, z in LANE_SCREWS + EARS: cuts += [cyl((X0 - 1, y, z), (20, 0, 0), P.CSK["clear_d"] / 2), cyl((HEAD_X, y, z), (20, 0, 0), 2.3)]
    inside = lambda b: b.xmin < SPLIT - .02 if A else b.xmax > SPLIT + .02  # by its box: a boolean here once skipped two holes silently
    return one(union(parts).clean(), [c for c in cuts if inside(c.BoundingBox())]).clean()


GZ = (-75.6, -72.35, -68.1)  # top guide: bottom, shoulder under the transition's roof, top
GSCREW = [(-12.2, 0.0), (12.2, 0.0)]


def guide():
    """One small comb for all 32 tubes at the upper bend. The two faces push it in opposite directions, so the forces cancel in it."""
    o = union([box(-10.2, 10.2, -13.2, 13.2, GZ[0], GZ[1]), box(-6.2, 6.2, -12.2, 12.2, GZ[1] - .1, GZ[2]), box(-15.0, 15.0, -3.6, 3.6, GZ[0], GZ[1])])
    cuts = [cyl((x, y, GZ[0] - 1), (0, 0, 10), P.CSK["clear_d"] / 2) for x, y in GSCREW]
    for F in "PN": cuts += [pipe(t, BORE / 2) if F == "P" else rz(pipe(t, BORE / 2), 180) for t in T(F)]
    pos = []; Z = np.arange(GZ[0] - 1.0, GZ[2] + .6, .5)
    for t in T("P") + T("N"):
        p = np.array(t["poly"]); k = np.argsort(p[:, 2]); q = np.array([np.interp(Z, p[k, 2], p[k, i]) for i in (0, 1)]).T; pos.append(q if t["face"] == "P" else -q)
    for i in range(32):  # where two tubes come too close for a printable wall, their holes become one slot
        for j in range(i):
            for m, n in ranges(Z, np.linalg.norm(pos[i] - pos[j], axis=1) - BORE < WEB):
                w = []
                for k in (m, n):
                    a, b = pos[i][k], pos[j][k]; u = (b - a) / np.linalg.norm(b - a); v = np.array([-u[1], u[0]]) * 1.0; w.append(cq.Wire.makePolygon([cq.Vector(*c, Z[k]) for c in (a + v, b + v, b - v, a - v)], close=True))
                cuts.append(cq.Solid.makeLoft(w, True))
    return cutall(o, cuts)


def transition(): return V.PARTS["transition"][0]().cut(union([cyl((-y, x, GZ[1] - 1), (0, 0, 4.6), P.PILOT / 2) for x, y in GSCREW]))


def face(F):
    zc = ZF - .3
    parts = [box(S[0], S[1], -V.FY, V.FY, ZB + V.END, ZJ - V.END), box(RIB_X, S[0] + .01, -RIB_Y, RIB_Y, ZB + B.RIM_T + .3, zc)]
    parts.append(box(S[1] - .01, S[1] + 4.0, -7.5, 7.5, ZL - 3.2, ZL - .1))  # ledge: carries the tubes' push
    parts += [box(16.6, S[0] + .01, *sorted((s * (EAR_Y[0] - .2), s * EAR_Y[1])), *EAR_Z) for s in (-1, 1)]
    cuts = [box(S[0] - 1, S[1] + 1, -14.5, 14.5, zc, ZJ + 1)]
    cuts += [box(S[0] - 1, S[1] + 1, *sorted((s * 31.2, s * 40)), ZJ - 8.3, ZJ + 1) for s in (-1, 1)]
    for j, z in enumerate(L.SUB_Z): cuts.append(cyl((S[0] - .5, L.col_y(j), z), (S[1] - S[0] + 1, 0, 0), P.POCKET_R))
    for y, z in LANE_SCREWS + EARS: cuts.append(cyl((S[1] + .01, y, z), (-6.0, 0, 0), P.PILOT / 2))
    for y, z in V.PILLARS:
        parts.append(box(S[1] - .01, P.COVER_IN, y - 2.9, y + 2.9, z - 4, z + 4)); cuts.append(cyl((P.COVER_IN + .01, y, z), (-6.5, 0, 0), P.PILOT / 2))
    for row in V.SCREWS.values():
        for y, z in row: cuts += csk((S[1], y, z), (-1, 0, 0), S[1] - S[0])
    o = union(parts).cut(union(cuts)); lim = box(S[0] + .05, S[1], -40, 40, -300, 0)  # inner tubes' lower bend: grooves in the wall's top edge
    o = o.fuse(box(15.0, S[1], -10.2, 10.2, -131.4, zc), *[ramp(t, 15.0, zc - 1, max(y0, -10.2), min(y1, 10.2)).intersect(box(15.0, S[1], -40, 40, -300, 0)) for t, y0, y1 in widths(F, "A")])  # 5 mm deeper in the middle: no other support there
    for t in T(F, "A"):
        if t["slot"] >= 6: q = lowbend(t)[:, 1]; o = o.fuse(ramp(t, S[0] + .05, zc - 1, float(q.min()) - 1.8, float(q.max()) + 1.8).intersect(lim))
    o = cutall(o.clean(), [channel(t, 1) for t in T(F, "A")] + [boss(t, 2.65, X0 - .95, X0 + 9) for t in T(F, "A")])
    return o if F == "P" else rz(o, 180)


def cover(F):
    """V3's cover without driver holes for the wall screws: the cover always comes off first, and the bottom holes broke through its edge."""
    keep, V.BR_SCREWS, V.SCREWS = (V.BR_SCREWS, V.SCREWS), [], {}
    old = V.R; V.R = {n: dict(v, face=v["face"], slot=v["slot"]) for n, v in RT.items()}
    try: return V.soft(lambda: V.cover(F))()
    finally: (V.BR_SCREWS, V.SCREWS), V.R = keep, old


def side():
    """V3's side wall with a wider cable window: the rail behind it fills x +-4, so 8 flat cables need the room beside it."""
    return V.PARTS["side"][0]().cut(box(-14.2, 14.2, 30, 45, ZB + B.RIM_T, -219.9))


PARTS = {k: v for k, v in V.PARTS.items() if not k.startswith(("face", "bridge", "rod_comb", "cover"))}
PARTS["side"] = (side, V.PARTS["side"][1]); PARTS["guide"] = (guide, True); PARTS["transition"] = (transition, V.PARTS["transition"][1])
for _f in "PN":
    for _n, _g in (("face", face), ("lane", lane), ("tray", tray), ("cover", cover)): PARTS[f"{_n}_{_f}"] = ((lambda g=_g, f=_f: g(f)), True)
SHARED = [k for k in V.PARTS if k in PARTS and not k.startswith(("face", "cover", "top_plate", "side", "transition"))]  # unchanged parts: read from ../straight/out


def load(n):
    d = (HERE.parent / "straight" if n in SHARED else HERE) / "out" / "parts"
    return rz(cq.importers.importStep(str(d / f"{n}.step")).val().translate(cq.Vector(*-B.W)), -90)


def tubes(F):
    """Tubes with their ends squeezed to the tapered hole."""
    o = {}
    for t in T(F):
        d, s = seat_dir(t), t["stop"]; k = cyl(np.array(s) - d, d * 4.1, 1.3).cut(cq.Solid.makeCone(SEAT[0] / 2 - .01, SEAT[1] / 2 - .01, SEAT[2], vec(s), vec(d)))  # only where the hole is narrower than the tube
        o[t["name"]] = rz(max(pipe(t, 1.0).cut(k).Solids(), key=lambda q: q.Volume()), 0 if F == "P" else 180)
    return o
def bares(F): return {t["name"]: rz(cyl(np.array(t["drum"]), np.array(t["stop"]) - np.array(t["drum"]), .25), 0 if F == "P" else 180) for t in T(F)}


if __name__ == "__main__":
    for n in sys.argv[1:]:
        t = time.time(); s = PARTS[n][0](); sp = spike(s); bb = s.BoundingBox(); vols = sorted((round(q.Volume(), 1) for q in s.Solids()), reverse=True)
        print(f"{n:9s} valid {s.isValid()} solids {vols[:6]} {s.Volume() / 1000:.1f} cm3  {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}  z {bb.zmin:.1f}..{bb.zmax:.1f}  {time.time() - t:.0f} s{'  MESH SPIKE' if sp > .3 else ''}", flush=True)
        if len(vols) > 1: s = max(s.Solids(), key=lambda q: q.Volume())
        B.export(s, n, OUT / "parts", PARTS[n][1])
