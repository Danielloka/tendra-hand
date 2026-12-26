"""Take-down cartridge forearm (CadQuery). Wrist frame while building, V1 world frame in out/.

Two cartridges (back +Y, palm -Y), 8 servos each, interleaved. A cartridge holds servos, spools and every strand
guide (18G steel eyelets). It sits on a wedge seat of the neck; free it and it swings out on its own tendons.
"""
import json, sys, time
import cadquery as cq
from strings import *
import parts as FP

NAME = "E_tilt10_y15"
D = json.loads((HERE / "out" / f"layout_{NAME}.json").read_text())
CFG = {k: tuple(v) if isinstance(v, list) else v for k, v in D["cfg"].items()}
SV = inline(**CFG)
V = cq.Vector
RAIL_X, RAIL_Y = (29.6, 35.2), (1.5, 24.0)
Z_TOP, Z_BOT = -131.5, -253.5  # seat height / cap joint
HARP_T = 5.0
SEAT_DEG = 25.0  # wedge seat, rising outward: steeper than the strands (~18 deg), so sliding out slackens them
COL_X, COL_Y = (30.5, 37.9), (15.5, 24.0)
HX, HY, T = 39.4, 40.0, 2.4  # cover: half width, half depth, wall
EYE_OD, EYE_ID = 1.27, 0.84  # 18G hypotube, the stock of the thumb guides
M3I = (2.0, 5.7)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), V(min(x0, x1), min(y0, y1), min(z0, z1)))


def cyl(p, d, h, r):
    return cq.Solid.makeCylinder(r, h, V(*map(float, p)), V(*map(float, d)))


def rod(a, b, r):
    return cyl(a, b - a, float(np.linalg.norm(b - a)), r)


def fuse(*s):
    return s[0].fuse(*s[1:]) if len(s) > 1 else s[0]


def safe_cut(b, tools):
    """OCC sometimes loses the body in a many-tool cut: cut in small groups and stop if the volume collapses."""
    for i in range(0, len(tools), 12):
        n = b.cut(*tools[i:i + 12])
        if n.Volume() < .5 * b.Volume():
            n = b
            for t in tools[i:i + 12]:
                m = n.cut(t)
                if m.Volume() < .5 * n.Volume():
                    m = n.cut(t.moved(cq.Location(V(.013, .017, .011))))
                assert m.Volume() > .5 * n.Volume(), "boolean lost the body"
                n = m
        b = n
    return b


def frame_of(s):
    """Servo frame -> wrist frame."""
    return cq.Plane(origin=tuple(s["o"]), xDir=tuple(s["ex"]), normal=tuple(s["ez"]))


def place(shape, s):
    return shape.moved(cq.Location(frame_of(s)))


def lbox(s, x0, x1, y0, y1, z0, z1):
    return place(box(x0, x1, y0, y1, z0, z1), s)


def lcyl(s, x, y, z0, z1, r):
    return place(cyl((x, y, z0), (0, 0, 1), z1 - z0, r), s)


def slot(a, b, f, w=1.5, out=45.0):
    """Outward-open slot for one straight strand piece."""
    d = unit(b - a); a = a - d * 0.3; b = b + d * 0.3
    n = unit(np.cross(d, [0, f, 0.0]))
    y = np.array([0, f, 0.0])
    pts = [a - y * 0.8, b - y * 0.8, b + y * out, a + y * out]
    face = cq.Face.makeFromWires(cq.Wire.makePolygon([V(*map(float, p - n * w / 2)) for p in pts], close=True))
    return cq.Solid.extrudeLinear(face, V(*map(float, n * w)))


STR = [dict(a, path=np.array(a["path"])) for a in D["strands"]]


def guides(a):
    """(point, bisector, kind) of the strand's eyelets; the comb one last."""
    p = a["path"]; out = []
    for j in range(1, len(p)):
        u = unit(p[j] - p[j - 1]); v = unit(p[j + 1] - p[j]) if j + 1 < len(p) else np.array([0, 0, 1.0])
        kind = "comb" if j == len(p) - 1 else "harp" if abs(p[j, 2] + 129) < .1 else "lane" if p[j, 2] < -129 else "corner"
        out.append((p[j], unit(u + v), kind))
    return out


def frame(f):
    """The printed cartridge frame (face f)."""
    own = [s for s in SV if s["face"] == f]; oth = [s for s in SV if s["face"] != f]
    st = [a for a in STR if SV[a["servo"]]["face"] == f]
    Y = lambda y: f * y
    b = box(-RAIL_X[0] - .1, RAIL_X[0] + .1, Y(8.0), Y(20.0), Z_BOT + 1.5, Z_TOP)
    cuts = []
    for s in own:
        g = .2
        cuts += [lbox(s, P.HLS_X0 - g, P.HLS_X1 + g, -6 - g, 6 + g, -60, .15),
                 lbox(s, P.HLS_TAB_X[0] - g, P.HLS_TAB_X[1] + g, -6 - g, 6 + g, -60, P.HLS_TAB_Z[1]),
                 lcyl(s, 0, 0, -1, 40, 4.8), lcyl(s, 0, 0, 3.3, 40, 9.6), lcyl(s, 0, 0, 11.3, 40, 11.1)]
        if s["level"]:  # room for the spacer bar and the upper servo's tab above this servo's short tab: already open
            pass
        for x in P.HLS_HOLE_X:
            for y in (-3.25, 3.25):
                cuts.append(lcyl(s, x, y, P.HLS_TAB_Z[1] - 1, 2.6, .8))
    for s in oth:  # the other cartridge's cases, and their way in
        x = s["o"][0]
        cuts.append(box(x - 6.35, x + 6.35, Y(0), Y(15.6), -300, Z_TOP + 1))
    b = b.cut(*cuts)
    sl = [slot(a["path"][i], a["path"][i + 1], f) for a in st for i in range(len(a["path"]) - 1) if a["path"][i, 2] < -130]
    b = b.cut(*sl)
    # rails with a wedge seat and a screw tab
    t = math.tan(math.radians(SEAT_DEG))
    add = []
    for sx in (-1, 1):
        r = box(sx * RAIL_X[0], sx * RAIL_X[1], Y(RAIL_Y[0]), Y(RAIL_Y[1]), Z_BOT, -120)
        add.append(r)
        add.append(box(sx * (RAIL_X[0] + .9), sx * RAIL_X[1], Y(RAIL_Y[1] - .01), Y(RAIL_Y[1] + 3.4), -146, -119))
    harp = fuse(box(-RAIL_X[0] - .5, RAIL_X[0] + .5, Y(15.6), Y(31.0), Z_TOP - .01, Z_TOP + HARP_T),
                box(-13.3, 13.3, Y(10.2), Y(16), Z_TOP - .01, Z_TOP + HARP_T))
    add.append(harp)
    towers = []
    for a in st:
        for p, d, k in guides(a):
            if k == "lane":
                q = min((o["o"][0] for o in own), key=lambda x: abs(x - p[0])); sg = np.sign(p[0] - q)  # thick on the side away from the spool
                towers.append(box(p[0] - sg * 1.7, p[0] + sg * 3.4, Y(15.7), p[1] + f * 2.0, p[2] - 3.6, p[2] + 2.6))
            elif k == "corner":
                sx = np.sign(p[0])
                x0, x1 = sorted((sx * max(13.9, abs(p[0]) - 1.7) if abs(p[0]) > 15.6 else sx * 12.4, p[0] + sx * 6.5))
                zt = p[2] + 2.5
                towers.append(cq.Workplane("YZ", origin=(x0, 0, 0)).polyline([(Y(15.6), Z_TOP + 1), (Y(31.0), Z_TOP + 1), (Y(31.0), Z_TOP + 5), (p[1] + f * 3.0, zt), (Y(15.6), zt)]).close().extrude(x1 - x0).val())
    v0 = b.Volume(); b = b.fuse(*add)
    for q in towers: b = b.fuse(q)
    assert b.Volume() > v0
    # wedge seat: the rail top rises toward the outside
    cut = []
    for sx in (-1, 1):
        w = cq.Workplane("YZ", origin=(sx * RAIL_X[0] if sx > 0 else -RAIL_X[1] - 1, 0, 0)).polyline(
            [(Y(0), Z_TOP - 5), (Y(COL_Y[0] - .4), Z_TOP - 5), (Y(COL_Y[0] - .4), Z_TOP - .2), (Y(RAIL_Y[1]), Z_TOP - .2 + (RAIL_Y[1] - COL_Y[0] + .4) * t),
             (Y(RAIL_Y[1]), -90), (Y(0), -90)]).close().extrude(RAIL_X[1] - RAIL_X[0] + 1).val()
        cut.append(w)
        cut.append(cyl((sx * 33.0, Y(RAIL_Y[1] - 1), -124.5), (0, f, 0), 10, 1.7))
        cut.append(cyl((sx * 32.4, Y(12.0), Z_BOT - 1), (0, 0, 1), M3I[1] + 1, M3I[0]))
        for z in (-150.0, -243.0):
            cut.append(cyl((sx * (RAIL_X[1] + 1), Y(14.0), z), (-sx, 0, 0), M3I[1] + 1, M3I[0]))
    for s in own:
        cut.append(lcyl(s, 0, 0, 3.45, 40, 9.35)); cut.append(lcyl(s, 0, 0, 11.3, 40, 10.8))
    for a in st:
        for i in range(len(a["path"]) - 1):
            cut.append(rod(a["path"][i], a["path"][i + 1], .65))
        for p, d, k in guides(a)[:-1]:
            cut.append(cyl(p - d * 5, d, 10, EYE_OD / 2 + .04))
    b = safe_cut(b, cut).intersect(shell(T + .25)).clean()
    assert b.Volume() > 5e4
    S = sorted(b.Solids(), key=lambda s: -s.Volume())
    print(f"  frame {f:+d}: solids {[round(s.Volume(), 1) for s in S][:6]} valid {S[0].isValid()}")
    return S[0], S[1:]


def superell(z, hx, hy, n=4.0, m=48):
    t = np.linspace(0, 2 * math.pi, m, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    pts = [V(float(np.sign(a) * hx * abs(a) ** (2 / n)), float(np.sign(b_) * hy * abs(b_) ** (2 / n)), z) for a, b_ in zip(c, s)]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


SEC = [(-253.2, HX, HY, 4), (-140.0, HX, HY, 4), (-104.0, HX, 34.5, 6), (-68.0, HX, 27.0, 8)]  # z, half x, half y, roundness


def shell(off):
    lo = cq.Solid.extrudeLinear(superell(SEC[0][0], HX - off, HY - off), [], V(0, 0, SEC[1][0] - SEC[0][0]))
    up = cq.Solid.makeLoft([superell(z, x - off, y - off, n) for z, x, y, n in SEC[1:]], True)
    return lo.fuse(up)


def cover(f):
    own = [s for s in SV if s["face"] == f]
    o, i = shell(0), shell(T)
    c = o.cut(i)
    boss = [lcyl(s, 0, 0, P.Z["bearing"][0], 26.5, P.BOSS_D / 2) for s in own]
    c = c.fuse(*[q.intersect(o) for q in boss])
    half = box(-60, 60, f * .3, f * 60, -260, -60)
    c = c.intersect(half)
    cut = []
    for s in own:
        cut += [lcyl(s, 0, 0, P.Z["bearing"][0] - 1, P.Z["bearing"][1], P.BEAR_POCKET_D / 2), lcyl(s, 0, 0, 10, 40, P.SHOULDER_HOLE_D / 2)]
    cut += [box(sx * 30, sx * 60, -15.4, 15.4, -134.5, -60) for sx in (-1, 1)]  # the wrist modules' own faces show
    cut += [box(sx * 37.8, sx * 60, -19.9, 19.9, -134.5, -60) for sx in (-1, 1)]  # and their lips
    cut.append(box(-60, 60, 0, f * 60, -70.5, -60))
    for sx in (-1, 1):
        for z in (-150.0, -243.0):
            cut.append(cyl((sx * 30, f * 14.0, z), (sx, 0, 0), 20, 1.7)); cut.append(cyl((sx * 38.2, f * 14.0, z), (sx, 0, 0), 20, 3.1))
        for k in range(8):  # exhaust slots high on the sides
            cut.append(box(sx * 30, sx * 60, f * 3.5, f * 9.5, -170 + 4.5 * k - .9 - 0, -170 + 4.5 * k + .9))
    c = c.cut(*cut).clean()
    S = sorted(c.Solids(), key=lambda s: -s.Volume())
    print(f"  cover {f:+d}: solids {[round(s.Volume(), 1) for s in S][:5]} valid {S[0].isValid()}")
    return S[0]


def neck():
    """Bolts under the wrist's comb plate; four columns down beside the modules; comb eyelets."""
    t = math.tan(math.radians(SEAT_DEG))
    ps = [box(-13.4, 13.4, -23.9, 23.9, -77, -68)]
    for f in (1, -1):
        ps.append(box(-COL_X[1], COL_X[1], f * COL_Y[0], f * COL_Y[1], -73, -68))
        for sx in (-1, 1):
            c = cq.Workplane("YZ", origin=(COL_X[0] if sx > 0 else -COL_X[1], 0, 0)).polyline(
                [(f * COL_Y[0], -68), (f * COL_Y[0], Z_TOP), (f * COL_Y[1], Z_TOP + (COL_Y[1] - COL_Y[0]) * t), (f * COL_Y[1], -68)]).close().extrude(COL_X[1] - COL_X[0]).val()
            ps.append(c)
    n = fuse(*ps)
    cut = []
    for x, y in P.WP.INTERFACE_BOLTS:
        cut.append(cyl((x, y, -80), (0, 0, 1), 20, 1.7))
    for f in (1, -1):
        for sx in (-1, 1):
            cut.append(cyl((sx * 33.0, f * (COL_Y[1] + .1), -124.5), (0, -f, 0), M3I[1] + .1, M3I[0]))
    for a in STR:
        p, d, _ = guides(a)[-1]
        q = a["path"][-2]
        cut.append(rod(q, p, .7)); cut.append(cyl(p - d * 6, d, 12, EYE_OD / 2 + .04))
    n = n.cut(*cut).intersect(shell(T + .25)).cut(*[rod(a["path"][-2], a["path"][-1], .75) for a in STR]).clean()
    S = sorted(n.Solids(), key=lambda s: -s.Volume())
    print("  neck: solids", [round(s.Volume(), 1) for s in S][:5], S[0].isValid())
    return S[0]


def cap():
    """End cap: holds both cartridges on their seats, carries a 40 x 10 fan inside."""
    w = superell(-267.5, HX, HY); c = cq.Solid.extrudeLinear(w, [], V(0, 0, 13.7))
    cut = [box(-20.2, 20.2, -20.2, 20.2, -264.5, -250), box(-26, 26, -14, 14, -257.5, -250)]
    for k in range(-7, 8):
        h = math.sqrt(max(18.5**2 - (2.5 * k) ** 2, 0)) if abs(k) < 7.4 else 0
        if h > 2: cut.append(box(2.5 * k - .8, 2.5 * k + .8, -h, h, -270, -260))
    for sx in (-1, 1):
        for sy in (-1, 1):
            cut.append(cyl((sx * 32.4, sy * 12, -270), (0, 0, 1), 20, 1.7)); cut.append(cyl((sx * 32.4, sy * 12, -270), (0, 0, 1), 9.5, 3.1))
            cut.append(cyl((sx * 16, sy * 16, -270), (0, 0, 1), 20, 1.7))
    c = c.cut(*cut)
    c = c.cut(box(-3, 3, 20, 26, -270, -250)).clean()
    S = c.Solids(); print("  cap: solids", len(S), S[0].isValid())
    return S[0]


def spacer():
    b = box(P.HLS_X1 + .35, P.HLS_TAB_X[1] - .1, -5.8, 5.8, 0, 3.2)
    for y in (-3.25, 3.25): b = b.cut(cyl((P.HLS_HOLE_X[1], y, -1), (0, 0, 1), 6, 1.2))
    return b


def bought():
    out = {}
    hub, ten, horn, sv, br, scr = [q().val() for q in (FP.hub, FP.tensioner, FP.horn, FP.hls3606m, FP.tip_bearing, FP.centre_screw)]
    sp = spacer()
    for i, s in enumerate(SV):
        out[f"servo_{i:02d}"] = place(sv, s); out[f"hub_{i:02d}"] = place(hub, s); out[f"tensioner_{i:02d}"] = place(ten, s)
        out[f"horn_{i:02d}"] = place(horn, s); out[f"tipbrg_{i:02d}"] = place(br, s)
        if s["level"] < 3:  # between this servo's long-end tab (below, inside) and the next servo's short-end tab
            out[f"spacer_{i:02d}"] = place(sp.translate(V(0, 0, P.HLS_TAB_Z[0] - 3.28)), s)
    for a in STR:
        p = a["path"]
        out["strand_" + a["name"]] = cq.Compound.makeCompound([rod(p[i], p[i + 1], .2) for i in range(len(p) - 1)])
        for j, (q, d, k) in enumerate(guides(a)):
            out[f"eye_{a['name']}_{j}_{k}"] = cyl(q - d * 2.5, d, 5, EYE_OD / 2).cut(cyl(q - d * 3, d, 6, EYE_ID / 2))
    return out


if __name__ == "__main__":
    t0 = time.time(); O = HERE / "out" / "parts"; O.mkdir(parents=True, exist_ok=True)
    PR = {}
    for f, n in ((1, "back"), (-1, "palm")):
        PR[f"frame_{n}"], junk = frame(f); print("   dropped", [round(j.Volume(), 1) for j in junk], round(time.time() - t0))
        PR[f"cover_{n}"] = cover(f); print("  ", round(time.time() - t0), "s", flush=True)
    PR["neck"] = neck(); PR["cap"] = cap(); PR["spacer_bar"] = spacer()
    W0 = V(*P.W)
    for k, v in PR.items():
        w = v if k == "spacer_bar" else v.translate(W0)
        cq.exporters.export(cq.Workplane(obj=w), str(O / f"{k}.step")); cq.exporters.export(cq.Workplane(obj=v), str(O / f"{k}.stl"), tolerance=.05, angularTolerance=.2)
        bb = v.BoundingBox(); print(f"  {k}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}, {v.Volume() / 1000:.1f} cm3, valid {v.isValid()}, solids {len(v.Solids())}")
    print(round(time.time() - t0), "s")
