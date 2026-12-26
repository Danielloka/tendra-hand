"""Spools-outside forearm CAD, version 2 "slim" (concept study, 2026-12-19).

Run:  uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python \
          hardware/cad/forearm_outside/build.py --parts      (printed parts)
      ... build.py --asm                                       (assembly + display + summary)

Parts (built in the design frame, spool faces +-x, then turned 90 deg about z into the wrist frame; V1 world frame
in the files): spine, beam (x 2), face (x 2: wall + stop blocks + pillars), side (x 2: wall + corner posts, the
servo cables run inside), cover (x 2: the 8 tip bearings of a face), top_plate (+ the wrist modules' stands),
bottom_cap, transition. The x 2 parts are one part turned 180 deg.
Read params.py first (concept, frames), then layout.py (module path, fan). Version 1 is in study/v1/.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import guides as GD  # noqa: E402
import layout as L  # noqa: E402
import params as P  # noqa: E402

OUT = HERE / "out"


def _load(name: str, path: Path):
    import importlib.util

    sp = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(sp)
    keep = sys.modules.get("params")
    sys.modules["params"] = P.FA  # the forearm's parts.py reads its own params
    try:
        sp.loader.exec_module(m)
    finally:
        sys.modules["params"] = keep
    return m


FPT = _load("tendra_forearm_parts", HERE.parent / "forearm" / "parts.py")  # the spool's own parts (arrow, key)
SPOOL_PARTS = HERE.parent / "forearm" / "out" / "parts"
SPOOL_FILES = ["hls3606m", "horn", "hub", "tensioner", "tip_bearing"]
W = np.array(P.W)
GRIP_BORE, STRAND_BORE = 2.1, 1.2
ZB, ZT = L.BOTTOM, L.TOP_PLATE[1]
ZW = GD.COMB_Z0  # the walls and covers rise to the comb plate's underside (owner 2026-12-20: one flat comb plate)
ZC = GD.COMB_Z0 + GD.COMB_T  # comb plate top = the transition's base
RIM_T = 5.0  # bottom cap's inner rim (the walls screw onto it); 5 so the screws sit 1.3 above the panels' edge
S = P.SKIN
SY = P.SIDE_Y


# -----------------------------------------------------------------------------------------------------
# helpers
# -----------------------------------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(p0, d, r):
    d = np.asarray(d, float)
    h = float(np.linalg.norm(d))
    return cq.Solid.makeCylinder(r, h, cq.Vector(*map(float, p0)), cq.Vector(*(d / h)))


def rz(shape, deg: float):
    return shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), deg) if deg % 360 else shape


def rx180(shape):
    return shape.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)


def tz(shape, z):
    return shape.translate(cq.Vector(0, 0, z))


def union(shapes):
    shapes = [s for s in shapes if s is not None]
    out = shapes[0]
    if len(shapes) > 1:
        out = out.fuse(*shapes[1:]).clean()
    return out


def rounded_rect_wire(hx, y0, y1, z, r):
    f = cq.Sketch().rect(2 * hx, y1 - y0).vertices().fillet(r)
    return f._faces.Faces()[0].outerWire().translate(cq.Vector(0, (y0 + y1) / 2, z))


def rounded_box(hx, hy, z0, z1, r):
    return (
        cq.Workplane("XY", origin=(0, 0, z0))
        .rect(2 * hx, 2 * hy)
        .extrude(z1 - z0)
        .edges("|Z")
        .fillet(r)
        .val()
    )


def to_world(shape, turn: bool = True):
    s = rz(shape, 90) if turn else shape
    return s.translate(cq.Vector(*W))


def sweep_tube(pts, r):
    pts = L.dense(np.asarray(pts, float), 2.0)  # a spline through sparse points bulges off the path (2026-12-20)
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 0.4:
            keep.append(i)
    pts = pts[keep]
    if len(pts) == 2:
        return cyl(pts[0], pts[1] - pts[0], r)
    try:
        path = cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*p) for p in pts])])
        t0 = pts[1] - pts[0]
        prof = cq.Wire.makeCircle(r, cq.Vector(*pts[0]), cq.Vector(*(t0 / np.linalg.norm(t0))))
        return cq.Solid.sweep(prof, [], path, True, True)
    except Exception:  # noqa: BLE001
        segs = [cyl(a, b - a, r) for a, b in zip(pts[:-1], pts[1:]) if np.linalg.norm(b - a) > 1e-3]
        return cq.Compound.makeCompound(segs)


def csk(p, d, t):
    """Plain Ø2.4 clearance hole for an M2 pan-head screw (owner 2026-12-20: no countersinks, no curves): p = point
    on the outer surface (the head sits there), d = into the part, t = this part's thickness along d."""
    p, d = np.asarray(p, float), np.asarray(d, float) / np.linalg.norm(d)
    return [cyl(p - 0.3 * d, (t + 0.6) * d, P.CSK["clear_d"] / 2)]


def pilot(p, d, depth=6.0):
    """Self-tapping pilot in the mating part: p = its surface, d = into it."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    return cyl(np.asarray(p, float) - 0.01 * d, (depth + 0.01) * d, P.CSK["pilot_d"] / 2)


def face_screws(row: str) -> list:
    """(y, z) of the face wall's screws for row 'top_plate' | 'bottom_rim' | 'side_pads' (+x face)."""
    return [tuple(v) for v in GD.guides()["screws"][row]]


def both_faces(pts):
    """+x face (y, z) list -> [(sx, y, z)] for both faces (the -x face is the +x face turned 180 deg)."""
    return [(1, y, z) for y, z in pts] + [(-1, -y, z) for y, z in pts]


# the comb plate's 4 vertical screws into the side walls (local x, y)
COMB_PAD = {"x": 9.0, "y": 42.7, "h": 9.0}  # pads at the side walls' tops, over the servo-cable room
POST_TOP_XY = [(sx * COMB_PAD["x"], sy * COMB_PAD["y"]) for sx in (-1, 1) for sy in (-1, 1)]


def tab_holes_y(s: int) -> tuple:
    """(inner, outer) tab hole y of sub-level parity s's +x servo."""
    yc = (P.CASE_Y[0] + P.CASE_Y[1]) / 2
    sg = 1 if s == 0 else -1
    return sg * (yc - P.TAB_HOLE_PITCH / 2), sg * (yc + P.TAB_HOLE_PITCH / 2)


# -----------------------------------------------------------------------------------------------------
# bought parts (local frame)
# -----------------------------------------------------------------------------------------------------
def servo_loc() -> cq.Location:
    """Servo frame -> S0: origin on the shaft at the case top, z = shaft (+x), x = toward the case's long end (-y)."""
    return cq.Location(
        cq.Plane(origin=(P.CASE_TOP_X, P.SHAFT_Y, 0), xDir=(0, -1, 0), normal=(1, 0, 0))
    )


def spool_unit_s0():
    loc = servo_loc()
    return [
        (f"{i + 1}_{n}", cq.importers.importStep(str(SPOOL_PARTS / f"{n}.step")).val().moved(loc))
        for i, n in enumerate(SPOOL_FILES)
    ]


def place_servo(shape, j: int, d: int):
    """S0 shape -> sub-level j, face d (local frame)."""
    s = rx180(shape) if j % 2 else shape
    return rz(tz(s, L.SUB_Z[j]), 180 * d)


# -----------------------------------------------------------------------------------------------------
# printed parts (local frame)
# -----------------------------------------------------------------------------------------------------
# The rails stand in sockets: both go down through the bottom cap's rim to its plate, the spine also goes up through the
# top plate into the foot of the tab post. So their end screws stay clear of the end servos' tab screws (2026-12-23).
SPINE_Z = (ZB, L.TOP_PLATE[1])
BEAM_Z = (ZB, L.TOP_PLATE[0])
SOCKET_CLR = 0.15
POST_FLOOR = 4.0  # the tab post is solid this high: the spine's top screw clamps it


def spine():
    """Middle rail: the inner tabs of both servos of every sub-level screw onto its two faces (M2 x 8, 5.5 deep)."""
    hx, hy = P.SPINE
    sp = box(-hx, hx, -hy, hy, *SPINE_Z)
    cuts = []
    for z in L.SUB_Z:
        for sx in (-1, 1):
            for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
                cuts.append(cyl((sx * (hx + 0.01), 0, z + zz), (-sx * P.TAB_PILOT, 0, 0), P.PILOT / 2))
    for zz, dz in (
        (SPINE_Z[0] - 0.01, 6.0),
        (SPINE_Z[1] + 0.01, -6.0),
    ):  # end screws into the rim / top plate
        # on the axis: between the tips of the tab screws from both sides (at x +-3.5 they crossed: review 2026-12-21)
        cuts.append(cyl((0, 0, zz), (0, 0, dz), P.PILOT / 2))
    return sp.cut(union(cuts))


CBORE_DEPTH = 1.8  # bottom cap's counterbores: the heads sit flush
BEAM_END_X = (-2.0, 2.0)  # +y beam's bottom / top end screws: clear of the end servos' tab pilots (DFM 2026-12-20)


def beam():
    """+y beam: core |x| <= 4 (the grommets pass at |x| >= 4.75) + a pad to 6.75 under each outer tab, alternating
    sides with the sub-levels. The -y beam is this part turned 180 deg."""
    y0, y1 = P.BEAM_Y
    c = P.BEAM_CORE_X
    parts = [box(-c, c, y0, y1, *BEAM_Z)]
    cuts = []
    _, yo = tab_holes_y(0)
    for j, z in enumerate(L.SUB_Z):
        sx = 1 if j % 2 == 0 else -1  # +y end: the +x servo (j even) or the turned -x servo (j odd)
        a, b = sorted((sx * c, sx * P.TAB_X[0]))
        parts.append(box(a, b, y0, y1, z - P.CASE_W / 2, z + P.CASE_W / 2))
        for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
            cuts.append(cyl((sx * (P.TAB_X[0] + 0.01), yo, z + zz), (-sx * P.TAB_PILOT, 0, 0), P.PILOT / 2))
    for (zz, dz), x in zip(((BEAM_Z[0] - 0.01, 6.0), (BEAM_Z[1] + 0.01, -6.0)), BEAM_END_X):
        cuts.append(cyl((x, (y0 + y1) / 2, zz), (0, 0, dz), P.PILOT / 2))
    return union(parts).cut(union(cuts))


BLOCK_BANDS = 4  # stop block: stacked square bands


def block_local(j: int, side: str):
    """Stop block of sub-level j's +x spool (local): a square block (owner 2026-12-20: no sloped faces) from the wall
    out to 2.3 past the groove plane, round its tilted bores (1.2 strand hole through the 1.5 shoulder, 2.1 grip for
    6 mm); >= 1.2 mm wall round the grip at both ends."""
    m = L.MOD
    b0, b1 = m["block"]
    d = m["dir"]
    n = np.array([d[1], -d[0]]) * P.BLOCK_W / 2
    yc, z0 = L.col_y(j), L.SUB_Z[j]
    sg = P.SIDE[side]
    pts = [(yc + sg * q[0], z0 + q[1]) for q in (b0 + n, b1 + n, b1 - n, b0 - n)]
    x0, x1 = S[1] - 0.01, P.G[side] + P.BLOCK_W / 2

    def pp(q):
        return L.face_to_local(q, side, yc)[0] + [0, 0, z0]

    a0, a_sh, a1 = pp(b0), pp(b0 + P.STOP_SHOULDER * d), pp(b1)
    ax = (a1 - a0) / np.linalg.norm(a1 - a0)
    # stacked square boxes (owner 2026-12-20: no sloped faces) that follow the tilted bore: each band is only as wide
    # as the bore + 1.2 walls needs over its own height, so the top inner corner clears the ratchet cup of the spool
    # above and the outer side clears the tubes passing up beside it (one flat box hit both)
    w = P.BLOCK_HALF - 1.19  # 2.25: grip radius + 1.2 wall
    u0, u1 = sg * (a0[1] - yc), sg * (a1[1] - yc)  # bore axis distance from the column centre (grows upward)
    bands = []
    for k in range(BLOCK_BANDS):
        f0, f1 = k / BLOCK_BANDS, (k + 1) / BLOCK_BANDS
        ua, ub = u0 + f0 * (u1 - u0), u0 + f1 * (u1 - u0)
        ya, yb = sorted((yc + sg * (ua - w), yc + sg * (ub + w)))
        za, zb = a0[2] + f0 * (a1[2] - a0[2]), a0[2] + f1 * (a1[2] - a0[2])
        bands.append(box(x0, x1, ya, yb, za - (0.01 if k else 0), zb))
    prism = union(bands)
    bores = [
        cyl(a0 - 0.5 * ax, (a_sh - a0) + 0.5 * ax, STRAND_BORE / 2),
        cyl(a_sh, (a1 - a_sh) + 0.5 * ax, GRIP_BORE / 2),
    ]
    return prism, bores


def stop_web(j: int):
    """Web between the two stop blocks of a spool (2026-12-23): stacked square boxes in the gap between this spool's
    path and the next one's (r 11), so the pull of one strand is carried by both blocks. Free of the strands."""
    yc, z0, r = L.col_y(j), L.SUB_Z[j], P.CUP_R + 0.5
    zb = L.MOD["block"][0, 1]
    out = []
    for a, b in ((0.0, 3.0), (3.0, 5.0), (5.0, 6.6), (6.6, 8.3)):
        lo = math.sqrt(r * r - a * a) + 0.05
        hi = P.PITCH - lo if j < P.N_SUB - 1 else GD.COMB_Z0 - 0.4 - z0  # nothing above the top spool
        if a >= 6.6:
            lo = max(lo, zb)  # the strand enters the block from below there
        for side in ("A", "B"):
            sg = P.SIDE[side]
            ya, yb = sorted((yc + sg * (a - 0.01), yc + sg * b))
            top = P.G["A" if (side == "A" and a >= 6.6) else "B"] + P.BLOCK_W / 2
            out.append(box(S[1] - 0.01, top, ya, yb, z0 + lo, z0 + hi))
    return out


def pillars():
    """(y, z) of the cover pillars on the +x face: free spots outside every spool's path (guides.py)."""
    return [(p[0], p[1]) for p in GD.guides()["pillars"]]


# the comb plate's 4 blocks the transition screws into, sideways (local x, beside the wrist modules' stands)
TBLOCK = {"x": (15.0, P.SKIN[0]), "y": (37.6, P.HALF_Y - L.TRANS_BASE_T - 0.05), "h": 8.0}
TSCREW_Z = ZC + TBLOCK["h"] / 2


def comb_plate():
    """One flat plate over the whole section (owner 2026-12-20): the exit comb for both faces' tubes (one Ø2.2 hole
    each, >= 2.6 mm from the edges), a frame round the middle opening (the wrist modules' stands pass through).
    4 countersunk screws down into the side walls' corner posts; 4 blocks on top take the transition's side screws."""
    g = GD.guides()
    hx, hy = P.HALF_X, P.HALF_Y
    opening = union([box(-S[0], S[0], -TBLOCK["y"][0], TBLOCK["y"][0], ZW - 1, ZC + 1),
                     box(-TBLOCK["x"][0], TBLOCK["x"][0], -40.2, 40.2, ZW - 1, ZC + 1)])  # blocks fully on the plate
    p = box(-hx, hx, -hy, hy, ZW, ZC).cut(opening)
    parts, cuts = [p], []
    for sx in (-1, 1):
        for sy in (-1, 1):
            a, b = sorted((sx * TBLOCK["x"][0], sx * TBLOCK["x"][1]))
            c, d = sorted((sy * TBLOCK["y"][0], sy * TBLOCK["y"][1]))
            parts.append(box(a, b, c, d, ZC - 0.01, ZC + TBLOCK["h"]))
            cuts.append(pilot((sx * sum(TBLOCK["x"]) / 2, sy * TBLOCK["y"][1], TSCREW_Z), (0, -sy, 0), 6.6))
    for h in g["comb_holes"]:
        c, d = np.array(h["c"]), np.array(h["d"])
        for c2, d2 in ((c, d), (c * [-1, -1, 1], d * [-1, -1, 1])):  # both faces
            cuts.append(cyl(c2 - 4 * d2, 8 * d2, (GD.CLIP["bore"] + 0.1) / 2))
    for x, y in POST_TOP_XY:
        cuts += csk((x, y, ZC), (0, 0, -1), ZC - ZW)
    return union(parts).cut(union(cuts))


def tube_guides():
    """Snap clips (on the face wall) for the face's tubes (guides.py); the comb is its own plate now."""
    g = GD.guides()
    parts, cuts = [], []
    for c in g["clips"]:
        if c["z"] is None:
            continue
        lo, hi, ctr, d = c["lo"], c["hi"], np.array(c["c"]), np.array(c["d"])
        parts.append(box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
        cuts.append(cyl(ctr - 4 * d, 8 * d, GD.CLIP["bore"] / 2))
        t = GD.CLIP["throat"] / 2
        cuts.append(box(ctr[0], hi[0] + 1, ctr[1] - t, ctr[1] + t, lo[2] - 1, hi[2] + 1))
    return parts, cuts


def face():
    """+x face wall: spool pockets, the 16 stop blocks of its 8 spools, the cover pillars and the tube clips (up to
    the comb plate). No servo-screw access holes (owner 2026-12-20): the servo
    block is screwed together before the face walls go on. Countersunk screws into the top plate, the bottom rim and
    the side walls' pads, on spots no tube passes over (guides.py)."""
    fy = SY[0] - P.FACE_CLR
    parts = [box(S[0], S[1], -fy, fy, ZB, ZW)]
    cuts = []
    for j, z in enumerate(L.SUB_Z):
        yc = L.col_y(j)
        cuts.append(cyl((S[0] - 0.5, yc, z), (S[1] - S[0] + 1, 0, 0), P.POCKET_R))
        for side in ("A", "B"):
            prism, bores = block_local(j, side)
            parts.append(prism)
            cuts += bores
        parts += stop_web(j)
    h = GD.PILLAR_HALF
    for y, zc in pillars():
        parts.append(box(S[1] - 0.01, P.COVER_IN, y - h, y + h, zc - h, zc + h))
        cuts.append(cyl((P.COVER_IN + 0.01, y, zc), (-6.0, 0, 0), P.PILOT / 2))
    gp, gc = tube_guides()
    parts += gp
    cuts += gc
    for row in ("top_plate", "bottom_rim", "side_pads"):
        for y, z in face_screws(row):
            cuts += csk((S[1], y, z), (-1, 0, 0), S[1] - S[0])
            cuts.append(cyl((S[1], y, z), (20.0, 0, 0), 2.3))  # head and driver room (through the top web)
    return union(parts).cut(union(cuts))


SIDE_SCREWS = ((ZB + RIM_T / 2, 12.0), (L.TOP_PLATE[0] + 4.0, 17.3))  # (z, |x|): bottom rim, top plate's raised edges
SIDE_PAD = {"x": (14.5, None), "h": 8.0}  # face-wall screw pads on the side wall's inside (x 14.5 .. face wall)


def side():
    """+y side wall, a flat plate, with its two corner posts (cover screws, the comb plate on top); the servo cables run down inside it and leave
    through a notch at the bottom. The -y side is this part turned 180 deg."""
    hx = P.HALF_X
    parts = [box(-P.COVER_IN, P.COVER_IN, SY[0], SY[1], ZB, ZW)]  # flat plate between the covers (2026-12-20)
    cuts = []
    for sx in (-1, 1):
        c = COMB_PAD
        parts.append(box(sx * c["x"] - 3.5, sx * c["x"] + 3.5, 40.4, SY[0] + 0.01, ZW - c["h"], ZW))
    for x, y in POST_TOP_XY:  # the transition screws down into the posts' tops
        if y > 0:
            cuts.append(pilot((x, y, ZW), (0, 0, -1), 6.0))
    for sx, y, z in both_faces(face_screws("side_pads")):  # pads for the face walls' screws
        if y > 0:
            a, b = sorted((sx * SIDE_PAD["x"][0], sx * S[0]))
            parts.append(box(a, b, 34.5, SY[0] + 0.01, z - SIDE_PAD["h"] / 2, z + SIDE_PAD["h"] / 2))  # to y 34.5
            cuts.append(pilot((sx * S[0], y, z), (-sx, 0, 0), 6.0))  # through the 5.7 pad: M2 x 8 never bottoms
    cuts.append(box(-5.5, 5.5, SY[0] - 1, SY[1] + 1, ZB + RIM_T, ZB + RIM_T + 13.5))  # cable exit
    for i in range(4):  # vents high up, clear of the face-wall pads (x >= 14.5)
        x = -10.5 + 7.0 * i
        cuts.append(box(x - 1.0, x + 1.0, SY[0] - 1, SY[1] + 1, ZT - 40.0, ZT - 12.0))
    for zz, xs in SIDE_SCREWS:
        for x in (-xs, xs):
            cuts += csk((x, SY[1], zz), (0, -1, 0), SY[1] - SY[0])
    return union(parts).cut(union(cuts))


LABEL_DZ, LABEL_H, ENGRAVE = 11.0, 4.5, 0.4


def cover(d: str = "P"):
    """Cover of the +x face ("P") or, turned 180 deg, the -x face ("N"); only the engraved servo numbers differ. A flat
    plate with the face's 8 MR128ZZ tip bearings (half in a boss, half in the plate). Through each bearing's hole the
    tension key reaches the spool's hat with the cover on (owner 2026-12-23). 4 x M2 x 8 into the face wall's pillars;
    it goes straight on, the hats find the bearings, and its top and bottom edges rest on the comb plate and the
    bottom cap's lip."""
    x0, x1, c = P.COVER_IN, P.HALF_X, P.COVER_CLR
    bx0 = P.CASE_TOP_X + P.BOSS_Z[0]
    e1 = P.CASE_TOP_X + P.Z["bearing"][1]
    parts, cuts = [box(x0, x1, -P.HALF_Y, P.HALF_Y, ZB + c, ZW - c)], []
    ids = L.load_assignment(L.slots())
    arrow = FPT.tighten_arrow(6.6, 0.7, 0.0, ENGRAVE + 1).val()
    for j, z in enumerate(L.SUB_Z):
        yc = L.col_y(j)
        parts.append(cyl((bx0, yc, z), (x0 - bx0 + 0.01, 0, 0), P.BOSS_D / 2))
        cuts.append(cyl((bx0 - 0.01, yc, z), (e1 - bx0 + 0.01, 0, 0), P.BEAR_POCKET_D / 2))
        cuts.append(cyl((bx0, yc, z), (x1 - bx0 + 1, 0, 0), P.SHOULDER_HOLE_D / 2))
        pl = cq.Plane(origin=(x1 - ENGRAVE, yc, z), xDir=(0, 1, 0), normal=(1, 0, 0))
        cuts.append(arrow.moved(cq.Location(pl)))
        sid = str(L.JOINTS.index(ids[L.slot_name(j, "PN".index(d))][0]) + 1)
        cuts += cq.Workplane(pl).center(0, LABEL_DZ).text(sid, LABEL_H, ENGRAVE + 1, combine=False).solids().vals()
    for y, zc in pillars():
        cuts += csk((x1, y, zc), (-1, 0, 0), P.COVER_T)
    out = union(parts)
    for k in cuts:
        out = out.cut(k)
    return rz(out, 180) if d == "N" else out


def horn_clear():
    """Pockets round every horn and hub (r POCKET_R from the case top out through the face wall): the top plate and
    the bottom rim reach within 6.5 / 12 mm of the end servos' shafts."""
    out = []
    for j, z in enumerate(L.SUB_Z):
        for sx in (-1, 1):
            y = L.col_y(j) if sx > 0 else -L.col_y(j)
            out.append(cyl((sx * (P.CASE_TOP_X - 0.3), y, z), (sx * (S[1] - P.CASE_TOP_X + 1.0), 0, 0), P.POCKET_R))
    return out


EDGE_X = 14.6  # the raised edges start beside the stands


def top_plate():
    """Inside the walls over the servo block; the spine and beams screw up into it; the wrist's two actuator modules
    stand on it (on hollow stands when the stack is lowered)."""
    z0, z1 = L.TOP_PLATE
    parts = [box(-S[0], S[0], -SY[0], SY[0], z0, z1)]
    zs = L.MODULE_FLOOR
    if zs > z1 + 0.5:
        mc = P.WP.MODULE_CUT  # wrist frame -> local: local x = wrist y, local y = -wrist x
        for sx in (-1, 1):
            a, b = sorted((-sx * (mc[0] + 0.5), -sx * (mc[1] - 0.5)))
            o = box(mc[2] + 0.5, mc[3] - 0.5, a, b, z1 - 0.01, zs)
            i = box(
                mc[2] + 0.5 + P.STAND_T,
                mc[3] - 0.5 - P.STAND_T,
                a + P.STAND_T,
                b - P.STAND_T,
                z1,
                zs + 1,
            )
            parts.append(o.cut(i))
    for sx in (-1, 1):  # raised edges (2026-12-23): 3.1 mm of plastic round the walls' pilots (was 1.1)
        a, b = sorted((sx * EDGE_X, sx * S[0]))
        parts.append(box(a, b, -SY[0], SY[0], z1 - 0.01, z0 + 10.0))
    t = L.TAB_POST  # post under the wrist servos' inner tabs; wrist frame -> local: local x = wrist y
    zt = P.WP.SERVO_TOP_Z + P.WP.HLS_TAB_Z[0]
    parts.append(box(-t["hy"], t["hy"], -t["hx"], t["hx"], z1 - 0.01, zt))
    p = union(parts)
    cuts = csk((0, 0, z1 + POST_FLOOR), (0, 0, -1), POST_FLOOR)
    g = SOCKET_CLR
    cuts.append(box(-P.SPINE[0] - g, P.SPINE[0] + g, -P.SPINE[1] - g, P.SPINE[1] + g, z0 - 1, z1))  # spine socket
    cuts.append(cyl((0, 0, z1 + POST_FLOOR), (0, 0, zt - z1), 2.25))  # screwdriver well down to the spine screw
    hy = P.WP.SCREW_XY[0] - P.WP.HLS_HOLE_X[1]
    for sy in (-1, 1):
        for x in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
            cuts.append(cyl((x, sy * hy, zt + 0.01), (0, 0, -8.0), P.PILOT / 2))
    for sy in (-1, 1):
        cuts += csk((sy * BEAM_END_X[1], sy * sum(P.BEAM_Y) / 2, z1), (0, 0, -1), z1 - z0)
    for sx, y, z in both_faces(face_screws("top_plate")):
        cuts.append(pilot((sx * S[0], y, z), (-sx, 0, 0), 6.0))
    zz, xs = SIDE_SCREWS[1]
    for sy in (-1, 1):
        for x in (-xs, xs):
            cuts.append(cyl((x, sy * (SY[0] + 0.01), zz), (0, -sy * 6.0, 0), P.PILOT / 2))
    return p.cut(union(cuts + horn_clear()))


def bottom_cap():
    """4 mm plate under everything + an inner rim the walls screw onto; the spine and beams screw down into it;
    intake slots under each face's spools."""
    plate = box(-P.HALF_X, P.HALF_X, -P.HALF_Y, P.HALF_Y, ZB - 4.0, ZB)
    rim = box(-S[0], S[0], -SY[0], SY[0], ZB - 0.01, ZB + RIM_T)
    c = union([plate, rim])
    cuts = []
    g = SOCKET_CLR
    cuts.append(box(-P.SPINE[0] - g, P.SPINE[0] + g, -P.SPINE[1] - g, P.SPINE[1] + g, ZB, ZB + RIM_T + 1))
    for sy in (-1, 1):
        a, b = sorted((sy * (P.BEAM_Y[0] - g), sy * (P.BEAM_Y[1] + g)))
        cuts.append(box(-P.TAB_X[0] - g, P.TAB_X[0] + g, a, b, ZB, ZB + RIM_T + 1))
    for x, y in [(0, 0)] + [(sy * BEAM_END_X[0], sy * sum(P.BEAM_Y) / 2) for sy in (-1, 1)]:
        cuts += csk((x, y, ZB - 4.0), (0, 0, 1), 4.0)
        cuts.append(cyl((x, y, ZB - 4.01), (0, 0, CBORE_DEPTH + 0.01), 2.2))
    zz = ZB + RIM_T / 2
    for sx, y, z in both_faces(face_screws("bottom_rim")):
        cuts.append(pilot((sx * S[0], y, z), (-sx, 0, 0), 6.0))
    for sx in (-1, 1):
        for i in range(-4, 5):
            yv = 6.0 * i
            a, b = sorted((sx * 26.0, sx * 36.0))
            cuts.append(box(a, b, yv - 1.0, yv + 1.0, ZB - 5, ZB + 1))
    for sy in (-1, 1):
        for x in (-12.0, 12.0):
            cuts.append(cyl((x, sy * (SY[0] + 0.01), zz), (0, -sy * 6.0, 0), P.PILOT / 2))
    return c.cut(union(cuts + horn_clear()))


def transition():
    """Wrist frame (relative to W, not turned): shell from the body's top to the wrist interface (-68): straight up
    to FAN_START + TRANS_STRAIGHT, then lofted to the wrist's section; open beside the wrist's actuator modules;
    top flange with the 4 M3 bolts. 1.6 thick at the base (the outermost tubes), 2.4 at the top. Stands on the comb
    plate, held by 4 countersunk screws through its thumb/little walls into the plate's blocks."""
    z0, z1 = ZC, P.WP.FRAME_Z_BOTTOM
    zs = L.FAN_START + L.TRANS_STRAIGHT
    tb, tt = L.TRANS_BASE_T, P.WP.SHELL_T
    hx, hy = P.HALF_Y, P.HALF_X  # wrist frame
    y0t, y1t = P.WP.SHELL_Y
    hx1 = P.WP.SHELL_HALF_X
    rb = 0.6  # base corners nearly sharp, like the body (owner 2026-12-20); the loft above stays as it was
    straight = rounded_box(hx, hy, z0, zs, rb).cut(rounded_box(hx - tb, hy - tb, z0 - 1, zs + 1, 0.2))
    outer = cq.Solid.makeLoft(
        [rounded_rect_wire(hx, -hy, hy, zs, rb), rounded_rect_wire(hx1, y0t, y1t, z1, 3.0)]
    )
    inner = cq.Solid.makeLoft(
        [
            rounded_rect_wire(hx - tb, -hy + tb, hy - tb, zs - 0.01, 0.2),
            rounded_rect_wire(hx1 - tt, y0t + tt, y1t - tt, z1 + 0.01, 1.0),
        ]
    )
    sh = union([straight, outer.cut(inner)])
    pcuts = []
    for sx in (-1, 1):  # 4 countersunk screws through the thumb/little walls into the comb plate's blocks
        for sy in (-1, 1):
            lx, ly = sx * sum(TBLOCK["x"]) / 2, sy * hx  # local; wrist = (-ly, lx)
            pcuts += csk((-ly, lx, TSCREW_Z), (np.sign(ly), 0, 0), tb)
    sh = sh.cut(union(pcuts))
    mc = P.WP.MODULE_CUT
    for sx in (-1, 1):
        a, b = sorted((sx * mc[0], sx * (hx + 2)))  # past the outer wall: no 0.4 mm sliver (DFM 2026-12-20)
        sh = sh.cut(box(a, b, mc[2], mc[3], L.MODULE_FLOOR - 1, z1 + 1))
    fl = outer.intersect(box(-200, 200, -200, 200, z1 - 4, z1))  # filled to the outer wall: no thin wedge (DFM)
    io = P.WP.INTERFACE_OPEN
    fl = fl.cut(box(-io[0], io[0], -io[1], io[1], z1 - 5, z1 + 1))
    for sx in (-1, 1):
        a, b = sorted((sx * mc[0], sx * (mc[1] + 6)))
        fl = fl.cut(box(a, b, mc[2], mc[3], z1 - 5, z1 + 1))
    for bx, by in P.WP.INTERFACE_BOLTS:
        fl = fl.cut(cyl((bx, by, z1 - 5), (0, 0, 6), 1.7))
    return union([sh, fl])


# -----------------------------------------------------------------------------------------------------
# assembly
# -----------------------------------------------------------------------------------------------------
def tubes_strands_world():
    """Strands and tubes (wrist frame relative to W)."""
    sl = L.slots()
    fan, _ = L.fan_routes(sl)
    a = L.load_assignment(sl)
    strands, tubes = [], []
    for s in sl:
        joint, flip = a[s["name"]]
        names = (joint + "_flex", joint + "_ext")[:: -1 if flip else 1]
        for side, nm in zip(("A", "B"), names):
            strands.append(s[side]["strand"])
            tubes.append(np.vstack([s[side]["tube"], fan[nm][1:]]))
    return strands, tubes


def export(shape, name, folder, turn=True):
    folder.mkdir(parents=True, exist_ok=True)
    w = to_world(shape, turn)
    cq.exporters.export(w, str(folder / f"{name}.step"))
    cq.exporters.export(w, str(folder / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)


PARTS = [
    ("spine", spine, True),
    ("beam", beam, True),
    ("face", face, True),
    ("comb_plate", comb_plate, True),
    ("side", side, True),
    ("cover_P", lambda: cover("P"), True),
    ("cover_N", lambda: cover("N"), True),
    ("top_plate", top_plate, True),
    ("bottom_cap", bottom_cap, True),
    ("transition", transition, False),
]
COPIES = {"beam": 2, "face": 2, "side": 2}  # the second one turned 180 deg


def load_local(n, turn=True):
    s = cq.importers.importStep(str(OUT / "parts" / f"{n}.step")).val().translate(cq.Vector(*-W))
    return rz(s, -90)  # transition too: everything goes back through to_world(turn=True)


def main():
    t0 = time.time()
    force = "--force" in sys.argv
    if "--parts" in sys.argv:
        for n, fn, turn in PARTS:
            f = OUT / "parts" / f"{n}.step"
            if f.exists() and not force:
                continue
            s = fn()
            print(n, "valid", s.isValid(), "solids", len(s.Solids()), round(s.Volume() / 1000, 1), "cm3",
                  round(time.time() - t0, 1), flush=True)  # fmt: skip
            export(s, n, OUT / "parts", turn)
    if "--asm" in sys.argv:
        local, names = [], []
        for n, _, _ in PARTS:
            s = load_local(n)
            local.append(s)
            names.append(n)
            if n in COPIES:
                local.append(rz(s, 180))
                names.append(n)
        su = spool_unit_s0()
        bought = [place_servo(s, j, d) for j in range(P.N_SUB) for d in range(2) for _, s in su]
        strands, tubes = tubes_strands_world()  # wrist frame (relative to W)
        tube_sh = [rz(sweep_tube(t, P.TUBE_OD / 2), -90) for t in tubes]
        strand_sh = [rz(cyl(s[0], s[-1] - s[0], 0.2), -90) for s in strands]
        disp = OUT / "display"
        disp.mkdir(parents=True, exist_ok=True)
        for n, shs in (("tubes", tube_sh), ("strands", strand_sh), ("bought", bought)):
            cq.exporters.export(to_world(cq.Compound.makeCompound(shs)), str(disp / f"{n}.stl"),
                                tolerance=0.1, angularTolerance=0.3)  # fmt: skip
        cq.exporters.export(
            cq.Compound.makeCompound([to_world(s) for s in local + bought + tube_sh + strand_sh]),
            str(OUT / "assembly.step"),
        )
        opened = [s for s, n in zip(local, names) if n not in ("cover_P", "cover_N", "transition")]
        cq.exporters.export(
            cq.Compound.makeCompound([to_world(s) for s in opened + bought + tube_sh + strand_sh]),
            str(OUT / "view_open.step"),
        )
        _, m = L.fan_routes()
        summ = {
            "params": P.summary(),
            "layout": L.report(),
            "fan": m,
            "build_s": round(time.time() - t0),
        }
        (OUT / "summary.json").write_text(json.dumps(summ, indent=1, default=float))
        print(json.dumps(summ, indent=1, default=float))


if __name__ == "__main__":
    main()
