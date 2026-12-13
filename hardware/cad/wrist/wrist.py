"""Tendra Hand wrist (cable drive, 2026-12-11): CadQuery build, exports and checks.

    uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py [--quick]

A hollow cardan (dev outer about Y, flex inner about X) moved by two HLS3606M in the hand-servo bay through four
strands (2:1 tackle round a dowel at each palm corner, see wrist_params section 6). Builds every part in the wrist
frame (origin = wrist centre W, V1 world axes), exports them shifted by W (so they line up with the palm in the V1
world frame) to out/:
    <part>.step / .stl     one per printed part, in its own build pose (q = 0)
    wrist_assembly.step    everything incl. bought parts as simple solids (git-ignored)
    wrist_summary.json     numbers + check results
Checks: solid validity, interference over the pose grid (incl. the palm chassis STEP and the eight strand legs),
hard stops, and a sanity test that a forced overlap is reported. --quick: 3 x 2 poses instead of 5 x 3, no STL.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely.geometry import MultiPoint

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import kinematics as K
import wrist_params as P

OUT = HERE / "out"
V = cq.Vector
PALM_STEP = P._PALM_PARAMS.parent / "out" / "palm_chassis.step"


# =====================================================================================================
# helpers (all return cq.Shape)
# =====================================================================================================
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(p0, p1, r):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    h = float(np.linalg.norm(d))
    return cq.Solid.makeCylinder(r, h, V(*p0), V(*(d / h)))


def cyl_x(x0, x1, y, z, r):
    return cyl((x0, y, z), (x1, y, z), r)


def cyl_y(y0, y1, x, z, r):
    return cyl((x, y0, z), (x, y1, z), r)


def cyl_z(z0, z1, x, y, r):
    return cyl((x, y, z0), (x, y, z1), r)


def prism(axis, a0, a1, pts):
    """Extrude a 2D polygon. axis 'x': pts are (y, z), from x=a0 to a1; 'y': (x, z); 'z': (x, y)."""
    if axis == "x":
        pl = cq.Plane(origin=(a0, 0, 0), xDir=(0, 1, 0), normal=(1, 0, 0))
    elif axis == "y":
        pl = cq.Plane(origin=(0, a1, 0), xDir=(1, 0, 0), normal=(0, -1, 0))
    else:
        pl = cq.Plane(origin=(0, 0, a0), xDir=(1, 0, 0), normal=(0, 0, 1))
    return (
        cq.Workplane(pl)
        .polyline([tuple(map(float, p)) for p in pts])
        .close()
        .extrude(a1 - a0)
        .val()
    )


def rrect_pts(hx, hy, r, cx=0.0, cy=0.0, n=6):
    pts = []
    for sx, sy, a0 in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        c = (cx + sx * (hx - r), cy + sy * (hy - r))
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))
    return pts


def arc_slot_pts(r, a0, a1, w, n=40):
    """Slot along an arc of radius r from angle a0 to a1 (deg, measured from the +b axis toward +a),
    half width w, round ends. Points are (a, b)."""

    def p(rr, a):
        return (rr * math.sin(math.radians(a)), rr * math.cos(math.radians(a)))

    out = [p(r + w, a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    c1 = p(r, a1)
    ang = math.degrees(math.atan2(c1[1], c1[0]))
    for i in range(1, 12):
        t = math.radians(ang - 180 * i / 12)
        out.append((c1[0] + w * math.cos(t), c1[1] + w * math.sin(t)))
    out += [p(r - w, a1 - (a1 - a0) * i / n) for i in range(n + 1)]
    c0 = p(r, a0)
    ang = math.degrees(math.atan2(c0[1], c0[0])) + 180
    for i in range(1, 12):
        t = math.radians(ang - 180 * i / 12)
        out.append((c0[0] + w * math.cos(t), c0[1] + w * math.sin(t)))
    return out


def fuse(*shapes):
    s = shapes[0]
    for o in shapes[1:]:
        s = s.fuse(o)
    return s.clean()


def rot(shape, axis, deg, about=(0, 0, 0)):
    if abs(deg) < 1e-9:
        return shape
    a = V(*about)
    return shape.rotate(a, a + V(*axis), float(deg))


def palm_pose(shape, flex, dev):
    """Palm-frame shape -> forearm frame (R = Ry(dev) Rx(flex))."""
    return rot(rot(shape, (1, 0, 0), flex), (0, 1, 0), dev)


def ring_pose(shape, dev):
    return rot(shape, (0, 1, 0), dev)


def mirror_x(shape):
    return shape.mirror("YZ", (0, 0, 0))


def frame_to(shape, origin, ex, ey, ez):
    """Place a shape built in a local frame (x, y, z) at origin with axes ex, ey, ez (orthonormal, right-handed)."""
    m = np.column_stack([ex, ey, ez])
    rv = _rotvec(m)
    ang = float(np.linalg.norm(rv))
    s = shape if ang < 1e-9 else shape.rotate(V(0, 0, 0), V(*(rv / ang)), math.degrees(ang))
    return s.translate(V(*origin))


def _rotvec(m):
    c = (np.trace(m) - 1) / 2
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return np.zeros(3)
    if abs(ang - math.pi) < 1e-6:
        w, v = np.linalg.eigh((m + np.eye(3)) / 2)
        ax = v[:, np.argmax(w)]
        return ax * ang
    ax = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]]) / (2 * math.sin(ang))
    return ax * ang
# =====================================================================================================
# cardan ring (ring frame; rotates by dev about Y). Pins pressed in, bearings in the lugs.
# =====================================================================================================
def ring_body(m: float = 0.0, axial: str = ""):
    """The ring without holes. m > 0: a fattened copy used as a swept keep-out: z range and boss radius +m, and in
    the direction that is not `axial` the opening -m and the outer size +m (the axial faces run against a lug at
    a fixed gap, so they stay where they are)."""
    ix, iy = P.RING_IN
    ox, oy = P.RING_OUT
    if axial != "x":
        ix, ox = ix - m, ox + m
    if axial != "y":
        iy, oy = iy - m, oy + m
    z0, z1 = P.RING_Z[0] - m, P.RING_Z[1] + m
    rr = P.RING_IN_R + P.RING_WALL
    body = prism("z", z0, z1, rrect_pts(ox, oy, rr))
    br = P.RING_BOSS_R + m
    for s in (-1, 1):
        body = body.fuse(cyl_x(s * (P.RING_IN[0] - 0.5), s * ox, 0, 0, br))
        dev = cyl_y(s * (P.RING_IN[1] - 0.5), s * oy, 0, 0, br)
        body = body.fuse(
            dev.intersect(box(-br - 1, br + 1, -oy - 1, oy + 1, -br - 1, P.DEV_BOSS_TOP + m))
        )
    body = body.cut(prism("z", z0 - 10, z1 + 10, rrect_pts(ix, iy, max(0.3, P.RING_IN_R - m))))
    return body.clean()


def make_ring():
    body = ring_body()
    ox, oy = P.RING_OUT
    dp = (P.STOP_PIN_D + P.PRESS) / 2
    ri, di, rc = P.INSERT_M4[0] / 2, P.INSERT_M4[1], (P.PIN_D + 0.4) / 2
    sp = P.LUG_GAP - 0.05
    for s in (-1, 1):  # spacer on the lug bearing's inner race, M4 insert for the set-screw axle, clearance behind
        body = body.fuse(cyl_x(s * (ox - 0.01), s * (ox + sp), 0, 0, P.BRG_RACE_R))
        body = body.fuse(cyl_y(s * (oy - 0.01), s * (oy + sp), 0, 0, P.BRG_RACE_R))
        body = body.cut(cyl_x(s * (ox + sp + 0.1), s * (ox - di), 0, 0, ri))
        body = body.cut(cyl_x(s * (ox - di + 0.01), s * (P.RING_IN[0] - 1.0), 0, 0, rc))
        body = body.cut(cyl_y(s * (oy + sp + 0.1), s * (oy - di), 0, 0, ri))
        body = body.cut(cyl_y(s * (oy - di + 0.01), s * (P.RING_IN[1] - 1.0), 0, 0, rc))
        body = body.cut(
            cyl_x(s * (ox + 0.1), s * (ox - 3.5), 0, P.STOP_PIN_R, dp)
        )  # flex stop pin, +Z
        body = body.cut(
            cyl_y(s * (oy + 0.1), s * (oy - 3.5), 0, -P.STOP_PIN_R, dp)
        )  # dev stop pin, -Z
    return body.clean()


def ring_stop_pins():
    ox, oy, pr = P.RING_OUT[0], P.RING_OUT[1], P.STOP_PIN_PROUD
    out = {}
    for s, n in ((1, "R"), (-1, "L")):
        out["stop_pin_flex_" + n] = cyl_x(
            s * (ox - 3.5), s * (ox + pr), 0, P.STOP_PIN_R, P.STOP_PIN_D / 2
        )
        out["stop_pin_dev_" + ("B" if s > 0 else "F")] = cyl_y(
            s * (oy - 3.5), s * (oy + pr), 0, -P.STOP_PIN_R, P.STOP_PIN_D / 2
        )
    return out


# =====================================================================================================
# palm side: flange = clamp pocket + bridges + two flex lugs with the anchor forks; clamp plates
# =====================================================================================================
def clamp_rows():
    cells = K.bundle_cells()
    ys = sorted({round(float(c[1]), 3) for c in cells})
    return cells, ys


def make_clamp_plates():
    """Laminated comb: one plate per tube row (U grooves open toward +y), the next plate's flat back is the lid;
    the last plate is a plain lid. Tubes run along z through the grooves."""
    cells, ys = clamp_rows()
    z0, z1 = P.CLAMP_Z
    hx = K.clamp_half_x()
    r = P.TUBE_OD / 2
    plates = {}
    for i, y in enumerate(ys):
        top = y + r - P.CLAMP_SQUEEZE  # tube top minus squeeze: the next plate's back sits here
        bot = top - P.CELL_PITCH - (P.CLAMP_END_T[0] if i == 0 else 0.0)
        p = box(-hx, hx, bot, top, z0, z1)
        for c in cells:
            if abs(c[1] - y) < 1e-3:
                gw = P.CLAMP_GROOVE_W / 2
                p = p.cut(
                    box(c[0] - gw, c[0] + gw, y - r + P.CLAMP_SQUEEZE, top + 0.1, z0 - 1, z1 + 1)
                )
        plates[f"clamp_plate_{i + 1}"] = p
    top = ys[-1] + r - P.CLAMP_SQUEEZE
    plates["clamp_lid"] = box(-hx, hx, top, top + P.CLAMP_END_T[1], z0, z1)
    return plates


def pocket_box():
    """(x half inner, x half outer, y0 inner, y1 inner, y0 outer, y1 outer, z floor) of the clamp pocket."""
    hx = K.clamp_half_x()
    y0, y1 = K.clamp_y()
    xi = hx + P.CLEAR_SLIDE
    yi0, yi1 = y0 + P.CLAMP_PRESS / 2, y1 - P.CLAMP_PRESS / 2  # the stack is pressed in along y
    w = P.POCKET_WALL
    return xi, xi + w, yi0, yi1, y0 - w, y1 + w, P.CLAMP_Z[0] - P.POCKET_FLOOR


def lug_profile(s: int):
    """The flex lug on side s (palm frame): the bearing part (x 19.4..24.4: round end around the pin + top plate)
    and the 8 mm thick top plate and fork arms (x 19.4..27.4)."""
    x0, x1 = P.PALM_LUG_X
    xo = P.PALM_LUG_OUT_X
    zt = P.FLANGE_Z[1]
    ya, rb = P.ANCHOR_Y, P.FORK_BOSS_R
    xa, xb = sorted((s * x0, s * x1))
    xa2, xb2 = sorted((s * x0, s * xo))
    near = fuse(cyl_x(xa, xb, 0, 0, P.LUG_R), box(xa, xb, -12.0, 12.0, 0.0, zt))
    far = [box(xa2, xb2, -ya - rb, ya + rb, P.FLANGE_Z[0], zt)]  # top plate (palm bolts)
    for sy in (-1, 1):
        far.append(box(xa2, xb2, *sorted((sy * (ya - rb), sy * (ya + rb))), 0.0, zt))  # fork arm
        far.append(cyl_x(xa2, xb2, sy * ya, P.ANCHOR_Z, rb))  # fork end round the dowel
    return fuse(near, *far)


def fork_slot(s: int, sy: int):
    """The cut that makes one anchor fork (palm frame): the slot for the pulley and the strand (up over it), a fan below the dowel for the legs' front/back swing, and the sideways flare of the cheek faces. Kept
    out of the lug's bearing boss (r 8.5 round the pin)."""
    ya, za = sy * P.ANCHOR_Y, P.ANCHOR_Z
    half = P.FORK_GAP / 2
    xa, xb = s * P.ANCHOR_X - half, s * P.ANCHOR_X + half
    rw = P.BRG[1] / 2 + 0.4
    R = P.FORK_BOSS_R + 10.0
    fan = [(ya, za)] + [
        (ya + R * math.sin(math.radians(a)), za - R * math.cos(math.radians(a)))
        for a in np.linspace(-P.FORK_FAN_DEG, P.FORK_FAN_DEG, 15)
    ]
    slot = fuse(
        prism("x", xa, xb, fan),
        box(xa, xb, ya - rw, ya + rw, za - 1.0, za + P.FORK_SLOT_TOP),  # the pulley + the wrap over it
    )
    z0 = za - P.ANCHOR_PIN_D / 2 - 0.3  # flare starts under the pulley
    t = math.tan(math.radians(P.FORK_FLARE_DEG))
    h = 14.0
    flare = prism("y", ya - R, ya + R,
                  [(xa, z0), (xb, z0), (xb + h * t, z0 - h), (xa - h * t, z0 - h)])  # fmt: skip
    slot = fuse(slot, flare.intersect(prism("x", xa - h, xb + h, fan)))
    return slot.cut(cyl_x(s * (P.PALM_LUG_X[0] - 1), s * (P.PALM_LUG_OUT_X + 1), 0, 0, 8.5))


def make_flange():
    """Palm flange in the palm frame, one print: the clamp pocket (floor with 32 holes) in the ring opening, two
    bridges (|y| <= BRIDGE_HALF_Y, z 9.5..15, over the ring's flex bosses) to the flex lugs; each lug has the
    MR84ZZ seat (from the inner face, shoulder outside with the key hole), the stop slot, two palm-bolt inserts on its
    top plate and two anchor forks (MR84ZZ pulley on an M4 set screw)."""
    xi, xo, yi0, yi1, yo0, yo1, zf = pocket_box()
    zt = P.FLANGE_Z[1]
    bh = P.BRIDGE_HALF_Y
    parts = [box(-xo, xo, yo0, yo1, zf, P.CLAMP_Z[1])]
    for s in (-1, 1):
        parts.append(
            box(*sorted((s * xi, s * (P.PALM_LUG_X[0] + 0.5))), -bh, bh, P.FLANGE_Z[0], zt)
        )
        parts.append(
            box(*sorted((s * xi, s * xo)), -bh, bh, zf, zt)
        )  # pocket wall up to the bridge
        parts.append(lug_profile(s))
    f = fuse(*parts)
    f = f.cut(box(-xi, xi, yi0, yi1, P.CLAMP_Z[0], zt + 1))  # the pocket
    for c in K.bundle_cells():
        f = f.cut(cyl_z(zf - 1, P.CLAMP_Z[0] + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for bx, by in P.FLANGE_BOLTS:  # M3 heat-set inserts from the lug tops
        f = f.cut(cyl_z(zt - P.INSERT_M3[1], zt + 0.1, bx, by, P.INSERT_M3[0] / 2))
    for s in (-1, 1):
        x0, x1 = P.PALM_LUG_X
        b = P.BRG  # MR84ZZ pressed in from the inner face onto a shoulder; the key reaches the set screw through it
        f = f.cut(cyl_x(s * (x0 - 0.1), s * (x0 + b[2]), 0, 0, (b[1] + P.PRESS) / 2))
        f = f.cut(cyl_x(s * (x0 - 0.1), s * (x1 + 0.1), 0, 0, (P.PIN_D + 0.4) / 2))
        sx0 = x0 if s > 0 else -x0 - P.STOP_SLOT_DEPTH
        slot = prism("x", sx0 - 0.01, sx0 + P.STOP_SLOT_DEPTH + 0.01,
                     arc_slot_pts(P.STOP_PIN_R, P.FLEX_STOP[0], P.FLEX_STOP[1], P.STOP_PIN_D / 2 + 0.15))  # fmt: skip
        f = f.cut(slot)
        for sy in (-1, 1):
            f = f.cut(fork_slot(s, sy))
            ya, za, xa = sy * P.ANCHOR_Y, P.ANCHOR_Z, s * P.ANCHOR_X
            for k in (-1, 1):  # spacers on the pulley's inner race
                xc = xa + k * (P.FORK_GAP / 2 - P.FORK_SPACER / 2)
                f = f.fuse(cyl_x(xc - P.FORK_SPACER / 2 - 0.01, xc + P.FORK_SPACER / 2 + 0.01, ya, za, P.BRG_RACE_R))
            xo = s * P.PALM_LUG_OUT_X
            f = f.cut(cyl_x(*sorted((xo + s * 0.1, xo - s * (P.ANCHOR_SCREW_L + 0.5))), ya, za, 3.4 / 2))  # set screw
    return f.clean()


# =====================================================================================================
# forearm side: two dev lugs, the frame (deck, walls, strand stops, comb plate), the front cover
# =====================================================================================================
LUG_FOOT_X = 13.0
LUG_FOOT_T = 4.0
LUG_BOLT_X = 10.5


def make_lug(side: int):
    """Dev lug on side `side` (+1 back, -1 front), forearm frame: MR84ZZ seat from the inner face (shoulder outside
    with the key hole), stop slot on the inner
    face, a widened foot with two M3 inserts from below (bolts come up through the deck)."""
    y0, y1 = P.FORE_LUG_Y
    ya, yb = sorted((side * y0, side * y1))
    zd = P.TOP_DECK_Z[1]
    hx, ft = P.FORE_LUG_HALF_X, LUG_FOOT_X
    prof = [(-ft, zd), (ft, zd), (ft, zd + LUG_FOOT_T), (hx, zd + LUG_FOOT_T + 9.0), (hx, P.FORE_LUG_TOP),
            (-hx, P.FORE_LUG_TOP), (-hx, zd + LUG_FOOT_T + 9.0), (-ft, zd + LUG_FOOT_T)]  # fmt: skip
    lug = prism("y", ya, yb, prof)
    b = P.BRG  # MR84ZZ from the inner face onto a shoulder, key access hole through it
    lug = lug.cut(cyl_y(side * (y0 - 0.1), side * (y0 + b[2]), 0, 0, (b[1] + P.PRESS) / 2))
    lug = lug.cut(cyl_y(side * (y0 - 0.1), side * (y1 + 0.1), 0, 0, (P.PIN_D + 0.4) / 2))
    sy0 = y0 if side > 0 else -y0 - P.STOP_SLOT_DEPTH
    lo, hi = 180.0 + P.DEV_STOP[0], 180.0 + P.DEV_STOP[1]
    lug = lug.cut(
        prism(
            "y",
            sy0 - 0.01,
            sy0 + P.STOP_SLOT_DEPTH + 0.01,
            arc_slot_pts(P.STOP_PIN_R, lo, hi, P.STOP_PIN_D / 2 + 0.15),
        )  # fmt: skip
    )
    for x in (-LUG_BOLT_X, LUG_BOLT_X):
        lug = lug.cut(
            cyl_z(zd - 0.1, zd + P.INSERT_M3[1], x, side * (y0 + y1) / 2, P.INSERT_M3[0] / 2)
        )
    return lug.clean()


def hull_prism(points_xy, z0, z1, grow):
    poly = MultiPoint([tuple(map(float, p)) for p in points_xy]).convex_hull.buffer(
        grow, quad_segs=4
    )
    return prism("z", z0, z1, list(poly.exterior.coords)[:-1])


def deck_bundle_opening():
    """Hull of every sheath where it crosses the deck (pose grid), + tube radius + 1 mm."""
    z0, z1 = P.TOP_DECK_Z
    pts = []
    for f, d in K.grid(7, 5):
        t = K.bundle_tubes(f, d).reshape(-1, 3)
        pts += t[(t[:, 2] > z0 - 2) & (t[:, 2] < z1 + 2)][:, :2].tolist()
    return hull_prism(pts, z0 - 0.1, z1 + 0.1, P.TUBE_OD / 2 + 1.0)


def deck_strand_slots():
    """One slot per strand leg: the hull of where it crosses the deck over the range, + 1.2 mm."""
    z0, z1 = P.TOP_DECK_Z
    out = []
    for c in K.CORNERS:
        for leg in (0, 1):
            pts = [K.strand_xy_at(c, f, d, z, leg) for f, d in K.grid(9, 7) for z in (z0, z1)]
            out.append(hull_prism(pts, z0 - 0.1, z1 + 0.1, P.WRIST_STRAND_D / 2 + 1.0))
    return out


def obox(cxy, u, a0, a1, b, z0, z1):
    """Box aligned to the horizontal unit vector u: from a0 to a1 along u, +-b across, z0..z1, about cxy."""
    u3 = np.array([u[0], u[1], 0.0])
    n3 = np.array([-u[1], u[0], 0.0])
    return frame_to(box(a0, a1, -b, b, z0, z1), (cxy[0], cxy[1], 0.0), u3, n3, (0.0, 0.0, 1.0))


def crossing_rail(c):
    """Corner c's crossing (forearm frame): the rail (a bar along the track, RAIL_HALF across, comb top .. RAIL_TOP) and its
    cuts: two idler pockets open at the top, their M3 axle holes across the rail, the track slot (open at the top,
    the strand is laid in), the strand hole through the shoulder under idler 2 and the sheath bore from below."""
    x = K.crossing(c)
    u, n = x["u"], np.array([-x["u"][1], x["u"][0]])
    D, B = P.IDLER[1], P.IDLER[2]
    ca, cl = P.POCKET_CLEAR[1], P.POCKET_CLEAR[0] / 2
    L = x["length"]
    rail = obox(x["s"], u, -P.RAIL_END, L + P.RAIL_END, P.RAIL_HALF, P.Z_COMB - 0.01, P.RAIL_TOP)
    cuts = []
    for key, zc in (("i1", P.Z_IDLER1), ("i2", P.Z_IDLER2)):
        p = x[key]
        ztop = max(P.RAIL_TOP + 0.1, zc + D / 2 + P.POCKET_CLEAR[0])  # past the bearing's top (a rail at the wall)
        cuts.append(obox(p, u, -D / 2 - ca, D / 2 + ca, B / 2 + cl, zc - D / 2 - P.POCKET_CLEAR[0], ztop))
        w = P.RAIL_HALF + 0.1
        cuts.append(cyl((*(p - n * w), zc), (*(p + n * w), zc), 2.5 / 2))  # M3 set screw, thread-formed
        q, a, L = K.idler_access(c, key)  # access hole along the axle to the outside (screw in, key)
        cuts.append(cyl((*(q[:2] + a * P.RAIL_HALF), zc), (*(q[:2] + a * (L + 0.5)), zc), P.ACCESS_HOLE / 2))
    cuts.append(obox(x["s"], u, 0.0, L, P.TRACK_SLOT[0] / 2, P.Z_TRACK - P.TRACK_SLOT[1] / 2, P.RAIL_TOP + 0.1))
    e = x["e"]
    zs = P.SHEATH_SHOULDER_Z
    cuts.append(cyl_z(zs - 1.6, zs + 0.1, e[0], e[1], P.STOP_HOLE / 2))
    cuts.append(cyl_z(P.FRAME_Z_BOTTOM - 0.1, zs - 1.5, e[0], e[1], P.SHEATH_BORE_W / 2))
    return rail, cuts


def dead_adjuster(c):
    """Corner c's dead end (forearm frame): a block from the drop point out to the y wall with an open-top strand
    slot (bell at the drop point), the 2 mm pin hole across it (through the side wall, or from the box's middle for
    DEAD_PIN_INWARD corners), the slider pocket (open at the top) and the M2 screw hole through the wall. Returns
    (block, cuts, slider travel mm)."""
    g = K.dead_layout(c)
    d, xw, yw, ry, rz, zc, zs, xc, y0 = (g[k] for k in ("d", "xw", "yw", "ry", "rz", "zc", "zs", "xc", "y0"))
    sx, sy = c
    rd = P.DEAD_ROD[0]
    sw, _, _ = P.DEAD_SLIDER
    x_in = min(d[0] - sx * 2.8, xc - sx * (sw / 2 + 0.95), key=lambda v: sx * v)  # block's inner x edge
    blk = box(x_in, sx * (xw + 0.01), d[1] - sy * 2.5, yw + sy * 0.01, P.Z_COMB - 0.01, P.STOP_TOP_Z)
    zt = P.STOP_TOP_Z
    w = P.DEAD_SLOT_W / 2
    cuts = [
        box(d[0] - w, d[0] + w, d[1] - sy * w, y0, zc - 0.6, zt + 0.1),  # the drop and the run under the pin
        box(min(d[0], xc) - w, max(d[0], xc) + w, ry, y0, zc - 0.6, zt + 0.1),  # the jog to the slider's hole
    ]
    bd, bh = P.STOP_BELL
    cuts.append(cq.Solid.makeCone(P.STOP_HOLE / 2, bd / 2, bh, V(d[0], d[1], zt - bh + 0.001), V(0, 0, 1)))
    # the bell's full width up to the rail top: the rail ends stand 2.5 above the deck beside the hole
    cuts.append(cq.Solid.makeCylinder(bd / 2, P.RAIL_TOP + 0.2 - zt + 0.01, V(d[0], d[1], zt - 0.01), V(0, 0, 1)))
    a0, a1 = dead_pin_span(c)
    hole = (a0 - sx * 0.1, sx * (P.SHELL_HALF_X + 0.1)) if c not in P.DEAD_PIN_INWARD else (a0 - sx * 0.1, a1 + sx * 0.1)
    cuts.append(cyl_x(*sorted(hole), ry, rz, rd / 2 - 0.05))
    cuts.append(box(xc - sw / 2 - 0.15, xc + sw / 2 + 0.15, y0, yw, zc + P.DEAD_SLIDER_Z0 - 0.15, zt + 0.1))
    cuts.append(cyl_y(yw - sy * 0.1, yw + sy * (P.SHELL_T + 0.1), xc, zs, P.M2_CLEAR / 2))
    travel = g["travel"]
    return blk, cuts, travel


def dead_pin_span(c) -> tuple[float, float]:
    """x from .. to of corner c's 2 mm turning pin (DEAD_PIN_L long): flush 0.3 inside the side wall's outer face,
    or for DEAD_PIN_INWARD corners 0.15 inside the block's inner face (pushed in from the box's middle)."""
    g = K.dead_layout(c)
    sx = c[0]
    if tuple(c) in P.DEAD_PIN_INWARD:
        sw = P.DEAD_SLIDER[0]
        x_in = min(g["d"][0] - sx * 2.8, g["xc"] - sx * (sw / 2 + 0.95), key=lambda v: sx * v)
        a0 = x_in + sx * 0.15
        return a0, a0 + sx * P.DEAD_PIN_L
    a1 = sx * (P.SHELL_HALF_X - 0.3)
    return a1 - sx * P.DEAD_PIN_L, a1


def make_slider(c, pos: float = 0.5):
    """Corner c's dead-end slider (printed), in place with its inner face pos x travel from the pocket start. Strand
    hole along y at zc, knot pocket on the wall face, screw hole at zs (below the strand), hex-nut slot open on the
    inner x side."""
    g = K.dead_layout(c)
    sy = c[1]
    sw, sl, sh = P.DEAD_SLIDER
    xc, zc, zs = g["xc"], g["zc"], g["zs"]
    yi = g["y0"] + sy * pos * g["travel"]
    yo = yi + sy * sl
    z0 = zc + P.DEAD_SLIDER_Z0
    s = box(xc - sw / 2, xc + sw / 2, yi, yo, z0, z0 + sh)
    s = s.cut(cyl_y(yi - sy * 0.1, yo + sy * 0.1, xc, zc, P.DEAD_STRAND_HOLE / 2))
    kw, kd = P.DEAD_KNOT  # knot pocket round the strand hole, on the wall side
    s = s.cut(cyl_y(yo - sy * kd, yo + sy * 0.1, xc, zc, kw / 2))
    s = s.cut(cyl_y(yi - sy * 0.1, yo + sy * 0.1, xc, zs, P.M2_CLEAR / 2 - 0.1))
    af, nt = P.M2_NUT  # hex nut slot, open on the slider's inner x side (slide the nut in, then the slider in)
    sx, hc = c[0], af / math.sqrt(3) + 0.1
    s = s.cut(box(xc + sx * (af / 2 + 0.1), xc - sx * (sw / 2 + 0.1), yo - sy * 0.6, yo - sy * (0.6 + nt + 0.2),
                  zs - hc, zs + hc))  # fmt: skip
    return s.clean()


def slider_screw(c, pos: float = 0.5):
    """Bought parts of corner c's adjuster: the M2 x 10 pan head from outside the wall, and its nut in the slot."""
    g = K.dead_layout(c)
    sy = c[1]
    d, L, hd, hh = P.DEAD_SCREW
    xc, zs, yw = g["xc"], g["zs"], g["yw"]
    yo_wall = yw + sy * P.SHELL_T
    screw = fuse(cyl_y(yo_wall, yo_wall + sy * hh, xc, zs, hd / 2), cyl_y(yo_wall - sy * L, yo_wall, xc, zs, d / 2))
    af, nt = P.M2_NUT
    yo = g["y0"] + sy * (pos * g["travel"] + P.DEAD_SLIDER[1])
    ya, yb = sorted((yo - sy * 0.7, yo - sy * (0.7 + nt)))
    r = af / math.sqrt(3)
    hexp = [(xc + r * math.cos(math.radians(90 + 60 * k)), zs + r * math.sin(math.radians(90 + 60 * k))) for k in range(6)]
    nut = prism("y", ya, yb, hexp).cut(cyl_y(ya - 0.1, yb + 0.1, xc, zs, d / 2))
    return screw, nut


def make_frame():
    """Forearm top frame, one print (on its back face): comb plate as the bottom (interface to the bay), back and
    side walls, the low front band, the four crossings and dead-end adjusters, the top deck (bundle opening, strand
    slots, lug bolts)."""
    X, t = P.SHELL_HALF_X, P.SHELL_T
    yf, yb = P.SHELL_Y
    zb0, zb1 = P.FRAME_Z_BOTTOM, P.Z_COMB
    zt0, zt1 = P.TOP_DECK_Z
    parts = [
        box(-X, X, yf, yb, zb0, zb1),
        box(-X, X, yf, yb, zt0, zt1),
        box(-X, X, yb - t, yb, zb1 - 0.01, zt0 + 0.01),
        box(-X, X, yf, yf + t, zb1 - 0.01, P.FRONT_BAND_TOP),
    ]
    for s in (-1, 1):
        parts.append(box(*sorted((s * (X - t), s * X)), yf, yb, zb1 - 0.01, zt0 + 0.01))
        parts.append(box(*sorted((s * (X - t - COVER_POST[0]), s * (X - t + 0.01))), yf, yf + COVER_POST[1],
                         P.FRONT_BAND_TOP - 0.01, zt0 + 0.01))  # fmt: skip  # front-cover post (2 M3 inserts)
    cuts = []
    for x, z in cover_bolts():
        cuts.append(cyl_y(yf - 0.1, yf + P.INSERT_M3[1], x, z, P.INSERT_M3[0] / 2))
    for c in K.CORNERS:
        rail, cs = crossing_rail(c)
        blk, cs2, _ = dead_adjuster(c)
        parts += [rail, blk]
        cuts += cs + cs2
    f = fuse(*parts)
    f = f.cut(deck_bundle_opening())
    for sl in deck_strand_slots():
        f = f.cut(sl)
    for c in K.bundle_cells():
        f = f.cut(cyl_z(zb0 - 0.1, zb1 + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for cu in cuts:
        f = f.cut(cu)
    for side in (-1, 1):
        for x in (-LUG_BOLT_X, LUG_BOLT_X):
            y = side * sum(P.FORE_LUG_Y) / 2
            f = f.cut(cyl_z(zt0 - 0.1, zt1 + 0.1, x, y, P.M3_CLEAR / 2))
    for bx, by in P.INTERFACE_BOLTS:
        f = f.cut(cyl_z(zb0 - 0.1, zb0 + P.INSERT_M3[1], bx, by, P.INSERT_M3[0] / 2))
    return f.clean()


def deck_keepouts(palm_parts, step: float = 4.0, margin: float = 1.0):
    """The palm-side parts posed over the range wherever they dip near the top deck; the frame is cut by each copy
    and by it moved down by the margin."""
    zt = P.TOP_DECK_Z[1]
    fl = np.unique(np.r_[np.arange(P.FLEX_STOP[0], P.FLEX_STOP[1], step), P.FLEX_STOP[1]])
    dv = np.unique(np.r_[np.arange(P.DEV_STOP[0], P.DEV_STOP[1], step), P.DEV_STOP[1]])
    out = []
    for f in fl:
        for d in dv:
            g = palm_pose(palm_parts, f, d)
            if g.BoundingBox().zmin < zt + margin:
                out += [g, g.translate(V(0, 0, -margin))]
    return out


COVER_POST = (6.0, 6.0)  # front-cover posts inside the front corners (x, y), from the front band to the deck


def cover_bolts():
    """(x, z) of the front cover's 4 M3 screws: into heat-set inserts in the two corner posts."""
    xp = P.SHELL_HALF_X - P.SHELL_T - COVER_POST[0] / 2
    return [(s * xp, z) for s in (-1, 1) for z in (P.FRONT_BAND_TOP + 3.0, P.TOP_DECK_Z[0] - 3.0)]


def make_front_cover():
    X = P.SHELL_HALF_X
    yf = P.SHELL_Y[0]
    c = box(-X, X, yf - P.SHELL_T, yf, P.FRONT_BAND_TOP, P.TOP_DECK_Z[1])
    for x, z in cover_bolts():
        c = c.cut(cyl_y(yf - P.SHELL_T - 0.1, yf + 0.1, x, z, P.M3_CLEAR / 2))
    return c.clean()


# =====================================================================================================
# strands (for the checks and the assembly)
# =====================================================================================================
def corner_tag(c) -> str:
    return f"{'R' if c[0] > 0 else 'L'}{'B' if c[1] > 0 else 'F'}"


def strand_legs(flex: float, dev: float, trim_palm: float = 4.5, trim_stop: float = 0.5):
    """name -> thin cylinder for each of the 8 legs, posed; trimmed near the dowel (it runs in the fork gap there)
    and just above the stop."""
    rp = K.r_palm(flex, dev)
    out = {}
    for c in K.CORNERS:
        tag = corner_tag(c)
        for leg, (p, s) in zip(("live", "dead"), K.legs(c)):
            a = rp @ p
            u = (s - a) / np.linalg.norm(s - a)
            a1 = a + u * trim_palm
            s1 = s - u * (trim_stop / max(1e-6, -u[2]))
            out[f"strand_{tag}_{leg}"] = cyl(a1, s1, P.WRIST_STRAND_D / 2)
    return out


# =====================================================================================================
# build one pose
# =====================================================================================================
class Builder:
    def __init__(self):
        t0 = time.time()
        self.palm = load_palm()
        self.ring = make_ring()
        if self.palm is not None:  # notch the ring where the palm heel passes near the flex stops
            clip = self.palm.intersect(box(-20, 20, -30, 30, -12, 24))
            for a in np.arange(36.0, P.FLEX_STOP[1] + 3.01, 1.0):
                for sg in (-1, 1):
                    self.ring = self.ring.cut(rot(clip, (1, 0, 0), sg * a))
            self.ring = self.ring.clean()
        m = P.KEEPOUT_MARGIN
        fl = np.arange(P.FLEX_STOP[0], P.FLEX_STOP[1] + 1e-6, P.SWEEP_STEP)
        fat_p = ring_body(m, "x")
        self.ring_sweep_palm = fuse(*[rot(fat_p, (1, 0, 0), -a) for a in fl])
        dv = np.arange(P.DEV_STOP[0], P.DEV_STOP[1] + 1e-6, P.SWEEP_STEP)
        fat_f = ring_body(m, "y")
        self.ring_sweep_fore = fuse(*[rot(fat_f, (0, 1, 0), a) for a in dv])
        self.flange = make_flange().cut(self.ring_sweep_palm).clean()
        self.clamp = {k: v.cut(self.ring_sweep_palm) for k, v in make_clamp_plates().items()}
        self.lugs = {sd: make_lug(sd).cut(self.ring_sweep_fore) for sd in (1, -1)}
        if self.palm is not None:  # notch the dev lug tops where the palm heel passes at the flex stops
            clip = self.palm.intersect(box(-16, 16, -32, 32, -12, 30))
            for sd in (1, -1):
                for f in np.arange(44.0, P.FLEX_STOP[1] + 2.01, 2.0):
                    for d in np.linspace(P.DEV_STOP[0], P.DEV_STOP[1], 7):
                        g = palm_pose(clip, -sd * f, d)
                        self.lugs[sd] = self.lugs[sd].cut(g).cut(g.translate(V(0, 0, -0.5)))
        self.lugs = {sd: v.clean() for sd, v in self.lugs.items()}
        self.frame = make_frame()
        swing = self.flange.intersect(
            box(-40, 40, -40, 40, -40, 6.0)
        )  # only the low part can reach the deck
        for k in deck_keepouts(swing):
            self.frame = self.frame.cut(k)
        self.frame = self.frame.clean()
        self.front = make_front_cover()
        self.sliders = {c: make_slider(c) for c in K.CORNERS}
        self.stop_pins = ring_stop_pins()
        print(f"  parts built in {time.time() - t0:.0f} s")

    def pose(self, flex: float, dev: float, solids: str = "check"):
        """Dict name -> shape in the forearm frame. solids='check': parts (+ strands inside the working envelope);
        'all': + bought parts."""
        out = {"wrist_ring": ring_pose(self.ring, dev)}
        for k, v in self.stop_pins.items():
            out[k] = ring_pose(v, dev)
        out["palm_flange"] = palm_pose(self.flange, flex, dev)
        out["clamp_stack"] = palm_pose(fuse(*self.clamp.values()), flex, dev)
        out["dev_lug_B"] = self.lugs[1]
        out["dev_lug_F"] = self.lugs[-1]
        out["forearm_frame"] = self.frame
        out["front_cover"] = self.front
        for c in K.CORNERS:
            out[f"dead_slider_{corner_tag(c)}"] = self.sliders[c]
        if K.in_envelope(flex, dev):
            out.update(strand_legs(flex, dev))
        if solids == "all":
            out.update(self.bought(flex, dev))
        return out

    def bought(self, flex, dev):
        """Bought parts, posed: MR84ZZ in the lugs on M4 set screws in the ring, the tackle pulleys (MR84ZZ on M4
        set screws), the crossing idlers (MR63ZZ on M3 set screws), the 2 mm aluminium dead-end pins."""
        out = {}
        b = P.BRG
        r4 = P.PIN_D / 2

        def race(axis, a0, a1, u, v, d, D):
            mk = cyl_x if axis == "x" else cyl_y
            return mk(a0, a1, u, v, D / 2).cut(mk(min(a0, a1) - 1, max(a0, a1) + 1, u, v, d / 2))

        ox, oy = P.RING_OUT
        for s, n in ((1, "R"), (-1, "L")):
            x0, y0 = P.PALM_LUG_X[0], P.FORE_LUG_Y[0]
            e = P.CARDAN_SCREW_L - P.LUG_GAP - b[2]  # set screw: this far into the ring, the rest across + in the bearing
            out["axle_flex_" + n] = ring_pose(cyl_x(*sorted((s * (ox - e), s * (x0 + b[2]))), 0, 0, r4), dev)
            out["bearing_flex_" + n] = palm_pose(race("x", *sorted((s * x0, s * (x0 + b[2]))), 0, 0, b[0], b[1]), flex, dev)
            tag = "B" if s > 0 else "F"
            out["axle_dev_" + tag] = ring_pose(cyl_y(*sorted((s * (oy - e), s * (y0 + b[2]))), 0, 0, r4), dev)
            out["bearing_dev_" + tag] = race("y", *sorted((s * y0, s * (y0 + b[2]))), 0, 0, b[0], b[1])
            for sy in (-1, 1):
                t = f"{n}{'B' if sy > 0 else 'F'}"
                xa, ya, za = s * P.ANCHOR_X, sy * P.ANCHOR_Y, P.ANCHOR_Z
                out["pulley_" + t] = palm_pose(race("x", xa - b[2] / 2, xa + b[2] / 2, ya, za, b[0], b[1]), flex, dev)
                xo = s * P.PALM_LUG_OUT_X
                out["pulley_axle_" + t] = palm_pose(cyl_x(*sorted((xo, xo - s * P.ANCHOR_SCREW_L)), ya, za, r4), flex, dev)
        for c in K.CORNERS:
            t = corner_tag(c)
            x = K.crossing(c)
            u, nn = x["u"], np.array([-x["u"][1], x["u"][0]])
            for key, zc in (("i1", P.Z_IDLER1), ("i2", P.Z_IDLER2)):
                q = x[key]
                hb = P.IDLER[2] / 2
                ring_ = cyl((*(q - nn * hb), zc), (*(q + nn * hb), zc), P.IDLER[1] / 2).cut(
                    cyl((*(q - nn * 2), zc), (*(q + nn * 2), zc), P.IDLER[0] / 2))
                out[f"idler_{key}_{t}"] = ring_
                hs = P.IDLER_SCREW_L / 2
                out[f"idler_axle_{key}_{t}"] = cyl((*(q - nn * hs), zc), (*(q + nn * hs), zc), P.IDLER[0] / 2)
            g = K.dead_layout(c)
            out[f"dead_pin_{t}"] = cyl_x(*sorted(dead_pin_span(c)), g["ry"], g["rz"], P.DEAD_ROD[0] / 2)
            out[f"dead_screw_{t}"], out[f"dead_nut_{t}"] = slider_screw(c)
        return out


def bundle_solids(flex=0.0, dev=0.0, n=25):
    tubes = K.bundle_tubes(flex, dev, n)
    out = []
    for p in tubes:
        pts = [V(*map(float, q)) for q in p]
        path = cq.Wire.assembleEdges([cq.Edge.makeSpline(pts)])
        t0 = p[1] - p[0]
        t0 = t0 / np.linalg.norm(t0)
        circ = cq.Wire.makeCircle(P.TUBE_OD / 2, V(*p[0]), V(*t0))
        try:
            out.append(cq.Solid.sweep(circ, [], path, makeSolid=True, isFrenet=False))
        except Exception:  # noqa: BLE001, S110 -- a sheath that OCC cannot sweep is only left out of the assembly view
            pass
    return out


# =====================================================================================================
# checks
# =====================================================================================================
def overlap(a, b) -> float:
    ba, bb = a.BoundingBox(), b.BoundingBox()
    if (
        ba.xmax < bb.xmin
        or bb.xmax < ba.xmin
        or ba.ymax < bb.ymin
        or bb.ymax < ba.ymin
        or ba.zmax < bb.zmin
        or bb.zmax < ba.zmin
    ):
        return 0.0
    try:
        return float(a.intersect(b).Volume())
    except Exception:  # noqa: BLE001 -- a failed boolean is reported as NaN (counted as a hit)
        return float("nan")


GROUPS = {  # rigid bodies; pairs inside one body are not checked
    "palm": ["palm_flange", "clamp_stack", "palm_chassis"],
    "ring": [
        "wrist_ring",
        "stop_pin_flex_R",
        "stop_pin_flex_L",
        "stop_pin_dev_B",
        "stop_pin_dev_F",
    ],
    "fore": ["dev_lug_B", "dev_lug_F", "forearm_frame", "front_cover"],
}
STRAND_TOL = 0.002  # mm3: a strand is 0.4 mm thick, so any real overlap counts


def body_of(name):
    if name.startswith("strand_"):
        return name
    for g, names in GROUPS.items():
        if name in names:
            return g
    return name


def interference(parts: dict, threshold: float = 0.05):
    names = list(parts)
    hits = []
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            if body_of(a) == body_of(b) or (a.startswith("strand_") and b.startswith("strand_")):
                continue
            th = STRAND_TOL if "strand_" in a + b else threshold
            v = overlap(parts[a], parts[b])
            if v > th or math.isnan(v):
                hits.append((a, b, round(v, 3), where(parts[a], parts[b])))
    return hits


def where(a, b):
    """Centre of the overlap of a and b (for the report)."""
    try:
        c = a.intersect(b).BoundingBox().center
        return [round(c.x, 1), round(c.y, 1), round(c.z, 1)]
    except Exception:  # noqa: BLE001
        return None


def load_palm():
    if not PALM_STEP.exists():
        return None
    wp = cq.importers.importStep(str(PALM_STEP))
    s = cq.Compound.makeCompound(wp.vals()) if len(wp.vals()) > 1 else wp.val()
    return s.moved(cq.Location(V(-P.W[0], -P.W[1], -P.W[2])))


def check_poses(bld: Builder, palm, quick: bool):
    """The rectangle grid up to the hard stops (+ the envelope's four corners); strands only inside the envelope."""
    fl = [P.FLEX_STOP[0], 0.0, P.FLEX_STOP[1]] if quick else list(P.POSE_GRID_FLEX)
    dv = [P.DEV_STOP[0], P.DEV_STOP[1]] if quick else list(P.POSE_GRID_DEV)
    k = 2.0 ** (-1.0 / P.ENVELOPE_P)
    poses = [(f, d) for f in fl for d in dv] + [(round(k * f, 1), round(k * d, 1)) for f in P.FLEX_STOP for d in P.DEV_STOP]
    res = {}
    for f, d in poses:
        parts = bld.pose(f, d)
        if palm is not None:
            parts["palm_chassis"] = palm_pose(palm, f, d)
        hits = interference(parts)
        res[f"{f:+.1f}/{d:+.1f}"] = hits
        print(
            f"  flex {f:+5.1f} dev {d:+5.1f}: "
            + ("clear" if not hits else "; ".join(f"{a} x {b} = {v} mm3 at {w}" for a, b, v, w in hits))
        )
    return res


def check_stops(bld: Builder):
    """Inside the range (stop - 2 deg) the stop pins touch nothing; 2 deg past the stop they hit the slot end."""
    out = {}
    pins = bld.stop_pins
    for name, (f, d) in {
        "flex+": (P.FLEX_STOP[1], 0),
        "flex-": (P.FLEX_STOP[0], 0),
        "dev+": (0, P.DEV_STOP[1]),
        "dev-": (0, P.DEV_STOP[0]),
    }.items():
        row = {}
        for tag, delta in (("inside", -2.0), ("past", 2.0)):
            if "flex" in name:
                ff = f + math.copysign(1.0, f) * delta
                other = palm_pose(bld.flange, ff, 0)
                v = sum(overlap(pins[k], other) for k in ("stop_pin_flex_R", "stop_pin_flex_L"))
            else:
                dd = d + math.copysign(1.0, d) * delta
                v = sum(
                    overlap(ring_pose(pins[k], dd), bld.lugs[sgn])
                    for k, sgn in (("stop_pin_dev_B", 1), ("stop_pin_dev_F", -1))
                )
            row[tag] = round(v, 3)
        row["ok"] = row["inside"] < 1e-3 and row["past"] > 1e-3
        out[name] = row
        print(
            f"  stop {name}: inside {row['inside']} mm3, 2 deg past {row['past']} mm3 -> {'OK' if row['ok'] else 'FAIL'}"
        )
    return out


def check_bought(bld: Builder):
    """The forearm-side bought parts at q = 0 (idlers, axles, turning pins, sliders, screws, nuts) against each other
    and the frame. Axles and pins are pressed / thread-formed into the frame, so they count as the frame's body; each
    idler is its own body (it must clear its pocket and every other part)."""
    b = bld.bought(0.0, 0.0)
    parts = {"forearm_frame": bld.frame, "front_cover": bld.front}
    for k, v in b.items():
        if k.startswith(("idler_", "dead_pin_", "dead_screw_", "dead_nut_")):
            parts[k] = v
    for c in K.CORNERS:
        parts[f"dead_slider_{corner_tag(c)}"] = bld.sliders[c]
    groups = {k: "fore" for k in parts if k.startswith(("idler_axle_", "dead_pin_", "forearm_frame", "front_cover"))}
    for c in K.CORNERS:  # slider, its nut and its screw are one adjuster
        t = corner_tag(c)
        for k in (f"dead_slider_{t}", f"dead_nut_{t}", f"dead_screw_{t}"):
            groups[k] = "adj_" + t
    names = list(parts)
    hits = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, bb = names[i], names[j]
            if groups.get(a, a) == groups.get(bb, bb):
                continue
            v = overlap(parts[a], parts[bb])
            if not v < 0.05:
                hits.append((a, bb, round(v, 3)))
    print("  bought parts at q = 0:", "clear" if not hits else hits)
    return hits


def sanity(bld: Builder):
    """The check must be able to fail: shift the ring 3 mm along +y into the back dev lug and expect an overlap
    (and the same pair at its real place must be clear)."""
    real = interference({"wrist_ring": bld.ring, "dev_lug_B": bld.lugs[1]})
    hits = interference({"wrist_ring": bld.ring.translate(V(0, 3.0, 0)), "dev_lug_B": bld.lugs[1]})
    ok = not real and bool(hits) and hits[0][2] > 1.0
    print(
        f"  sanity: ring in place {real}; pushed 3 mm into the lug {hits} -> {'OK' if ok else 'FAIL'}"
    )
    return {"in_place": real, "pushed_3mm": hits, "ok": ok}


# =====================================================================================================
# main
# =====================================================================================================
DENS = {"petg": 1.27, "pacf": 1.20}
PRINTED = {
    "wrist_ring": ("PA-CF (or PETG)", "flat, z up: the pin bores run along the layers"),
    "palm_flange": (
        "PA-CF (or PETG)",
        "upside down on the lug tops: the pin and dowel holes run along the layers",
    ),
    "dev_lug_B": ("PA-CF (or PETG)", "lying on its outer y face: pin hole vertical"),
    "dev_lug_F": ("PA-CF (or PETG)", "as dev_lug_B"),
    "forearm_frame": ("PETG", "on its back face (y+ down): all walls vertical"),
    "front_cover": ("PETG", "flat"),
    "dead_slider": ("PETG", "x4 (one shape for every corner); on its side, the screw and strand holes vertical"),
}


def main():
    quick = "--quick" in sys.argv
    OUT.mkdir(exist_ok=True)
    t0 = time.time()
    print("kinematics ...")
    kin = K.report()
    print("building parts ...")
    bld = Builder()
    q0 = bld.pose(0.0, 0.0, "all")
    printed = {k: q0[k] for k in PRINTED if k != "dead_slider"}
    printed["dead_slider"] = bld.sliders[(1, 1)]
    printed["palm_flange"] = bld.flange
    for k, v in bld.clamp.items():
        printed[k] = v
        PRINTED.setdefault(k, ("PETG", "flat on its back (grooves up)"))
    valid, masses = {}, {}
    w = V(*P.W)
    for old in OUT.glob("*.st*"):  # the old drive's parts (cranks, gears, swivels) must not linger
        if old.stem not in printed and old.stem != "wrist_assembly":
            old.unlink()
    for k, s in printed.items():
        valid[k] = bool(s.isValid()) and s.Volume() > 0
        mat = PRINTED[k][0]
        n = 4 if k == "dead_slider" else 1
        masses[k] = round(n * s.Volume() / 1000 * (DENS["pacf"] if "PA" in mat else DENS["petg"]), 1)
        sw = s.translate(w)
        cq.exporters.export(sw, str(OUT / f"{k}.step"))
        if not quick:
            cq.exporters.export(sw, str(OUT / f"{k}.stl"), tolerance=0.05, angularTolerance=0.2)
    print("  valid:", all(valid.values()), {k: v for k, v in valid.items() if not v})
    asm = cq.Assembly(name="tendra_wrist")
    for k, s in q0.items():
        asm.add(s.translate(w), name=k)
    if not quick:
        for i, t in enumerate(bundle_solids()):
            asm.add(t.translate(w), name=f"sheath_{i + 1:02d}")
    try:
        asm.save(str(OUT / "wrist_assembly.step"))
    except AttributeError:
        asm.export(str(OUT / "wrist_assembly.step"))
    print("checks ...")
    palm = bld.palm
    print("  palm chassis:", "loaded" if palm is not None else "NOT FOUND (run palm.py)")
    poses = check_poses(bld, palm, quick)
    stops = check_stops(bld)
    san = sanity(bld)
    bought_hits = check_bought(bld)
    allp = fuse(*[v for k, v in q0.items() if not k.startswith("strand_")])
    bb = allp.BoundingBox()
    summary = {
        "frame": "V1 world (mm); wrist centre W = " + str([round(v, 4) for v in P.W]),
        "kinematics": kin,
        "valid": valid,
        "mass_g_solid": masses,
        "mass_g_printed_total": round(sum(masses.values()), 1),
        "wrist_size_q0": {
            "x": round(bb.xlen, 1),
            "y": round(bb.ylen, 1),
            "z": [round(bb.zmin, 1), round(bb.zmax, 1)],
        },
        "forearm_top": {
            "width": 2 * P.SHELL_HALF_X,
            "depth": P.SHELL_Y[1] - P.SHELL_Y[0] + P.SHELL_T,  # incl. the front cover
            "z_range": [P.FRAME_Z_BOTTOM, P.FORE_LUG_TOP],
            "top_deck_z": list(P.TOP_DECK_Z),
        },
        "interference": poses,
        "interference_clear": all(not v for v in poses.values()),
        "stops": stops,
        "sanity": san,
        "bought_parts_q0": bought_hits,
        "palm_chassis_checked": palm is not None,
        "print": {k: {"material": v[0], "orientation": v[1]} for k, v in PRINTED.items()},
        "seconds": round(time.time() - t0),
    }
    (OUT / "wrist_summary.json").write_text(
        json.dumps(
            summary, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)
        )
    )
    print(f"done in {time.time() - t0:.0f} s -> {OUT}")


if __name__ == "__main__":
    main()
