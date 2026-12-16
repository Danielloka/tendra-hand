"""Tendra Hand wrist (lead-screw rod drive, 2026-12-13): CadQuery build, exports and checks.

    uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py [--quick]

A hollow cardan (dev outer about Y, flex inner about X) moved by two push-pull rods, one at each front corner of the
palm (a printed U-joint on the flex lug's ear: pin 1 an M3 screw, pin 2 a 2 mm aluminium pin). Each rod ends in an
M3 ball link on a carriage that a T8 (lead 8) brass nut drives up and down; the lead screw sits straight on the
horn of an HLS3606M lying across the forearm right under the joint (servos 17/18), one actuator module per side.
Both nuts the same way = flex, opposite = dev (wrist_params section 6, kinematics.py). Builds every part in the
wrist frame (origin = wrist centre W, V1 world axes), exports them shifted by W to out/:
    <part>.step / .stl     one per printed part, in its own build pose (q = 0)
    wrist_assembly.step    everything incl. bought parts as simple solids (git-ignored)
    wrist_summary.json     numbers + check results
Checks: solid validity, interference over the pose grid up to the hard stops (incl. the palm chassis STEP, the
rods, carriages and the drive stack), hard stops, the hand's sheath fan against the modules, and a sanity test that
a forced overlap is reported. --quick: 3 x 2 poses instead of 5 x 3, no STL.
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

LUG_PLATE_OUT = (
    26.8  # |x| of the palm lug's top plate (the palm bolts at x 23.4 + insert + 1.2 wall)
)
LUG_HALF_Y = 10.5  # the lug body's y half width (the palm bolts at y +-8)


def lug_profile(s: int):
    """The flex lug on side s (palm frame): the bearing part (x 19.4..24.4: round end around the pin, a body up to
    the top plate), the top plate (palm bolts) and, at the front corner, the ear that holds pin 1 of the rod's
    U-joint (round boss around ROD_P on the lug's outer face, joined to the body)."""
    x0, x1 = P.PALM_LUG_X
    zt = P.FLANGE_Z[1]
    xa, xb = sorted((s * x0, s * x1))
    xp0, xp1 = sorted((s * x0, s * LUG_PLATE_OUT))
    _, py, pz = P.ROD_P
    return fuse(
        cyl_x(xa, xb, 0, 0, P.LUG_R),
        box(xa, xb, -LUG_HALF_Y, LUG_HALF_Y, 0.0, zt),
        box(xp0, xp1, -LUG_HALF_Y, LUG_HALF_Y, P.FLANGE_Z[0], zt),
        cyl_x(xa, xb, py, pz, P.U_EAR_R),
        box(xa, xb, py, 0.0, pz, zt),
    )


def make_flange():
    """Palm flange in the palm frame, one print: the clamp pocket (floor with 32 holes) in the ring opening, two
    bridges (|y| <= BRIDGE_HALF_Y, z 9.5..15, over the ring's flex bosses) to the flex lugs; each lug has the
    MR84ZZ seat (from the inner face, shoulder outside with the key hole), the stop slot, two palm-bolt inserts on its
    top plate and the ear for the rod's U-joint (pin 1: an M3 screw thread-formed 5 mm into it, a 0.5 mm boss on
    the inner race-like land spaces the cross block off the lug)."""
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
        x1 = P.PALM_LUG_X[1]
        parts.append(
            cyl_x(*sorted((s * (x1 - 0.01), s * P.U_BLOCK["x"][0])), P.ROD_P[1], P.ROD_P[2], 3.0)
        )  # spacer boss: pin 1 threads through it into the lug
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
        xe = (
            s * P.U_BLOCK["x"][0]
        )  # pin 1: M3 thread-formed (2.5 hole) through the spacer boss into the lug
        f = f.cut(
            cyl_x(
                *sorted((xe + s * 0.1, xe - s * (P.U_BLOCK["x"][0] - P.PALM_LUG_X[1] + 5.0))),
                P.ROD_P[1],
                P.ROD_P[2],
                1.25,
            )
        )
    return f.clean()


# =====================================================================================================
# the rod's U-joint (built in local frames, posed with kinematics.u_frames)
# =====================================================================================================
def _block_u(s: int) -> tuple[float, float]:
    """The cross block's extent along pin 1, measured from A along the palm's +X axis."""
    a, b = sorted((s * P.U_BLOCK["x"][0], s * P.U_BLOCK["x"][1]))
    return a - s * P.ROD_P[0], b - s * P.ROD_P[0]


def make_block(s: int):
    """Cross block, local frame (u along pin 1 = palm +X, v along pin 2, w down from pin 1 toward pin 2): turns on
    pin 1 (3.3 bore on the M3 shank) and on pin 2 (2.15 bore, the pin is pressed into the head)."""
    u0, u1 = _block_u(s)
    hw, d = P.U_BLOCK["half_w"], P.U_PIN2_DZ
    rb = P.U_BLOCK["below_pin2"]  # round under pin 2: the rod head's bridge turns round it at a constant gap
    blk = fuse(box(u0, u1, -hw, hw, -P.U_BLOCK["top"], d), cyl((0, -hw, d), (0, hw, d), rb).intersect(box(u0, u1, -hw, hw, d - 0.01, d + rb)))
    blk = blk.cut(cyl((u0 - 1, 0, 0), (u1 + 1, 0, 0), 3.3 / 2))
    blk = blk.cut(cyl((0, -hw - 1, d), (0, hw + 1, d), (P.U_PIN2_D + 0.15) / 2))
    return blk.clean()


def make_head():
    """Rod head, local frame (a = across, b along pin 2, c down the rod from pin 2): a clevis round the block on
    pin 2 (pressed in), a bridge under the block, and a boss with the M3 thread for the rod (turn the rod to set
    its length)."""
    h = P.U_HEAD
    hw = P.U_BLOCK["half_w"]
    bi, bo = hw + h["gap"], hw + h["gap"] + h["cheek_t"]
    c_bridge = P.U_BLOCK["below_pin2"] + 0.6
    parts = [box(-h["half_x"], h["half_x"], sb * bi, sb * bo, -2.2, c_bridge) for sb in (-1, 1)]
    parts.append(box(-h["half_x"], h["half_x"], -bo, bo, c_bridge, c_bridge + 2.0))
    parts.append(cyl((0, 0, c_bridge + 1.0), (0, 0, c_bridge + 2.0 + h["boss_l"]), h["boss_r"]))
    hd = fuse(*parts)
    hd = hd.cut(cyl((0, -bo - 1, 0), (0, bo + 1, 0), (P.U_PIN2_D - 0.05) / 2))
    hd = hd.cut(
        cyl((0, 0, c_bridge + 3.0), (0, 0, c_bridge + 2.0 + h["boss_l"] + 0.1), 1.25)
    )  # M3 tap (2.5)
    return hd.clean()


def pin1_screw(s: int):
    """Pin 1 (palm frame): an M3 x 12 socket screw, thread-formed into the lug's ear, its shank through the block."""
    _, py, pz = P.ROD_P
    x0, x1 = P.U_BLOCK["x"]
    shank = cyl_x(*sorted((s * (x1 - 12.0 + 0.01), s * x1)), py, pz, 1.5)
    head = cyl_x(*sorted((s * x1, s * (x1 + 3.0))), py, pz, 2.75)
    return fuse(shank, head)


HEAD_ROD_C = (
    P.U_BLOCK["below_pin2"] + 0.6 + 3.5
)  # the rod starts this far down from pin 2 (inside the boss thread)


def rod_parts(s: int, flex: float, dev: float, blk, head):
    """The posed U-joint and rod of side s: block, head + rod + ball-link cup (one rigid body), pin 2, pin 1 screw."""
    u = K.u_frames(s, flex, dev)
    out = {}
    out["block"] = frame_to(blk, u["A"], u["x1"], u["e2"], u["e3"])
    rod = u["rod"]
    a_ax = np.cross(u["e2"], rod)
    hd = frame_to(head, u["c2"], a_ax, u["e2"], rod)
    bl = P.BALL_LINK
    b = u["B"]
    cup_r, cup_top = bl["cup_d"] / 2, bl["cup_l"] - bl["cup_d"] / 2
    cup = cyl(b + rod * cup_r, b - rod * cup_top, cup_r)
    cup = cup.cut(cq.Solid.makeSphere(bl["ball_d"] / 2 + 0.05, V(*b)))
    cup = cup.cut(
        cyl(b, b + np.array([0, 9.0, 0]), 1.75)
    )  # the stud's way out (toward the carriage, +y)
    r0 = u["c2"] + rod * HEAD_ROD_C
    r1 = b - rod * (cup_top - 1.0)
    out["rod"] = fuse(hd, cyl(r0, r1, P.ROD_D / 2 - 0.01), cup)
    hw = P.U_BLOCK["half_w"] + P.U_HEAD["gap"] + P.U_HEAD["cheek_t"]
    out["pin2"] = cyl(u["c2"] - u["e2"] * hw, u["c2"] + u["e2"] * hw, P.U_PIN2_D / 2)
    out["pin1"] = palm_pose(pin1_screw(s), flex, dev)
    return out


# =====================================================================================================
# forearm side: two dev lugs, the forearm top, the two actuator modules and their moving parts
# =====================================================================================================
LUG_FOOT_X = 12.5
LUG_FOOT_T = 4.0
LUG_BOLT_X = 9.0
def hull_prism(points_xy, z0, z1, grow):
    poly = MultiPoint([tuple(map(float, p)) for p in points_xy]).convex_hull.buffer(
        grow, quad_segs=4
    )
    return prism("z", z0, z1, list(poly.exterior.coords)[:-1])


def bundle_keepout(z0: float, z1: float, slabs: int = 4):
    """Where the free sheaths pass between z0 and z1 over the pose grid: the hull per slab, + tube radius + 1 mm."""
    zs = np.linspace(z0, z1, slabs + 1)
    tubes = [K.bundle_tubes(f, d).reshape(-1, 3) for f, d in K.grid(7, 5)]
    out = []
    for za, zb in zip(zs[:-1], zs[1:]):
        pts = []
        for t in tubes:
            pts += t[(t[:, 2] > za - 2) & (t[:, 2] < zb + 2)][:, :2].tolist()
        if pts:
            out.append(hull_prism(pts, za - 0.1, zb + 0.1, P.TUBE_OD / 2 + 1.0))
    return out


def rod_zone(s: int, z0: float):
    """The free space a rod and its ball link sweep in front of the module (x mirrored for the left side)."""
    yf = P.SHELL_Y[0] + 1.2  # the front wall is 1.2 thick where the ball links pass
    return box(
        s * P.MODULE_CUT[0], s * (P.SHELL_HALF_X - P.SHELL_T), yf, P.MODULE_CUT[2] + 0.01, z0, 10.0
    )


def module_cut(s: int):
    x0, x1, y0, y1, z0, z1 = P.MODULE_CUT
    return box(s * x0, s * x1, y0, y1, z0, z1)


BACK_COL = (
    15.3,
    21.0,
)  # y of the forearm top's back corner columns (the modules screw into them along y)
MODULE_SCREWS_BACK = [
    (24.0, -45.0),
    (33.0, -60.0),
]  # (|x|, z) of the 2 M3 per module into the back column
# The modules' foot no longer screws into the lane plate (2026-12-14: the 3 mm plate can't take an M3 insert, the
# screw head hit the outer wall and no driver reached it under the servo shelf). The module has lips in the
# transition's rebates beside the opening, like the rigid spacer's side plugs: 4 x M2 x 8 from outside into the
# transition's bosses (forearm.side_lips, forearm.plug_screws).


def make_forearm_top():
    """Forearm top, one print (upside down on the lug pads... or on its back face): the comb plate as its bottom
    (interface to the bay), the front and back walls, the side walls in front of and behind the modules, two back
    corner columns (the modules screw into them), and two pads that carry the dev lugs. Open at the sides for the
    actuator modules and, in front of them, for the rods."""
    X, t = P.SHELL_HALF_X, P.SHELL_T
    yf, yb = P.SHELL_Y
    zb0, zb1 = P.FRAME_Z_BOTTOM, P.Z_COMB
    zt0, zt1 = P.TOP_DECK_Z
    parts = [
        box(-X, X, yf, yb, zb0, zb1),
        box(-X, X, yf, yf + t, zb1 - 0.01, zt1),
        box(-X, X, yb - t, yb, zb1 - 0.01, zt1),
    ]
    for s in (-1, 1):
        parts.append(box(*sorted((s * (X - t), s * X)), yf, P.MODULE_CUT[2] - 0.3, zb1 - 0.01, zt1))
        parts.append(box(*sorted((s * (X - t), s * X)), P.MODULE_CUT[3] + 0.3, yb, zb1 - 0.01, zt1))
        parts.append(
            box(
                *sorted((s * P.MODULE_CUT[0], s * (X - t + 0.01))),
                BACK_COL[0],
                yb - t + 0.01,
                zb1 - 0.01,
                zt0,
            )
        )
    for sd in (-1, 1):
        y0, y1 = sorted((sd * 15.0, sd * (yb - t + 0.01 if sd > 0 else -(yf + t) + 0.01)))
        parts.append(box(-LUG_FOOT_X, LUG_FOOT_X, y0, y1, zt0, zt1))
        parts.append(box(-LUG_FOOT_X, LUG_FOOT_X, y0, y1, zb1 - 0.01, zt0 + 0.01).cut(
            box(-LUG_FOOT_X + t, LUG_FOOT_X - t, y0 - 1, y1 + 1, zb1 - 1, zt0 - 3.0)))  # fmt: skip
    f = fuse(*parts)
    for k in bundle_keepout(zb1 - 0.5, zt1 + 0.5):
        f = f.cut(k)
    for s in (-1, 1):
        f = f.cut(module_cut(s)).cut(rod_zone(s, zb0 - 1))
    for c in K.bundle_cells():
        f = f.cut(cyl_z(zb0 - 0.1, zb1 + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for bx, by in P.INTERFACE_BOLTS:
        f = f.cut(cyl_z(zb0 - 0.1, zb0 + P.INSERT_M3[1], bx, by, P.INSERT_M3[0] / 2))
    for side in (-1, 1):  # dev lug bolts from below through the pads
        for x in (-LUG_BOLT_X, LUG_BOLT_X):
            f = f.cut(cyl_z(zb1 - 1, zt1 + 0.1, x, side * sum(P.FORE_LUG_Y) / 2, P.M3_CLEAR / 2))
    for s in (-1, 1):  # module screws: M3 inserts along y into the back columns
        for x, z in MODULE_SCREWS_BACK:
            f = f.cut(
                cyl_y(BACK_COL[0] - 0.1, BACK_COL[0] + P.INSERT_M3[1], s * x, z, P.INSERT_M3[0] / 2)
            )
    return f.clean()


def make_lug(side: int):
    """Dev lug on side `side` (+1 back, -1 front), forearm frame: MR84ZZ seat from the inner face (shoulder outside
    with the key hole), stop slot on the inner face, a widened foot with two M3 inserts from below (bolts come up
    through the forearm top's pad)."""
    y0, y1 = P.FORE_LUG_Y
    ya, yb = sorted((side * y0, side * y1))
    zd = P.TOP_DECK_Z[1]
    hx, ft = P.FORE_LUG_HALF_X, LUG_FOOT_X
    prof = [(-ft, zd), (ft, zd), (ft, zd + LUG_FOOT_T), (hx, zd + LUG_FOOT_T + 9.0), (hx, P.FORE_LUG_TOP),
            (-hx, P.FORE_LUG_TOP), (-hx, zd + LUG_FOOT_T + 9.0), (-ft, zd + LUG_FOOT_T)]  # fmt: skip
    lug = prism("y", ya, yb, prof)
    b = P.BRG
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
        )
    )
    for x in (-LUG_BOLT_X, LUG_BOLT_X):
        lug = lug.cut(
            cyl_z(zd - 0.1, zd + P.INSERT_M3[1], x, side * (y0 + y1) / 2, P.INSERT_M3[0] / 2)
        )
    return lug.clean()


# ---------------------------------------------------------------------------------------------------------------
# actuator module (right side; the left one is its mirror image)
# ---------------------------------------------------------------------------------------------------------------
SX, SY = P.SCREW_XY
CAR = P.CARRIAGE
WALL_IN_Y = (
    CAR["half_y"] + 0.2
)  # the carriage runs between the back wall and the front strip (+-0.2)
WALL_OUT_Y = WALL_IN_Y + 2.2
FRONT_STRIP_TOP = -28.0  # the rod heads dip to z -25.4 here when flexed; the back wall alone keeps the carriage from
# turning (a turn either way pushes one of its back corners into the wall), the strip only helps lower down
FRONT_STRIP_X0 = (
    SX + P.BALL_LINK["cup_d"] / 2 + 1.0 + 3.0
)  # the front wall only outside the rod's cup
PLATE_Z = (P.BEARING_Z[0] - 2.3, P.BEARING_Z[1])  # bearing plate (MR128ZZ seat from the top)
PLATE_X0 = SX - P.MR128[1] / 2 - 2.0
MODULE_BOTTOM = -129.8  # stands on the bay's lane plate (z -130)
SHELF = (
    SX + P.HLS_X0 * -1 + 0.4,
    -6.5,
    6.5,
)  # outer tab shelf: from past the case end outward, y range
TAB_HOLE_X = (
    SX - P.HLS_HOLE_X[0],
    SX - P.HLS_HOLE_X[1],
)  # outer / inner tab hole x (the case points inward)
SCREW_TOP = -14.0
SCREW_BOTTOM = P.COUPLER_Z[0] + 2.1  # inside the coupler, just above the horn screw head pocket


def carriage_bottom(ball_z: float) -> float:
    return ball_z - (CAR["h"] - CAR["plate_t"] / 2)


def _module_side(m):
    """Lips in the transition's rebates (screwed from outside) and the outer wall made flush with the transition's
    tapered shell below the interface (it stood up to 0.4 proud at the bottom)."""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "forearm"))
    import forearm as FA  # the transition's shell, rebates and screws (imported here: forearm reads wrist_params)

    dz = cq.Vector(0, 0, FA.BAY_Z0)  # bay frame -> wrist frame
    z1 = P.FRAME_Z_BOTTOM - 0.3
    lips = FA.side_lips(MODULE_BOTTOM - FA.BAY_Z0, z1 - FA.BAY_Z0, WALL_OUT_Y - 1.0).translate(dz)
    keep = FA.shell_envelope().translate(dz).fuse(box(-100, 100, -100, 100, P.FRAME_Z_BOTTOM - 0.01, 100))
    return m.intersect(keep).fuse(lips).clean()


def make_module():
    """Right actuator module, one print (on its outer face): the outer wall (the forearm's side surface), the back
    wall and a front strip that guide the carriage, the bearing plate (MR128ZZ from the top) and the shelf for the
    servo's outer tab. The servo's inner tab screws to the post on the bay's lane plate."""
    X, t = P.SHELL_HALF_X, P.MODULE_WALL
    xw = X - t
    zt = P.MODULE_TOP_Z
    parts = [
        box(xw, X, -WALL_OUT_Y, WALL_OUT_Y, MODULE_BOTTOM, zt),
        box(PLATE_X0 - 1.5, X, WALL_IN_Y, WALL_OUT_Y, PLATE_Z[0], zt),
        box(FRONT_STRIP_X0, X, -WALL_OUT_Y, -WALL_IN_Y, PLATE_Z[0], FRONT_STRIP_TOP),  # low: the U-joint passes over it
        box(PLATE_X0, X, -WALL_OUT_Y, WALL_OUT_Y, *PLATE_Z),
        box(
            SHELF[0],
            xw + 0.01,
            SHELF[1],
            SHELF[2],
            P.SERVO_TOP_Z + P.HLS_TAB_Z[0] - 4.0,
            P.SERVO_TOP_Z + P.HLS_TAB_Z[0],
        ),
        box(
            SHELF[0],
            xw + 0.01,
            -WALL_OUT_Y,
            WALL_OUT_Y,
            P.SERVO_TOP_Z + P.HLS_TAB_Z[0] - 4.0,
            PLATE_Z[0] + 0.01,
        ).cut(
            box(
                SHELF[0] - 2,
                xw - 0.5,
                -WALL_IN_Y,
                WALL_IN_Y,
                P.SERVO_TOP_Z + P.HLS_TAB_Z[0] + 0.01,
                PLATE_Z[0] - 0.5,
            )
        ),  # fmt: skip
    ]
    for y in (-1, 1):  # feet for the 2 screws down into the lane plate
        parts.append(
            box(
                SHELF[0],
                xw + 0.01,
                *sorted((y * 8.0, y * WALL_OUT_Y)),
                MODULE_BOTTOM,
                MODULE_BOTTOM + 5.0,
            )
        )
    m = fuse(*parts)
    m = m.cut(cyl_z(P.BEARING_Z[0], P.BEARING_Z[1] + 0.1, SX, SY, (P.MR128[1] + P.PRESS) / 2))
    m = m.cut(cyl_z(PLATE_Z[0] - 0.1, P.BEARING_Z[0] + 0.1, SX, SY, 4.7))
    for y in (-P.HLS_TAB_HOLE_Y, P.HLS_TAB_HOLE_Y):  # outer tab: 2 x M2 self-tapping (1.6 pilot)
        m = m.cut(cyl_z(P.SERVO_TOP_Z + P.HLS_TAB_Z[0] - 4.1, P.SERVO_TOP_Z + P.HLS_TAB_Z[0] + 0.1, TAB_HOLE_X[0], y, 0.8))
    m = _module_side(m)
    for x, z in MODULE_SCREWS_BACK:
        m = m.cut(cyl_y(WALL_IN_Y - 0.1, WALL_OUT_Y + 0.1, x, z, P.M3_CLEAR / 2))
    return m.clean()


def make_carriage():
    """Carriage (built at z = 0 = its bottom): a plate under the nut's flange (2 M3 down into inserts... the flange's
    holes), a sleeve round the nut body, and an M3 insert in the plate's front face for the ball stud."""
    h, pt = CAR["h"], CAR["plate_t"]
    c = fuse(
        box(SX - CAR["half_x"], SX + CAR["half_x"], -CAR["half_y"], CAR["half_y"], h - pt, h),
        cyl_z(0.0, h - pt + 0.01, SX, SY, CAR["body_r"]),
    )
    c = c.cut(cyl_z(-0.1, h + 0.1, SX, SY, (P.NUT["body_d"] + 0.2) / 2))
    for a in (45.0, 225.0):  # 2 of the flange's 4 holes: M3 inserts
        x, y = (
            SX + P.NUT["pcd"] / 2 * math.cos(math.radians(a)),
            SY + P.NUT["pcd"] / 2 * math.sin(math.radians(a)),
        )
        c = c.cut(cyl_z(h - P.INSERT_M3[1], h + 0.1, x, y, P.INSERT_M3[0] / 2))
    zb = h - pt / 2
    c = c.cut(
        cyl_y(-CAR["half_y"] - 0.1, -CAR["half_y"] + P.INSERT_M3[1], SX, zb, P.INSERT_M3[0] / 2)
    )
    return c.clean()


def make_coupler():
    """Coupler on the servo horn: 4 M2 screws in the horn stand up as pins in slip holes (torque only, no axial
    load into the servo), the screw clamped by 2 M3 set screws, a boss up to the MR128ZZ's inner race."""
    z0, z1 = P.COUPLER_Z
    zd = z1 - 2.6  # the disc stays under the bearing plate's shoulder (0.6 gap); a boss reaches the inner race
    c = fuse(cyl_z(z0, zd, SX, SY, 7.5), cyl_z(zd - 0.01, P.BEARING_Z[0], SX, SY, 4.4))
    c = c.cut(cyl_z(SCREW_BOTTOM - 0.3, P.BEARING_Z[0] + 0.1, SX, SY, (P.SCREW["d"] + 0.1) / 2))
    c = c.cut(cyl_z(z0 - 0.1, z0 + 2.0, SX, SY, 3.8))  # the stock horn screw's head (1.6; horn top is flat)
    for k in range(4):
        a = math.radians(22.5 + 90 * k)
        c = c.cut(cyl_z(z0 - 0.1, z0 + 3.0, SX + 6.0 * math.cos(a), SY + 6.0 * math.sin(a), 1.15))
    zs = (z0 + 2.0 + zd) / 2
    for a in (0.0, 90.0):
        d = np.array([math.cos(math.radians(a)), math.sin(math.radians(a)), 0])
        c = c.cut(cyl((SX, SY, zs) + d * 3.0, (SX, SY, zs) + d * 8.0, 1.25))
    return c.clean()


def make_collar():
    z0, z1 = P.COLLAR_Z
    c = fuse(cyl_z(z0, z1, SX, SY, 7.0), cyl_z(P.BEARING_Z[1], z0 + 0.01, SX, SY, 5.0))
    c = c.cut(cyl_z(P.BEARING_Z[1] - 0.1, z1 + 0.1, SX, SY, (P.SCREW["d"] + 0.1) / 2))
    c = c.cut(cyl((SX, SY, (z0 + z1) / 2), (SX + 8.0, SY, (z0 + z1) / 2), 1.25))
    return c.clean()


def servo_model():
    """HLS3606M (right module), shaft up at (SX, SY), case pointing inward (-x): case, tabs, horn."""
    zt = P.SERVO_TOP_Z
    x0, x1 = SX - P.HLS_X1, SX - P.HLS_X0  # case x range (long end inward)
    hw = P.HLS["W"] / 2
    case = box(x0, x1, -hw, hw, zt - P.HLS["H"], zt)
    tx0, tx1 = SX - P.HLS_TAB_X[1], SX - P.HLS_TAB_X[0]
    tabs = box(tx0, tx1, -hw, hw, zt + P.HLS_TAB_Z[0], zt + P.HLS_TAB_Z[1])
    horn = fuse(cyl_z(zt + P.HORN_Z0, zt + P.HORN_DISC_TOP, SX, SY, P.HORN["d"] / 2),
                cyl_z(zt + P.HORN_Z0, zt + P.HORN_HUB_TOP, SX, SY, P.HORN["hub_d"] / 2))  # fmt: skip
    return fuse(case, tabs), horn


def drive_static():
    """The parts that stay put (right side): servo, horn, coupler, MR128ZZ, collar, lead screw."""
    sv, horn = servo_model()
    b = P.MR128
    brg = cyl_z(*P.BEARING_Z, SX, SY, b[1] / 2).cut(
        cyl_z(P.BEARING_Z[0] - 1, P.BEARING_Z[1] + 1, SX, SY, b[0] / 2)
    )
    screw = cyl_z(SCREW_BOTTOM, SCREW_TOP, SX, SY, P.SCREW["d"] / 2)
    return {"servo": sv, "horn": horn, "bearing_mr128": brg, "lead_screw": screw}


def nut_model():
    """Brass flange nut at z = 0 = carriage bottom: flange on top of the carriage plate, body down in the sleeve."""
    h = CAR["h"]
    n = fuse(cyl_z(h, h + P.NUT["flange_t"], SX, SY, P.NUT["flange_d"] / 2),
             cyl_z(h + P.NUT["flange_t"] - P.NUT["l"], h + 0.01, SX, SY, P.NUT["body_d"] / 2))  # fmt: skip
    return n.cut(cyl_z(-5, h + 10, SX, SY, P.SCREW["d"] / 2))


def ball_stud(ball_z: float):
    """Ball (at the rod's ball centre) and its M3 stud into the carriage's front insert (right side)."""
    b = np.array([SX, P.ROD_B_DY, ball_z])
    ball = cq.Solid.makeSphere(P.BALL_LINK["ball_d"] / 2, V(*b))
    stud = cyl(b, (SX, -CAR["half_y"] + 4.0, ball_z), 1.5)
    return fuse(ball, stud)
def drop_slivers(shape, vmin: float = 1.0):
    """Only the solids of at least vmin mm3 (a sweep of cuts can leave specks that print as nothing)."""
    keep = [s for s in shape.Solids() if s.Volume() >= vmin]
    return keep[0] if len(keep) == 1 else cq.Compound.makeCompound(keep)


def keepouts(shape, step: float = 4.0, margin: float = 1.0, zmax: float = -5.0):
    """A palm-side shape posed over the hard-stop rectangle wherever it dips below zmax; each copy and the copy
    moved down by the margin (a forearm-side part is cut by them)."""
    fl = np.unique(np.r_[np.arange(P.FLEX_STOP[0], P.FLEX_STOP[1], step), P.FLEX_STOP[1]])
    dv = np.unique(np.r_[np.arange(P.DEV_STOP[0], P.DEV_STOP[1], step), P.DEV_STOP[1]])
    out = []
    for f in fl:
        for d in dv:
            g = palm_pose(shape, f, d)
            if g.BoundingBox().zmin < zmax:
                out += [g, g.translate(V(0, 0, -margin))]
    return out


def mirror_side(shape, s: int):
    return shape if s > 0 else mirror_x(shape)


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
        if (
            self.palm is not None
        ):  # notch the dev lug tops where the palm heel passes at the flex stops
            clip = self.palm.intersect(box(-16, 16, -32, 32, -12, 30))
            for sd in (1, -1):
                for f in np.arange(44.0, P.FLEX_STOP[1] + 2.01, 2.0):
                    for d in np.linspace(P.DEV_STOP[0], P.DEV_STOP[1], 7):
                        g = palm_pose(clip, -sd * f, d)
                        self.lugs[sd] = self.lugs[sd].cut(g).cut(g.translate(V(0, 0, -0.5)))
        self.lugs = {sd: v.clean() for sd, v in self.lugs.items()}
        self.blocks = {s: make_block(s) for s in K.SIDES}
        self.head = make_head()
        self.top = make_forearm_top()
        mod = make_module()
        self.modules = {s: mirror_side(mod, s) for s in K.SIDES}
        for k in keepouts(self.flange):  # the whole flange: with dev its top corners reach z -15 too
            self.top = self.top.cut(k)
            for s in K.SIDES:
                self.modules[s] = self.modules[s].cut(k)
        self.top = self.top.clean()
        self.modules = {s: drop_slivers(v.clean()) for s, v in self.modules.items()}  # the sweep left slivers on L
        car, cpl, col, nut = make_carriage(), make_coupler(), make_collar(), nut_model()
        stat = drive_static()
        self.carriage = {s: mirror_side(car, s) for s in K.SIDES}
        self.nut = {s: mirror_side(nut, s) for s in K.SIDES}
        self.coupler = {s: mirror_side(cpl, s) for s in K.SIDES}
        self.collar = {s: mirror_side(col, s) for s in K.SIDES}
        self.static = {s: {k: mirror_side(v, s) for k, v in stat.items()} for s in K.SIDES}
        self.stop_pins = ring_stop_pins()
        print(f"  parts built in {time.time() - t0:.0f} s")

    def pose(self, flex: float, dev: float, solids: str = "check"):
        """Dict name -> shape in the forearm frame. solids='check': the printed parts and the moving drive parts;
        'all': + every bought part."""
        out = {"wrist_ring": ring_pose(self.ring, dev)}
        for k, v in self.stop_pins.items():
            out[k] = ring_pose(v, dev)
        out["palm_flange"] = palm_pose(self.flange, flex, dev)
        out["clamp_stack"] = palm_pose(fuse(*self.clamp.values()), flex, dev)
        out["dev_lug_B"] = self.lugs[1]
        out["dev_lug_F"] = self.lugs[-1]
        out["forearm_top"] = self.top
        for s in K.SIDES:
            t = "R" if s > 0 else "L"
            out[f"module_{t}"] = self.modules[s]
            bz = K.ball_z(s, flex, dev)
            dz = V(0, 0, carriage_bottom(bz))
            out[f"carriage_{t}"] = self.carriage[s].translate(dz)
            out[f"nut_{t}"] = self.nut[s].translate(dz)
            out[f"ball_stud_{t}"] = mirror_side(ball_stud(bz), s)
            rp = rod_parts(s, flex, dev, self.blocks[s], self.head)
            out[f"u_block_{t}"] = rp["block"]
            out[f"rod_{t}"] = rp["rod"]
            out[f"u_pin2_{t}"] = rp["pin2"]
            out[f"u_pin1_{t}"] = rp["pin1"]
            out[f"coupler_{t}"] = self.coupler[s]
            out[f"collar_{t}"] = self.collar[s]
            out[f"lead_screw_{t}"] = self.static[s]["lead_screw"]
            out[f"servo_{t}"] = self.static[s]["servo"]
            out[f"horn_{t}"] = self.static[s]["horn"]
            out[f"bearing_mr128_{t}"] = self.static[s]["bearing_mr128"]
        if solids == "all":
            out.update(self.bought(flex, dev))
        return out

    def bought(self, flex, dev):
        """The cardan's bought parts, posed: MR84ZZ in the lugs on M4 set screws in the ring."""
        out = {}
        b = P.BRG
        r4 = P.PIN_D / 2

        def race(axis, a0, a1, u, v, d, D):
            mk = cyl_x if axis == "x" else cyl_y
            return mk(a0, a1, u, v, D / 2).cut(mk(min(a0, a1) - 1, max(a0, a1) + 1, u, v, d / 2))

        ox, oy = P.RING_OUT
        for s, n in ((1, "R"), (-1, "L")):
            x0, y0 = P.PALM_LUG_X[0], P.FORE_LUG_Y[0]
            e = P.CARDAN_SCREW_L - P.LUG_GAP - b[2]
            out["axle_flex_" + n] = ring_pose(
                cyl_x(*sorted((s * (ox - e), s * (x0 + b[2]))), 0, 0, r4), dev
            )
            out["bearing_flex_" + n] = palm_pose(
                race("x", *sorted((s * x0, s * (x0 + b[2]))), 0, 0, b[0], b[1]), flex, dev
            )
            tag = "B" if s > 0 else "F"
            out["axle_dev_" + tag] = ring_pose(
                cyl_y(*sorted((s * (oy - e), s * (y0 + b[2]))), 0, 0, r4), dev
            )
            out["bearing_dev_" + tag] = race(
                "y", *sorted((s * y0, s * (y0 + b[2]))), 0, 0, b[0], b[1]
            )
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
    "palm": ["palm_flange", "clamp_stack", "palm_chassis", "u_pin1_R", "u_pin1_L"],
    "ring": ["wrist_ring", "stop_pin_flex_R", "stop_pin_flex_L", "stop_pin_dev_B", "stop_pin_dev_F"],
    "fore": ["dev_lug_B", "dev_lug_F", "forearm_top", "module_R", "module_L", "bearing_mr128_R", "bearing_mr128_L"],
}
for _t in ("R", "L"):
    GROUPS["rod_" + _t] = ["rod_" + _t, "u_pin2_" + _t]  # pin 2 is pressed into the rod head
    GROUPS["carriage_" + _t] = ["carriage_" + _t, "nut_" + _t, "ball_stud_" + _t]
    GROUPS["screw_" + _t] = ["coupler_" + _t, "collar_" + _t, "lead_screw_" + _t, "horn_" + _t]  # turns as one
# the parts that sit on each other by design (zero-gap contacts are fine, but a boolean can report a sliver)
TOUCH = {
    frozenset(p)
    for t in ("R", "L")
    for p in (
        ("servo_" + t, "horn_" + t),
        ("servo_" + t, "fore"),  # the outer tab on the module's shelf
        ("fore", "screw_" + t),  # the MR128ZZ (pressed into the module) on the screw
        ("carriage_" + t, "screw_" + t),
    )
}


def body_of(name):
    for g, names in GROUPS.items():
        if name in names:
            return g
    return name


def interference(parts: dict, threshold: float = 0.05):
    names = list(parts)
    hits = []
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            ga, gb = body_of(a), body_of(b)
            if ga == gb:
                continue
            th = 0.5 if frozenset((ga, gb)) in TOUCH else threshold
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
    """The rectangle grid up to the hard stops: the rods work over the whole rectangle (no envelope needed)."""
    fl = [P.FLEX_STOP[0], 0.0, P.FLEX_STOP[1]] if quick else list(P.POSE_GRID_FLEX)
    dv = [P.DEV_STOP[0], P.DEV_STOP[1]] if quick else list(P.POSE_GRID_DEV)
    res = {}
    for f, d in [(f, d) for f in fl for d in dv]:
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


def fan_points() -> np.ndarray | None:
    """The hand's sheath fan (lane plate z -130 up to the comb's underside) as points in the wrist frame, from the
    forearm layout (bay frame x, y = wrist frame x, y; the fan ends at FRAME_Z_BOTTOM)."""
    try:
        sys.path.insert(0, str(HERE.parent / "forearm"))
        import layout as LY  # noqa: PLC0415
    except Exception as e:  # noqa: BLE001 -- reported, not fatal
        print("  fan: forearm layout not readable:", e)
        return None
    rts = LY.fan_routes(LY.slots(), 0.0, n=81)
    pts = np.vstack(list(rts.values()))
    pts[:, 2] += P.FRAME_Z_BOTTOM - LY.FAN_H
    return pts


def check_fan(bld: Builder):
    """Smallest gap (mm, to the tube surface) between the hand's sheath fan and the right drive's parts (the left
    side is the mirror image)."""
    pts = fan_points()
    if pts is None:
        return None
    q0 = bld.pose(0.0, 0.0)
    out = {}
    for k in ("module_R", "servo_R", "horn_R", "coupler_R", "bearing_mr128_R", "collar_R", "carriage_R", "nut_R"):
        s = q0[k]
        bb = s.BoundingBox()
        m = 10.0
        near = pts[(pts[:, 0] > bb.xmin - m) & (pts[:, 0] < bb.xmax + m) & (pts[:, 1] > bb.ymin - m)
                   & (pts[:, 1] < bb.ymax + m) & (pts[:, 2] > bb.zmin - m) & (pts[:, 2] < bb.zmax + m)]  # fmt: skip
        if not len(near):
            out[k] = None
            continue
        d = min(s.distance(cq.Vertex.makeVertex(*map(float, q))) for q in near)
        out[k] = round(float(d) - P.TUBE_OD / 2, 2)
    print("  fan gaps (mm, tube surface):", out)
    return out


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
    "palm_flange": ("PA-CF (or PETG)", "upside down on the lug tops: the pin holes run along the layers"),
    "dev_lug_B": ("PA-CF (or PETG)", "lying on its outer y face: pin hole vertical"),
    "dev_lug_F": ("PA-CF (or PETG)", "as dev_lug_B"),
    "forearm_top": ("PETG", "on its back face (y+ down): walls vertical"),
    "module_R": ("PETG", "on its outer face (x+ down)"),
    "module_L": ("PETG", "mirror of module_R"),
    "carriage": ("PA-CF (or PETG)", "plate down (2 printed, the left one mirrored)"),
    "coupler": ("PA-CF (or PETG)", "horn face down (2 printed)"),
    "collar": ("PETG", "flat (2 printed)"),
    "u_block_R": ("PA-CF (or PETG)", "on its side, pin 1 bore vertical"),
    "u_block_L": ("PA-CF (or PETG)", "as u_block_R"),
    "rod_head": ("PA-CF (or PETG)", "boss up (2 printed); tap M3 for the rod"),
}


def printed_parts(bld: Builder, q0: dict) -> dict:
    out = {k: q0[k] for k in ("wrist_ring", "dev_lug_B", "dev_lug_F", "forearm_top", "module_R", "module_L")}
    out["palm_flange"] = bld.flange
    out["carriage"] = bld.carriage[1]
    out["coupler"] = bld.coupler[1]
    out["collar"] = bld.collar[1]
    out["u_block_R"] = bld.blocks[1]
    out["u_block_L"] = bld.blocks[-1]
    out["rod_head"] = bld.head
    for k, v in bld.clamp.items():
        out[k] = v
        PRINTED.setdefault(k, ("PETG", "flat on its back (grooves up)"))
    return out


def main():
    quick = "--quick" in sys.argv
    OUT.mkdir(exist_ok=True)
    t0 = time.time()
    print("kinematics ...")
    kin = K.report()
    print("building parts ...")
    bld = Builder()
    q0 = bld.pose(0.0, 0.0, "all")
    printed = printed_parts(bld, q0)
    valid, masses = {}, {}
    w = V(*P.W)
    for old in OUT.glob("*.st*"):  # the old drives' parts must not linger
        if old.stem not in printed and old.stem != "wrist_assembly":
            old.unlink()
    for k, s in printed.items():
        valid[k] = bool(s.isValid()) and s.Volume() > 0
        mat = PRINTED[k][0]
        masses[k] = round(s.Volume() / 1000 * (DENS["pacf"] if "PA" in mat else DENS["petg"]), 1)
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
    fan = check_fan(bld)
    bb = cq.Compound.makeCompound(list(q0.values())).BoundingBox()  # no boolean of ~40 parts (OCC crashed on it)
    summary = {
        "frame": "V1 world (mm); wrist centre W = " + str([round(v, 4) for v in P.W]),
        "kinematics": kin,
        "valid": valid,
        "mass_g_solid": masses,
        "mass_g_printed_total": round(sum(masses.values()) + masses["carriage"] + masses["coupler"]
                                      + masses["collar"] + masses["rod_head"], 1),  # fmt: skip
        "wrist_size_q0": {"x": round(bb.xlen, 1), "y": round(bb.ylen, 1), "z": [round(bb.zmin, 1), round(bb.zmax, 1)]},
        "forearm_top": {
            "width": 2 * P.SHELL_HALF_X,
            "depth": P.SHELL_Y[1] - P.SHELL_Y[0],
            "z_range": [P.FRAME_Z_BOTTOM, P.FORE_LUG_TOP],
        },
        "interference": poses,
        "interference_clear": all(not v for v in poses.values()),
        "stops": stops,
        "sanity": san,
        "fan_gaps_mm": fan,
        "palm_chassis_checked": palm is not None,
        "print": {k: {"material": v[0], "orientation": v[1]} for k, v in PRINTED.items()},
        "seconds": round(time.time() - t0),
    }
    (OUT / "wrist_summary.json").write_text(
        json.dumps(summary, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
    )
    print(f"done in {time.time() - t0:.0f} s -> {OUT}")


if __name__ == "__main__":
    main()
