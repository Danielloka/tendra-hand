"""Tendra Hand wrist: CadQuery build, exports and checks.

    uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py [--quick]

Builds every part in the wrist frame (origin = wrist centre W, V1 world axes), exports them shifted by W (so they
line up with the palm in the V1 world frame) to out/:
    <part>.step / .stl     one per printed part, in its own build pose (q = 0)
    wrist_assembly.step    everything incl. bought parts as simple solids (git-ignored)
    wrist_summary.json     numbers + check results
Checks: solid validity, interference over the pose grid (incl. the palm chassis STEP), hard stops, and a sanity
test that a forced overlap is reported. --quick: 3 x 2 poses instead of 5 x 3 and no STL.
"""

from __future__ import annotations

import itertools
import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import kinematics as K
import wrist_params as P

sys.path.insert(0, str(HERE.parent / "forearm"))
import parts as FAP  # the HLS3606M solid and its horn (../forearm/parts.py, its own `params`)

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
# cardan ring (ring frame; rotates by dev about Y)
# =====================================================================================================
def make_ring(m: float = 0.0, stop_pins: bool = False):
    """m > 0: a fattened copy used as a keep-out (inner opening -m, radial sizes +m, axial faces unchanged)."""
    hx, hy = P.X_BEARING[1], P.Y_BEARING[1]
    ix, iy = P.RING_IN[0] - m, P.RING_IN[1] - m
    h = P.RING_H / 2 + m
    body = box(-hx, hx, -hy, hy, -h, h)
    body = body.cut(prism("z", -h - 1, h + 1, rrect_pts(ix, iy, max(0.3, P.RING_IN_R - m))))
    br = P.BOSS_R + 2.0 + m  # bosses also carry the 2 mm stop pins (r 8.5)
    for s in (-1, 1):
        body = body.fuse(
            cyl_x(s * P.X_BEARING[0] if s > 0 else -hx, hx if s > 0 else -P.X_BEARING[0], 0, 0, br)
        )
        body = body.fuse(
            cyl_y(s * P.Y_BEARING[0] if s > 0 else -hy, hy if s > 0 else -P.Y_BEARING[0], 0, 0, br)
        )
    for sx in (-1, 1):  # corners cut back so the palm heel clears them at flex +-52
        for sy in (-1, 1):
            body = body.cut(box(sx * P.RING_CORNER_X, sx * (hx + 1), sy * P.RING_CORNER_Y, sy * (hy + 1), -20, 20))
    body = body.clean()
    if m > 0:
        return body
    d = P.BRG_624[1] + P.PRESS
    for s in (-1, 1):
        body = body.cut(cyl_x(s * (P.X_BEARING[0] - 0.01), s * (hx + 0.01), 0, 0, d / 2))
        body = body.cut(cyl_y(s * (P.Y_BEARING[0] - 0.01), s * (hy + 0.01), 0, 0, d / 2))
        # stop-pin holes (2 mm dowels, press): flex pin at +Z in the X boss, dev pin at -Z in the Y boss
        body = body.cut(
            cyl_x(s * hx, s * (hx - 3.5), 0, P.STOP_PIN_R, (P.STOP_PIN_D + P.PRESS) / 2)
        )
        body = body.cut(
            cyl_y(s * hy, s * (hy - 3.5), 0, -P.STOP_PIN_R, (P.STOP_PIN_D + P.PRESS) / 2)
        )
    return body


def ring_stop_pins():
    hx, hy, pr = P.X_BEARING[1], P.Y_BEARING[1], P.STOP_PIN_PROUD
    out = {}
    for s, n in ((1, "R"), (-1, "L")):
        out["stop_pin_flex_" + n] = cyl_x(
            s * (hx - 3.5), s * (hx + pr), 0, P.STOP_PIN_R, P.STOP_PIN_D / 2
        )
        out["stop_pin_dev_" + ("B" if s > 0 else "F")] = cyl_y(
            s * (hy - 3.5), s * (hy + pr), 0, -P.STOP_PIN_R, P.STOP_PIN_D / 2
        )
    return out


# =====================================================================================================
# palm side: flange (with lugs, clamp pocket, gimbal ears), clamp plates, swivels
# =====================================================================================================
def clamp_rows():
    cells = K.bundle_cells()
    ys = sorted({round(float(c[1]), 3) for c in cells})
    return cells, ys


def clamp_extent():
    _, ys = clamp_rows()
    y0 = ys[0] - P.CLAMP_GROOVE_W / 2 - P.CLAMP_BACK - P.CLAMP_END_T[0] + P.CLAMP_SQUEEZE
    y1 = ys[-1] + 1.0 - P.CLAMP_SQUEEZE + P.CLAMP_END_T[1]
    return y0, y1


def make_clamp_plates():
    """Laminated comb: one plate per tube row (U grooves open toward +y), the next plate's flat back is the lid;
    the last plate is a plain lid. Tubes run along z through the grooves (z 5..15). Plate i: y from
    (row_y + 0.9 - 2.6) to (row_y + 0.9); the groove bottom is 1.0 - squeeze below the tube centre's far side."""
    cells, ys = clamp_rows()
    z0, z1 = P.CLAMP_Z[0], P.FLANGE_Z[1]
    hx = P.CLAMP_HALF_X
    plates = {}
    for i, y in enumerate(ys):
        top = y + 1.0 - P.CLAMP_SQUEEZE  # tube top minus squeeze: the next plate's back sits here
        bot = top - P.CELL_PITCH - (P.CLAMP_END_T[0] if i == 0 else 0.0)
        p = box(-hx, hx, bot, top, z0, z1)
        for c in cells:
            if abs(c[1] - y) < 1e-3:
                p = p.cut(
                    box(
                        c[0] - P.CLAMP_GROOVE_W / 2,
                        c[0] + P.CLAMP_GROOVE_W / 2,
                        y - 1.0 + P.CLAMP_SQUEEZE,
                        top + 0.1,
                        z0 - 1,
                        z1 + 1,
                    )
                )
        plates[f"clamp_plate_{i + 1}"] = p
    top = ys[-1] + 1.0 - P.CLAMP_SQUEEZE
    plates["clamp_lid"] = box(-hx, hx, top, top + P.CLAMP_END_T[1], z0, z1)
    return plates


def make_flange(keepout=None):
    """Palm flange in the palm frame (z 10..15 plate, flex lugs, clamp pocket with tube floor, gimbal ears)."""
    z0, z1 = P.FLANGE_Z
    hx, hy = P.FLANGE_HALF
    y0, y1 = clamp_extent()
    plate = prism("z", z0, z1, rrect_pts(hx, hy, P.FLANGE_CORNER_R))
    pocket_body = box(
        -P.CLAMP_HALF_X - 0.6, P.CLAMP_HALF_X + 0.6, y0 - 2.2, y1 + 2.2, P.CLAMP_Z[0] - 1.5, z1
    )
    # set-screw bosses (2 x M3 set screw along +y into the stack's first plate, low where there is room)
    ss = box(-7.5, 7.5, y0 - 5.0, y0, P.CLAMP_Z[0] - 1.5, P.CLAMP_Z[0] + 4.5)
    parts = [plate, pocket_body, ss]
    for s in (-1, 1):
        x0, x1 = sorted((s * P.PALM_LUG_X[0], s * P.PALM_LUG_X[1]))
        parts.append(box(x0, x1, -10.5, 10.5, 0.0, z1))
        parts.append(cyl_x(x0, x1, 0, 0, P.LUG_R))
        parts += gimbal_ear(s)
    f = fuse(*parts)
    # clamp pocket (slide fit) and the tube floor with 32 holes
    f = f.cut(
        box(
            -P.CLAMP_HALF_X - P.CLEAR_SLIDE,
            P.CLAMP_HALF_X + P.CLEAR_SLIDE,
            y0 - P.CLEAR_SLIDE,
            y1 + P.CLEAR_SLIDE,
            P.CLAMP_Z[0],
            z1 + 1,
        )
    )
    cells, _ = clamp_rows()
    for c in cells:
        f = f.cut(cyl_z(P.CLAMP_Z[0] - 2, P.CLAMP_Z[0] + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for x in (-4.0, 4.0):  # M3 inserts for the set screws, along y
        f = f.cut(cyl_y(y0 - 5.1, y0 + 0.1, x, P.CLAMP_Z[0] + 2.0, P.INSERT_M3[0] / 2))
    # palm bolts: M3 x 4 short heat-set inserts from the top face
    for bx, by in P.FLANGE_BOLTS:
        f = f.cut(cyl_z(z1 - 5.0, z1 + 0.1, bx, by, P.INSERT_M3[0] / 2))
    # flex pins (press) and stop slots in the lug inner faces
    for s in (-1, 1):
        x0, x1 = sorted((s * P.PALM_LUG_X[0], s * P.PALM_LUG_X[1]))
        f = f.cut(cyl_x(x0 - 0.1, x1 + 0.1, 0, 0, (P.PIN_D + P.PRESS) / 2))
        sx0 = P.PALM_LUG_X[0] if s > 0 else -P.PALM_LUG_X[0] - P.STOP_SLOT_DEPTH
        slot = prism("x", sx0 - (0.01 if s > 0 else 0), sx0 + P.STOP_SLOT_DEPTH + (0 if s > 0 else 0.01),
                     arc_slot_pts(P.STOP_PIN_R, P.FLEX_STOP[0], P.FLEX_STOP[1], P.STOP_PIN_D / 2 + 0.15))  # fmt: skip
        f = f.cut(slot)
    if keepout is not None:
        f = f.cut(keepout)
    return f


def gimbal_frame(side: int):
    """(B, ear axis) of the palm gimbal on one side, palm frame."""
    xb, yb, zb = P.DRIVE["B"]
    return np.array([side * xb, yb, zb])


def gimbal_ear(side: int):
    """Flange ear (684ZZ seat) on the swivel axis outboard of B, joined to the flange plate by an L bracket that
    stays out of the swivel's sweep: a vertical web outboard of the swivel (x >= B + ear start) and a horizontal
    arm in front of it (y <= B_y - 9.5, z 10..15)."""
    b = gimbal_frame(side)
    e0, e1 = P.SWIVEL_EAR_X
    xa, xb_ = sorted((b[0] + side * e0, b[0] + side * e1))
    ear = cyl_x(xa, xb_, b[1], b[2], P.SWIVEL_EAR_R)
    web = box(xa, xb_, b[1] - 9.5 - 6.0, b[1], b[2], P.FLANGE_Z[1])
    ax0, ax1 = sorted((side * (P.FLANGE_HALF[0] - 3.0), b[0] + side * e1))
    arm = box(ax0, ax1, b[1] - 9.5 - 6.0, b[1] - 9.5, P.FLANGE_Z[0], P.FLANGE_Z[1])
    return [ear, web, arm]


def gimbal_ear_holes(side: int):
    b = gimbal_frame(side)
    e0, e1 = P.SWIVEL_EAR_X
    xa, xb_ = sorted((b[0] + side * e0 - side * 0.5, b[0] + side * e1 + side * 0.5))
    hole = cyl_x(xa, xb_, b[1], b[2], (P.BRG_684[1] + P.PRESS) / 2)
    # bearing seat 4 deep from the inner face + a 2 mm lip; the stub passes through
    return hole


def make_swivel_local():
    """Gimbal fork in its local frame: x = palm X (outboard for the right side), y = k (rod-end pin), z = w.
    The rod-end ball (centre at the origin) is clamped between the cheeks by an M3 screw along y."""
    t, g, hw = P.SWIVEL_CHEEK_T, P.SWIVEL_CHEEK_GAP, P.ROD_END["head_w"] / 2
    x0, x1 = P.SWIVEL_X
    w0, w1 = P.SWIVEL_W
    cheeks = [
        box(x0, x1, -(hw + g + t), -(hw + g), w0, w1),
        box(x0, x1, hw + g, hw + g + t, w0, w1),
    ]
    # outboard of the head (r 6.25) and on the side away from the rod (the rod leaves toward +w = -u)
    bridge = box(7.0, x1, -(hw + g + t), hw + g + t, w0, 2.5)
    f = fuse(*cheeks, bridge)
    f = f.cut(cyl_y(-10, 10, 0, 0, 1.7))  # M3 clamp screw through both cheeks and the ball
    f = f.cut(cyl_x(7.0, x1 + 0.1, 0, 0, (4.0 + P.PRESS) / 2))  # 4 mm stub pin pressed into the bridge
    return f


def swivel_stub_local():
    return cyl_x(7.0, P.SWIVEL_EAR_X[1] + 0.5, 0, 0, 2.0)


def swivel_place(shape, side: int, psi: float):
    """Local swivel frame -> palm frame for one side at swivel angle psi (deg, about palm X)."""
    b = gimbal_frame(side)
    s = shape if side > 0 else mirror_x(shape)
    s = rot(s, (1, 0, 0), psi)
    return s.translate(V(*b))


# =====================================================================================================
# forearm side: wrist base, frame (deck, walls, servo plates, bulkheads, comb, interface plate), covers
# =====================================================================================================
LUG_FOOT_T = 4.0


def lug_bolts(side: int):
    """M3 bolts from under the top deck into inserts in the lug foot."""
    ys = [28.5, 38.0] if side > 0 else [-28.5]
    return [(x, side * abs(y) if side > 0 else y) for x in (-4.0, 4.0) for y in ys]


def make_lug(side: int, keepout=None):
    """Forearm dev lug column (one per side, y > 0 = back): stands on the top deck, carries the pressed 4 mm dev
    pin and the dev stop slot. Bolted from below (2-4 x M3 x 10), so the ring with its pins and bearings can be
    assembled between the two lugs on the bench and then dropped in."""
    hx = P.FORE_LUG_HALF_X
    z0 = P.TOP_DECK_Z[1]
    y0, y1 = sorted((side * P.FORE_LUG_Y[0], side * P.FORE_LUG_Y[1]))
    col = box(-hx, hx, y0, y1, z0, 0.0).fuse(cyl_y(y0, y1, 0, 0, hx))
    fy0, fy1 = sorted((side * P.FORE_LUG_Y[0], side * (P.BACK_INNER_Y - 0.5) if side > 0 else side * (-P.SHELL_Y[0] - P.SHELL_T - 0.5)))
    b = col.fuse(box(-hx, hx, fy0, fy1, z0, z0 + LUG_FOOT_T)).clean()
    b = b.cut(cyl_y(y0 - 0.1, y1 + 0.1, 0, 0, (P.PIN_D + P.PRESS) / 2))
    sy0 = P.FORE_LUG_Y[0] if side > 0 else -P.FORE_LUG_Y[0] - P.STOP_SLOT_DEPTH
    pts = [(-p[0], -p[1]) for p in arc_slot_pts(P.STOP_PIN_R, P.DEV_STOP[0], P.DEV_STOP[1], P.STOP_PIN_D / 2 + 0.15)]
    b = b.cut(prism("y", sy0 - (0.01 if side > 0 else 0), sy0 + P.STOP_SLOT_DEPTH + (0 if side > 0 else 0.01), pts))
    for x, y in lug_bolts(side):
        b = b.cut(cyl_z(z0 - 0.1, z0 + P.INSERT_M3[1], x, y, P.INSERT_M3[0] / 2))
    if keepout is not None:
        b = b.cut(keepout)
    return b


def rod_slot_rects():
    """Where each rod crosses the top cover plane, over the whole pose grid (+ rod radius + 1.5 mm)."""
    zc = sum(P.TOP_DECK_Z) / 2
    pts = {1: [], -1: []}
    for f, d in K.grid(15, 9):
        st = K.state(P.DRIVE, f, d)
        for i, s in enumerate((1, -1)):
            c, b = st["C"][i], st["B"][i]
            t = (zc - c[2]) / (b[2] - c[2])
            pts[s].append(c + t * (b - c))
    out = {}
    m = ROD_R + 1.5
    for s, p in pts.items():
        p = np.array(p)
        out[s] = (p[:, 0].min() - m, p[:, 0].max() + m, p[:, 1].min() - m, p[:, 1].max() + m)
    return out


ROD_R = 6.35 / 2  # hex standoff 5.5 AF -> 6.35 across corners


# ---- servo trains: HLS3606M (real solid from ../forearm/parts.py), horn, horn pinion, idler, sensor ----------
LAYOUT = K.servo_layout(P.DRIVE)


def servo_frame(side: int):
    """(origin, ex, ey, ez) of the HLS servo frame for one side: origin on the shaft axis in the case top face,
    ez = shaft direction (+X right / -X left), ex = toward the case's long end (SERVO_ALPHA in the y-z plane)."""
    L = LAYOUT["R" if side > 0 else "L"]
    ys, zs = L["shaft"]
    a = math.radians(L["alpha"])
    ez = np.array([float(side), 0.0, 0.0])
    ex = np.array([0.0, math.cos(a), math.sin(a)])
    ey = np.cross(ez, ex)
    return np.array([side * P.SERVO_TOP_X, ys, zs]), ex, ey, ez


def in_servo_frame(shape, side: int):
    o, ex, ey, ez = servo_frame(side)
    return frame_to(shape, o, ex, ey, ez)


def make_servo(side: int):
    """The HLS3606M as one solid (case, tabs with holes, boss, spline), from ../forearm/parts.py."""
    return in_servo_frame(FAP.hls3606m().val(), side)


def make_horn(side: int):
    return in_servo_frame(FAP.horn().val(), side)


def horn_pinion_local():
    """Custom horn pinion in the servo frame: flange dia 17 x 3 on the horn disc (hub recess, 4 x M2 countersunk on
    PCD 12), then 12 T m0.5 teeth (modelled as the tip cylinder) 6 long."""
    z0 = P.HORN_DISC_TOP
    fl = cyl_z(z0, z0 + 3.0, 0, 0, 8.5)
    fl = fl.cut(cyl_z(z0 - 0.1, P.HORN_HUB_TOP + 0.1, 0, 0, P.HORN["hub_d"] / 2 + 0.05))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        fl = fl.cut(cyl_z(z0 - 0.1, z0 + 3.1, 6 * math.cos(a), 6 * math.sin(a), 1.1))
    teeth = cyl_z(
        z0 + 3.0 - 0.01, z0 + 3.0 + P.G1_PINION_FACE, 0, 0, P.G1_MODULE * (P.G1_PINION_T + 2) / 2
    )
    return fuse(fl, teeth)


def make_horn_pinion(side: int):
    return in_servo_frame(horn_pinion_local(), side)


def idler_yz(side: int):
    return LAYOUT["R" if side > 0 else "L"]["idler"]


def make_idler_parts(side: int):
    """(64 T stage-1 gear, 15 T stage-2 pinion) on the idler axle, tip cylinders."""
    yi, zi = idler_yz(side)
    g1 = cyl_x(
        *sorted((side * P.G1_X[0], side * P.G1_X[1])), yi, zi, P.G1_MODULE * (P.G1_GEAR_T + 2) / 2
    )
    g2 = cyl_x(
        *sorted((side * P.GEAR_X[0], side * P.GEAR_X[1])),
        yi,
        zi,
        P.G2_MODULE * (P.G2_PINION_T + 2) / 2,
    )
    return g1, g2


def sensor_x():
    """x (right side) of: magnet (x0, x1), chip (x0, x1), board (x0, x1)."""
    m1 = P.IDLER_SHAFT_X[0]
    m0 = m1 - P.MAGNET[1]
    c1 = m0 - P.SENSOR_GAP
    c0 = c1 - P.SENSOR_CHIP_T
    return (m0, m1), (c0, c1), (c0 - P.SENSOR_PCB_T, c0)


def make_sensor_board(side: int):
    """Angle sensor board (MT6701 / AS5600) facing the magnet on the idler shaft end: board + chip."""
    yi, zi = idler_yz(side)
    dy0, dy1, dz0, dz1 = P.SENSOR_PCB_YZ
    _, (c0, c1), (b0, b1) = sensor_x()
    b = box(side * b0, side * b1, yi + dy0, yi + dy1, zi + dz0, zi + dz1)
    return b.fuse(box(side * c0, side * c1, yi - 1.5, yi + 1.5, zi - 1.5, zi + 1.5)).clean()


def sensor_posts(side: int):
    """Two printed posts (part of the drive plate) that hold the board at its +y edge, away from the other servo."""
    yi, zi = idler_yz(side)
    _, _, (_b0, b1) = sensor_x()
    yp = yi + P.SENSOR_PCB_YZ[1] - 1.6
    out = []
    for dz in (P.SENSOR_PCB_YZ[2] + 1.6, P.SENSOR_PCB_YZ[3] - 1.6):
        p = cyl_x(*sorted((side * b1, side * (P.DRIVE_PLATE_X[0] + 0.01))), yp, zi + dz, 1.8)
        out.append(
            (p, cyl_x(*sorted((side * (b1 - 0.1), side * (b1 + 4.0))), yp, zi + dz, 0.8))
        )  # M2 x 6 pilot
    return out


def tab_pads(side: int):
    """(y0, y1, z0, z1) of the two tab pads (tab rectangle beyond each case end) and the 4 tab hole centres (y, z)."""
    L = LAYOUT["R" if side > 0 else "L"]
    c = np.array(L["shaft"])
    a = math.radians(L["alpha"])
    ex = np.array([math.cos(a), math.sin(a)])
    ey = np.array([-ex[1], ex[0]])
    hw = P.HLS["W"] / 2
    pads = [
        K._rect_yz(c, L["alpha"], u0, u1, hw)
        for u0, u1 in ((P.HLS_TAB_X[0], P.HLS_X0), (P.HLS_X1, P.HLS_TAB_X[1]))
    ]
    holes = [
        c + ex * u + ey * w
        for u in P.HLS_HOLE_X
        for w in (-P.HLS["tab_hole_y"], P.HLS["tab_hole_y"])
    ]
    return pads, holes


def drive_plate(side: int):
    """Drive plate (one per side, part of the frame): holds the crank dowel, the idler 685ZZ, the servo (slot open
    to the front, tab pads with M2 inserts) and the sensor board posts; stands on the interface plate in front of
    the sheath column and is cut away round the free sheath bundle."""
    i = 0 if side > 0 else 1
    L = LAYOUT["R" if side > 0 else "L"]
    ya, za = P.DRIVE["yA"][i], P.DRIVE["zA"][i]
    yi, zi = L["idler"]
    x0, x1 = sorted((side * P.DRIVE_PLATE_X[0], side * P.DRIVE_PLATE_X[1]))
    zb1 = P.FRAME_Z_BOTTOM + P.INTERFACE_T
    ztop = min(P.TOP_DECK_Z[0] + 0.01, max(L["tabs"][3] + 2.0, zi + 9.0, za + 9.0))
    plate = box(x0, x1, P.SHELL_Y[0], ya + 8.0, zb1 - 0.01, ztop)
    # bundle keep-outs: the free bundle above the comb, the straight sheath column below it
    plate = plate.cut(box(x0 - 1, x1 + 1, -17.0, 17.0, -60.0, 0.0))
    plate = plate.cut(
        box(x0 - 1, x1 + 1, -P.COLUMN_HALF, P.COLUMN_HALF, zb1 - 1, P.Z_COMB - P.COMB_T)
    )
    parts = [
        plate,
        box(x0, x1, ya - 8.0, ya + 8.0, za - 11.0, za + 9.0),
    ]  # crank boss (comb level up)
    bx0, bx1 = sorted((side * P.IDLER_BOSS_X[0], side * P.IDLER_BOSS_X[1]))
    parts.append(cyl_x(bx0, bx1, yi, zi, 8.5))
    pads, holes = tab_pads(side)
    pz0, pz1 = sorted((side * P.DRIVE_PLATE_X[1], side * (P.SERVO_TOP_X + P.HLS_TAB_Z[0])))
    for y0, y1, z0, z1 in pads:
        parts.append(box(pz0, pz1, y0, y1, z0, z1))
    for post, _ in sensor_posts(side):
        parts.append(post)
    f = fuse(*parts)
    # servo slot: the case footprint + clearance, open toward the front
    _cy0, cy1, cz0, cz1 = L["case"]
    c = P.SERVO_SLOT_CLEAR
    sx0, sx1 = sorted((side * (P.DRIVE_PLATE_X[0] - 1.0), side * (P.DRIVE_PLATE_X[1] + 0.5)))
    f = f.cut(box(sx0, sx1, P.SHELL_Y[0] - 1.0, cy1 + c, cz0 - c, cz1 + c))
    for h in holes:  # M2 heat-set inserts from the pad face
        hx0, hx1 = sorted(
            (
                side * (P.SERVO_TOP_X + P.HLS_TAB_Z[0] + 0.1),
                side * (P.SERVO_TOP_X + P.HLS_TAB_Z[0] - P.INSERT_M2[1] - 1.0),
            )
        )
        f = f.cut(cyl_x(hx0, hx1, h[0], h[1], P.INSERT_M2[0] / 2))
    # crank dowel (press), idler 685ZZ seat (press, 0.1 lip inboard) + shaft clearance
    f = f.cut(
        cyl_x(
            *sorted((side * P.CRANK_PIN_X[0], side * (P.DRIVE_PLATE_X[1] + 0.1))),
            ya,
            za,
            (P.PIN_CRANK[0] + P.PRESS) / 2,
        )
    )
    f = f.cut(
        cyl_x(
            *sorted((side * (P.IDLER_BOSS_X[0] + 0.1), side * (P.IDLER_BOSS_X[1] + 0.1))),
            yi,
            zi,
            (P.BRG_685[1] + P.PRESS) / 2,
        )
    )
    f = f.cut(
        cyl_x(
            *sorted((side * (P.IDLER_BOSS_X[0] - 0.1), side * (P.IDLER_BOSS_X[0] + 0.2))),
            yi,
            zi,
            3.2,
        )
    )
    for _, pilot in sensor_posts(side):
        f = f.cut(pilot)
    return f


def funnel_solid(margin: float = 0.0, z_bottom: float = P.FRAME_Z_BOTTOM - 0.1):
    """The free sheath funnel below the comb (P.FUNNEL, square in x and y), from the comb's lower face down to
    z_bottom, grown by margin: lofted frustums between the FUNNEL points."""
    zs = [z for z, _ in P.FUNNEL if z > z_bottom] + [z_bottom]
    out = None
    for z0, z1 in itertools.pairwise(zs):
        h0, h1 = K.funnel_half(z0) + margin, K.funnel_half(z1) + margin
        seg = (
            cq.Workplane("XY", origin=(0, 0, z1))
            .rect(2 * h1, 2 * h1)
            .workplane(offset=z0 - z1)
            .rect(2 * h0, 2 * h0)
            .loft()
            .val()
        )
        out = seg if out is None else out.fuse(seg)
    return out.clean()


def make_frame():
    """Forearm top frame, one print (on its back face): interface plate (sheath opening, 4 x M3 to the hand-servo
    bay), back wall, side walls (crank dowels, idler MR105ZZ bosses), top deck (bundle opening, rod slots, lug bolts),
    the two drive plates and the comb."""
    X = P.SHELL_HALF_X
    t = P.SHELL_T
    yf, yb = P.SHELL_Y
    zb0 = P.FRAME_Z_BOTTOM
    zb1 = zb0 + P.INTERFACE_T
    zt0, zt1 = P.TOP_DECK_Z
    parts = [
        box(-X, X, yf, yb, zb0, zb1),
        box(-X, X, yf, yb, zt0, zt1),
        box(-X, X, yb - t, yb, zb1 - 0.01, zt0 + 0.01),
    ]
    for s in (-1, 1):
        x0, x1 = sorted((s * (X - t), s * X))
        parts.append(box(x0, x1, yf, yb, zb1 - 0.01, zt0 + 0.01))  # side walls
        yi, zi = idler_yz(s)
        parts.append(
            cyl_x(*sorted((s * (P.IDLER_OUT_BRG_X[0] + 0.2), s * (X - t + 0.01))), yi, zi, 7.0)
        )  # idler boss
        parts.append(drive_plate(s))
    parts.append(
        box(
            -P.DRIVE_PLATE_X[0] - 0.01,
            P.DRIVE_PLATE_X[0] + 0.01,
            -9.5,
            9.5,
            P.Z_COMB - P.COMB_T,
            P.Z_COMB,
        )
    )
    f = fuse(*parts)
    ox, oy, orr = P.TOP_OPEN
    f = f.cut(prism("z", zt0 - 0.1, zt1 + 0.1, rrect_pts(ox, oy, orr)))
    f = f.cut(funnel_solid(P.FUNNEL_MARGIN))  # keep the sheath fan below the comb free
    ix, iy, ir = P.INTERFACE_OPEN
    f = f.cut(prism("z", zb0 - 0.1, zb1 + 0.1, rrect_pts(ix, iy, ir)))
    for c in K.bundle_cells():
        f = f.cut(cyl_z(P.Z_COMB - P.COMB_T - 0.1, P.Z_COMB + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for s, (x0, x1, y0, y1) in rod_slot_rects().items():
        f = f.cut(
            prism(
                "z",
                zt0 - 0.1,
                zt1 + 0.1,
                rrect_pts((x1 - x0) / 2, (y1 - y0) / 2, 3.0, (x0 + x1) / 2, (y0 + y1) / 2),
            )
        )
    for i, s in enumerate((1, -1)):
        ya, za = P.DRIVE["yA"][i], P.DRIVE["zA"][i]
        f = f.cut(cyl_x(s * (X - t - 0.1), s * (X + 0.1), ya, za, (P.PIN_CRANK[0] + P.PRESS) / 2))
        yi, zi = idler_yz(s)
        f = f.cut(
            cyl_x(
                *sorted((s * (P.IDLER_OUT_BRG_X[0] - 0.1), s * (X + 0.1))),
                yi,
                zi,
                (P.BRG_MR105[1] + P.PRESS) / 2,
            )
        )
        for x, y in lug_bolts(s):
            f = f.cut(cyl_z(zt0 - 0.1, zt1 + 0.1, x, y, P.M3_CLEAR / 2))
    for bx, by in P.INTERFACE_BOLTS:
        f = f.cut(cyl_z(zb0 - 0.1, zb0 + P.INSERT_M3[1], bx, by, P.INSERT_M3[0] / 2))
    return f


def gimbal_deck_keepouts(flange, swivel_local, step: float = 2.0, margin: float = 0.8):
    """The flange near each palm gimbal + the swivel, posed over the range (step 2 deg, both stops included)
    wherever they dip to the top deck; the frame is cut by each copy and by it moved down by the margin."""
    zt = P.TOP_DECK_Z[1]
    out = []
    for i, s in enumerate((1, -1)):
        b = gimbal_frame(s)
        x0, x1 = sorted((b[0] - s * 16.0, b[0] + s * 22.0))
        near = flange.intersect(box(x0, x1, b[1] - 20.0, b[1] + 12.0, -20.0, P.FLANGE_Z[1] + 0.1))
        for f in np.arange(P.FLEX_STOP[0], P.FLEX_STOP[1] + 1e-6, step):
            for d in np.arange(P.DEV_STOP[0], P.DEV_STOP[1] + 1e-6, step):
                if (K.r_palm(f, d) @ b)[2] > zt + 30.0:
                    continue
                st = K.state(P.DRIVE, f, d)
                kp = np.linalg.inv(K.r_palm(f, d)) @ st["gimbal_k"][i]
                psi = math.degrees(math.atan2(kp[2], kp[1]))
                g = near.fuse(swivel_place(swivel_local, s, psi))
                gp = palm_pose(g, f, d)
                if gp.BoundingBox().zmin < zt + margin:
                    out += [gp, gp.translate(V(0, 0, -margin))]
    return out


def make_front_cover():
    X = P.SHELL_HALF_X
    yf = P.SHELL_Y[0]
    c = box(-X, X, yf - P.SHELL_T, yf, P.FRAME_Z_BOTTOM, P.TOP_DECK_Z[1])
    for x in (-X + 5, X - 5):
        for z in (P.FRAME_Z_BOTTOM + 2.5, P.TOP_DECK_Z[0] + 2.0):
            c = c.cut(cyl_y(yf - P.SHELL_T - 0.1, yf + 0.1, x, z, P.M3_CLEAR / 2))
    return c.clean()


# =====================================================================================================
# drive: cranks, gears, rods, rod ends
# =====================================================================================================
def make_crank_local():
    """Right crank at phi = 0 (arm along +Y), axle along X through (0, 0, 0) local; x as in the forearm.
    Spigot in the gear bore (MR105 inside), hub + arm (second MR105), rod end outboard of the arm."""
    r = P.DRIVE["r"]
    spig = cyl_x(*P.CRANK_SPIGOT, 0, 0, P.GEAR_BORE / 2 - 0.05)
    hub = cyl_x(P.CRANK_ARM_X[0], P.CRANK_ARM_X[1], 0, 0, P.CRANK_HUB_R)
    w = P.CRANK_ARM_W / 2
    arm = prism("x", P.CRANK_ARM_X[0], P.CRANK_ARM_X[1], [(0, -w), (r, -w), (r, w), (0, w)])
    end = cyl_x(P.CRANK_ARM_X[0], P.CRANK_ARM_X[1], r, 0, w)
    c = fuse(spig, hub, arm, end)
    c = c.cut(
        cyl_x(P.CRANK_SPIGOT[0] - 0.1, P.CRANK_ARM_X[1] + 0.1, 0, 0, P.PIN_CRANK[0] / 2 + 0.3)
    )
    bd = (P.BRG_MR105[1] + P.PRESS) / 2
    c = c.cut(cyl_x(P.CRANK_SPIGOT[0] - 0.1, P.CRANK_SPIGOT[0] + P.BRG_MR105[2], 0, 0, bd))
    c = c.cut(cyl_x(P.CRANK_ARM_X[1] - P.BRG_MR105[2], P.CRANK_ARM_X[1] + 0.1, 0, 0, bd))
    c = c.cut(cyl_x(P.CRANK_ARM_X[1] - 4.6, P.CRANK_ARM_X[1] + 0.1, r, 0, P.INSERT_M3[0] / 2))
    # outer face recessed 1 mm except a 9 mm boss under the spacer: room for the tilting rod-end housing
    rec = prism(
        "x",
        P.CRANK_ARM_X[1] - 1.0,
        P.CRANK_ARM_X[1] + 0.1,
        [(P.CRANK_HUB_R, -w - 1), (r + w + 1, -w - 1), (r + w + 1, w + 1), (P.CRANK_HUB_R, w + 1)],
    )
    c = c.cut(rec.cut(cyl_x(P.CRANK_ARM_X[1] - 1.1, P.CRANK_ARM_X[1] + 0.2, r, 0, 4.5)))
    for k in range(3):  # gear screws, M3 thread-forming, PCD 22
        a = math.radians(30 + 120 * k)
        c = c.cut(
            cyl_x(
                P.CRANK_ARM_X[0] - 0.1,
                P.CRANK_ARM_X[0] + 6.0,
                11 * math.cos(a),
                11 * math.sin(a),
                1.25,
            )
        )
    return c


def crank_place(shape, side: int, phi: float, za: float):
    s = rot(shape, (1, 0, 0), phi)
    s = s.translate(V(0, P.DRIVE["yA"][0 if side > 0 else 1], za))
    return s if side > 0 else mirror_x(s)


def make_gear(teeth: int, x0: float, x1: float, centre, side: int, module: float = P.G2_MODULE):
    ro = module * (teeth + 2) / 2
    g = cyl_x(x0, x1, centre[0], centre[1], ro)
    return g if side > 0 else mirror_x(g)


def make_rod_end(c, axis, u):
    """Rod end head (eye along `axis`, centre c) with its neck toward +u."""
    c, axis, u = np.asarray(c), np.asarray(axis), np.asarray(u)
    hw = P.ROD_END["head_w"] / 2
    head = cyl(c - axis * hw, c + axis * hw, P.ROD_END["head_d"] / 2)
    head = head.cut(cyl(c - axis * (hw + 1), c + axis * (hw + 1), P.ROD_END["ball_d"] / 2 - 1.2))
    neck = cyl(c + u * (P.ROD_END["head_d"] / 2 - 1.0), c + u * 12.0, 2.5)
    return head.fuse(neck)


def make_rod(cpt, bpt):
    """Standoff + jam nuts between two rod-end necks (forearm frame)."""
    cpt, bpt = np.asarray(cpt), np.asarray(bpt)
    u = (bpt - cpt) / np.linalg.norm(bpt - cpt)
    a = cpt + u * (12.0 + P.JAM_NUT[1])
    b = bpt - u * (12.0 + P.JAM_NUT[1])
    body = cyl(a, b, ROD_R)
    nuts = [
        cyl(cpt + u * 12.0, a, P.JAM_NUT[0] / math.sqrt(3)),
        cyl(b, bpt - u * 12.0, P.JAM_NUT[0] / math.sqrt(3)),
    ]
    return fuse(body, *nuts)


# =====================================================================================================
# build one pose
# =====================================================================================================
class Builder:
    def __init__(self):
        t0 = time.time()
        self.palm = load_palm()
        self.ring = make_ring()
        if self.palm is not None:  # notch the ring where the palm heel passes near the flex stops
            clip = self.palm.intersect(box(-17, 17, -30, 30, -12, 24))
            for a in np.arange(38.0, P.FLEX_STOP[1] + 3.01, 1.0):
                for sg in (-1, 1):
                    self.ring = self.ring.cut(rot(clip, (1, 0, 0), sg * a))
            self.ring = self.ring.clean()
        fat = make_ring(P.KEEPOUT_MARGIN)
        lo, hi = P.FLEX_STOP
        angs = np.arange(lo, hi + 1e-6, P.SWEEP_STEP)
        self.ring_sweep_palm = fuse(*[rot(fat, (1, 0, 0), -a) for a in angs])
        lo, hi = P.DEV_STOP
        angs = np.arange(lo, hi + 1e-6, P.SWEEP_STEP)
        self.ring_sweep_fore = fuse(*[rot(fat, (0, 1, 0), a) for a in angs])
        self.flange = make_flange(self.ring_sweep_palm)
        for s in (-1, 1):
            self.flange = self.flange.cut(gimbal_ear_holes(s))
        self.clamp = {k: v.cut(self.ring_sweep_palm) for k, v in make_clamp_plates().items()}
        self.lugs = {1: make_lug(1, self.ring_sweep_fore), -1: make_lug(-1, self.ring_sweep_fore)}
        self.swivel_local = make_swivel_local()
        self.frame = make_frame()
        # pockets in the top deck under the palm gimbals at the extreme poses
        for k in gimbal_deck_keepouts(self.flange, self.swivel_local):
            self.frame = self.frame.cut(k)
        self.frame = self.frame.clean()
        self.front = make_front_cover()
        self.crank_local = make_crank_local()
        self.servo = {sd: make_servo(sd) for sd in (1, -1)}
        self.horn = {sd: make_horn(sd) for sd in (1, -1)}
        self.hpinion = {sd: make_horn_pinion(sd) for sd in (1, -1)}
        self.idler = {sd: make_idler_parts(sd) for sd in (1, -1)}
        self.sensor = {sd: make_sensor_board(sd) for sd in (1, -1)}
        self.stop_pins = ring_stop_pins()
        print(f"  parts built in {time.time() - t0:.0f} s")

    def pose(self, flex: float, dev: float, solids: str = "check"):
        """Dict name -> shape in the forearm frame. solids='check': parts for interference; 'all': + bought parts."""
        st = K.state(P.DRIVE, flex, dev)
        out = {}
        out["wrist_ring"] = ring_pose(self.ring, dev)
        for k, v in self.stop_pins.items():
            out[k] = ring_pose(v, dev)
        out["palm_flange"] = palm_pose(self.flange, flex, dev)
        clamp = fuse(*self.clamp.values())
        out["clamp_stack"] = palm_pose(clamp, flex, dev)
        out["dev_lug_B"] = self.lugs[1]
        out["dev_lug_F"] = self.lugs[-1]
        out["forearm_frame"] = self.frame
        out["front_cover"] = self.front
        for i, (s, n) in enumerate(((1, "R"), (-1, "L"))):
            za = P.DRIVE["zA"][i]
            out["servo_" + n] = self.servo[s]
            out["horn_" + n] = self.horn[s]
            out["hpinion_" + n] = self.hpinion[s]
            out["idler_gear_" + n], out["idler_pinion_" + n] = self.idler[s]
            out["sensor_" + n] = self.sensor[s]
            out["crank_" + n] = crank_place(self.crank_local, s, st["phi"][i], za)
            out["gear_" + n] = make_gear(P.G2_GEAR_T, *P.GEAR_X, (P.DRIVE["yA"][i], za), s)
            kp = np.linalg.inv(K.r_palm(flex, dev)) @ st["gimbal_k"][i]
            psi = math.degrees(math.atan2(kp[2], kp[1]))  # local y -> k (mirroring only flips x)
            out["swivel_" + n] = palm_pose(swivel_place(self.swivel_local, s, psi), flex, dev)
            c, b, u = st["C"][i], st["B"][i], st["u"][i]
            out["rod_" + n] = make_rod(c, b)
            out["rodend_crank_" + n] = make_rod_end(c, np.array([1.0, 0, 0]), u)
            out["rodend_palm_" + n] = make_rod_end(b, st["gimbal_k"][i], -u)
            if solids == "all":
                out["stub_" + n] = palm_pose(swivel_place(swivel_stub_local(), s, psi), flex, dev)
        if solids == "all":
            out.update(self.bought(flex, dev, st))
        return out

    def bought(self, flex, dev, st):
        out = {}
        d4 = P.PIN_D / 2
        for s, n in ((1, "R"), (-1, "L")):
            out["pin_flex_" + n] = palm_pose(
                cyl_x(*sorted((s * P.X_BEARING[0], s * P.PALM_LUG_X[1])), 0, 0, d4), flex, dev
            )
            out["pin_dev_" + n] = cyl_y(
                *sorted((s * P.Y_BEARING[0], s * P.FORE_LUG_Y[1])), 0, 0, d4
            )
            b6 = P.BRG_624
            out["bearing_flex_" + n] = palm_pose(
                cyl_x(*sorted((s * P.X_BEARING[0], s * P.X_BEARING[1])), 0, 0, b6[1] / 2).cut(
                    cyl_x(-40, 40, 0, 0, b6[0] / 2)
                ),
                flex,
                dev,
            )
            out["bearing_dev_" + n] = ring_pose(
                cyl_y(*sorted((s * P.Y_BEARING[0], s * P.Y_BEARING[1])), 0, 0, b6[1] / 2).cut(
                    cyl_y(-40, 40, 0, 0, b6[0] / 2)
                ),
                dev,
            )
            za = P.DRIVE["zA"][0 if s > 0 else 1]
            out["axle_" + n] = cyl_x(
                *sorted((s * P.CRANK_PIN_X[0], s * P.CRANK_PIN_X[1])),
                P.DRIVE["yA"][0 if s > 0 else 1],
                za,
                P.PIN_CRANK[0] / 2,
            )
            yi, zi = idler_yz(s)
            out["idler_shaft_" + n] = cyl_x(
                *sorted((s * P.IDLER_SHAFT_X[0], s * P.IDLER_SHAFT_X[1])), yi, zi, 2.5
            )
            (m0, m1), _, _ = sensor_x()
            out["magnet_" + n] = cyl_x(*sorted((s * m0, s * m1)), yi, zi, P.MAGNET[0] / 2)
            b5 = P.BRG_685
            out["bearing_idler_in_" + n] = cyl_x(
                *sorted((s * (P.IDLER_BOSS_X[1] - b5[2]), s * P.IDLER_BOSS_X[1])), yi, zi, b5[1] / 2
            )
            out["bearing_idler_out_" + n] = cyl_x(
                *sorted((s * P.IDLER_OUT_BRG_X[0], s * P.IDLER_OUT_BRG_X[1])),
                yi,
                zi,
                P.BRG_MR105[1] / 2,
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
    "palm": ["palm_flange", "clamp_stack", "palm_chassis"],
    "ring": [
        "wrist_ring",
        "stop_pin_flex_R",
        "stop_pin_flex_L",
        "stop_pin_dev_B",
        "stop_pin_dev_F",
    ],
    "fore": ["dev_lug_B", "dev_lug_F", "forearm_frame", "front_cover", "sensor_R", "sensor_L"],
    # servo + horn + horn pinion turn together (the horn pinion is bolted to the horn); idler gears on one shaft
    "servoR": ["servo_R", "horn_R", "hpinion_R"],
    "servoL": ["servo_L", "horn_L", "hpinion_L"],
    "idlerR": ["idler_gear_R", "idler_pinion_R"],
    "idlerL": ["idler_gear_L", "idler_pinion_L"],
}
IGNORE = {  # designed contacts, listed explicitly (modelled solids touch or overlap on purpose)
    ("crank_R", "gear_R"), ("crank_L", "gear_L"),  # gear bolted on the crank shoulder (spigot in the bore)
    ("gear_R", "idler_pinion_R"), ("gear_L", "idler_pinion_L"),  # stage-2 mesh: tip cylinders
    ("hpinion_R", "idler_gear_R"), ("hpinion_L", "idler_gear_L"),  # stage-1 mesh: tip cylinders
    ("rod_R", "rodend_crank_R"), ("rod_R", "rodend_palm_R"),  # rod-end threads screwed into the standoff
    ("rod_L", "rodend_crank_L"), ("rod_L", "rodend_palm_L"),
}  # fmt: skip
# Not in the check at all (they sit in holes by design): cardan pins, 624/684/685/MR105 bearings, crank axles,
# idler shafts + magnets, swivel stubs, clamp screws. The rod-end balls are clamped between washers 0.5 mm from the crank arm / swivel cheeks,
# so those pairs are checked like any other.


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
            if body_of(a) == body_of(b) or (a, b) in IGNORE or (b, a) in IGNORE:
                continue
            v = overlap(parts[a], parts[b])
            if v > threshold or math.isnan(v):
                hits.append((a, b, round(v, 2)))
    return hits


def load_palm():
    if not PALM_STEP.exists():
        return None
    wp = cq.importers.importStep(str(PALM_STEP))
    s = cq.Compound.makeCompound(wp.vals()) if len(wp.vals()) > 1 else wp.val()
    return s.moved(cq.Location(V(-P.W[0], -P.W[1], -P.W[2])))


FUNNEL = None  # built once in check_poses


def check_poses(bld: Builder, palm, quick: bool):
    global FUNNEL
    FUNNEL = funnel_solid()
    fl = [P.FLEX_STOP[0], 0.0, P.FLEX_STOP[1]] if quick else list(P.POSE_GRID_FLEX)
    dv = [P.DEV_STOP[0], P.DEV_STOP[1]] if quick else list(P.POSE_GRID_DEV)
    res = {}
    for f in fl:
        for d in dv:
            parts = bld.pose(f, d)
            if palm is not None:
                parts["palm_chassis"] = palm_pose(palm, f, d)
            hits = interference(parts)
            for k, v in parts.items():  # nothing may enter the sheath funnel below the comb
                if v.BoundingBox().zmin < P.FUNNEL[0][0]:
                    ov = overlap(FUNNEL, v)
                    if not ov <= 0.05:  # NaN (failed boolean) counts as a hit
                        hits.append(("sheath_funnel", k, round(ov, 2)))
            res[f"{f:+.0f}/{d:+.0f}"] = hits
            print(
                f"  flex {f:+5.0f} dev {d:+5.0f}: "
                + ("clear" if not hits else "; ".join(f"{a} x {b} = {v} mm3" for a, b, v in hits))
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
DENS = {"pla": 1.24, "petg": 1.27, "pacf": 1.20}
PRINTED = {
    "wrist_ring": ("PA-CF (or PETG)", "flat, z up: the pin bores run along the layers"),
    "palm_flange": (
        "PA-CF (or PETG)",
        "top face (palm side) down: lugs stand up, pin holes horizontal along layers",
    ),
    "dev_lug_B": (
        "PA-CF (or PETG)",
        "lying on its outer y face: layers in the XZ plane, pin hole vertical",
    ),
    "dev_lug_F": ("PA-CF (or PETG)", "as dev_lug_B"),
    "forearm_frame": ("PETG", "on its back face (y+ down): all walls vertical"),
    "front_cover": ("PETG", "flat"),
    "crank_R": ("PA-CF", "arm face down (x+), axis vertical: bearing seats round"),
    "crank_L": ("PA-CF", "mirror of crank_R"),
    "swivel_R": (
        "PA-CF",
        "a cheek flat on the bed: the clamp screw load runs across the layers' plane",
    ),
    "swivel_L": ("PA-CF", "mirror of swivel_R"),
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
    printed = {k: q0[k] for k in PRINTED}
    for k, v in bld.clamp.items():
        printed[k] = v.translate(V(0, 0, 0))
        PRINTED.setdefault(k, ("PETG", "flat on its back (grooves up)"))
    printed["palm_flange"] = bld.flange
    printed["swivel_R"] = swivel_place(bld.swivel_local, 1, 0.0)
    printed["swivel_L"] = swivel_place(bld.swivel_local, -1, 0.0)
    valid, masses = {}, {}
    w = V(*P.W)
    for k, s in printed.items():
        valid[k] = bool(s.isValid()) and s.Volume() > 0
        mat = PRINTED[k][0]
        masses[k] = round(s.Volume() / 1000 * (DENS["pacf"] if "PA" in mat else DENS["petg"]), 1)
        sw = s.translate(w)
        cq.exporters.export(sw, str(OUT / f"{k}.step"))
        if not quick:
            cq.exporters.export(sw, str(OUT / f"{k}.stl"), tolerance=0.05, angularTolerance=0.2)
    print("  valid:", all(valid.values()), {k: v for k, v in valid.items() if not v})
    # assembly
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
    boxes = {
        k: v
        for k, v in K.fixed_boxes(P.DRIVE).items()
        if k.startswith(("servo", "pinion", "bulkhead", "lug", "idlergear", "sensor"))
    }
    tube_gaps = K.bundle_clearance_to_boxes(boxes)
    print(
        "  bundle gap to servos / bulkheads (mm):", {k: round(v, 2) for k, v in tube_gaps.items()}
    )
    width = 2 * P.SHELL_HALF_X
    summary = {
        "frame": "V1 world (mm); wrist centre W = " + str([round(v, 4) for v in P.W]),
        "kinematics": kin,
        "valid": valid,
        "mass_g_solid": masses,
        "mass_g_printed_total": round(sum(masses.values()), 1),
        "forearm_top": {
            "width": width,
            "depth": P.SHELL_Y[1] - P.SHELL_Y[0] + P.SHELL_T,  # incl. the front cover
            "z_range": [P.FRAME_Z_BOTTOM - 0.0, 8.0],
            "top_deck_z": list(P.TOP_DECK_Z),
            "rod_clearances_numpy": K.rod_clearances(P.DRIVE),
        },
        "interference": poses,
        "interference_clear": all(not v for v in poses.values()),
        "stops": stops,
        "sanity": san,
        "bundle_gap_to_boxes": tube_gaps,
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
