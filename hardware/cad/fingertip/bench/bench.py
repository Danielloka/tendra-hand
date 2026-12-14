"""Bench rig for the single-taxel and fingertip tests (CadQuery). Numbers: bench_params.py. Story: README.md.

    uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip/bench/bench.py

Writes out/<part>.stl + .step, out/views_overview.png, out/checks.json. Every STL is in its printing orientation.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bench_params as P  # noqa: E402

OUT = P.HERE / "out"
OUT.mkdir(exist_ok=True)
SPEC = P.SCREW_SPEC[P.SCREW]
HA = P.HOLE_ALLOW


# ------------------------------------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cylz(x, y, z0, z1, d):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def cylx(y, z, x0, x1, d):
    return cq.Workplane("YZ").workplane(offset=x0).center(y, z).circle(d / 2).extrude(x1 - x0)


def cyly(x, z, y0, y1, d):
    return cq.Workplane("XZ").workplane(offset=-y1).center(x, z).circle(d / 2).extrude(y1 - y0)


def hexz(x, y, z0, z1, af):
    return (
        cq.Workplane("XY")
        .workplane(offset=z0)
        .center(x, y)
        .polygon(6, af / math.cos(math.radians(30)))
        .extrude(z1 - z0)
    )


def hexx(y, z, x0, x1, af):
    return (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(y, z)
        .polygon(6, af / math.cos(math.radians(30)))
        .extrude(x1 - x0)
    )


def sq_chamfer(cx, cy, w, ch, z0, z1):
    """Square with the +X +Y corner chamfered by ch (ch = 0: plain square). The N-pole-out marker."""
    h = w / 2
    if ch <= 0:
        return box(cx - h, cx + h, cy - h, cy + h, z0, z1)
    pts = [
        (cx - h, cy - h),
        (cx + h, cy - h),
        (cx + h, cy + h - ch),
        (cx + h - ch, cy + h),
        (cx - h, cy + h),
    ]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


def nut_af() -> float:
    return SPEC["af"] + P.NUT_CLR


def label(wp, text, x, y, z, size=4.0, depth=0.4):
    """Engrave text on a top face; skipped silently if no font is available."""
    try:
        t = (
            cq.Workplane("XY")
            .workplane(offset=z - depth)
            .center(x, y)
            .text(text, size, depth + 0.2, combine=False)
        )
        return wp.cut(t)
    except Exception:  # noqa: BLE001
        return wp


# ------------------------------------------------------------------------------------------------ 1. holder
BASE_X = P.BOARD_L + 2 * P.BASE_PAD
BASE_Y = P.BOARD_W + 2 * P.BASE_PAD
BX0, BX1 = P.BOARD_CX - BASE_X / 2, P.BOARD_CX + BASE_X / 2
BY0, BY1 = P.BOARD_CY - BASE_Y / 2, P.BOARD_CY + BASE_Y / 2
CLAMP = (
    (P.BOARD_CX - P.SCREW_X, P.BOARD_CY - P.SCREW_Y),
    (P.BOARD_CX + P.SCREW_X, P.BOARD_CY + P.SCREW_Y),
)


def holder_base():
    zt = -P.BOARD_T
    b = box(BX0, BX1, BY0, BY1, zt - P.BASE_T, zt).edges("|Z").fillet(3.0)
    for hx, hy in P.HOLES:  # 4 locating pins in the board's mounting holes
        pin = cylz(hx, hy, zt, zt + P.PIN_H, P.PIN_D).faces(">Z").chamfer(0.4)
        b = b.union(pin)
    for sx, sy in CLAMP:  # M3 through hole + nut trap on the underside
        b = b.cut(cylz(sx, sy, zt - P.BASE_T - 1, zt + 1, P.SCREW_D + 0.4 + HA))
        b = b.cut(hexz(sx, sy, zt - P.BASE_T - 1, zt - P.BASE_T + 2.6, 5.5 + P.NUT_CLR))
    return b


def holder_lid():
    zt = -P.BOARD_T
    lid = box(BX0, BX1, BY0, BY1, zt, P.LID_TOP).edges("|Z").fillet(3.0)
    # relief over the board (components up to RELIEF_TOP), board outline + clearance
    pw, ph = P.BOARD_L + 2 * P.BOARD_CLR, P.BOARD_W + 2 * P.BOARD_CLR
    pocket = (
        cq.Workplane("XY")
        .workplane(offset=zt - 0.01)
        .center(P.BOARD_CX, P.BOARD_CY)
        .rect(pw, ph)
        .extrude(P.RELIEF_TOP - zt + 0.01)
        .edges("|Z")
        .fillet(P.BOARD_R + P.BOARD_CLR)
    )
    lid = lid.cut(pocket)
    for (
        hx,
        hy,
    ) in P.HOLES:  # hold-down tabs on the 4 hole rings (touch the board top), hole for the pin
        tab = cylz(hx, hy, 0.0, P.RELIEF_TOP + 0.01, 5.0).cut(
            cylz(hx, hy, -0.1, P.RELIEF_TOP, P.PIN_D + 0.4 + HA)
        )
        lid = lid.union(tab)
    # puck window, datum corner (-X,-Y) exactly PUCK_W/2 from the chip axes
    lo, hi = -P.WIN_DATUM, -P.WIN_DATUM + P.PUCK_W + P.WIN_CLR
    lid = lid.cut(box(lo, hi, lo, hi, P.RELIEF_TOP - 0.02, P.LID_TOP + 1))
    # cable notches in both X ends (open to the top) for the STEMMA QT plugs
    jy = P.JST_Y - P.CHIP_IN_BOARD[1]
    for x0, x1 in ((BX0 - 1, P.BOARD_X0 + 4), (P.BOARD_X0 + P.BOARD_L - 4, BX1 + 1)):
        lid = lid.cut(
            box(x0, x1, jy - P.CABLE_SLOT / 2, jy + P.CABLE_SLOT / 2, zt - 0.5, P.LID_TOP + 1)
        )
    for sx, sy in CLAMP:
        lid = lid.cut(cylz(sx, sy, zt - 1, P.LID_TOP + 1, P.SCREW_D + 0.4 + HA))
        lid = lid.cut(cylz(sx, sy, P.LID_TOP - 1.2, P.LID_TOP + 1, 6.4))  # screw head counterbore
    # cross-hair ticks at the chip centre (x = 0 and y = 0)
    for a, b in ((9.0, 14.0), (-14.0, -9.0)):
        lid = lid.cut(box(-0.3, 0.3, a, b, P.LID_TOP - 0.4, P.LID_TOP + 1))
        lid = lid.cut(box(a, b, -0.3, 0.3, P.LID_TOP - 0.4, P.LID_TOP + 1))
    return lid


# ------------------------------------------------------------------------------------------------ 2. pucks
CAV_C = (
    -P.CAV_PITCH / 2,
    P.CAV_PITCH / 2,
)  # cavity centres (x and y); x = -9 plain (S out), x = +9 chamfered (N out)
BLOCK = 2 * P.PUCK_W + 3 * P.MOULD_WALL


def puck_mould(gap: float, mag_t: float = 1.0):
    t = gap + mag_t + P.COVER
    m = (
        box(-BLOCK / 2, BLOCK / 2, -BLOCK / 2, BLOCK / 2, 0, P.MOULD_FLOOR + t)
        .edges("|Z")
        .fillet(2.0)
    )
    for cx in CAV_C:
        for cy in CAV_C:
            ch = P.CHAMFER if cx > 0 else 0.0
            # cavity above the relief level, plus the foot square down to the floor
            m = m.cut(
                sq_chamfer(
                    cx, cy, P.PUCK_W, ch, P.MOULD_FLOOR + P.PART_RELIEF, P.MOULD_FLOOR + t + 1
                )
            )
            m = m.cut(
                box(
                    cx - P.FOOT / 2,
                    cx + P.FOOT / 2,
                    cy - P.FOOT / 2,
                    cy + P.FOOT / 2,
                    P.MOULD_FLOOR,
                    P.MOULD_FLOOR + 1,
                )
            )
    m = label(m, f"G{gap:g}", 0, -BLOCK / 2 + 1.8, P.MOULD_FLOOR + t, size=2.6, depth=0.5)
    return m


def puck_lid(mag_t: float = 1.0, template_d: float | None = None):
    """Closed-mould lid (template_d None): 4 plugs that leave exactly gap-layer thickness; 2 pour + vent holes each.
    Template (template_d = magnet diameter): same plugs with a centre hole that guides the magnet.
    Printed orientation: plate down, plugs up (flip it over onto the mould)."""
    plug_len = mag_t + P.COVER
    w = P.PUCK_W - 2 * P.PLUG_CLR
    plate = box(-BLOCK / 2, BLOCK / 2, -BLOCK / 2, BLOCK / 2, 0, P.LID_T).edges("|Z").fillet(2.0)
    for cx in CAV_C:
        for cy in CAV_C:
            ch = P.CHAMFER + 0.2 if cx > 0 else 0.0
            plate = plate.union(sq_chamfer(cx, cy, w, ch, P.LID_T - 0.01, P.LID_T + plug_len))
            if template_d is None:
                plate = plate.cut(cylz(cx - 4.5, cy - 4.5, -1, P.LID_T + plug_len + 1, P.POUR_D))
                plate = plate.cut(cylz(cx + 4.5, cy - 4.5, -1, P.LID_T + plug_len + 1, P.VENT_D))
            else:
                plate = plate.cut(
                    cylz(cx, cy, -1, P.LID_T + plug_len + 1, template_d + P.MAG_HOLE_CLR)
                )
    return plate


# ------------------------------------------------------------------------------------------------ 3. press fixture
def crossbar():
    L = P.SCALE_SPAN
    bar = box(-L / 2, L / 2, -P.BAR_T / 2, P.BAR_T / 2, 0, P.BAR_H)
    bx, by, bz = P.BOSS
    bar = bar.union(box(-bx / 2, bx / 2, -by / 2, by / 2, 0, bz))
    hexd = 3 * SPEC["nut_h"] + 1.5
    web = 3.0
    bar = bar.cut(cylz(0, 0, -1, bz - hexd - web, P.ROD_D + 0.4))  # guide bore for the indenter rod
    bar = bar.cut(cylz(0, 0, 0, bz + 1, SPEC["d"] + 0.5))  # screw hole through the web
    bar = bar.cut(
        hexz(0, 0, bz - hexd, bz + 1, nut_af())
    )  # nut stack (3 nuts) = a long internal thread
    # dial pointer: a post just outside the knob, joined to the boss by a corbel below the knob
    pr = P.KNOB_D / 2 + 1.5
    bar = bar.union(box(bx / 2 - 1, pr + 2.5, -1.5, 1.5, bz - 6, bz))
    bar = bar.union(box(pr, pr + 2.5, -1.2, 1.2, bz, bz + 34))
    # end bolts (2 per end): M4 bolt along X into a nut slot opened to the top
    for sgn in (-1, 1):
        for yb in (-8.0, 8.0):
            xe = sgn * L / 2
            bar = bar.cut(
                cylx(yb, P.BAR_H / 2, min(xe, xe - sgn * 14), max(xe, xe - sgn * 14), 4.4 + HA)
            )
            xs = xe - sgn * 8
            bar = bar.cut(
                box(xs - 1.9, xs + 1.9, yb - 3.7, yb + 3.7, P.BAR_H / 2 - 3.7, P.BAR_H + 1)
            )
    return bar


def leg():
    """Left leg (print as is; the right leg is the mirror image). Inner face at x = 0, column x -16..0."""
    h = P.SCALE_H + P.BAR_Z + P.BAR_H
    col = box(-P.LEG_W, 0, -P.BAR_T / 2, P.BAR_T / 2, 0, h)
    foot = box(-P.FOOT_X, 0, -P.FOOT_Y / 2, P.FOOT_Y / 2, 0, 5).edges("|Z").fillet(4)
    rib = (
        cq.Workplane("XZ")
        .polyline([(-P.FOOT_X + 4, 5), (-P.LEG_W, 5), (-P.LEG_W, 60)])
        .close()
        .extrude(3, both=True)
    )
    leg_ = col.union(foot).union(rib)
    for yb in (-8.0, 8.0):
        zb = h - P.BAR_H / 2
        leg_ = leg_.cut(cylx(yb, zb, -P.LEG_W - 1, 1, 4.4 + HA))
        leg_ = leg_.cut(cylx(yb, zb, -P.LEG_W - 1, -P.LEG_W + 3, 8.4))  # bolt head counterbore
    return leg_


def knob():
    k = cylz(0, 0, 0, P.KNOB_H, P.KNOB_D)
    for i in range(P.KNOB_MARKS):
        w = 2.4 if i == 0 else 1.2
        g = box(P.KNOB_D / 2 - 1.2, P.KNOB_D / 2 + 1, -w / 2, w / 2, P.KNOB_H / 2 - 5, P.KNOB_H + 1)
        k = k.cut(g.rotate((0, 0, 0), (0, 0, 1), i * 360.0 / P.KNOB_MARKS))
    k = k.cut(cylz(0, 0, -1, P.KNOB_H + 1, SPEC["d"] + 0.5))
    k = k.cut(hexz(0, 0, P.KNOB_H - 2 * SPEC["nut_h"] - 0.5, P.KNOB_H + 1, nut_af()))
    k = k.cut(hexz(0, 0, -1, SPEC["nut_h"] + 0.5, nut_af()))
    return k


def rod(weight_mode: bool = False):
    """Indenter rod. Screw mode: plain shaft, the screw presses its top. Weight mode: long shaft with a flange and a
    stacking post (remove the screw and stack calibration weights on the flange)."""
    body = P.ROD_BODY + (28.0 if weight_mode else 0.0)
    head_len = 8.0
    shaft = cylz(0, 0, 0, body - head_len, P.ROD_D)
    shaft = shaft.cut(cylz(0, 0, -1, 8.0, P.HEAD_PIN_D + 0.2 + HA))  # head socket
    if weight_mode:
        shaft = shaft.union(cylz(0, 0, body - head_len - 3, body - head_len, 34.0))
        shaft = shaft.union(cylz(0, 0, body - head_len, body - head_len + 15, 6.0))
    else:
        shaft = shaft.cut(
            cylz(0, 0, body - head_len - 1.0, body - head_len + 1, 2.6)
        )  # dimple for the screw tip
    return shaft


def head_flat():
    b = box(-P.FLAT_HEAD / 2, P.FLAT_HEAD / 2, -P.FLAT_HEAD / 2, P.FLAT_HEAD / 2, 0, 8.0)
    return b.union(cylz(0, 0, 8.0, 15.5, P.HEAD_PIN_D))


def head_ball():
    r = P.BALL_HEAD_D / 2
    ball = cq.Workplane("XY").sphere(r).translate((0, 0, r))
    ball = ball.intersect(box(-r, r, -r, r, 0, r))  # hemisphere, flat side up... flat side faces +Z
    ball = ball.union(cylz(0, 0, r - 0.01, 8.0, 6.0)) if r < 8.0 else ball
    return ball.union(cylz(0, 0, 7.9, 15.5, P.HEAD_PIN_D))


# ------------------------------------------------------------------------------------------------ 4/5. stage etc.
Z_BOARD_TOP = (
    P.BASE_T - P.POCKET_DEPTH + P.BOARD_T
)  # board top above the stage top (stage top = z 0)
Z_PUCK_TOP = Z_BOARD_TOP + P.CHIP_H + P.PUCK_T_REF
EYE_Z = Z_PUCK_TOP + P.SLIDER_PAD_H + P.SLIDER[2] / 2


def stage():
    sx, sy, st = P.STAGE
    s = box(-sx / 2, sx / 2, -sy / 2, sy / 2, -st, 0).edges("|Z").fillet(4)
    # pocket for the holder base
    s = s.cut(
        box(
            P.BOARD_CX - BASE_X / 2 - P.CLR,
            P.BOARD_CX + BASE_X / 2 + P.CLR,
            P.BOARD_CY - BASE_Y / 2 - P.CLR,
            P.BOARD_CY + BASE_Y / 2 + P.CLR,
            -P.POCKET_DEPTH,
            1,
        )
    )
    # 4 pins for the interference posts
    for sxp in (-P.POST_PINX, P.POST_PINX):
        for syp in (-P.POST_Y, P.POST_Y):
            s = s.union(cylz(sxp, syp, -0.01, 3.0, 4.0 - P.PIN_CLR).faces(">Z").chamfer(0.4))
    # pulley fork (two arms on tabs) at the -X end
    ax = P.PULLEY_X
    az = EYE_Z - (P.PULLEY_D / 2 - 1.0)  # string rides in the groove 1 mm inside the rim
    for sg in (-1, 1):
        y0, y1 = sorted((sg * 3.8, sg * 6.8))
        arm = box(ax - 11, -P.STAGE[0] / 2 + 8, y0, y1, -st, az + 7)
        arm = arm.cut(cyly(ax, az, y0 - 1, y1 + 1, 3.4 + HA))
        s = s.union(arm)
    # screw bracket at the +X end of the slider path
    b0, b1 = P.BRACKET_X, P.BRACKET_X + P.BRACKET_T
    br = box(b0, b1, -20, 20, -st, 38)
    hexd = 3 * SPEC["nut_h"] + 1.5
    br = br.cut(cylx(0, EYE_Z, b0 - 1, b1 + 1, SPEC["d"] + 0.5))
    br = br.cut(hexx(0, EYE_Z, b1 - hexd, b1 + 1, nut_af()))
    br = br.union(
        box(b1 - 0.5, b1 + 38, -1.2, 1.2, EYE_Z + P.KNOB_D / 2 + 1.5, EYE_Z + P.KNOB_D / 2 + 4)
    )  # dial pointer arm
    return s.union(br)


def pulley():
    r = P.PULLEY_D / 2
    w = 7.0
    p = cylz(0, 0, 0, w, P.PULLEY_D)
    p = (
        p.cut(cylz(0, 0, w / 2 - 1.25, w / 2 + 1.25, 1).union(cylz(0, 0, 0, 0.01, 0.01)))
        if False
        else p
    )
    groove = cylz(0, 0, w / 2 - 1.25, w / 2 + 1.25, 2 * r + 2).cut(
        cylz(0, 0, w / 2 - 1.5, w / 2 + 1.5, 2 * (r - 1.0))
    )
    p = p.cut(groove)
    p = p.cut(cylz(0, 0, -1, w + 1, 3.4 + HA))
    p = p.cut(cylz(0, 0, -1, 4.0, 10.1))  # optional 623 bearing (3 x 10 x 4)
    return p


def slider():
    sx, sy, sz = P.SLIDER
    s = (
        box(-sx / 2, sx / 2, -sy / 2, sy / 2, P.SLIDER_PAD_H, P.SLIDER_PAD_H + sz)
        .edges("|Z")
        .fillet(2)
    )
    s = s.union(
        box(
            -P.SLIDER_PAD / 2,
            P.SLIDER_PAD / 2,
            -P.SLIDER_PAD / 2,
            P.SLIDER_PAD / 2,
            0,
            P.SLIDER_PAD_H + 0.01,
        )
    )
    zm = P.SLIDER_PAD_H + sz / 2
    s = s.cut(cylz(-sx / 2 + 8, 0, P.SLIDER_PAD_H + sz - 1.4, P.SLIDER_PAD_H + sz + 1, 5.4))  # knot recess
    s = s.cut(cylz(-sx / 2 + 8, 0, zm, P.SLIDER_PAD_H + sz, 2.2))  # string path up to the recess
    s = s.cut(cylx(0, zm, -sx / 2 - 1, -sx / 2 + 8, 2.2))  # string in from the -X face
    return s


def hanger():
    cup = cylz(0, 0, 0, 22, 32).cut(cylz(0, 0, 2, 23, 28.8))
    cup = cup.union(box(-16, 16, -2, 2, 20, 24))
    return cup.cut(
        cylz(0, 0, 19, 25, 2.4).rotate((0, 0, 0), (0, 0, 1), 0)
        if False
        else cylz(8, 0, 19, 25, 2.4)
    )


def posts(d: float):
    """Two posts (y = +-POST_Y) that hold the carrier plate bottom d - LEDGE above the puck surface (T = 5.5 puck)."""
    h = Z_PUCK_TOP + d - 0.8
    out = None
    for sy in (-P.POST_Y, P.POST_Y):
        p = box(
            -P.POST_PLAN[0] / 2,
            P.POST_PLAN[0] / 2,
            sy - P.POST_PLAN[1] / 2,
            sy + P.POST_PLAN[1] / 2,
            0,
            h,
        )
        for sxp in (-P.POST_PINX, P.POST_PINX):
            p = p.cut(cylz(sxp, sy, -1, 3.6, 4.0 + HA))  # blind hole over the stage pin
            p = p.union(cylz(sxp, sy, h - 0.01, h + 2.5, 4.0 - P.PIN_CLR))  # pin into the carrier
        out = p if out is None else out.union(p)
    return out


def carrier():
    cx, cy = P.CARRIER
    c = box(-cx / 2, cx / 2, -cy / 2, cy / 2, 0, 1.6).edges("|Z").fillet(3)
    lo, hi = -P.WIN_DATUM, -P.WIN_DATUM + P.PUCK_W + P.WIN_CLR
    c = c.cut(box(lo, hi, lo, hi, -1, 3))
    for x0, x1 in ((lo, lo + 2.0), (hi - 2.0, hi)):
        for y0, y1 in ((lo, lo + 2.0), (hi - 2.0, hi)):
            c = c.union(box(x0, x1, y0, y1, 0, 0.8))
    for sxp in (-P.POST_PINX, P.POST_PINX):
        for syp in (-P.POST_Y, P.POST_Y):
            c = c.cut(cylz(sxp, syp, -1, 3, 4.0 + HA))
    return c


# ------------------------------------------------------------------------------------------------ build + checks
def build() -> dict[str, cq.Workplane]:
    parts: dict[str, cq.Workplane] = {}
    parts["holder_base"] = holder_base()
    parts["holder_lid"] = holder_lid()
    for g in P.GAPS:
        parts[f"puck_mould_g{g:g}"] = puck_mould(g)
    parts["puck_lid"] = puck_lid()
    for name, (d, tt) in P.MAGNETS.items():
        parts[f"puck_template_{name}"] = puck_lid(tt, d)
    parts["press_crossbar"] = crossbar()
    parts["press_leg"] = leg()
    parts["press_leg_mirror"] = leg().mirror("YZ")
    parts["press_knob"] = knob()
    parts["press_rod_screw"] = rod(False)
    parts["press_rod_weights"] = rod(True)
    parts["press_head_flat6x6"] = head_flat()
    parts["press_head_ball10"] = head_ball()
    parts["stage"] = stage()
    parts["shear_pulley"] = pulley()
    parts["shear_slider"] = slider()
    parts["shear_hanger"] = hanger()
    for d in P.DISTANCES:
        parts[f"jig_posts_d{d:g}"] = posts(d)
    parts["jig_carrier"] = carrier()
    return parts


def overlap(a: cq.Workplane, b: cq.Workplane) -> float:
    return a.intersect(b).val().Volume() if a.intersect(b).vals() else 0.0


def run_checks(parts) -> dict:
    res: dict = {}
    bed = {}
    for n, w in parts.items():
        bb = w.val().BoundingBox()
        bed[n] = (round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1))
    res["bbox_xyz"] = bed
    res["fits_220_bed"] = all(max(v[0], v[1]) <= 220 for v in bed.values())
    res["volumes_positive"] = all(w.val().Volume() > 1 for w in parts.values())
    res["all_valid"] = all(w.val().isValid() for w in parts.values())
    # holder: lid and base touch only through the pins' clearance holes
    res["lid_vs_base_mm3"] = round(overlap(parts["holder_lid"], parts["holder_base"]), 3)
    # puck (T = 5.5, foot) vs lid window: window wider than the puck by WIN_CLR, datum corner exact
    puck = box(
        -P.WIN_DATUM, P.WIN_DATUM, -P.WIN_DATUM, P.WIN_DATUM, P.CHIP_H, P.CHIP_H + P.PUCK_T_REF
    )
    res["puck_vs_lid_mm3"] = round(overlap(puck, parts["holder_lid"]), 3)
    # puck on the board: chip centre is the origin, the foot covers the chip with margin
    res["foot_margin_around_chip_mm"] = round((P.FOOT - 3.0) / 2, 2)
    # lid plugs in the mould cavities (printed lid flipped onto the mould): no interference
    t = 3.5 + 1.0 + P.COVER
    lid_flipped = (
        parts["puck_lid"].mirror("XY").translate((0, 0, P.MOULD_FLOOR + t + P.LID_T + 2.0))
    )
    # plugs reach down 2.0 from the lid underside: lid underside at the rim = MOULD_FLOOR + t
    lid_flipped = lid_flipped.translate((0, 0, -2.0))
    res["lid_plugs_vs_mould_g3.5_mm3"] = round(overlap(lid_flipped, parts["puck_mould_g3.5"]), 3)
    res["plug_bottom_above_floor_g3.5_mm"] = round(t - 2.0, 2)
    # rod in the guide bore, heads fit the socket
    res["rod_clearance_mm"] = round((P.ROD_D + 0.4 - P.ROD_D) / 2, 2)
    res["head_pin_in_socket_clearance_mm"] = round((P.HEAD_PIN_D + 0.2 + HA - P.HEAD_PIN_D) / 2, 3)
    # stage posts vs carrier: post pins in carrier holes
    res["screw_resolution_mm_per_mark"] = round(SPEC["pitch"] / P.KNOB_MARKS, 4)
    # press geometry: heights above the scale surface (rod top at contact must stay under the nut-stack web)
    boss_top = P.BAR_Z + P.BOSS[2]
    web_under = boss_top - (3 * SPEC["nut_h"] + 1.5) - 3.0
    puck_top = Z_PUCK_TOP - Z_BOARD_TOP + (P.BASE_T + P.BOARD_T) + 0.0  # holder sits straight on the scale
    res["press"] = dict(
        puck_top_above_scale=round(puck_top, 2),
        rod_top_at_contact=round(puck_top + P.ROD_BODY, 2),
        rod_top_retracted_8mm=round(puck_top + P.ROD_BODY + 8, 2),
        web_underside=round(web_under, 2),
        weight_rod_top_at_contact=round(puck_top + P.ROD_BODY + 28, 2),
        boss_top=boss_top,
        leg_height=P.SCALE_H + P.BAR_Z + P.BAR_H,
    )
    res["press"]["rod_fits_under_web"] = res["press"]["rod_top_retracted_8mm"] <= web_under
    res["shear"] = dict(eye_height_above_stage=round(EYE_Z, 2), stage_z_puck_top=round(Z_PUCK_TOP, 2))
    return res


def export(parts):
    for n, w in parts.items():
        cq.exporters.export(w, str(OUT / f"{n}.step"))
        cq.exporters.export(w, str(OUT / f"{n}.stl"), tolerance=0.03, angularTolerance=0.2)


def render(parts):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    def tris(shp):
        v, f = shp.tessellate(0.1, 0.4)
        v = np.array([[p.x, p.y, p.z] for p in v])
        return v[np.array(f)]

    names = [
        n
        for n in parts
        if n != "press_leg_mirror" and not n.startswith("jig_posts_d") or n == "jig_posts_d4"
    ]
    cols = 6
    rows = math.ceil(len(names) / cols)
    fig = plt.figure(figsize=(3.2 * cols, 3.2 * rows), dpi=80)
    for i, n in enumerate(names):
        ax = fig.add_subplot(rows, cols, i + 1, projection="3d")
        shp = parts[n].val()
        ax.add_collection3d(
            Poly3DCollection(tris(shp), facecolors=(0.55, 0.7, 0.9), shade=True, linewidths=0)
        )
        bb = shp.BoundingBox()
        cc = np.array([(bb.xmin + bb.xmax) / 2, (bb.ymin + bb.ymax) / 2, (bb.zmin + bb.zmax) / 2])
        r = max(bb.xlen, bb.ylen, bb.zlen) / 2
        ax.set_xlim(cc[0] - r, cc[0] + r)
        ax.set_ylim(cc[1] - r, cc[1] + r)
        ax.set_zlim(cc[2] - r, cc[2] + r)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=28, azim=-60)
        ax.set_axis_off()
        ax.set_title(n, fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "views_overview.png")
    plt.close(fig)


if __name__ == "__main__":
    parts = build()
    checks = run_checks(parts)
    export(parts)
    render(parts)
    (OUT / "checks.json").write_text(json.dumps(checks, indent=2))
    print(json.dumps({k: v for k, v in checks.items() if k != "bbox_xyz"}, indent=2))
    for n, v in checks["bbox_xyz"].items():
        print(f"{n:28s} {v[0]:6.1f} x {v[1]:6.1f} x {v[2]:6.1f}")
