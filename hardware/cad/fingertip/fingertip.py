"""Tendra Hand sensing fingertip (2026-12-05): CadQuery model built from params.py and geom.py.

Parts (fingertip frame, mm; see README.md):
- core          PETG: the reference distal phalanx (unchanged below z = 5 except the wire channel and the
                brass conduit), cut down on the pad and the tip for the two sensor boards
- nail          PETG or resin: clamps the skin flange with 2 x M2 countersunk screws, hard edge at the tip
- skin_shell    cast 1, Dragon Skin 20: 1 mm shell with the magnet bosses and the back flange
- skin_soft     cast 2, Ecoflex 00-30: fills between the shell and the core / boards / chips
- envelopes     pad board, tip board, chips, caps, flex neck, magnets, screws, brass tube (for checks)
- moulds        mould_pad_half + mould_back_half (outer, used for both casts), mould_insert_cast1,
                mould_dummy_core_cast2

v2 (TENDRA_TIP=v2, params.py section 10): the core gets the MCU pocket under the nail and grooves / slots for the flex
arms; the nail gets a boss that fills the pocket; the skin becomes skin_soft (cast A, onto the core with the flex),
skin_cover (ground 0.2 + dielectric 0.4, laminated) and skin_sleeve (0.6, the replaceable grip sleeve, with the
flange); envelopes add the sensing sheet (comb + tongue + arms), the MCU tab and its chips; moulds = the sleeve's
outer halves + its former, and the two halves of cast A.

Run (TT5 ~25 min, v2 longer; stages are cached in out*/.cache, so a stopped run continues):
    uv run --no-project --with cadquery --with numpy --with matplotlib python \
        hardware/cad/fingertip/fingertip.py [--no-views]
    (prefix TENDRA_TIP=v2 for v2)
Outputs: hardware/cad/fingertip/out/ (v2: out_v2/) (*.step, *.stl, fingertip_assembly.step, views_*.png, summary.json)
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq
import numpy as np
from cadquery import Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import geom as G  # noqa: E402

P = G.P

OUT = HERE / ("out_v2" if P.V2 else "out")
SKIN_OUTER = "skin_sleeve" if P.V2 else "skin_shell"  # the outer silicone part
XB = 20.0  # "infinite" half width for YZ extrusions
BIG = 60.0

# --------------------------------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------------------------------


def v3(p) -> Vector:
    return Vector(float(p[0]), float(p[1]), float(p[2]))


def yzv(p, x=0.0) -> Vector:
    return Vector(x, float(p[0]), float(p[1]))


def yz_wire(segs, x=0.0) -> cq.Wire:
    edges = []
    for s in segs:
        if s.kind == "line":
            edges.append(cq.Edge.makeLine(yzv(s.p0, x), yzv(s.p1, x)))
        else:
            edges.append(cq.Edge.makeThreePointArc(yzv(s.p0, x), yzv(s.mid, x), yzv(s.p1, x)))
    return cq.Wire.assembleEdges(edges)


def yz_poly(pts, radii=None) -> cq.Wire:
    return yz_wire(G.fillet_polygon(pts, radii or [0.0] * len(pts)))


def ext_x(wire: cq.Wire, x0: float, x1: float) -> cq.Solid:
    face = cq.Face.makeFromWires(wire).translate(Vector(x0, 0, 0))
    return cq.Solid.extrudeLinear(face, Vector(x1 - x0, 0, 0))


def box(x0, x1, y0, y1, z0, z1) -> cq.Solid:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def cyl(p0, d, dia, length) -> cq.Solid:
    return cq.Solid.makeCylinder(dia / 2, length, v3(p0), v3(G.unit(d)))


def fuse(*shapes):
    shapes = [s for s in shapes if s is not None]
    if not shapes:
        return None
    out = shapes[0]
    for s in shapes[1:]:  # one at a time: a multi-argument fuse can silently drop a compound
        out = out.fuse(s)
    return out.clean()


def tip_box(x0, x1, s0, s1, n0, n1) -> cq.Solid:
    """Box in the tip board frame: x, s along the board from QB (T_TIP), n off the tip floor (N_TIP)."""
    b = cq.Solid.makeBox(x1 - x0, s1 - s0, n1 - n0, Vector(x0, s0, n0))
    return b.rotate(Vector(0, 0, 0), Vector(1, 0, 0), P.TIP_TILT_DEG).translate(
        Vector(0, float(G.QB[0]), float(G.QB[1]))
    )


def load_ref(path) -> cq.Solid:
    return cq.importers.importStep(str(path)).translate(Vector(*P.REF_SHIFT)).val()


# --------------------------------------------------------------------------------------------------
# outer shape and its offsets
# --------------------------------------------------------------------------------------------------

OUTER_WIRE = yz_wire(G.outer_profile())
_PROF_CACHE: dict[float, cq.Wire] = {}


def prof_wire(d: float) -> cq.Wire:
    """Outer side-view profile offset inward by d."""
    if d == 0:
        return OUTER_WIRE
    if d not in _PROF_CACHE:
        a0 = cq.Face.makeFromWires(OUTER_WIRE).Area()
        cands = OUTER_WIRE.offset2D(-d, "arc") + OUTER_WIRE.offset2D(d, "arc")
        inner = [w for w in cands if cq.Face.makeFromWires(w).Area() < a0]
        _PROF_CACHE[d] = max(inner, key=lambda w: cq.Face.makeFromWires(w).Area())
    return _PROF_CACHE[d]


def prof_prism(d: float) -> cq.Solid:
    """Side profile offset by d, extruded right across (box shape); the round shape's own offset solid."""
    if P.SHAPE == "round":
        return outer_solid(d)
    return ext_x(prof_wire(d), -XB, XB)


_ROUND_CACHE: dict[float, cq.Solid] = {}


def round_solid(d: float) -> cq.Solid:
    """The round outer shape offset inward by d: a loft through the surface grid's rows, closed at the apex."""
    if d in _ROUND_CACHE:
        return _ROUND_CACHE[d]
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from OCP.gp import gp_Pnt

    rows, apex = G.round_grid(d)
    z0 = [float(r[0, 2]) for r in G.round_grid(0.0)[0]]  # the rows' heights before the offset

    def ring(pts, z=None):  # z=None: keep each point's own height (offset rows are not flat)
        e = cq.Edge.makeSpline(
            [Vector(float(p[0]), float(p[1]), float(p[2]) if z is None else z) for p in pts], periodic=True
        )
        return cq.Wire.assembleEdges([e])

    # below Z_ARC0 the section does not change: an exact prism of the bottom row (offset in its plane), so
    # booleans down there (core vs the reference distal) meet a plain extruded surface. The loft covers only
    # the curved tip, starting from the prism's top ring.
    base = ring(rows[0], P.Z_LOW)
    prism = cq.Solid.extrudeLinear(cq.Face.makeFromWires(base), Vector(0, 0, G.Z_ARC0 - P.Z_LOW))
    loft = BRepOffsetAPI_ThruSections(True, False, 1e-6)
    loft.CheckCompatibility(False)
    loft.AddWire(ring(rows[0], G.Z_ARC0).wrapped)
    for r, z in zip(rows, z0):
        if z > G.Z_ARC0 + 1e-6:
            loft.AddWire(ring(r).wrapped)
    loft.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, apex))).Vertex())
    loft.Build()
    top = cq.Shape.cast(loft.Shape())
    top = top.Solids()[0] if not isinstance(top, cq.Solid) else top
    if top.Volume() < 0:
        top = cq.Solid(top.wrapped.Reversed())
    s = prism.fuse(top).clean()
    s = s.Solids()[0] if len(s.Solids()) == 1 else s
    _ROUND_CACHE[d] = s
    return s


def outer_solid(d: float) -> cq.Solid:
    """The finished outer shape offset inward by d (side view offset, width -2d, edge round -d)."""
    if P.SHAPE == "round":
        return round_solid(d)
    hw = P.HALF_W_OUT - d
    s = ext_x(prof_wire(d), -hw, hw)
    r = P.R_SIDE_EDGE - d
    if r > 0.05:
        zmin = s.BoundingBox().zmin
        edges = [
            e
            for e in s.Edges()
            if abs(abs(e.Center().x) - hw) < 1e-6 and abs(e.Center().z - zmin) > 1e-6
        ]
        s = s.fillet(r, edges)
    return s


# --------------------------------------------------------------------------------------------------
# zones on the back: nail band, flange band, squeeze band
# --------------------------------------------------------------------------------------------------


def back_zones() -> dict:
    fp = box(-XB, XB, G.NAIL_EDGE_Y, BIG, P.Z_SKIN_START, BIG)
    nail_zone = prof_prism(0).cut(prof_prism(P.NAIL_T)).intersect(fp)
    # the flange runs along both sides and across the tip end; the middle of the back stays open (core
    # meets the nail there). One box cut is used instead of a union of three boxes (that gave an invalid solid).
    middle = box(-P.FLANGE_SIDE_IN, P.FLANGE_SIDE_IN, G.NAIL_EDGE_Y + P.FLANGE_W_TIP, BIG, -BIG, BIG)
    band = prof_prism(P.NAIL_T).cut(prof_prism(P.NAIL_T + P.FLANGE_T)).intersect(fp)
    flange_zone = band.cut(middle).clean()
    squeeze = prof_prism(P.NAIL_T - P.FLANGE_SQUEEZE).cut(prof_prism(P.NAIL_T)).intersect(fp).cut(middle).clean()
    if P.V2:  # no flange over the MCU pocket: the nail's boss fills it
        flange_zone = flange_zone.cut(mcu_pocket()).cut(notch_boxes()).clean()
        squeeze = squeeze.cut(mcu_pocket()).cut(notch_boxes()).clean()
    zones = dict(fp=fp, middle=middle, nail_zone=nail_zone, flange_zone=flange_zone, squeeze=squeeze)
    if P.FLANGE_LIP > 0:
        # the core steps back to the flange's depth over the lip band below the nail edge, so the skin there
        # (all shell, see build_skin) joins the shell to the flange. Starts at depth 0.5, not at the core's
        # surface (SHELL_T): a tool sharing that curved surface makes the boolean fail.
        lip = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, G.NAIL_EDGE_Y + 0.01, P.Z_SKIN_START, BIG)
        zones["lip_zone"] = prof_prism(0.5).cut(prof_prism(P.NAIL_T + P.FLANGE_T)).intersect(lip).clean()
    return zones


# --------------------------------------------------------------------------------------------------
# core
# --------------------------------------------------------------------------------------------------


def pad_tip_cut() -> cq.Solid:
    """Everything on the palm / tip side of: pocket wall -> pad floor -> rounded corner -> tip floor -> step."""
    zp = P.PAD_BOARD_Z0 - P.POCKET_CLR
    out = G.STEP_TOP2 + 10.0 * G.STEP_TOP_N
    # close straight up to z 45 (closing along z = out's height left a loose island once the nail edge moved
    # onto the bevel)
    pts = [(-30.0, zp), (G.Y_FLOOR, zp), G.QB, G.STEP_P, G.STEP_TOP, G.STEP_TOP2, out, (float(out[0]), 45.0), (-30.0, 45.0)]
    return ext_x(yz_poly(pts, [0, 0, G.R_CORNER, 0, 0, 0, 0, 0, 0]), -XB, XB)


def corner_band(d_in: float, d_out: float, z0: float, s1: float, r_in: float) -> cq.Wire:
    """Side-view band that follows the pad floor, the corner and the tip floor, from depth d_out to d_in
    below the core surface (d > 0 = into the core). r_in = round of the d_in line."""
    pad_in = np.array([G.Y_FLOOR + d_in, z0])
    pad_out = np.array([G.Y_FLOOR + d_out, z0])
    q_in = G.line_x_line(pad_in, (0, 1), G.QB - d_in * G.N_TIP, G.T_TIP)
    q_out = G.line_x_line(pad_out, (0, 1), G.QB - d_out * G.N_TIP, G.T_TIP)
    t_in = G.QB + s1 * G.T_TIP - d_in * G.N_TIP
    t_out = G.QB + s1 * G.T_TIP - d_out * G.N_TIP
    r_out = r_in + (d_in - d_out)
    return yz_poly([pad_in, q_in, t_in, t_out, q_out, pad_out], [0, r_in, 0, 0, r_out, 0])


def neck_band() -> cq.Solid:
    """Raised band under the flex neck: NECK_BAND[1] above the pad / tip floor (stiffener height), from the pad
    stiffener's edge round the corner to the tip stiffener's edge; its outer round is FLEX_BEND_R."""
    bw, bh = P.NECK_BAND
    d_in = 0.3  # reaches into the core so it fuses cleanly
    w = corner_band(d_in, -bh, G.PAD_BOARD_Z1, G.S_TIP_BOARD0, G.R_CORNER - d_in)
    return ext_x(w, -bw / 2, bw / 2)


def wire_channel() -> cq.Solid:
    e, a = G.WIRE_ENTRY, G.WIRE_AXIS_PT
    d = G.unit(a - e)
    length = float(np.linalg.norm(a - e)) - P.TURN_CAVITY[0] / 2 + 0.4
    return cyl(e - 1.0 * d, d, P.WIRE_CH_D + P.HOLE_ALLOW, length + 1.0)


def conduit_cuts() -> cq.Solid:
    sx = P.TUBE_SIDE
    bore = cyl(
        (sx * P.TUBE_INNER_X, 0, 0),
        (sx, 0, 0),
        P.TUBE_OD + P.TUBE_BORE_FIT,
        P.STUB_X[1] + 0.3 - P.TUBE_INNER_X,
    )
    cav = cyl(
        (sx * P.TURN_CAVITY[1], 0, 0),
        (sx, 0, 0),
        P.TURN_CAVITY[0],
        P.TUBE_INNER_X - P.TURN_CAVITY[1] + 0.01,
    )
    return fuse(bore, cav)


def nail_screw_solids() -> dict:
    """Screw bodies (pilot diameter) + countersunk heads, nail clearance holes, core pilots."""
    sc = P.NAIL_SCREW
    heads, shanks, nail_holes, pilots = [], [], [], []
    h_csk = (sc["head_d"] - sc["clear"]) / 2 / math.tan(math.radians(sc["csk_deg"] / 2))
    for p, d in G.nail_screws():
        d = G.unit(d)
        heads.append(cq.Solid.makeCone(sc["head_d"] / 2, sc["clear"] / 2, h_csk, v3(p), v3(d)))
        shanks.append(cyl(p, d, sc["pilot"], sc["length"]))
        if P.V2:  # straight down through the nail's boss: countersink, counterbore above it, clearance to the tab
            reach = float(p[1]) - (G.MCU_TAB_TOP - 0.1)
            nail_holes.append(
                fuse(
                    cq.Solid.makeCone(sc["head_d"] / 2 + 0.2, sc["clear"] / 2 + P.HOLE_ALLOW / 2, h_csk + 0.2,
                                      v3(p - 0.2 * d), v3(d)),
                    cyl(p, -d, sc["head_d"] + 0.4, 4.0),
                    cyl(p, d, sc["clear"] + P.HOLE_ALLOW, reach),
                )
            )
            pilots.append(cyl(p, d, sc["pilot"], sc["length"]))
            continue
        nail_holes.append(
            fuse(
                cq.Solid.makeCone(
                    sc["head_d"] / 2 + 0.2,
                    sc["clear"] / 2 + P.HOLE_ALLOW / 2,
                    h_csk + 0.2,
                    v3(p - 0.2 * d),
                    v3(d),
                ),
                cyl(p - 0.5 * d, d, sc["clear"] + P.HOLE_ALLOW, P.NAIL_T + 1.0),
            )
        )
        pilots.append(cyl(p, d, sc["pilot"], sc["length"] + 0.5))
    return dict(
        screws=[fuse(h, s) for h, s in zip(heads, shanks)],
        nail_holes=fuse(*nail_holes),
        pilots=fuse(*pilots),
        pilot_list=pilots,
    )


def reg_pin_solids() -> dict:
    """Flange registration pins (TT5; v2 has none: the nail's boss locates the nail). Values are None when empty."""
    pins, nail_holes, mould_pins = [], [], []
    for base, n in G.reg_pins():
        pins.append(cyl(base - 0.3 * n, n, P.REG_PIN_D, 0.3 + P.FLANGE_T + P.REG_PIN_INTO_NAIL))
        nail_holes.append(
            cyl(base, n, P.REG_PIN_D + P.HOLE_ALLOW, P.FLANGE_T + P.REG_PIN_INTO_NAIL + 0.1)
        )
        # the outer mould forms the flange holes with pins that reach down to the core surface
        mould_pins.append(cyl(base, n, P.REG_PIN_D, P.FLANGE_T + P.FLANGE_SQUEEZE + 0.5))
    return dict(pins=fuse(*pins), nail_holes=fuse(*nail_holes), mould_pins=fuse(*mould_pins))


def mcu_pocket() -> cq.Solid:
    """v2: the MCU tab's pocket, open to the back (the nail's boss fills it above the tab)."""
    h = G.MCU_POCKET_HALF_X
    return box(-h, h, P.MCU_TAB_Y, BIG, *G.MCU_POCKET_Z)


def pocket_fins() -> cq.Shape:
    """v2: above the nail edge the core beside the pocket is cut back to the nail + flange depth, leaving a
    0..0.16 mm fin. Cut off the FINISHED core (fusing this into the pocket made the core cut fail) and kept as air.
    The boxes overlap the pocket by 0.1 so no side face is shared."""
    h, w = G.MCU_POCKET_HALF_X, P.POCKET_TOP_WIDEN
    return fuse(*[box(lo, hi, G.NAIL_EDGE_Y, BIG, *G.MCU_POCKET_Z) for lo, hi in ((-h - w, -h + 0.1), (h - 0.1, h + w))])


_SEC_CACHE: dict[float, cq.Face] = {}


def section_face(d: float) -> cq.Face:
    """v2: the round shape's cross-section in the prism zone (z < Z_ARC0), offset inward by d, as a face at z = 0
    (the same spline through the same points as round_solid's prism, so it matches the core's sides)."""
    if d not in _SEC_CACHE:
        pts = G.round_grid(d)[0][0]
        e = cq.Edge.makeSpline([Vector(float(p[0]), float(p[1]), 0.0) for p in pts], periodic=True)
        _SEC_CACHE[d] = cq.Face.makeFromWires(cq.Wire.assembleEdges([e]))
    return _SEC_CACHE[d]


def ring_band(d0: float, d1: float, z0: float, z1: float) -> cq.Solid:
    """v2: the band between depths d0 < d1 under the round surface, z0..z1 (prism zone only)."""
    f = section_face(d0).cut(section_face(d1))
    f = f.Faces()[0] if not isinstance(f, cq.Face) else f
    return cq.Solid.extrudeLinear(f.translate(Vector(0, 0, z0)), Vector(0, 0, z1 - z0))


def arm_notch_z(side: int) -> tuple[float, float]:
    """v2: z range of an arm's groove and notch (arm + ARM_CLR); side -1 = -x arm, +1 = +x arm."""
    z = P.ARM_Z if side < 0 else P.ARM_Z_POS
    return z[0] - P.ARM_CLR, z[1] + P.ARM_CLR


def arm_cuts() -> dict:
    """v2: grooves in the core's side walls (the arms lie flush in them), one z range per arm."""
    y_top = G.MCU_FLEX_Y[1] + P.ARM_CLR
    out = []
    for sx in (-1, 1):
        z0, z1 = arm_notch_z(sx)
        band = ring_band(P.CORE_SKIN_T - 0.2, P.CORE_SKIN_T + P.ARM_GROOVE, z0, z1)  # starts outside the core
        side = box(-BIG, -3.0, -4.0, y_top, -BIG, BIG) if sx < 0 else box(3.0, BIG, -4.0, y_top, -BIG, BIG)
        out.append(band.intersect(side))
    return dict(arm_grooves=fuse(*out))


def notch_boxes() -> cq.Shape:
    """v2 (TT6 rev 2): open-top notches, one per arm: from the notch floor (= the arm's underside, level with the
    MCU tab's flex) up through the back and out through the side, from 0.2 inside the MCU pocket. A one-piece flex
    can't be threaded through closed slots; the nail boss's tongues fill the notches again and clamp the arms."""
    x_in, yf = G.MCU_POCKET_HALF_X - 0.2, G.MCU_FLEX_Y[0]
    return fuse(box(-BIG, -x_in, yf, BIG, *arm_notch_z(-1)), box(x_in, BIG, yf, BIG, *arm_notch_z(1)))


def corner_tool(p, d1, d2, r: float, z0: float, z1: float, sx: int = 1) -> cq.Shape:
    """v2: the material outside a radius-r round on a convex corner at p (|x|, y) between faces along the unit
    directions d1, d2 (away from p), z0..z1; mirrored to -x when sx < 0. Cut it to round the corner."""
    p, d1, d2 = (np.asarray(v, float) for v in (p, d1, d2))
    th = math.acos(float(np.clip(d1 @ d2, -1.0, 1.0)))
    t = r / math.tan(th / 2)
    c = p + r / math.sin(th / 2) * (d1 + d2) / np.linalg.norm(d1 + d2)
    pts = [(sx * float(q[0]), float(q[1])) for q in (p, p + t * d1, c, p + t * d2)]
    quad = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()
    return quad.cut(cyl((sx * float(c[0]), float(c[1]), z0 - 0.1), (0, 0, 1), 2 * r, z1 - z0 + 0.2))


def lip_round_tools() -> cq.Shape:
    """v2: rounds on the notch floors' outer lips, where the arms bend from the side wall into the notch (flex
    bend radius ARM_LIP_R; the corner is ~103 deg, the side wall leans)."""
    yf, d = G.MCU_FLEX_Y[0], P.CORE_SKIN_T + P.ARM_GROOVE
    xg = G.side_x(yf, d)
    d1 = np.array([G.side_x(yf - 0.5, d) - xg, -0.5])
    d1 /= np.linalg.norm(d1)
    tools = [corner_tool((xg, yf), d1, (-1.0, 0.0), r, *arm_notch_z(sx), sx) for sx, r in zip((-1, 1), P.ARM_LIP_R)]
    return fuse(*tools)


def pad_band() -> cq.Shape:
    """v2: +x arm: a raised band (stiffener + adhesive thick) on the pad pocket floor from the stiffener's edge
    (PAD_STIFF_X_AT_ARM) to the side wall's groove, so the flex runs on flat and bends up round ARM_PAD_R."""
    z0, z1 = arm_notch_z(1)
    yb, d = G.PAD_FLEX_Y[1], P.CORE_SKIN_T + P.ARM_GROOVE
    xg = G.side_x(yb, d)
    inside = cq.Solid.extrudeLinear(section_face(d).translate(Vector(0, 0, z0)), Vector(0, 0, z1 - z0))
    band = box(P.PAD_STIFF_X_AT_ARM, xg + 0.5, yb, G.Y_FLOOR + 0.05, z0, z1).intersect(inside)
    d1 = np.array([G.side_x(yb + 0.5, d) - xg, 0.5])
    d1 /= np.linalg.norm(d1)
    return band.cut(corner_tool((xg, yb), d1, (-1.0, 0.0), P.ARM_PAD_R, z0 - 0.1, z1 + 0.1))


def lip_refill_z() -> tuple[float, float]:
    """z range of the shallow lip: the MCU pocket plus MIN_WALL past each end (else its corners stay thin)."""
    return max(G.MCU_POCKET_Z[0] - P.MIN_WALL, P.Z_SKIN_START), G.MCU_POCKET_Z[1] + P.MIN_WALL


def lip_refill() -> cq.Solid:
    """v2: core material put back under the sleeve's lip groove beside the MCU pocket (depth LIP_DEPTH_AT_POCKET to
    the groove's floor, 0.05 into the core so the fuse meets no coincident face), so the pocket's side walls stay
    >= MIN_WALL. (Cutting a shallower lip zone instead left an invalid core.)"""
    band = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, G.NAIL_EDGE_Y, *lip_refill_z())
    return prof_prism(P.LIP_DEPTH_AT_POCKET).cut(prof_prism(P.NAIL_T + P.FLANGE_T + 0.05)).intersect(band)


def build_core(dist: cq.Solid, zones: dict, nail: dict, reg: dict):
    low = dist.intersect(box(-XB, XB, -XB, XB, -XB, P.Z_KEEP))
    z_grow = 8.0  # above this the core fills the whole inner offset (grows the top / back under the nail)
    hi0 = dist.intersect(box(-XB, XB, -XB, XB, P.Z_KEEP, z_grow))
    env = outer_solid(P.CORE_SKIN_T)
    grow = env.intersect(box(-XB, XB, -XB, BIG, z_grow, BIG))
    # = (distal + grow) & env, written so that no boolean meets two coincident curved surfaces (that one
    # returned an empty solid with the round, lofted shape): the two pieces only touch on the plane z_grow
    if P.CORE_SKIN_T == P.SHELL_T:
        hi = hi0.intersect(env).fuse(grow)
    else:  # v2: the core steps 0.2 deeper at the skin's lower edge (below it the reference stays as it is)
        lo = hi0.intersect(box(-XB, XB, -XB, XB, P.Z_KEEP, P.Z_SKIN_START)).intersect(outer_solid(P.SHELL_T))
        mid = hi0.intersect(box(-XB, XB, -XB, XB, P.Z_SKIN_START, z_grow)).intersect(env)
        hi = lo.fuse(mid).fuse(grow)
    core = low.fuse(hi)
    # .copy(): OpenCascade's clean() further down can change sub-shapes shared with the tools in place,
    # which silently broke the flange zone used later for the skin
    core = core.cut(zones["nail_zone"].copy()).cut(zones["flange_zone"].copy())
    if "lip_zone" in zones:
        core = core.cut(zones["lip_zone"].copy())
        if P.V2:
            core = core.fuse(lip_refill())
    core = core.cut(pad_tip_cut()).fuse(neck_band()).clean()
    sc = P.BOARD_SCREW
    board_pilot = None if P.V2 else cyl(  # v2: no pad board screw (the cast-on soft layer holds the section)
        (0, G.Y_FLOOR - 0.5, P.PAD_GRID_Z),
        (0, 1, 0),
        sc["pilot"],
        sc["length"] - P.PAD_BOARD[2] + 1.0,
    )
    stub = cyl(
        (P.TUBE_SIDE * (P.STUB_X[0] - 0.01), 0, 0),
        (P.TUBE_SIDE, 0, 0),
        2 * P.STUB_R + 0.2,
        P.STUB_X[1] - P.STUB_X[0] + 0.3,
    )
    sp = P.SERVICE_POCKET
    tail_pocket = box(-sp["half_x"], sp["half_x"], *G.POCKET_Y, *G.POCKET_Z)  # holds the tail slot too
    tools = dict(
        conduit=fuse(wire_channel(), conduit_cuts(), stub),
        tail_pocket=tail_pocket,
    )
    if P.V2:
        tools["mcu_pocket"] = mcu_pocket()
        tools.update(arm_cuts())
    else:
        tools["board_pilot"] = board_pilot
    tools.update({f"nail_pilot_{i + 1}": p for i, p in enumerate(nail["pilot_list"])})
    voids = fuse(*tools.values())
    if P.FILL_TENDON_SLOT:  # unused V1 flexor slot around the axis on the tube side (see params)
        sx = P.TUBE_SIDE
        fill = cyl((sx * 0.2, 0, 0), (sx, 0, 0), 2 * P.TENDON_FILL_R, P.STUB_X[0] - 0.2)
        core = core.fuse(fill).clean()
    removed = core.intersect(notch_boxes()) if P.V2 else None  # the notches' core, before the cut
    core = core.cut(voids)
    if reg["pins"] is not None:
        core = core.fuse(reg["pins"].copy()).clean()
    # holes inside the core / boards: the skin must not fill them (only the part behind the pad floor)
    if P.V2:  # the arm grooves are filled (arm + soft layer); the notches (boss tongues) and the pocket stay empty
        fins = pocket_fins()
        # cut / fused one by one on the finished core (fusing tools first broke the cut before)
        core = core.cut(notch_boxes()).cut(lip_round_tools()).cut(fins).fuse(pad_band()).clean()
        if not core.isValid():
            raise RuntimeError("core is invalid after the notches / rounds / pad band")
        tools["arm_notches"] = removed
        # boss tongues: the notches' core, down to the arms' tops (-x: + the cover's ground tongue), 0.05 off the ends
        yt = G.MCU_FLEX_Y[1]
        x_in = G.MCU_POCKET_HALF_X - 0.2
        tb = []
        for sx, y0 in ((-1, yt + P.GND_TONGUE_T), (1, yt)):
            z0, z1 = arm_notch_z(sx)
            tb.append(box(-BIG, -x_in, y0, BIG, z0 + 0.05, z1 - 0.05) if sx < 0 else box(x_in, BIG, y0, BIG, z0 + 0.05, z1 - 0.05))
        tools["boss_tongues"] = removed.intersect(fuse(*tb)).clean()
        # the lip rounds stay empty too: under the flex's bend (glue), the cast can't reach them
        keep = [v for k, v in tools.items() if k not in ("arm_grooves", "boss_tongues")] + [fins, lip_round_tools()]
        voids = fuse(*keep).intersect(box(-XB, XB, G.Y_FLOOR, BIG, -XB, BIG))
        return core, voids, tools
    board_hole = cyl((0, G.Y_BOARD_TOP - 0.01, P.PAD_GRID_Z), (0, 1, 0), sc["board_hole"], P.PAD_BOARD[2] + 0.02)
    voids = fuse(voids.intersect(box(-XB, XB, G.Y_FLOOR, BIG, -XB, BIG)), board_hole)
    return core, voids, tools


# --------------------------------------------------------------------------------------------------
# electronics, magnets, hardware envelopes
# --------------------------------------------------------------------------------------------------


def build_sheet() -> cq.Shape:
    """v2: the sensing sheet's flex at depth SHEET_DEPTH..+SHEET_T under the surface: comb (plain base + 8 fingers),
    the tongue to the tip magnet, the -x arm (sheet -> MCU tab) and the +x arm (MCU tab -> MLX pad section), with
    their flat runs through the pocket slots and the +x arm's joint at the pad board's edge. Two solids: the flex is
    one piece, but the MCU tab between the arms is its own envelope."""
    shell = outer_solid(P.SHEET_DEPTH).cut(outer_solid(P.SHEET_DEPTH + P.SHEET_T))
    xe = G.sheet_x(P.SHEET_HALF_ARC)
    ypad = P.Y_EQUATOR - 1.0  # keeps the footprints on the pad half
    z0, zs, z1 = P.SHEET_Z
    feet = [box(-xe, xe, -BIG, ypad, z0, zs + 0.05)]
    feet += [box(a, b, -BIG, ypad, zs, z1) for a, b in G.comb_fingers()]
    # tongue: palm side of the line (along N_TIP) past the tip magnet, from the fingers' end up
    a = G.line_x_line(G.QB + G.S_TONGUE_END * G.T_TIP, G.N_TIP, (0.0, z1 - 0.05), (1.0, 0.0))
    far = a + 40.0 * G.N_TIP
    tx = G.sheet_x(P.TONGUE_W / 2)
    feet.append(ext_x(yz_poly([(-30.0, z1 - 0.05), a, far, (-30.0, float(far[1]))]), -tx, tx))
    ytop = G.MCU_FLEX_Y[1]
    # -x arm: continues the base round the side; wide at the sheet's edge, tapering to ARM_Z in the soft layer
    yf, yt = G.Y_FLOOR, G.Y_FLOOR - P.ARM_TAPER_Y
    (a0, a1), (s0, s1) = P.ARM_Z, P.ARM_Z_SHEET
    arm = [(ytop, a0), (ytop, a1), (yf, a1), (yt, s1), (-30.0, s1), (-30.0, s0), (yt, s0), (yf, a0)]
    feet.append(ext_x(yz_poly(arm), -BIG, -1.0))
    feet.append(box(5.0, BIG, G.PAD_FLEX_Y[0], ytop, *P.ARM_Z_POS))  # +x arm: down the side
    sheet = shell.intersect(fuse(*feet))
    dm = P.SHEET_DEPTH + P.SHEET_T / 2
    xa = G.side_x(G.MCU_FLEX_Y[0], dm)
    xj = G.side_x(G.PAD_FLEX_Y[0], dm)
    flat = [
        box(-xa, -P.MCU_TAB[0] / 2, *G.MCU_FLEX_Y, *P.ARM_Z),
        box(P.MCU_TAB[0] / 2, xa, *G.MCU_FLEX_Y, *P.ARM_Z_POS),
        box(P.PAD_BOARD[0] / 2, xj, *G.PAD_FLEX_Y, *P.ARM_Z_POS),
    ]
    return fuse(sheet, *flat)


def build_mcu() -> dict:
    """v2: the MCU tab (holes for the nail screws) and its two chips."""
    tw, _, tt = P.MCU_TAB
    tab = box(-tw / 2, tw / 2, P.MCU_TAB_Y, G.MCU_TAB_TOP, P.MCU_TAB_Z0, G.MCU_TAB_Z1)
    for p, _d in G.nail_screws():
        tab = tab.cut(cyl((0, P.MCU_TAB_Y - 0.1, float(p[2])), (0, 1, 0), P.MCU_SCREW_HOLE, tt + 0.2))
    chips = [
        box(x - sx / 2, x + sx / 2, G.MCU_TAB_TOP, G.MCU_TAB_TOP + h, z - sz / 2, z + sz / 2)
        for x, z, sx, sz, h in P.MCU_CHIPS.values()
    ]
    return dict(mcu_tab=tab, mcu_chips=fuse(*chips))


def build_envelopes() -> dict:
    bx, bz, bt = P.PAD_BOARD
    sc = P.BOARD_SCREW
    pad_board = box(-bx / 2, bx / 2, G.Y_BOARD_TOP, G.Y_FLOOR, P.PAD_BOARD_Z0, G.PAD_BOARD_Z1)
    if not P.V2:  # v2 has no board screw
        pad_board = pad_board.cut(cyl((0, G.Y_BOARD_TOP - 1, P.PAD_GRID_Z), (0, 1, 0), sc["board_hole"], 3))
    else:  # the stiffener stops at PAD_STIFF_X_AT_ARM in the +x arm's z range (the flex goes on over a band)
        pad_board = pad_board.cut(box(P.PAD_STIFF_X_AT_ARM, BIG, G.PAD_FLEX_Y[1], BIG, *arm_notch_z(1)))
    tw, tl, tt = P.TIP_BOARD
    tip_board = tip_box(-tw / 2, tw / 2, G.S_TIP_BOARD0, G.S_TIP_BOARD1, 0, tt)
    chips, magnets, bosses, marks = [], [], [], []
    mags = {n: (c, a) for n, c, a in G.magnets()}
    for t in G.taxels():
        cx, cl, ch = t.chip
        if t.name == "tip":
            chips.append(
                tip_box(-cx / 2, cx / 2, G.S_TIP_CHIP - cl / 2, G.S_TIP_CHIP + cl / 2, tt, tt + ch)
            )
        else:
            x, _, z = t.centre_floor
            chips.append(
                box(x - cx / 2, x + cx / 2, G.Y_CHIP_TOP, G.Y_BOARD_TOP, z - cl / 2, z + cl / 2)
            )
        magnets.append(cyl(*mags[t.name], P.MAG_D, P.MAG_T))
        if P.V2:  # glued under the sheet: no shell boss; polarity marked on the flex
            continue
        bosses.append(cyl(t.mag_in, t.normal, P.MAG_D + 2 * P.BOSS_WALL, P.MAG_T + 0.5))
        if t.polarity > 0:  # dimple beside each N-out pocket in the shell's inner face
            off = P.MAG_D / 2 + P.BOSS_WALL + 0.2 + P.POLARITY_MARK_D / 2
            c = t.surface - P.SHELL_T * t.normal + off * t.along
            marks.append(
                cyl(
                    c + P.POLARITY_MARK_H * t.normal,
                    -t.normal,
                    P.POLARITY_MARK_D,
                    P.POLARITY_MARK_H + 0.4,
                )
            )
    if P.V2:  # the accelerometer on the pad section's centre (TT6 rev 2), where TT5's board screw was
        x, z, sx_, sz_, h = P.IMU_ON_PAD
        chips.append(box(x - sx_ / 2, x + sx_ / 2, G.Y_BOARD_TOP - h, G.Y_BOARD_TOP, z - sz_ / 2, z + sz_ / 2))
    cl, cs, ch = P.CAP_0402  # long, short, height
    caps = []
    for ref, c, long_dir, along in G.caps():
        hx, hu = (cl / 2, cs / 2) if long_dir[0] else (cs / 2, cl / 2)
        if P.CAPS[ref][0] == "tip":
            s_c = G.S_TIP_CHIP + P.CAPS[ref][2]
            caps.append(tip_box(c[0] - hx, c[0] + hx, s_c - hu, s_c + hu, tt, tt + ch))
        else:
            caps.append(box(c[0] - hx, c[0] + hx, c[1] - ch, c[1], c[2] - hu, c[2] + hu))
    # flex neck: inner surface on the raised band (radius FLEX_BEND_R), between the two stiffened sections
    hb = P.NECK_BAND[1]
    flex = ext_x(
        corner_band(-hb, -hb - P.FLEX_T, G.PAD_BOARD_Z1, G.S_TIP_BOARD0, G.R_CORNER + hb),
        -P.FLEX_W / 2,
        P.FLEX_W / 2,
    )
    tail = box(-P.TAIL_W / 2, P.TAIL_W / 2, *G.TAIL_Y, P.TAIL_PADS_Z[0], P.PAD_BOARD_Z0)
    bp, bd = G.board_screw()
    board_screw = None if P.V2 else fuse(
        cyl(bp, -bd, sc["head_d"], sc["head_h"]), cyl(bp, bd, sc["pilot"], sc["length"])
    )
    sx = P.TUBE_SIDE
    tube = cyl(
        (sx * P.TUBE_INNER_X, 0, 0), (sx, 0, 0), P.TUBE_OD, P.TUBE_OUTER_X - P.TUBE_INNER_X
    ).cut(
        cyl(
            (sx * (P.TUBE_INNER_X - 0.1), 0, 0),
            (sx, 0, 0),
            P.TUBE_ID,
            P.TUBE_OUTER_X - P.TUBE_INNER_X + 0.2,
        )
    )
    out = dict(
        pad_board=pad_board,
        tip_board=tip_board,
        chips=fuse(*chips),
        caps=fuse(*caps),
        flex=flex,
        tail=tail,
        magnets=fuse(*magnets),
        magnet_list=magnets,
        chip_list=chips,
        bosses=fuse(*bosses),
        marks=fuse(*marks),
        board_screw=board_screw,
        tube=tube,
    )
    if P.V2:
        out["sheet"] = build_sheet()
        out.update(build_mcu())
    return out


# --------------------------------------------------------------------------------------------------
# skin, nail, moulds
# --------------------------------------------------------------------------------------------------


def build_skin_volume(core, voids, env: dict, zones: dict) -> cq.Shape:
    """All the silicone: the outer shape above the skin's lower edge minus the nail and everything rigid."""
    capz = outer_solid(0).intersect(box(-XB, XB, -XB, BIG, P.Z_SKIN_START, BIG))
    # cut the rigid parts one at a time, each first trimmed to the skin's height (fusing them all into one
    # solid first used too much memory against the round, lofted outer surface)
    skin = capz.cut(zones["nail_zone"])
    for part in (core, voids):
        skin = skin.cut(part.intersect(box(-XB, XB, -XB, BIG, P.Z_SKIN_START - 0.5, BIG)))
    for k in ("pad_board", "tip_board", "chips", "caps", "flex", "tail", "board_screw", "magnets", "sheet"):
        if env.get(k) is not None:
            skin = skin.cut(env[k])
    skin = skin.clean()
    if not skin.isValid() or skin.Volume() < 500:  # a failed cut can silently leave (almost) nothing
        raise RuntimeError(f"silicone volume is broken: valid {skin.isValid()}, {skin.Volume():.1f} mm3")
    return skin


def build_skin(skin, env: dict, zones: dict) -> dict:
    """Split the silicone into the shell (cast 1) and the soft layer (cast 2)."""
    # soft = the skin inside the outer 1 mm, minus the end wall at the lower edge, the flange under the nail
    # and the magnet bosses; shell = the rest. The tools are chosen so none shares a surface with the skin
    # (skin & inner offset, not skin - outer band; the flange = the open part of the nail footprint outside
    # the flange's inner offset): coincident curved faces made each boolean take minutes. Cut one at a time
    # (fusing the zones first gave an invalid solid on coplanar faces, which OpenCascade then ignored).
    fp_lip = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, BIG, P.Z_SKIN_START, BIG)
    flange_tool = fp_lip.cut(zones["middle"]).cut(prof_prism(P.NAIL_T + P.FLANGE_T))
    soft0 = skin.intersect(outer_solid(P.SHELL_T))
    for zone in (
        box(-XB, XB, -XB, BIG, P.Z_SKIN_START, P.Z_SKIN_START + P.END_WALL_T),
        flange_tool,
        env["bosses"],
    ):
        soft0 = soft0.cut(zone)
    # the polarity dimples in the shell's inner face are filled by the soft layer
    soft = soft0.fuse(skin.intersect(env["marks"])).clean()
    shell = skin.cut(soft0, tol=1e-4).cut(env["marks"]).clean()  # fuzzy: soft0's faces lie on the skin's
    if len(shell.Solids()) != 1:  # the shell is one cast: a loose piece (e.g. the flange) means a gap
        vols = [round(s.Volume(), 1) for s in shell.Solids()]
        raise RuntimeError(f"skin shell is {len(vols)} pieces (mm3: {vols})")
    return dict(shell=shell, soft=soft)


def flange_tool(zones: dict) -> cq.Shape:
    """Everything under the nail and its lip that belongs to the flange (outside the flange's inner offset)."""
    fp_lip = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, BIG, P.Z_SKIN_START, BIG)
    tool = fp_lip.cut(zones["middle"]).cut(prof_prism(P.NAIL_T + P.FLANGE_T))
    if P.V2:  # the lip band (below the nail edge) beside the MCU pocket is only LIP_DEPTH_AT_POCKET deep (back_zones)
        lip_band = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, G.NAIL_EDGE_Y, *lip_refill_z())
        tool = tool.cut(prof_prism(P.LIP_DEPTH_AT_POCKET).intersect(lip_band))
    return tool


def build_skin_v2(skin, zones: dict, log=print) -> dict:
    """v2: split the silicone into the grip sleeve (outer SLEEVE_T + the flange, replaceable), the cover (ground +
    dielectric, down to the sheet's top) and the soft layer (cast A, onto the core, from the sheet's top in)."""
    inner = skin.intersect(outer_solid(P.SLEEVE_T)).cut(flange_tool(zones))
    sleeve = skin.cut(inner, tol=1e-4).clean()  # fuzzy: inner's faces lie on the skin's
    soft = inner.intersect(outer_solid(P.SHEET_DEPTH)).clean()
    # this cut left the cover's shell open (an invalid solid with the same volume); ShapeFix closes it
    cover = inner.cut(outer_solid(P.SHEET_DEPTH)).clean().fix()
    for n, x in (("sleeve", sleeve), ("cover", cover), ("soft", soft)):
        if not x.isValid():
            raise RuntimeError(f"skin_{n} is not a valid solid")
    if (
        len(sleeve.Solids()) != 1
    ):  # the sleeve is one cast: a loose piece (e.g. the flange) means a gap
        vols = [round(x.Volume(), 1) for x in sleeve.Solids()]
        raise RuntimeError(f"grip sleeve is {len(vols)} pieces (mm3: {vols})")
    for n, x in (("cover", cover), ("soft", soft)):
        if len(x.Solids()) != 1:
            log(f"  note: skin_{n} is {len(x.Solids())} pieces (mm3: {[round(v.Volume(), 2) for v in x.Solids()]})")
    return dict(sleeve=sleeve, cover=cover, soft=soft)


def nail_boss(tongues=None) -> cq.Solid:
    """v2: the nail's boss that fills the MCU pocket over the tab: it presses the tab's ends (round the screws),
    has an open-sided recess over the MCU and pockets for the passives, and tongues that fill the arm notches
    (they clamp the arms' flat runs). Its top reaches into the nail plate (depth SLEEVE_T) so the two fuse."""
    h = G.MCU_POCKET_HALF_X - P.NAIL_BOSS_CLR
    z0, z1 = G.MCU_POCKET_Z[0] + P.NAIL_BOSS_CLR_Z, G.MCU_POCKET_Z[1] - P.NAIL_BOSS_CLR_Z
    boss = box(-h, h, G.MCU_TAB_TOP, BIG, z0, z1).intersect(outer_solid(P.SLEEVE_T))
    if tongues is not None:
        boss = boss.fuse(tongues)
    rx, rz0, rz1, rh = P.NAIL_BOSS_RECESS
    y0, y1 = G.MCU_TAB_TOP - 0.1, G.MCU_TAB_TOP + rh
    cuts = [box(-rx, rx, y0, y1, rz0, rz1)] + [box(a, b, y0, y1, c, d) for a, b, c, d in P.NAIL_BOSS_POCKETS]
    return boss.cut(fuse(*cuts)).clean()


def build_nail(zones: dict, nail_hw: dict, reg: dict, outer, tongues=None) -> cq.Solid:
    nail = outer.intersect(zones["nail_zone"])
    if P.V2:
        nail = nail.fuse(nail_boss(tongues))
    nail = nail.cut(nail_hw["nail_holes"])
    if reg["nail_holes"] is not None:
        nail = nail.cut(reg["nail_holes"])
    return nail.clean()


def cap_envelope(skin: dict, zones: dict) -> cq.Shape:
    """The cast's outer envelope = the outer shape above the skin's edge minus the nail. Same as
    capz - nail_zone, but the tool (nail footprint minus the nail's inner offset) shares no curved surface
    with capz, which makes it about 3x faster."""
    return skin["capz"].cut(zones["fp"].cut(prof_prism(P.NAIL_T)))


def build_moulds(core, voids, skin: dict, zones: dict, env: dict, reg: dict, log=print) -> dict:
    cap_env = cap_envelope(skin, zones)
    bb = cap_env.BoundingBox()
    w = P.MOULD_WALL
    z0 = P.Z_SKIN_START - w
    blk = box(bb.xmin - w, bb.xmax + w, bb.ymin - w, bb.ymax + w, z0, bb.zmax + w)
    # handle: the core's section at the skin's lower edge, extruded down out of the block
    sl = core.intersect(box(-XB, XB, -XB, BIG, P.Z_SKIN_START, P.Z_SKIN_START + 0.05))
    faces = [
        f
        for f in sl.Faces()
        if abs(f.Center().z - P.Z_SKIN_START) < 1e-4 and abs(f.normalAt().z) > 0.99
    ]
    # outer outline only: the wire channel crosses this plane and must not leave a loose pin in the mould
    faces = [cq.Face.makeFromWires(f.outerWire()) for f in faces]
    handle = fuse(*[cq.Solid.extrudeLinear(f, Vector(0, 0, -(w + P.HANDLE_LEN))) for f in faces])
    mould = blk.cut(cap_env).cut(handle)
    ys = G.NAIL_EDGE_Y
    pad_half = mould.intersect(box(-BIG, BIG, -BIG, ys, -BIG, BIG))
    back_half = mould.intersect(box(-BIG, BIG, ys, BIG, -BIG, BIG))
    # alignment pins (pad half) / holes (back half), clamp bolts
    xc = bb.xmax + w / 2
    zl, zh, zm = z0 + 3.0, bb.zmax + w - 3.0, 0.5 * (z0 + bb.zmax + w)
    for x, z in ((-xc, zl), (xc, zh)):
        pad_half = pad_half.fuse(
            cyl((x, ys - 0.5, z), (0, 1, 0), P.MOULD_PIN_D, P.MOULD_PIN_H + 0.5)
        )
        back_half = back_half.cut(
            cyl(
                (x, ys - 0.1, z),
                (0, 1, 0),
                P.MOULD_PIN_D + 2 * P.HOLE_ALLOW / 1.5,
                P.MOULD_PIN_H + 0.4,
            )
        )
    bolts = fuse(
        *[
            cyl((x, -BIG, z), (0, 1, 0), P.MOULD_BOLT_D, 2 * BIG)
            for x, z in ((xc, zl), (-xc, zh), (xc, zm), (-xc, zm))
        ]
    )
    pad_half, back_half = pad_half.cut(bolts), back_half.cut(bolts)
    # cast 1: thicker flange (squeeze), pins that form the flange holes, fill port + vents (displacement cast)
    back_half = back_half.cut(zones["squeeze"]).fuse(reg["mould_pins"])
    ports = [(6.0, 14.5, P.POUR_D)] + [
        (sx * 6.0, z, P.VENT_D) for sx in (-1, 1) for z in (9.0, 21.0)
    ]
    back_half = back_half.cut(
        fuse(*[cyl((x, BIG, z), (0, -1, 0), d, BIG - ys + 0.5) for x, z, d in ports])
    )
    # cast 1 insert: everything inside the shell (magnet pins included) + handle
    # everything inside the shell: the slowest boolean of the moulds (the shell's outer face lies on cap_env's),
    # so done once for both inserts and cached
    inside = cached(
        "mbase", _SKIN_FUNCS + ("cap_envelope",), ["inside"], lambda: dict(inside=cap_env.cut(skin["shell"])), log
    )["inside"]
    insert = inside.cut(zones["squeeze"]).cut(reg["mould_pins"]).fuse(handle).clean()
    # cast 2 dummy core: everything inside the soft layer (core, boards, chips as solid fill) + handle
    # = cap_env - shell - soft - magnets, built from the rigid parts themselves (each trimmed to the cast's
    # height): cutting the soft layer out of `inside` meets coincident faces and returned an empty solid
    capbox = box(-XB, XB, -XB, BIG, P.Z_SKIN_START, BIG)
    rigid = [core, voids] + [env[k] for k in ("pad_board", "tip_board", "chips", "caps", "flex", "tail", "board_screw")]
    # & cap_env: the core's registration pins reach into the nail, which is not part of the cast
    dummy = fuse(*[r.intersect(capbox) for r in rigid]).intersect(cap_env).cut(reg["mould_pins"]).fuse(handle)
    s_exit = G.S_TIP_BOARD1 - 0.8
    pex = G.QB + s_exit * G.T_TIP + P.TIP_BOARD[2] * G.N_TIP
    zb = z0 - P.HANDLE_LEN - 1.0
    pour = cyl((P.DUMMY_POUR_X, pex[0], zb), (0, 0, 1), P.DUMMY_POUR_D, float(pex[1]) - zb + 0.05)
    vents = fuse(
        *[cyl((sx * 1.0, G.Y_BOARD_TOP - 0.05, 8.7), (0, 1, 0), P.VENT_D, BIG) for sx in (-1, 1)]
    )
    dummy = dummy.cut(pour).cut(vents).clean()
    back_half = back_half.cut(vents)
    out = dict(
        mould_pad_half=pad_half.clean(),
        mould_back_half=back_half.clean(),
        mould_insert_cast1=insert,
        mould_dummy_core_cast2=dummy,
        _cap_env=cap_env,
        _channels=fuse(pour, vents),
        _handle=handle,
    )
    for k, v in out.items():  # a failed boolean can return an empty or split part: stop before caching it
        if not k.startswith("_") and (len(v.Solids()) != 1 or v.Volume() < 100):
            raise RuntimeError(f"{k} is broken: {len(v.Solids())} solids, {v.Volume():.0f} mm3")
    return out


def mould_handle(core, w: float):
    """The core's section at the skin's lower edge, extruded down out of the mould block (outer outline only: the
    wire channel crosses this plane and must not leave a loose pin in the mould)."""
    sl = core.intersect(box(-XB, XB, -XB, BIG, P.Z_SKIN_START, P.Z_SKIN_START + 0.05))
    faces = [
        f
        for f in sl.Faces()
        if abs(f.Center().z - P.Z_SKIN_START) < 1e-4 and abs(f.normalAt().z) > 0.99
    ]
    faces = [cq.Face.makeFromWires(f.outerWire()) for f in faces]
    return fuse(*[cq.Solid.extrudeLinear(f, Vector(0, 0, -(w + P.HANDLE_LEN))) for f in faces])


def core_shadow(core, w: float) -> cq.Shape:
    """v2 cast A sits on the REAL core, which below the skin's lower edge is the reference phalanx (back to y 8.5,
    sides x +-6.5): wider than its section at Z_SKIN_START. The mould's bottom wall gets the union of the core's
    outlines at several heights, extruded through it (the halves part along y, so this has no undercut)."""
    zb = P.Z_SKIN_START - w - P.HANDLE_LEN
    prisms = []
    # every 0.1 mm + both sides of the skin line, each outline grown 0.1 mm: 0.2 mm steps still missed a sloped bit
    # of the reference's back (z 4.8..5); 0.1 mm of growth covers slopes up to 45 deg between slices and gives the
    # cast core a little clearance
    zs = [P.Z_SKIN_START + 0.005, P.Z_SKIN_START - 0.002, *np.arange(P.Z_SKIN_START - 0.1, P.Z_SKIN_START - w - 0.01, -0.1)]
    for z in zs:
        sl = core.intersect(box(-XB, XB, -XB, BIG, z, z + 0.01))
        for f in sl.Faces():
            if abs(f.Center().z - z) < 1e-4 and abs(f.normalAt().z) > 0.99:
                face = cq.Face.makeFromWires(f.outerWire().offset2D(0.1)[0]).translate(Vector(0, 0, P.Z_SKIN_START - z))
                prisms.append(cq.Solid.extrudeLinear(face, Vector(0, 0, zb - P.Z_SKIN_START)))
    return fuse(*prisms)


def build_moulds_v2(core, voids, skin: dict, zones: dict, env: dict, log=print) -> dict:
    """v2 moulds. Cast A (skin_soft): two outer halves round the real core with its flex, sheet and magnets; the
    cavity ends at the sheet's top (depth SHEET_DEPTH), bottom-filled from the +x side, vented at the tip. Cast B
    (skin_sleeve, replaceable): the same two-half outer mould as TT5's cast 1 plus a printed former (everything inside
    the sleeve). The cover (ground + dielectric) is laminated, not cast."""
    cap_env = cap_envelope(skin, zones)
    bb = cap_env.BoundingBox()
    w = P.MOULD_WALL
    z0 = P.Z_SKIN_START - w
    blk = box(bb.xmin - w, bb.xmax + w, bb.ymin - w, bb.ymax + w, z0, bb.zmax + w)
    handle = mould_handle(core, w)
    ys = G.NAIL_EDGE_Y
    xc = bb.xmax + w / 2
    zl, zh, zm = z0 + 3.0, bb.zmax + w - 3.0, 0.5 * (z0 + bb.zmax + w)
    bolts = fuse(
        *[
            cyl((x, -BIG, z), (0, 1, 0), P.MOULD_BOLT_D, 2 * BIG)
            for x, z in ((xc, zl), (-xc, zh), (xc, zm), (-xc, zm))
        ]
    )

    def halves(cavity, hole):
        mould = blk.cut(cavity).cut(hole)
        pad = mould.intersect(box(-BIG, BIG, -BIG, ys, -BIG, BIG))
        back = mould.intersect(box(-BIG, BIG, ys, BIG, -BIG, BIG))
        for x, z in ((-xc, zl), (xc, zh)):  # alignment pins (pad half) / holes (back half)
            pad = pad.fuse(cyl((x, ys - 0.5, z), (0, 1, 0), P.MOULD_PIN_D, P.MOULD_PIN_H + 0.5))
            back = back.cut(
                cyl((x, ys - 0.1, z), (0, 1, 0), P.MOULD_PIN_D + 2 * P.HOLE_ALLOW / 1.5, P.MOULD_PIN_H + 0.4)
            )
        return pad.cut(bolts), back.cut(bolts)

    # each mould is its own cached sub-stage: this stage is the most memory-hungry, so a run stopped part way keeps
    # what it finished
    funcs = _SKIN_FUNCS + ("cap_envelope", "flange_tool", "mould_handle", "core_shadow", "build_moulds_v2")

    def cast_b():  # the sleeve (thicker flange = squeeze; fill port + vents through the back half)
        pad, back = halves(cap_env, handle)
        back = back.cut(zones["squeeze"])
        ports = [(6.0, 14.5, P.POUR_D)] + [(sx * 6.0, z, P.VENT_D) for sx in (-1, 1) for z in (9.0, 21.0)]
        back = back.cut(fuse(*[cyl((x, BIG, z), (0, -1, 0), d, BIG - ys + 0.5) for x, z, d in ports]))
        return dict(pad=pad.clean(), back=back.clean())

    b = cached("mould_b", funcs, ["pad", "back"], cast_b, log)
    pad_half, back_half = b["pad"], b["back"]
    inside = cached(
        "mbase", _SKIN_FUNCS + ("cap_envelope",), ["inside"], lambda: dict(inside=cap_env.cut(skin["sleeve"])), log
    )["inside"]
    former = inside.cut(zones["squeeze"]).fuse(handle).clean()

    def cast_a():  # the soft layer
        capbox = box(-XB, XB, -XB, BIG, P.Z_SKIN_START, BIG)
        cap_a = outer_solid(P.SHEET_DEPTH).intersect(capbox).cut(flange_tool(zones))
        if P.LIP_DEPTH_AT_POCKET < P.SHEET_DEPTH:  # the core's lip refill beside the pocket reaches out past the
            # cavity's skin (depth 1.1 < 1.2): add that strip (overlapping by 0.1, no shared face) so the mould clears it
            band = box(-XB, XB, G.NAIL_EDGE_Y - P.FLANGE_LIP, G.NAIL_EDGE_Y, *lip_refill_z())
            strip = prof_prism(P.LIP_DEPTH_AT_POCKET).cut(prof_prism(P.SHEET_DEPTH + 0.1)).intersect(band)
            cap_a = cap_a.fuse(strip).clean()
        a_pad, a_back = halves(cap_a, core_shadow(core, w))
        py, pz = P.SOFT_POUR
        x_in = G.side_x(py, P.SHEET_DEPTH) - 1.0
        pour = cyl((BIG, py, pz), (-1, 0, 0), P.POUR_D, BIG - x_in)
        q = G.QB + (G.S_TONGUE_END + 0.6) * G.T_TIP + (G.STACK_DEPTH_TIP - 2.2) * G.N_TIP  # in the soft, past the tongue
        vents = fuse(*[cyl((x, float(q[0]), float(q[1])), (0, 0, 1), P.VENT_D, BIG) for x in P.SOFT_VENTS_X])
        channels = fuse(pour, vents)
        return dict(pad=a_pad.cut(channels).clean(), back=a_back.cut(channels).clean(), cap_a=cap_a, channels=channels)

    a = cached("mould_a", funcs, ["pad", "back", "cap_a", "channels"], cast_a, log)
    a_pad, a_back, cap_a, channels = a["pad"], a["back"], a["cap_a"], a["channels"]
    out = dict(
        mould_pad_half=pad_half.clean(),
        mould_back_half=back_half.clean(),
        mould_insert_sleeve=former,
        mould_soft_pad_half=a_pad,
        mould_soft_back_half=a_back,
        _cap_env=cap_env,
        _cap_a=cap_a,
        _channels=channels,
        _handle=handle,
    )
    for k, v in out.items():  # a failed boolean can return an empty or split part: stop before caching it
        if not k.startswith("_") and (len(v.Solids()) != 1 or v.Volume() < 100):
            raise RuntimeError(f"{k} is broken: {len(v.Solids())} solids, {v.Volume():.0f} mm3")
    return out


# --------------------------------------------------------------------------------------------------
# build everything
# --------------------------------------------------------------------------------------------------


CACHE = OUT / ".cache"


def _snapshot_sources() -> dict[str, bytes]:
    """The code and inputs as they were when this module was imported (the cache keys must describe the code
    that actually runs: inspect.getsource re-reads the file, so an edit made during a run gave new keys to
    results of the old code)."""
    import ast

    src = Path(__file__).read_text(encoding="utf-8")
    out = {
        n.name: (ast.get_source_segment(src, n) or "").encode()
        for n in ast.parse(src).body
        if isinstance(n, ast.FunctionDef)
    }
    out["params.py"] = Path(P.__file__).read_bytes()
    out["geom.py"] = Path(G.__file__).read_bytes()
    out["ref"] = Path(P.REF_DISTAL).read_bytes()
    out["version"] = P.VERSION.encode()
    return out


_SOURCES = _snapshot_sources()
_HELPERS = ("v3", "yzv", "yz_wire", "yz_poly", "ext_x", "box", "cyl", "fuse", "tip_box", "load_ref")
_CORE_FUNCS = _HELPERS + (
    "round_solid", "outer_solid", "prof_wire", "prof_prism", "back_zones", "pad_tip_cut", "corner_band",
    "neck_band", "wire_channel", "conduit_cuts", "nail_screw_solids", "reg_pin_solids", "build_core",
    "mcu_pocket", "section_face", "ring_band", "arm_cuts", "lip_refill_z", "lip_refill", "pocket_fins",
    "arm_notch_z", "notch_boxes", "corner_tool", "lip_round_tools", "pad_band",
)
_SKIN0_FUNCS = _CORE_FUNCS + ("build_envelopes", "build_sheet", "build_mcu", "build_skin_volume")
_SKIN_FUNCS = _SKIN0_FUNCS + ("build_skin", "flange_tool", "build_skin_v2")


def cached(stage: str, funcs: tuple, names: list[str], make, log=print) -> dict:
    """Run make() (returns a dict of shapes keyed by names) or load its result from out/.cache (BREP).
    The core and the skin take minutes each with the round shape, so a rerun (or a run stopped part way)
    reuses them while params.py, geom.py, the reference STEPs and the code of funcs are unchanged."""
    import hashlib

    h = hashlib.sha256()
    for f in ("params.py", "geom.py", "ref", "version"):
        h.update(_SOURCES[f])
    for name in funcs:
        h.update(_SOURCES[name])
    key = h.hexdigest()[:16]
    files = {n: CACHE / f"{stage}_{key}_{n}.brep" for n in names}
    if all(f.exists() for f in files.values()):
        log(f"  {stage} from cache ({key})")
        return {n: cq.Shape.importBrep(str(f)) for n, f in files.items()}
    res = make()
    CACHE.mkdir(parents=True, exist_ok=True)
    for old in CACHE.glob(f"{stage}_*.brep"):
        old.unlink()
    for n in names:
        res[n].exportBrep(str(files[n]))
    return res


def cached_core(dist, zones, nail, reg, log=print):
    names = ["core", "voids", "conduit", "tail_pocket"]
    names += ["mcu_pocket", "arm_grooves", "arm_notches", "boss_tongues"] if P.V2 else ["board_pilot"]
    names += [f"nail_pilot_{i + 1}" for i in range(len(nail["pilot_list"]))]

    def make():
        core, voids, tools = build_core(dist, zones, nail, reg)
        # a failed boolean on the curved surfaces can silently return pieces or nothing: stop here
        n = len(core.Solids())
        zmax = core.BoundingBox().zmax
        if n != 1 or zmax < P.Z_SKIN_START + 5 or not core.isValid():
            raise RuntimeError(f"core is broken: {n} solids, top at z {zmax:.1f}, valid {core.isValid()}")
        return dict(core=core, voids=voids, **tools)

    s = cached("core", _CORE_FUNCS, names, make, log)
    return s.pop("core"), s.pop("voids"), s


def cached_skin(core, voids, env, zones, log=print) -> dict:
    """Two cached stages (the silicone volume, then its split), so a stopped run loses at most one."""

    def volume():
        return cached("skin0", _SKIN0_FUNCS, ["skin"], lambda: dict(skin=build_skin_volume(core, voids, env, zones)), log)["skin"]

    if P.V2:
        s = cached("skin", _SKIN_FUNCS, ["sleeve", "cover", "soft"], lambda: build_skin_v2(volume(), zones, log), log)
    else:
        s = cached("skin", _SKIN_FUNCS, ["shell", "soft"], lambda: build_skin(volume(), env, zones), log)
    s["outer"] = outer_solid(0)
    s["capz"] = s["outer"].intersect(box(-XB, XB, -XB, BIG, P.Z_SKIN_START, BIG))
    return s


def build(moulds: bool = True, log=print) -> dict:
    t0 = time.time()
    dist, mid = load_ref(P.REF_DISTAL), load_ref(P.REF_MIDDLE)
    zones = back_zones()
    nail_hw = nail_screw_solids()
    reg = reg_pin_solids()
    log(f"  zones ready ({time.time() - t0:.0f} s)")
    core, voids, void_tools = cached_core(dist, zones, nail_hw, reg, log)
    log(f"  core ready ({time.time() - t0:.0f} s)")
    env = build_envelopes()
    outer = outer_solid(0)
    nail = build_nail(zones, nail_hw, reg, outer, void_tools.get("boss_tongues"))
    skin = cached_skin(core, voids, env, zones, log)
    log(f"  skin ready ({time.time() - t0:.0f} s)")
    if P.V2:
        silicone = dict(skin_sleeve=skin["sleeve"], skin_cover=skin["cover"], skin_soft=skin["soft"])
    else:
        silicone = dict(skin_shell=skin["shell"], skin_soft=skin["soft"])
    parts = dict(
        core=core,
        nail=nail,
        **silicone,
        env_pad_board=env["pad_board"],
        env_tip_board=env["tip_board"],
        env_chips=env["chips"],
        env_caps=env["caps"],
        env_flex=env["flex"],
        env_tail=env["tail"],
        env_magnets=env["magnets"],
        env_board_screw=env["board_screw"],
        env_nail_screws=fuse(*nail_hw["screws"]),
        env_brass_tube=env["tube"],
    )
    if P.V2:
        del parts["env_board_screw"]
        parts.update(env_sheet=env["sheet"], env_mcu_tab=env["mcu_tab"], env_mcu_chips=env["mcu_chips"])
    extra = dict(
        dist=dist, mid=mid, voids=voids, void_tools=void_tools, zones=zones, env=env, skin=skin, nail_hw=nail_hw, reg=reg, outer=outer
    )
    if moulds and P.V2:
        names = ["mould_pad_half", "mould_back_half", "mould_insert_sleeve", "mould_soft_pad_half"]
        names += ["mould_soft_back_half", "_cap_env", "_cap_a", "_channels", "_handle"]
        m = cached(
            "moulds", _SKIN_FUNCS + ("cap_envelope", "flange_tool", "mould_handle", "core_shadow", "build_moulds_v2"), names,
            lambda: build_moulds_v2(core, voids, skin, zones, env, log), log,
        )
    elif moulds:
        names = ["mould_pad_half", "mould_back_half", "mould_insert_cast1", "mould_dummy_core_cast2"]
        names += ["_cap_env", "_channels", "_handle"]
        m = cached(
            "moulds", _SKIN_FUNCS + ("cap_envelope", "build_moulds"), names,
            lambda: build_moulds(core, voids, skin, zones, env, reg, log), log,
        )
    if moulds:
        parts.update({k: v for k, v in m.items() if not k.startswith("_")})
        extra["moulds"] = m
        log(f"  moulds ready ({time.time() - t0:.0f} s)")
    return dict(parts=parts, extra=extra)


COLORS = {
    "core": (0.85, 0.85, 0.82),
    "nail": (0.25, 0.25, 0.28),
    "skin_shell": (0.95, 0.55, 0.45),
    "skin_soft": (1.0, 0.85, 0.6),
    "env_pad_board": (0.1, 0.5, 0.2),
    "env_tip_board": (0.1, 0.5, 0.2),
    "env_chips": (0.1, 0.1, 0.1),
    "env_caps": (0.6, 0.5, 0.3),
    "env_flex": (0.9, 0.6, 0.1),
    "env_tail": (0.9, 0.6, 0.1),
    "env_magnets": (0.7, 0.7, 0.75),
    "env_board_screw": (0.8, 0.65, 0.2),
    "env_nail_screws": (0.7, 0.7, 0.7),
    "env_brass_tube": (0.8, 0.65, 0.2),
    # v2
    "skin_sleeve": (0.95, 0.55, 0.45),
    "skin_cover": (0.45, 0.45, 0.5),
    "env_sheet": (0.85, 0.5, 0.05),
    "env_mcu_tab": (0.1, 0.5, 0.2),
    "env_mcu_chips": (0.1, 0.1, 0.1),
}
ASSEMBLY = list(COLORS)  # the assembly and the drawings use the ones a version has


def export(parts: dict) -> None:
    OUT.mkdir(exist_ok=True)
    for name, shp in parts.items():
        cq.exporters.export(cq.Workplane().add(shp), str(OUT / f"{name}.step"))
        cq.exporters.export(
            cq.Workplane().add(shp), str(OUT / f"{name}.stl"), tolerance=0.02, angularTolerance=0.15
        )
    asm = cq.Assembly(name="tendra_sensing_fingertip")
    for name in ASSEMBLY:
        if name in parts:
            asm.add(parts[name], name=name, color=cq.Color(*COLORS[name]))
    path = str(OUT / "fingertip_assembly.step")
    asm.export(path) if hasattr(asm, "export") else asm.save(path)


def section_tris(shape, axis: int, c: float) -> np.ndarray:
    """Triangles (2D) of a solid's cut face on the plane coordinate[axis] = c."""
    lo = [-BIG, -BIG, -BIG]
    hi = [BIG, BIG, BIG]
    lo[axis] = c
    cut = shape.intersect(box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    keep = [k for k in range(3) if k != axis]
    out = []
    for f in cut.Faces():
        if f.geomType() != "PLANE":
            continue
        n = f.normalAt()
        if abs(abs((n.x, n.y, n.z)[axis]) - 1) > 1e-6 or abs((f.Center().x, f.Center().y, f.Center().z)[axis] - c) > 1e-5:
            continue
        v, t = f.tessellate(0.02, 0.2)
        pts = np.array([[(p.x, p.y, p.z)[keep[0]], (p.x, p.y, p.z)[keep[1]]] for p in v])
        out += [pts[list(tri)] for tri in t]
    return np.array(out) if out else np.zeros((0, 3, 2))


def render_views(parts: dict, mid: cq.Solid) -> None:
    """PNG section drawings (x = 0, x = -3 through two pad taxels, z across the distal pad row), a 3D
    overview, the moulds, and SVG line drawings of the printed parts."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    order = [n for n in ASSEMBLY if n in parts]
    sections = [
        ("views_section_x0.png", 0, 0.0, "side section x = 0 (pad left, nail right)", (-11, 12), (-9, 30)),
        ("views_section_x-3.png", 0, -3.0, "side section x = -3 (through two pad taxels)", (-11, 12), (-9, 30)),
        ("views_section_z16.png", 2, G.taxels()[2].centre_floor[2], "cross-section through the distal pad row", (-9, 9), (-11, 11)),
    ]
    if P.V2:
        sections.append(("views_section_z11.png", 2, 11.0, "cross-section through the flex arms and the MCU pocket",
                         (-9, 9), (-11, 11)))
    for fname, axis, c, title, xl, yl in sections:
        fig, ax = plt.subplots(figsize=(6.5, 8) if axis == 0 else (7, 7), dpi=120)
        handles = []
        if axis == 0:
            for t in section_tris(mid, axis, c):
                pass
            mt = section_tris(mid, axis, c)
            if len(mt):
                ax.add_collection(PolyCollection(mt, facecolors=(0.75, 0.78, 0.88), edgecolors="none"))
                handles.append(Patch(color=(0.75, 0.78, 0.88), label="middle phalanx (ref)"))
        for n in order:
            tr = section_tris(parts[n], axis, c)
            if len(tr):
                ax.add_collection(PolyCollection(tr, facecolors=COLORS[n], edgecolors=COLORS[n], linewidths=0.2))
                handles.append(Patch(color=COLORS[n], label=n.replace("env_", "")))
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_aspect("equal")
        ax.grid(True, lw=0.3, alpha=0.5)
        ax.set_xlabel("y (mm, palm <- -> back)" if axis == 0 else "x (mm)")
        ax.set_ylabel("z (mm, toward the tip)" if axis != 2 else "y (mm)")
        ax.set_title(title, fontsize=10)
        ax.legend(handles=handles, fontsize=6, loc="lower right")
        fig.tight_layout()
        fig.savefig(OUT / fname)
        plt.close(fig)

    def tris3(shp, tol=0.05):
        v, f = shp.tessellate(tol, 0.3)
        v = np.array([[p.x, p.y, p.z] for p in v])
        return v[np.array(f)] if len(f) else np.zeros((0, 3, 3))

    def show(ax, shp, color, el, az):
        ax.add_collection3d(Poly3DCollection(tris3(shp, 0.08), facecolors=color, shade=True))
        bb = shp.BoundingBox()
        cc = np.array([(bb.xmin + bb.xmax) / 2, (bb.ymin + bb.ymax) / 2, (bb.zmin + bb.zmax) / 2])
        r = max(bb.xlen, bb.ylen, bb.zlen) / 2
        ax.set_xlim(cc[0] - r, cc[0] + r)
        ax.set_ylim(cc[1] - r, cc[1] + r)
        ax.set_zlim(cc[2] - r, cc[2] + r)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=el, azim=az)
        ax.set_axis_off()

    # overview: finished tip (skin + nail + core), core with the boards, and the nail
    fig = plt.figure(figsize=(13, 5), dpi=100)
    tip = parts[SKIN_OUTER].fuse(parts["nail"])
    for k, (title, shp, col, el, az) in enumerate(
        [
            ("finished tip (pad side)", tip, (0.95, 0.6, 0.5), 15, -120),
            ("finished tip (back / nail)", tip, (0.95, 0.6, 0.5), 25, 60),
            ("core", parts["core"], (0.8, 0.8, 0.78), 15, -120),
            ("nail", parts["nail"], (0.4, 0.4, 0.45), 35, 60),
        ]
    ):
        ax = fig.add_subplot(1, 4, k + 1, projection="3d")
        show(ax, shp, col, el, az)
        ax.set_title(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT / "views_overview.png")
    plt.close(fig)
    names = ["mould_pad_half", "mould_back_half", "mould_insert_cast1", "mould_dummy_core_cast2"]
    if P.V2:
        names = ["mould_soft_pad_half", "mould_soft_back_half", "mould_back_half", "mould_insert_sleeve"]
    if all(n in parts for n in names):
        fig = plt.figure(figsize=(14, 5), dpi=100)
        for i, n in enumerate(names):
            ax = fig.add_subplot(1, 4, i + 1, projection="3d")
            show(ax, parts[n], (0.55, 0.7, 0.9), 25, (-60 if "pad" in n else 120 if "back" in n else -120))
            ax.set_title(n.replace("mould_", ""), fontsize=9)
        fig.tight_layout()
        fig.savefig(OUT / "views_moulds.png")
        plt.close(fig)
    # SVG line drawings (CadQuery's hidden-line projection)
    for name, d in (("core", (1, 0, 0)), ("core", (0, -1, 0)), ("nail", (0, 1, 0))):
        tag = {(1, 0, 0): "side", (0, -1, 0): "pad", (0, 1, 0): "back"}[d]
        cq.exporters.export(
            cq.Workplane().add(parts[name]),
            str(OUT / f"svg_{name}_{tag}.svg"),
            opt={"projectionDir": d, "showHidden": True, "width": 500, "height": 600, "strokeWidth": 0.15},
        )


def summary(parts: dict) -> dict:
    s = G.summary()
    s["volumes_mm3"] = {k: round(v.Volume(), 2) for k, v in parts.items()}
    # exact box: the quick BoundingBox() pads by an amount that depends on how the shape was made (a cached
    # rebuild of the same TT5 read 0.14 mm wider)
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib

    bb = Bnd_Box()
    BRepBndLib.AddOptimal_s(parts[SKIN_OUTER].fuse(parts["nail"]).wrapped, bb, False, False)
    x0, y0, _z0, x1, y1, z1 = bb.Get()
    s["outer_size_mm"] = dict(width_x=round(x1 - x0, 2), thickness_y=round(y1 - y0, 2), tip_z=round(z1, 2))
    s["polarity"] = P.POLARITY
    return s


def main() -> None:
    views = "--no-views" not in sys.argv
    t0 = time.time()
    print(f"Building the sensing fingertip ({P.VERSION}) ...")
    res = build(moulds=True)
    parts = res["parts"]
    print(f"Exporting to {OUT} ...")
    export(parts)
    if views:
        render_views(parts, res["extra"]["mid"])
    s = summary(parts)
    (OUT / "summary.json").write_text(json.dumps(s, indent=2))
    print(json.dumps(s, indent=2))
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
