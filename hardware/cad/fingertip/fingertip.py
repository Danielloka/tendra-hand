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

Run (about 2-4 min):
    uv run --no-project --with cadquery --with numpy --with matplotlib python \
        hardware/cad/fingertip/fingertip.py [--no-views]
Outputs: hardware/cad/fingertip/out/ (*.step, *.stl, fingertip_assembly.step, views_*.png, summary.json)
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

OUT = HERE / "out"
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
    pins, nail_holes, mould_pins = [], [], []
    for base, n in G.reg_pins():
        pins.append(cyl(base - 0.3 * n, n, P.REG_PIN_D, 0.3 + P.FLANGE_T + P.REG_PIN_INTO_NAIL))
        nail_holes.append(
            cyl(base, n, P.REG_PIN_D + P.HOLE_ALLOW, P.FLANGE_T + P.REG_PIN_INTO_NAIL + 0.1)
        )
        # the outer mould forms the flange holes with pins that reach down to the core surface
        mould_pins.append(cyl(base, n, P.REG_PIN_D, P.FLANGE_T + P.FLANGE_SQUEEZE + 0.5))
    return dict(pins=fuse(*pins), nail_holes=fuse(*nail_holes), mould_pins=fuse(*mould_pins))


def build_core(dist: cq.Solid, zones: dict, nail: dict, reg: dict):
    low = dist.intersect(box(-XB, XB, -XB, XB, -XB, P.Z_KEEP))
    z_grow = 8.0  # above this the core fills the whole inner offset (grows the top / back under the nail)
    hi0 = dist.intersect(box(-XB, XB, -XB, XB, P.Z_KEEP, z_grow))
    env = outer_solid(P.SHELL_T)
    grow = env.intersect(box(-XB, XB, -XB, BIG, z_grow, BIG))
    # = (distal + grow) & env, written so that no boolean meets two coincident curved surfaces (that one
    # returned an empty solid with the round, lofted shape): the two pieces only touch on the plane z_grow
    hi = hi0.intersect(env).fuse(grow)
    core = low.fuse(hi)
    # .copy(): OpenCascade's clean() further down can change sub-shapes shared with the tools in place,
    # which silently broke the flange zone used later for the skin
    core = core.cut(zones["nail_zone"].copy()).cut(zones["flange_zone"].copy())
    if "lip_zone" in zones:
        core = core.cut(zones["lip_zone"].copy())
    core = core.cut(pad_tip_cut()).fuse(neck_band()).clean()
    sc = P.BOARD_SCREW
    board_pilot = cyl(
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
        board_pilot=board_pilot,
    )
    tools.update({f"nail_pilot_{i + 1}": p for i, p in enumerate(nail["pilot_list"])})
    voids = fuse(*tools.values())
    if P.FILL_TENDON_SLOT:  # unused V1 flexor slot around the axis on the tube side (see params)
        sx = P.TUBE_SIDE
        fill = cyl((sx * 0.2, 0, 0), (sx, 0, 0), 2 * P.TENDON_FILL_R, P.STUB_X[0] - 0.2)
        core = core.fuse(fill).clean()
    core = core.cut(voids)
    core = core.fuse(reg["pins"].copy()).clean()
    # holes inside the core / boards: the skin must not fill them (only the part behind the pad floor)
    board_hole = cyl((0, G.Y_BOARD_TOP - 0.01, P.PAD_GRID_Z), (0, 1, 0), sc["board_hole"], P.PAD_BOARD[2] + 0.02)
    voids = fuse(voids.intersect(box(-XB, XB, G.Y_FLOOR, BIG, -XB, BIG)), board_hole)
    return core, voids, tools


# --------------------------------------------------------------------------------------------------
# electronics, magnets, hardware envelopes
# --------------------------------------------------------------------------------------------------


def build_envelopes() -> dict:
    bx, bz, bt = P.PAD_BOARD
    sc = P.BOARD_SCREW
    pad_board = box(-bx / 2, bx / 2, G.Y_BOARD_TOP, G.Y_FLOOR, P.PAD_BOARD_Z0, G.PAD_BOARD_Z1).cut(
        cyl((0, G.Y_BOARD_TOP - 1, P.PAD_GRID_Z), (0, 1, 0), sc["board_hole"], 3)
    )
    tw, tl, tt = P.TIP_BOARD
    tip_board = tip_box(-tw / 2, tw / 2, G.S_TIP_BOARD0, G.S_TIP_BOARD1, 0, tt)
    chips, magnets, bosses, marks = [], [], [], []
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
        magnets.append(cyl(t.mag_in, t.normal, P.MAG_D, P.MAG_T))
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
    board_screw = fuse(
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
    return dict(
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
    for k in ("pad_board", "tip_board", "chips", "caps", "flex", "tail", "board_screw", "magnets"):
        skin = skin.cut(env[k])
    return skin.clean()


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


def build_nail(zones: dict, nail_hw: dict, reg: dict, outer) -> cq.Solid:
    return (
        outer.intersect(zones["nail_zone"])
        .cut(nail_hw["nail_holes"])
        .cut(reg["nail_holes"])
        .clean()
    )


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
    return out


_SOURCES = _snapshot_sources()
_HELPERS = ("v3", "yzv", "yz_wire", "yz_poly", "ext_x", "box", "cyl", "fuse", "tip_box", "load_ref")
_CORE_FUNCS = _HELPERS + (
    "round_solid", "outer_solid", "prof_wire", "prof_prism", "back_zones", "pad_tip_cut", "corner_band",
    "neck_band", "wire_channel", "conduit_cuts", "nail_screw_solids", "reg_pin_solids", "build_core",
)
_SKIN0_FUNCS = _CORE_FUNCS + ("build_envelopes", "build_skin_volume")
_SKIN_FUNCS = _SKIN0_FUNCS + ("build_skin",)


def cached(stage: str, funcs: tuple, names: list[str], make, log=print) -> dict:
    """Run make() (returns a dict of shapes keyed by names) or load its result from out/.cache (BREP).
    The core and the skin take minutes each with the round shape, so a rerun (or a run stopped part way)
    reuses them while params.py, geom.py, the reference STEPs and the code of funcs are unchanged."""
    import hashlib

    h = hashlib.sha256()
    for f in ("params.py", "geom.py", "ref"):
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
    names = ["core", "voids", "conduit", "tail_pocket", "board_pilot"]
    names += [f"nail_pilot_{i + 1}" for i in range(len(nail["pilot_list"]))]

    def make():
        core, voids, tools = build_core(dist, zones, nail, reg)
        # a failed boolean on the curved surfaces can silently return pieces or nothing: stop here
        n = len(core.Solids())
        zmax = core.BoundingBox().zmax
        if n != 1 or zmax < P.Z_SKIN_START + 5:
            raise RuntimeError(f"core is broken: {n} solids, top at z {zmax:.1f}")
        return dict(core=core, voids=voids, **tools)

    s = cached("core", _CORE_FUNCS, names, make, log)
    return s.pop("core"), s.pop("voids"), s


def cached_skin(core, voids, env, zones, log=print) -> dict:
    """Two cached stages (the silicone volume, then its split), so a stopped run loses at most one."""

    def volume():
        return cached("skin0", _SKIN0_FUNCS, ["skin"], lambda: dict(skin=build_skin_volume(core, voids, env, zones)), log)["skin"]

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
    nail = build_nail(zones, nail_hw, reg, outer)
    skin = cached_skin(core, voids, env, zones, log)
    log(f"  skin ready ({time.time() - t0:.0f} s)")
    parts = dict(
        core=core,
        nail=nail,
        skin_shell=skin["shell"],
        skin_soft=skin["soft"],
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
    extra = dict(
        dist=dist, mid=mid, voids=voids, void_tools=void_tools, zones=zones, env=env, skin=skin, nail_hw=nail_hw, reg=reg, outer=outer
    )
    if moulds:
        names = ["mould_pad_half", "mould_back_half", "mould_insert_cast1", "mould_dummy_core_cast2"]
        names += ["_cap_env", "_channels", "_handle"]
        m = cached(
            "moulds", _SKIN_FUNCS + ("cap_envelope", "build_moulds"), names,
            lambda: build_moulds(core, voids, skin, zones, env, reg, log), log,
        )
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
}
ASSEMBLY = list(COLORS)


def export(parts: dict) -> None:
    OUT.mkdir(exist_ok=True)
    for name, shp in parts.items():
        cq.exporters.export(cq.Workplane().add(shp), str(OUT / f"{name}.step"))
        cq.exporters.export(
            cq.Workplane().add(shp), str(OUT / f"{name}.stl"), tolerance=0.02, angularTolerance=0.15
        )
    asm = cq.Assembly(name="tendra_sensing_fingertip")
    for name in ASSEMBLY:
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

    order = [n for n in ASSEMBLY]
    sections = [
        ("views_section_x0.png", 0, 0.0, "side section x = 0 (pad left, nail right)", (-11, 12), (-9, 30)),
        ("views_section_x-3.png", 0, -3.0, "side section x = -3 (through two pad taxels)", (-11, 12), (-9, 30)),
        ("views_section_z16.png", 2, G.taxels()[2].centre_floor[2], "cross-section through the distal pad row", (-9, 9), (-11, 11)),
    ]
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
    tip = parts["skin_shell"].fuse(parts["nail"])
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
    bb = parts["skin_shell"].fuse(parts["nail"]).BoundingBox()
    s["outer_size_mm"] = dict(
        width_x=round(bb.xlen, 2), thickness_y=round(bb.ylen, 2), tip_z=round(bb.zmax, 2)
    )
    s["polarity"] = P.POLARITY
    return s


def main() -> None:
    views = "--no-views" not in sys.argv
    t0 = time.time()
    print("Building the sensing fingertip ...")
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
