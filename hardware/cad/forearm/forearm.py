"""Tendra Hand forearm, servo bay (CadQuery). Run: uv run --no-project --python 3.12 --with cadquery python forearm.py

Builds the 16-servo bay (the hand; since 2026-12-13 the wrist's 2 servos drive lead screws in actuator modules at
the top of the transition, see ../wrist/) in the **bay frame** (wrist-frame axes, z = 0 at the lowest left spools). The files are
written in the **V1 world frame** (like the palm and the wrist): world = bay + TO_WORLD. It exports
STEP + STL per group to out/bay/, plus out/bay/summary.json. The fan and the wrist transition are added once the
wrist's frame (FRAME_Z_BOTTOM, opening) is final.

Printed parts (PETG or PA-CF, 0.2 mm layers):
- spine: the bar between the two servo columns; the inner tabs of every servo screw to its sides
- frame_A / frame_B: per column two idler ladders (one per side) and the front wall
- beam_A / beam_B: per column the outer tab beam (separate since 2026-12-15, so every tab screw can be reached)
- plate_bottom (air intake grille + 40 mm fan mount), transition (its floor is the "lane plate": every sheath
  passes it in its own hole)
Bought: 16 x HLS3606M, 32 x MR63ZZ idlers on 32 x 3 x 6 mm steel dowels, 94 x M2 x 8 self-tapping (64 hand servo tabs, 4 wrist servo
inner tabs, 14 plate screws, 12 side-cover screws: one screw for the whole bay since 2026-12-14, the plates and covers
were M2.5); later a 40 x 40 x 10 mm 5 V fan + 4 x M3 x 16 socket head (from the M3 kit; was M3 x 14 self-tapping).

Ventilation (2026-12-10, owner): the bay works as a chimney. Cool air comes in through the grille in the bottom
plate (under the fan mount), spreads in the 5 mm plenum under the lowest servos, rises past the cases, horns and
spools, and leaves high up: slots in the top of both side covers and both front walls, and through the lane plate
into the transition, whose sides are slotted too. No vents low on the sides, so a fan pushing in at the bottom
can't short-circuit: its air has to cross the whole bay.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cadquery as cq
import layout as LY
import numpy as np
import params as P
import parts as PT

WP = P.WP

OUT = Path(__file__).resolve().parent / "out" / "bay"

# ---------------------------------------------------------------------------------------------------------------
# geometry numbers of the structure (bay frame)
# ---------------------------------------------------------------------------------------------------------------
CLR = 0.5  # general clearance printed part <-> servo / spool
SLOT_W = P.SLOT_W  # lane slot in a ladder (its idler turns in it)
WALL_IN = (P.COL_FLEX - SLOT_W / 2 - 2.2, P.COL_FLEX - SLOT_W / 2)  # |x| of the inner ladder wall
WALL_MID = (P.COL_FLEX + SLOT_W / 2, P.COL_EXT - SLOT_W / 2)
WALL_OUT = (P.COL_EXT + SLOT_W / 2, P.COL_EXT + SLOT_W / 2 + 2.2)
DOWEL_HOLE_D = P.IDLER["d"] - 0.05  # press fit (ream to 3.0 if the dowel won't go in); through every wall of the
# ladder, so each dowel is pushed in from the outside (side cover off) through its idler
SPOOL_CUT_R = P.CUP_R + 1.0  # ladders keep this far from every spool axis (the ratchet cup turns in the middle wall)
# The inner and outer walls only face the hub plate and the tensioner flange (r FLANGE_R), so they keep closer:
# this closes the top idlers' dowel holes there (owner 2026-12-15: with SPOOL_CUT_R everywhere, 4 of them were
# open by 0.54 mm on the spool side; now 1.46 mm of wall is left; the middle wall's hole stays a C that holds it)
SPOOL_CUT_R_SIDE = P.FLANGE_R + 1.0
SLOT_Y_END = P.ROW_MAX + P.TUBE_OD / 2 + 0.3  # slots end here (outer rows + sheath)
FRONT_T = 3.0
FRONT_Y = (SLOT_Y_END, SLOT_Y_END + FRONT_T)
LADDER_Y0 = P.ROW0 - 2 * P.WRAP_R - 1.0  # inner end of the ladders
SPINE_HALF_Y = P.SHAFT_Y + P.HLS_X0 - CLR  # the cases' inner ends at +-9.79
# Servo cables (owner 2026-12-15; P.CABLE). Each grommet sits on a case's inner end at |x| GROM_X, the side away
# from the servo's spool. The cable turns from the grommet tip into a "cable slab" between the two columns (|y| <
# the spools' inner edge), runs out and down in one of two layers and leaves through a slot in the bottom plate,
# outside the fan, to the bus splitters under it.
GROM_X = (P.CASE_HALF - P.CABLE["grommet_z0"] - P.CABLE["grommet_h"], P.CASE_HALF - P.CABLE["grommet_z0"])  # 4.75..8.75
GROM_TIP_Y = P.SHAFT_Y + P.HLS_X0 - P.CABLE["grommet_out"]  # 5.79
GROM_CLR = 1.5  # grommet <-> spine core. Owner 2026-12-16 (test print): with CLR (0.5) the real grommet and
# its cable did not fit beside the core, so the core is narrower (8.5 -> 6.5 wide); servos and pads stay put
SPINE_CORE = GROM_X[0] - GROM_CLR  # 3.25: the spine's core |x| (pads reach out to the tab faces only where a tab is)
CABLE_LAYERS = (1.4, 3.7)  # |y| of the two cable layers' centres (2 mm thick; the spools' cups start at |y| 5.0)
CABLE_DOWN_X = (23.5, 30.5)  # |x| where the cables go down: levels 0-1, levels 2-3
# Out through a notch at the bottom of each side cover (owner 2026-12-15: electronics outside for now). Levels 0-1
# run out low, 2-3 above them, so no two strips in a layer cross. The notch is open at the cover's bottom edge (the
# bottom plate closes it) and wide enough for a plug (10 x 10 x 5) to pass.
CABLE_OUT_Z = (3.5, 10.0)  # height of the strips' centre above Z_BOT: levels 0-1, levels 2-3
CABLE_NOTCH = (5.5, 13.5)  # side cover notch: |y| <=, height above Z_BOT
TAB_FACE = P.CASE_HALF + P.HLS_TAB_Z[0]  # 6.75: |x| of the tab face (toward the middle) on the beams
BEAM_Y = (P.SHAFT_Y + P.HLS_X1 + CLR, SLOT_Y_END)  # outer tab beam (y range, + side)
PILOT_M2 = 1.6  # M2 self-tapping pilot
CLEAR_M2 = 2.4  # M2 clearance through the plates and covers (M2.5 until 2026-12-14)
PLATE_T = 3.0
BOT_PLATE_T = 4.0  # bottom plate: grille + fan screws + a counterbored spine screw under the fan hub
TUBE_GUIDE = 6.0  # lane plate + pad: how long each tube is guided on top (owner 2026-12-11)
SHEATH_HOLE = P.SHEATH_BORE + 0.1  # lane plate: a snug second guide for every tube (was a 2.3 clearance hole)

# Ventilation (see the module docstring). Slots are 2 mm wide: fingers, screws and most debris stay out.
VENT_W = 2.0
FAN = {
    "size": 40.0,  # 40 x 40 x 10 mm, 5 V (e.g. Noctua NF-A4x10 5V; any 4010 with 32 mm hole pitch)
    "t": 10.0,
    "hole_pitch": 32.0,
    "screw": "M3 x 16 socket head (M3 kit; was M3 x 14 self-tapping) through the fan into the bottom plate",
    "pilot": 2.5,
    "hub_r": 11.0,  # the fan's motor hub: no airflow inside this, so no grille there
    "blade_r": 19.0,
}
FAN_RINGS = (12.4, 15.8, 19.2)  # grille: concentric slot rings under the fan blades (r of the slot centre)
FAN_RING_W = 2.4  # (the fan itself guards these; 1 mm rings between them)
FAN_SPOKES = 4  # ribs across the rings (1.6 mm wide)
FAN_CABLE = (-9.0, 23.5)  # (x, y) of the fan cable hole (4 x 3 mm slot), outside the fan, into the plenum

SL = LY.slots()
LANES = LY.lane_strands()
Z_SERVO = [s["origin"][2] for s in SL]
Z_BOT = min(Z_SERVO) - P.CUP_R - 1.0  # top face of the bottom plate
Z_TOP = LY.z_free(SL)  # bottom face of the lane plate
X_SIDE = P.BAY_HALF_X  # inner face of the side covers
COVER_T = 2.0
CORNER_R = 4.0
COVER_SCREW_Z = (Z_BOT + 8.0, (Z_BOT + Z_TOP) / 2, Z_TOP - 8.0)  # the middle pair since the tip bearings

# Placing the bay under the wrist (wrist frame = bay frame + BAY_Z0 in z). The fan starts on the lane plate
# and ends under the wrist's comb; the transition reaches from the lane plate up to the wrist's interface plate.
FAN_Z0 = Z_TOP + PLATE_T
BAY_Z0 = (WP.Z_COMB - WP.COMB_T - LY.FAN_H) - FAN_Z0
Z_COMB = WP.Z_COMB - BAY_Z0  # comb top face, bay frame
Z_IF = WP.FRAME_Z_BOTTOM - BAY_Z0  # wrist interface plate underside, bay frame
TO_WORLD = cq.Vector(WP.W[0], WP.W[1], WP.W[2] + BAY_Z0)  # bay frame -> V1 world frame
FLANGE_T = 4.0
FLANGE_FLARE = 2.6  # extra half width (y) of the bundle opening at the flange underside
WINDOW_HALF_X = 22.0


def _loc(s: dict) -> cq.Location:
    """Servo frame: x = case length (ex), z = shaft (ez), y = z cross x."""
    pl = cq.Plane(origin=tuple(map(float, s["origin"])), xDir=tuple(map(float, s["ex"])), normal=tuple(map(float, s["ez"])))
    return cq.Location(pl)


def place(wp: cq.Workplane, s: dict) -> cq.Shape:
    return wp.val().moved(_loc(s))


def xcyl(r: float, x0: float, x1: float, y: float, z: float) -> cq.Workplane:
    """Cylinder along x."""
    return cq.Workplane("YZ").workplane(offset=x0).center(y, z).circle(r).extrude(x1 - x0)


def ycyl(r: float, y0: float, y1: float, x: float, z: float) -> cq.Workplane:
    return cq.Workplane("XZ").workplane(offset=-y0).center(x, z).circle(r).extrude(-(y1 - y0))


def seg_tube(p: np.ndarray, r: float) -> cq.Shape:
    """Polyline -> compound of cylinders (display only; checks use the polylines)."""
    sol = []
    for a, b in zip(p[:-1], p[1:]):
        d = b - a
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            continue
        sol.append(cq.Solid.makeCylinder(r, L, cq.Vector(*a), cq.Vector(*(d / L))))
    return cq.Compound.makeCompound(sol)


def slot_x(x0: float, x1: float, yc: float, zc: float, length: float, along: str = "z") -> cq.Workplane:
    """A rounded vent slot (VENT_W wide) cut through a wall that faces x (x0..x1); its long side along y or z."""
    wp = cq.Workplane("YZ").workplane(offset=x0).center(yc, zc)
    return wp.slot2D(length, VENT_W, 90 if along == "z" else 0).extrude(x1 - x0)


def slot_y(y0: float, y1: float, xc: float, zc: float, length: float) -> cq.Workplane:
    """A vertical rounded vent slot through a wall that faces y (y0..y1)."""
    wp = cq.Workplane("XZ").workplane(offset=-y1).center(xc, zc)
    return wp.slot2D(length, VENT_W, 90).extrude(y1 - y0)


def slot_z(z0: float, z1: float, xc: float, yc: float, length: float) -> cq.Workplane:
    """A rounded vent slot along y through a plate (z0..z1)."""
    return cq.Workplane("XY").workplane(offset=z0).center(xc, yc).slot2D(length, VENT_W, 90).extrude(z1 - z0)


# exhaust: high on the sides, front walls, lane plate and transition (see the module docstring)
VENT_Z = (Z_TOP - 40.0, Z_TOP - 6.0)  # side covers and front walls: the top ~30 % of the bay
VENT_COVER_Y = [-27.0 + 4.5 * i for i in range(13)]  # side covers: 13 slots, pitch 4.5
VENT_FRONT_X = (8.6, 12.1, 15.6)  # front walls, both halves: between the tab beam and the ladders
VENT_LANE = (7.5, 26.5)  # lane plate: |y| range of the slots at |x| = VENT_FRONT_X (over the cases)


# ---------------------------------------------------------------------------------------------------------------
# bought parts placed
# ---------------------------------------------------------------------------------------------------------------
def servos() -> dict:
    hls = PT.hls3606m()
    sp = PT.spool_parts()
    out = {"servos": [], "spools": [], "horns": []}
    for s in SL:
        out["servos"].append(place(hls, s))
        out["horns"].append(place(sp["horn"], s))
        out["horns"].append(place(sp["pins"], s))
        for k in ("hub", "tensioner", "centre_screw"):  # every servo, the wrist's too (2026-12-13)
            out["spools"].append(place(sp[k], s))
    return {k: cq.Compound.makeCompound(v) for k, v in out.items()}


def idlers_and_strands() -> dict:
    idl, dw = PT.idler(), PT.dowel()
    idlers, dowels, strands = [], [], []
    for s in SL:
        for kind, ln in s["lanes"].items():
            idlers.append(idl.val().translate(cq.Vector(*ln["idler"])))
            dowels.append(dw.val().translate(cq.Vector(*ln["idler"])))
            strands.append(seg_tube(LY.strand_polyline(ln, s["sign"]), P.STRAND_D / 2))
    return {
        "idlers": cq.Compound.makeCompound(idlers),
        "dowels": cq.Compound.makeCompound(dowels),
        "strands": cq.Compound.makeCompound(strands),
    }


def sheaths_in_bay() -> cq.Shape:
    """From each stop shoulder straight up through the lane plate."""
    sol = []
    for s in SL:
        for ln in s["lanes"].values():
            z0 = ln["z_sheath"]
            sol.append(
                cq.Solid.makeCylinder(
                    P.TUBE_OD / 2, Z_TOP + PLATE_T - z0, cq.Vector(ln["x"], ln["y"], z0)
                )
            )
    return cq.Compound.makeCompound(sol)


# ---------------------------------------------------------------------------------------------------------------
# printed parts
# ---------------------------------------------------------------------------------------------------------------
def _tab_holes(
    side_sx: int | None, col_sy: int | None, which: int
) -> list[tuple[float, float, int]]:
    """(y, z, sx) of the tab holes: which = 0 inner tab, 1 outer tab."""
    out = []
    for s in SL:
        sx = -1 if s["side"] == "L" else 1
        sy = s["sign"]
        if (col_sy is not None and sy != col_sy) or (side_sx is not None and sx != side_sx):
            continue
        y = sy * (P.SHAFT_Y + P.HLS_HOLE_X[which])
        for dz in (-P.HLS["tab_hole_y"], P.HLS["tab_hole_y"]):
            out.append((y, s["origin"][2] + dz, sx))
    return out


def spine() -> cq.Workplane:
    """The middle beam: a core (|x| <= SPINE_CORE) the whole height, and a pad out to the tab face under each
    servo's inner tab. Between the pads, beside the core, the cable grommets and the cables have room (2026-12-15;
    the spine was one 13.5 wide block before)."""
    b = PT.box(-SPINE_CORE, SPINE_CORE, -SPINE_HALF_Y, SPINE_HALF_Y, Z_BOT, Z_TOP)
    hw = P.HLS_HALF_W
    for s in SL:
        sx = -1 if s["side"] == "L" else 1
        sy, z = s["sign"], s["origin"][2]
        y0, y1 = P.SHAFT_Y + P.HLS_TAB_X[0] - 0.3, SPINE_HALF_Y
        xa, xb = sorted((sx * SPINE_CORE * 0.99, sx * TAB_FACE))
        ya, yb = sorted((sy * y0, sy * y1))
        b = b.union(PT.box(xa, xb, ya, yb, max(z - hw, Z_BOT), min(z + hw, Z_TOP)))
    for y, z, sx in _tab_holes(None, None, 0):
        x0 = sx * TAB_FACE
        b = b.cut(xcyl(PILOT_M2 / 2, min(x0, x0 - sx * 7), max(x0, x0 - sx * 7), y, z))
    for z in (Z_BOT, Z_TOP):  # plate screws, into the ends
        b = b.cut(PT.cyl(PILOT_M2 / 2, z - 10 if z == Z_TOP else z, z + 10 if z == Z_BOT else z))
    return b


def _ladder(sx: int, sy: int) -> cq.Workplane:
    """Three walls (inner, middle, outer) along z with the two lane slots between them, one stop shelf per lane
    and level, and a hole for each lane's idler dowel (through every wall: the dowel goes in from outside). Built
    for +x/+y, then mirrored."""
    y0, y1 = LADDER_Y0, SLOT_Y_END
    walls = None
    for w in (WALL_IN, WALL_MID, WALL_OUT):
        b = PT.box(w[0], w[1], y0, y1, Z_BOT, Z_TOP)
        walls = b if walls is None else walls.union(b)
    shelves = None
    holes, dowel_holes = [], []
    for s in SL:
        if (1 if s["side"] == "R" else -1) != sx or s["sign"] != sy:
            continue
        for kind, ln in s["lanes"].items():
            cx = abs(ln["x"])
            row = abs(ln["y"])
            z0 = ln["z_stop"]
            z1 = min(z0 + P.STOP_T, Z_TOP)  # the top level's shelves meet the lane plate
            sh = PT.box(
                cx - SLOT_W / 2 - 0.01,
                cx + SLOT_W / 2 + 0.01,
                row - 2 * P.WRAP_R - 0.5,
                row + 1.3,
                z0,
                z1,
            )
            shelves = sh if shelves is None else shelves.union(sh)
            holes.append(PT.cyl(P.SHEATH_BORE / 2 + 0.05, z0 + 1.5, z1 + 0.1, cx, row))
            holes.append(PT.cyl(1.1 / 2, z0 - 0.1, z0 + 1.6, cx, row))
            c = ln["idler"]
            dowel_holes.append(xcyl(DOWEL_HOLE_D / 2, WALL_IN[0] - 1, WALL_OUT[1] + 1, abs(c[1]), c[2]))
    lad = walls.union(shelves)
    for h in holes:
        lad = lad.cut(h)
    # keep clear of the spools of this side and column
    for s in SL:
        if (1 if s["side"] == "R" else -1) != sx or s["sign"] != sy:
            continue
        oy, oz = abs(s["origin"][1]), s["origin"][2]
        lad = lad.cut(xcyl(SPOOL_CUT_R, P.CASE_HALF, X_SIDE + 5, oy, oz))
        for w in (WALL_IN, WALL_OUT):  # give the side walls back down to SPOOL_CUT_R_SIDE (holes are re-cut below)
            ring = xcyl(SPOOL_CUT_R, w[0], w[1], oy, oz).cut(xcyl(SPOOL_CUT_R_SIDE, w[0] - 1, w[1] + 1, oy, oz))
            lad = lad.union(ring.intersect(walls))
    for h in dowel_holes:
        lad = lad.cut(h)
    return lad


# The outer tab beam is its own part (owner 2026-12-15): the ladders stand right outside the outer tabs, so no
# screwdriver reaches those screws once the frame is there. Build the servo block on the table (spine + 2 beams +
# 16 servos, every tab screw in the open), slide each frame on from the front, and screw the beam to the front wall
# from outside (BEAM_SCREW_Z, at x = 0, between the tab holes and > 10 mm from the plate screws in the beam's ends).
BEAM_SCREW_Z = (6.25, 43.75, 81.25)
# Guide channel for the beam (owner 2026-12-15, "a shaft so it fits easily"): two rails on the front wall's inner
# face, one each side of the beam, so the beam drops into the channel when the frame slides on and the screw holes
# line up by themselves. They start past the servo tab tips (y 37.29) and end below the front exhaust slots.
GUIDE_CLR = 0.2  # beam side -> rail, per side
GUIDE_W = 2.0  # rail width (x)
GUIDE_Y0 = 37.7  # rail free edge (y), 0.4 past the tab tips
GUIDE_Z1 = 61.3  # rail top (the exhaust slots start at VENT_Z[0] 62.8)
GUIDE_LEAD = 0.8  # chamfer on the free edges: lead-in


def tab_beam(sy: int) -> cq.Workplane:
    """The outer tab beam of one column: the outer tabs of its 8 servos screw into it (along x), the front wall
    holds it (3 x M2 x 8 from outside, along y), the bottom and lane plates screw into its ends."""
    b = PT.box(-TAB_FACE, TAB_FACE, BEAM_Y[0], BEAM_Y[1], Z_BOT, Z_TOP)
    for y, z, sx in _tab_holes(None, +1, 1):
        x0 = sx * TAB_FACE
        b = b.cut(xcyl(PILOT_M2 / 2, min(x0, x0 - sx * 7), max(x0, x0 - sx * 7), abs(y), z))
    yc = (BEAM_Y[0] + BEAM_Y[1]) / 2
    for z, d in ((Z_BOT, 1), (Z_TOP, -1)):
        b = b.cut(PT.cyl(PILOT_M2 / 2, min(z, z + 10 * d), max(z, z + 10 * d), 0.0, yc))
    for z in BEAM_SCREW_Z:
        b = b.cut(ycyl(PILOT_M2 / 2, BEAM_Y[1] - 6.0, BEAM_Y[1] + 1, 0.0, z))
    return b.mirror("XZ") if sy < 0 else b


def channel_frame(sy: int) -> cq.Workplane:
    """Both ladders + the front wall of one column (printed upright, one part); the tab beam is separate
    (tab_beam). Built at +y and mirrored for column B; each ladder is built from its own lanes (column B's
    shelves sit at the other spool side, see layout.slots)."""
    front = PT.box(-X_SIDE, X_SIDE, FRONT_Y[0], FRONT_Y[1], Z_BOT, Z_TOP)
    f = front.union(_ladder(+1, sy)).union(_ladder(-1, sy).mirror("YZ"))
    for sx in (-1, 1):  # the beam's guide channel
        xa, xb = sorted((sx * (TAB_FACE + GUIDE_CLR), sx * (TAB_FACE + GUIDE_CLR + GUIDE_W)))
        rail = PT.box(xa, xb, GUIDE_Y0, FRONT_Y[0] + 0.01, Z_BOT, GUIDE_Z1)
        f = f.union(rail.edges("|Z and <Y").chamfer(GUIDE_LEAD))
    for z in BEAM_SCREW_Z:  # the beam's screws, from outside
        f = f.cut(ycyl(CLEAR_M2 / 2, FRONT_Y[0] - 1, FRONT_Y[1] + 1, 0.0, z))
    for x, y in _plate_screws():
        if y > 0 and x != 0.0:
            for z, d in ((Z_BOT, 1), (Z_TOP, -1)):
                f = f.cut(PT.cyl(PILOT_M2 / 2, min(z, z + 10 * d), max(z, z + 10 * d), x, y))
    for sx in (-1, 1):  # side cover screws, into the front wall's ends
        for z in COVER_SCREW_Z:
            x0 = sx * X_SIDE
            f = f.cut(xcyl(PILOT_M2 / 2, min(x0, x0 - sx * 8), max(x0, x0 - sx * 8), sum(FRONT_Y) / 2, z))
        for x in VENT_FRONT_X:  # exhaust slots high in the front wall
            f = f.cut(slot_y(FRONT_Y[0] - 1, FRONT_Y[1] + 1, sx * x, sum(VENT_Z) / 2, VENT_Z[1] - VENT_Z[0]))
    return f.mirror("XZ") if sy < 0 else f


def _plate_screws():
    pts = [(0.0, 0.0)]
    for sy in (1, -1):
        pts.append((0.0, sy * (BEAM_Y[0] + BEAM_Y[1]) / 2))
        for x in (-sum(WALL_MID) / 2, sum(WALL_MID) / 2):
            pts.append((x, sy * (LADDER_Y0 + 1.5)))
    return pts


def fan_grille(z0: float, z1: float) -> cq.Workplane:
    """The air intake under the fan's blades: FAN_RINGS concentric slot rings, cut by FAN_SPOKES ribs (the cut
    volume, i.e. the open area)."""
    rings = None
    for r in FAN_RINGS:
        ring = PT.ring(r - FAN_RING_W / 2, r + FAN_RING_W / 2, z0, z1)
        rings = ring if rings is None else rings.union(ring)
    for i in range(FAN_SPOKES):
        a = 180.0 / FAN_SPOKES * i + 90.0 / FAN_SPOKES
        rib = PT.box(-FAN["blade_r"] - 2, FAN["blade_r"] + 2, -0.8, 0.8, z0 - 1, z1 + 1)
        rings = rings.cut(rib.rotate((0, 0, 0), (0, 0, 1), a))
    return rings


def plate_bottom() -> cq.Workplane:
    """Closes the bay at the elbow end. It is the air intake: a grille under a 40 mm fan's blades (fan screwed on
    underneath, blowing in; without a fan the grille is the chimney's inlet). The spine screw under the fan hub is
    counterbored so the fan sits flat. A 4 x 3 slot takes the fan cable into the bay."""
    hx, hy = X_SIDE + COVER_T, FRONT_Y[1]
    z0, z1 = Z_BOT - BOT_PLATE_T, Z_BOT
    p = PT.box(-hx, hx, -hy, hy, z0, z1).edges("|Z").fillet(CORNER_R)
    for x, y in _plate_screws():
        p = p.cut(PT.cyl(CLEAR_M2 / 2, z0 - 1, z1 + 1, x, y))
        if math.hypot(x, y) < FAN["hub_r"]:  # under the fan: pan head sunk flush
            p = p.cut(PT.cyl(4.8 / 2, z0 - 1, z0 + 2.0, x, y))
    p = p.cut(fan_grille(z0 - 1, z1 + 1))
    h = FAN["hole_pitch"] / 2
    for x in (-h, h):
        for y in (-h, h):
            p = p.cut(PT.cyl(FAN["pilot"] / 2, z0 - 1, z1 + 1, x, y))
    cx, cy = FAN_CABLE
    p = p.cut(PT.box(cx - 2.0, cx + 2.0, cy - 1.5, cy + 1.5, z0 - 1, z1 + 1).edges("|Z").fillet(1.0))
    return p


def cable_routes() -> list[dict]:
    """One route per servo cable (bay frame): the grommet tip, a turn into its layer, then a strip in the plane
    y = layer: out to the side, down, then out through the side cover's notch and 5 mm past it. Levels 0/2 in the
    inner layer, 1/3 in the outer; levels 0-1 go down at CABLE_DOWN_X[0] and out low, 2-3 at [1] and out above them,
    so no two strips in a layer cross."""
    w, t = P.CABLE["flat"]
    x_face = X_SIDE + COVER_T  # outer face of the side cover
    out = []
    for s in SL:
        g = 1 if s["side"] == "L" else -1  # grommet side in x: away from the spool
        sy, z, k = s["sign"], s["origin"][2], s["level"]
        ly = CABLE_LAYERS[k % 2]
        xd = CABLE_DOWN_X[k // 2]
        x0 = GROM_X[0] + w / 2
        zo = Z_BOT + CABLE_OUT_Z[k // 2]
        pts = [(x0, z), (x0 + 4.0, z), (xd, max(zo, Z_BOT + 8.0))]
        if zo < Z_BOT + 8.0:
            pts.append((xd, zo))
        pts.append((x_face, zo))
        length = (GROM_TIP_Y - ly) + sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        pts.append((x_face + 5.0, zo))
        pts = [(g * x, zz) for x, zz in pts]
        out.append({"name": s["name"], "g": g, "sy": sy, "z": z, "layer": ly, "pts": pts,
                    "len_to_cover_face": length, "spare_outside": P.CABLE["len"] - length})  # fmt: skip
    return out


def cables() -> cq.Shape:
    """The 16 flat cables as solids (2 mm thick strips in their layer + the turn from the grommet tip)."""
    w, t = P.CABLE["flat"]
    sol = []
    for r in cable_routes():
        ly, sy, g = r["layer"], r["sy"], r["g"]
        wire = cq.Wire.makePolygon([cq.Vector(x, 0, zz) for x, zz in r["pts"]])
        strip = cq.Workplane("XZ").add(wire).toPending().offset2D(w / 2, "arc").extrude(-t)  # XZ normal is -y
        strip = strip.translate((0, sy * ly - t / 2, 0))
        ya, yb = sorted((sy * (ly - t / 2), sy * GROM_TIP_Y))
        xa, xb = sorted((g * GROM_X[0], g * GROM_X[1]))
        turn = PT.box(xa, xb, ya, yb, r["z"] - P.CABLE["grommet_w"] / 2 + 0.5, r["z"] + P.CABLE["grommet_w"] / 2 - 0.5)
        sol.append(strip.union(turn).val())
    return cq.Compound.makeCompound(sol)


def fan() -> cq.Shape:
    """The optional 40 x 40 x 10 fan under the bottom plate (display only)."""
    a, t = FAN["size"] / 2, FAN["t"]
    z1 = Z_BOT - BOT_PLATE_T
    body = PT.box(-a, a, -a, a, z1 - t, z1).edges("|Z").fillet(3.0)
    body = body.cut(PT.cyl(FAN["blade_r"] + 0.5, z1 - t - 1, z1 + 1)).union(PT.cyl(FAN["hub_r"], z1 - t, z1))
    return body.val()


def _side_slots(sx: int) -> list[dict]:
    return [s for s in SL if (1 if s["side"] == "R" else -1) == sx]


def cover_vents(sx: int) -> cq.Workplane:
    """The exhaust slots of one side cover (top part only, so a fan at the bottom can't short-circuit), kept
    clear of the bearing bosses."""
    x0, x1 = sorted((sx * X_SIDE, sx * (X_SIDE + COVER_T)))
    v = None
    for y in VENT_COVER_Y:
        sl = slot_x(x0, x1, y, sum(VENT_Z) / 2, VENT_Z[1] - VENT_Z[0])
        v = sl if v is None else v.union(sl)
    for s in _side_slots(sx):
        v = v.cut(xcyl(P.BOSS_D / 2 + 1.0, x0 - 1, x1 + 1, s["origin"][1], s["origin"][2]))
    return v


def side_cover(sx: int) -> cq.Workplane:
    """Spool access + the spools' tip support: one screw-on cover per side (6 x M2 x 8 self-tapping into the front walls' ends).
    A boss per spool reaches in from the cover and holds an MR128ZZ that slides over the tensioner's hat when the
    cover goes on (the hats locate the cover). Take it off to turn a tensioner with a 12 mm socket."""
    x0, x1 = sorted((sx * X_SIDE, sx * (X_SIDE + COVER_T)))
    c = PT.box(x0, x1, -FRONT_Y[1], FRONT_Y[1], Z_BOT, Z_TOP).edges("|X").fillet(0.8)
    for sy in (-1, 1):
        for z in COVER_SCREW_Z:
            c = c.cut(xcyl(CLEAR_M2 / 2, x0 - 1, x1 + 1, sy * sum(FRONT_Y) / 2, z))
    c = c.cut(cover_vents(sx))
    hy, hz = CABLE_NOTCH  # the servo cables out (open at the bottom edge; the bottom plate closes it)
    notch = PT.box(x0 - 1, x1 + 1, -hy, hy, Z_BOT - 1, Z_BOT + hz).edges("|X and >Z").fillet(2.0)
    c = c.cut(notch)
    b0, b1 = P.CASE_HALF + P.BOSS_Z[0], X_SIDE + 0.01  # boss, |x|
    e0, e1 = P.CASE_HALF + P.Z["bearing"][0], P.CASE_HALF + P.Z["bearing"][1]  # bearing seat, |x|
    for s in _side_slots(sx):
        y, z = s["origin"][1], s["origin"][2]
        boss = xcyl(P.BOSS_D / 2, min(sx * b0, sx * b1), max(sx * b0, sx * b1), y, z)
        boss = boss.faces("<X" if sx > 0 else ">X").edges().chamfer(0.5)
        c = c.union(boss)
        c = c.cut(xcyl(P.BEAR_POCKET_D / 2, min(sx * (e0 - 1), sx * e1), max(sx * (e0 - 1), sx * e1), y, z))
        c = c.cut(xcyl(P.SHOULDER_HOLE_D / 2, min(sx * e1 - sx, sx * (X_SIDE + COVER_T + 1)),
                       max(sx * e1 - sx, sx * (X_SIDE + COVER_T + 1)), y, z))  # fmt: skip
    return c


def tip_bearings() -> cq.Shape:
    bb = PT.tip_bearing()
    return cq.Compound.makeCompound([place(bb, s) for s in SL])


def _rrect(hx0: float, hx1: float, y0: float, y1: float, r: float, z: float, n: int = 8) -> cq.Wire:
    """Rounded rectangle x hx0..hx1, y y0..y1 at height z as a polyline (n points per corner, so that two of them
    loft vertex to vertex)."""
    pts = []
    for cx, cy, a0 in ((hx1 - r, y1 - r, 0), (hx0 + r, y1 - r, 90), (hx0 + r, y0 + r, 180), (hx1 - r, y0 + r, 270)):
        for i in range(n):
            a = math.radians(a0 + 90 * i / (n - 1))
            pts.append(cq.Vector(cx + r * math.cos(a), cy + r * math.sin(a), z))
    return cq.Wire.makePolygon(pts, close=True)


def transition() -> cq.Workplane:
    """From the bay to the wrist's interface plate: the lane plate (floor, every sheath in its own hole), a 2.4 mm
    shell around the fan and the flange that bolts to the wrist (4 x M3 into its inserts; opening for the bundle).
    The front (-y) has a window, closed by transition_cover, to reach the screws."""
    t = WP.SHELL_T
    hb, yb = X_SIDE + COVER_T, FRONT_Y[1]
    ht, (y0t, y1t) = WP.SHELL_HALF_X, WP.SHELL_Y
    zb, zt = Z_TOP, Z_IF
    zi0, zi1 = zb + PLATE_T, zt - FLANGE_T
    out, inner = _shell_lofts(zi0, zi1)
    w = cq.Workplane().add(out).cut(cq.Workplane().add(inner))
    # exhaust: slots in the lane plate over the cases, and in both side walls of the shell
    for sx in (-1, 1):
        for x in VENT_FRONT_X:
            for sy in (-1, 1):
                w = w.cut(slot_z(zb - 1, zi0 + 1, sx * x, sy * sum(VENT_LANE) / 2, VENT_LANE[1] - VENT_LANE[0]))
        for y, z0, z1 in transition_vents():  # through the side wall only: inside, the fan sheaths stay at |x| < 29
            x0, x1 = sorted((sx * 30.0, sx * 60.0))
            w = w.cut(slot_x(x0, x1, y, (z0 + z1) / 2, z1 - z0))
    # bundle opening: the wrist's 36 x 36 at the top; wider at the flange underside, where the (62 mm, 2026-12-11)
    # fan is still spreading (tube centres to |y| 17.7 at zi1): FLANGE_FLARE more in y there, tapering to the top
    ox, oy, orr = WP.INTERFACE_OPEN
    w = w.cut(cq.Workplane().add(cq.Solid.makeLoft(
        [_rrect(-ox, ox, -oy - FLANGE_FLARE, oy + FLANGE_FLARE, orr, zi1 - 1),
         _rrect(-ox, ox, -oy, oy, orr, zt + 1)], True)))  # fmt: skip
    for x, y in WP.INTERFACE_BOLTS:
        w = w.cut(PT.cyl(3.4 / 2, zi1 - 1, zt + 1, x, y))
    for x, y in _plate_screws():
        w = w.cut(PT.cyl(CLEAR_M2 / 2, zb - 1, zi0 + 1, x, y))
    # tube guides (owner 2026-12-11): 6 mm long like the shelves. The plate is 3 mm, so a 3 mm pad stands on it over
    # each group of 4 holes; the holes through the pad follow each tube's own fan path (it bends < 0.1 mm there).
    pad_h = TUBE_GUIDE - PLATE_T
    for x in {round(ln["x"], 3) for s in SL for ln in s["lanes"].values()}:
        for sy in (-1, 1):
            y0, y1 = sorted((sy * (P.ROW0 - 2.4), sy * (P.ROW_MAX + 2.0)))
            w = w.union(PT.box(x - 2.4, x + 2.4, y0, y1, zi0 - 0.01, zi0 + pad_h))
    for s in SL:
        for ln in s["lanes"].values():
            # straight up to the plate top exactly, where the chords start (np.interp clamps zs[0] to the path's
            # start, zi0): ending 0.01 higher left a crescent that meshed to the origin in the STL (2026-12-14)
            w = w.cut(PT.cyl(SHEATH_HOLE / 2, zb - 1, zi0, ln["x"], ln["y"]))
    zp = zi0 + pad_h
    for pth in LY.fan_routes(SL, FAN_Z0, n=401).values():
        # two chords through the pad (the tube bends R 20 right above the plate since 2026-12-11: one chord would
        # leave it 0.08 off; two keep it within 0.02 of the snug hole's centre line)
        zs = (pth[0][2] - 1.0, zi0 + pad_h / 2, zp + 0.5)
        pts = [np.array([np.interp(z, pth[:, 2], pth[:, i]) for i in range(3)]) for z in zs]
        pts[0][:2] = pth[0][:2]  # vertical in the plate
        for a, b in zip(pts[:-1], pts[1:]):
            d = b - a
            w = w.cut(cq.Workplane().add(
                cq.Solid.makeCylinder(SHEATH_HOLE / 2, float(np.linalg.norm(d)), cq.Vector(*a), cq.Vector(*(d / np.linalg.norm(d))))))  # fmt: skip
    w = w.cut(_window(0.0))
    # the wrist's two actuator modules (2026-12-13): they stand on the lane plate in the shell's sides and their
    # outer walls close it there; the servos' inner tabs screw to a post on the plate between them
    x0, x1, y0, y1, _, z1 = WP.MODULE_CUT
    for sx in (-1, 1):
        w = w.cut(PT.box(*sorted((sx * x0, sx * x1)), y0, y1, zi0, z1 - BAY_Z0))
    w = w.union(tab_post())
    w = w.cut(plug_rebates())
    w = w.union(plug_bosses())
    for x, y, z in plug_screws():  # M2 x 8 self-tapping, from outside through the side plug's lip
        x0, x1 = sorted((x * (shell_hx(z) - WP.SHELL_T - PLUG_BOSS_L + 0.6), x * (shell_hx(z) + 1.0)))
        w = w.cut(xcyl(PILOT_M2 / 2, x0, x1, y, z))
    return w


# Side plugs of the rigid wrist spacer (../wrist/rigid_spacer.py; owner 2026-12-14): beside each module opening the
# shell has a PLUG_REBATE_D deep rebate in its outer face; the plug's lip lies in it, flush with the shell (one smooth
# surface), and is screwed into bosses inside the shell, 4 x M2 x 8 per plug, in the bands below and above the side
# vent slots (the lip has the same slots).
PLUG_REBATE_D = 1.2  # rebate depth = lip thickness (half the 2.4 shell)
PLUG_REBATE_Y = (15.0, 20.0)  # |y| of the rebate: from the opening edge to just before the shell's corner round
PLUG_SCREW_Y = 17.5
PLUG_BOSS_R = 2.2
PLUG_BOSS_L = 5.5  # boss length inward from the shell's inner face


def shell_envelope(inset: float = 0.0) -> cq.Solid:
    """The shell's outer envelope (a solid), inset by `inset` all round: the smooth loft of shell_sections."""
    return cq.Solid.makeLoft(
        [_rrect(-hx + inset, hx - inset, -hy + inset, hy - inset, CORNER_R - inset, z) for z, hx, hy in shell_sections()],
        False,
    )


def plug_rebates() -> cq.Workplane:
    """The outer PLUG_REBATE_D of the shell beside both module openings, lane plate top to the shell top."""
    skin = cq.Workplane().add(shell_envelope()).cut(cq.Workplane().add(shell_envelope(PLUG_REBATE_D)))
    w = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            y0, y1 = sorted((sy * PLUG_REBATE_Y[0], sy * PLUG_REBATE_Y[1]))
            x0, x1 = sorted((sx * 25.0, sx * 50.0))
            b = PT.box(x0, x1, y0, y1, Z_TOP + PLATE_T, Z_IF + 1.0)
            w = b if w is None else w.union(b)
    return skin.intersect(w)


def shell_hx(z: float) -> float:
    """Half x of the shell's outer face at z (bay frame): the straight side taper of shell_sections."""
    hb, ht = X_SIDE + COVER_T, WP.SHELL_HALF_X
    return hb + (ht - hb) * (z - Z_TOP) / (Z_IF - Z_TOP)


def plug_screws() -> list[tuple[int, float, float]]:
    """(side sign x, y, z) of the plug screws (bay frame): one low (just above the lane plate) and one high (just
    under the flange) on each side of each opening, clear of the side vents."""
    zi0, zi1 = Z_TOP + PLATE_T, Z_IF - FLANGE_T
    return [(sx, sy * PLUG_SCREW_Y, z) for sx in (-1, 1) for sy in (-1, 1) for z in (zi0 + PLUG_BOSS_R - 0.3, zi1 - 4.0)]  # low: 0.3 into the plate (tangent breaks the B-rep)


def plug_bosses() -> cq.Workplane:
    w = None
    for sx, y, z in plug_screws():
        xi = shell_hx(z) - WP.SHELL_T  # inner face
        x0, x1 = sorted((sx * (xi - PLUG_BOSS_L), sx * (xi + 0.5)))
        b = xcyl(PLUG_BOSS_R, x0, x1, y, z)
        w = b if w is None else w.union(b)
    return w


def tab_post() -> cq.Workplane:
    """Post on the lane plate under the wrist servos' inner tabs (x +-WP inner hole, 2 x M2 self-tapping each)."""
    zi0 = Z_TOP + PLATE_T
    zt = WP.SERVO_TOP_Z + WP.HLS_TAB_Z[0] - BAY_Z0  # tab underside, bay frame
    hx = WP.SCREW_XY[0] - P.HLS_HOLE_X[1]  # 5.71: the inner tab hole's |x|
    post = PT.box(-hx - 2.3, hx + 2.3, -5.5, 5.5, zi0 - 0.01, zt)
    for sx in (-1, 1):
        for y in (-P.HLS["tab_hole_y"], P.HLS["tab_hole_y"]):
            post = post.cut(PT.cyl(PILOT_M2 / 2, zt - 8, zt + 0.1, sx * hx, y))
    return post


# side vents of the transition: 3 slots on each side of each module opening (owner 2026-12-14: more spacing, one
# more; the old 11 at pitch 4.5 lay mostly in the opening). Pitch 5.5; each slot ends TRANSITION_VENT_MARGIN before
# the shell's corner round, so the outer ones are shorter (the shell narrows in y toward the top).
TRANSITION_VENT_Y = (17.5, 23.0, 28.5)  # |y|
TRANSITION_VENT_Z = (Z_TOP + PLATE_T + 5.0, Z_IF - FLANGE_T - 8.0)  # the longest slot's ends
TRANSITION_VENT_MARGIN = 1.5


def transition_vents() -> list[tuple[float, float, float]]:
    """(y, z0, z1) of every side vent slot (bay frame; both side walls use the same list)."""
    s = shell_sections()
    zz = np.linspace(*TRANSITION_VENT_Z, 2001)
    flat = np.interp(zz, s[:, 0], s[:, 2]) - CORNER_R - TRANSITION_VENT_MARGIN - VENT_W / 2
    out = []
    for y in TRANSITION_VENT_Y:
        z1 = float(zz[flat >= y].max())
        out += [(sy * y, TRANSITION_VENT_Z[0], round(z1, 2)) for sy in (-1, 1)]
    return out


def side_lips(z0: float, z1: float, y_in: float) -> cq.Shape:
    """The +x side's two lips (bay frame) of a part that closes a module opening (rigid spacer's side plug, the
    wrist's actuator module): PLUG_REBATE_D thick, flush with the shell's outer face, from |y| y_in (inside the
    opening, to fuse with the part's wall) to the rebate's end, z0..z1; the side vents and the screw holes cut."""
    g = 0.3
    env = shell_envelope()
    skin = env.cut(shell_envelope(PLUG_REBATE_D))
    y1 = PLUG_REBATE_Y[1] - g
    lips = PT.box(25.0, 60.0, y_in, y1, z0, z1).union(PT.box(25.0, 60.0, -y1, -y_in, z0, z1)).val().intersect(skin)
    for y, v0, v1 in transition_vents():
        if abs(y) < y1 + VENT_W:
            lips = lips.cut(slot_x(25.0, 60.0, y, (v0 + v1) / 2, v1 - v0).val())
    for sx, y, z in plug_screws():
        if sx > 0:
            lips = lips.cut(xcyl(CLEAR_M2 / 2, 25.0, 60.0, y, z).val())
    return lips


def _window(grow: float) -> cq.Workplane:
    wx, z0, z1 = WINDOW_HALF_X + grow, Z_TOP + PLATE_T + 2 - grow, Z_IF - FLANGE_T - 2 + grow
    return PT.box(-wx, wx, -60, -20, z0, z1)


def transition_cover() -> cq.Workplane:
    """The piece of the shell in the window, 0.2 smaller all round. Its fixing (a lip at the bottom, 2 screws at
    the top) is not modelled yet."""
    sh = transition_shell_solid()
    piece = sh.intersect(_window(-0.2))
    return piece


def transition_shell_solid() -> cq.Workplane:
    out, inner = _shell_lofts(Z_TOP, Z_IF)
    return cq.Workplane().add(out).cut(cq.Workplane().add(inner))


SHELL_MARGIN = 0.5  # sheath surface -> shell inner face


SHELL_BEND_R = 40.0  # radius of the one bend between the straight lower wall and the taper


def _bend_y(z: np.ndarray, zb: float, zt: float, y0: float, y1: float, z1: float, r: float) -> np.ndarray:
    """Half y of a wall that rises straight (y0) to z1, then tapers in a straight line to (zt, y1); the corner at z1
    is rounded with a tangent arc of radius r (it lies inside the corner)."""
    m = (y1 - y0) / (zt - z1)
    th = math.atan(-m)
    lt = r * math.tan(th / 2)
    za, zb_ = z1 - lt, z1 + lt * math.cos(th)
    y = np.where(z <= z1, y0, y0 + m * (z - z1))
    arc = (z > za) & (z < zb_)
    y[arc] = (y0 - r) + np.sqrt(r**2 - (z[arc] - za) ** 2)
    return y


def shell_sections(n: int = 27) -> np.ndarray:
    """(z, half x, half y) of the transition shell's OUTER face at n heights from the lane plate to the wrist
    interface. A clean profile (owner 2026-12-14; was 11 sections fitted to the tubes, which looked lumpy): the front
    and back walls rise straight from the bay, bend once (radius SHELL_BEND_R) and taper in one straight line to the
    wrist; the bend height is the lowest that still keeps every tube SHELL_MARGIN from the inner face. The sides
    taper in one straight line (they have room)."""
    t = WP.SHELL_T
    hb, yb = X_SIDE + COVER_T, FRONT_Y[1]
    ht, yt = WP.SHELL_HALF_X, WP.SHELL_Y[1]
    zb, zt = Z_TOP, Z_IF
    zc = np.linspace(zb, zt - FLANGE_T, 400)
    need = np.zeros((len(zc), 2))
    for pth in LY.fan_routes(SL, FAN_Z0, n=401).values():
        zz = np.maximum(zc, pth[0, 2])
        need = np.maximum(need, np.c_[np.abs(np.interp(zz, pth[:, 2], pth[:, 0])), np.abs(np.interp(zz, pth[:, 2], pth[:, 1]))])
    need += P.TUBE_OD / 2 + t + SHELL_MARGIN
    hx = hb + (ht - hb) * (zc - zb) / (zt - zb)
    assert (hx >= need[:, 0]).all(), "shell: the straight side taper cuts a tube"
    for z1 in np.arange(zb + 2.0, zt - 10.0, 0.1):
        if (_bend_y(zc, zb, zt, yb, yt, z1, SHELL_BEND_R) >= need[:, 1]).all():
            break
    else:
        raise ValueError("shell: no bend height covers the tubes")
    zs = np.linspace(zb, zt, n)
    return np.c_[zs, hb + (ht - hb) * (zs - zb) / (zt - zb), _bend_y(zs, zb, zt, yb, yt, z1, SHELL_BEND_R)]


def _shell_lofts(zi0: float, zi1: float):
    """Outer loft over the whole shell, inner loft (inset by the wall) from zi0 to zi1: smooth lofts through the
    shell_sections profile."""
    t = WP.SHELL_T
    sec = shell_sections()
    out = cq.Solid.makeLoft([_rrect(-hx, hx, -hy, hy, CORNER_R, z) for z, hx, hy in sec], False)
    zs = [zi0] + [z for z in sec[:, 0] if zi0 + 0.5 < z < zi1 - 0.5] + [zi1]
    inner = cq.Solid.makeLoft(
        [_rrect(-np.interp(z, sec[:, 0], sec[:, 1]) + t, np.interp(z, sec[:, 0], sec[:, 1]) - t,
                -np.interp(z, sec[:, 0], sec[:, 2]) + t, np.interp(z, sec[:, 0], sec[:, 2]) - t, CORNER_R - t, z)
         for z in zs], False)  # fmt: skip
    return out, inner


def fan_sheaths() -> cq.Shape:
    """Lane plate -> comb: the shared S-profile (layout.fan_routes), then straight through the comb."""
    sol = []
    for sn, p in LY.fan_routes(SL, FAN_Z0).items():
        top = np.array([[p[-1][0], p[-1][1], Z_COMB]])
        sol.append(seg_tube(np.vstack([p, top]), P.TUBE_OD / 2))
    return cq.Compound.makeCompound(sol)


def ventilation(printed: dict) -> dict:
    """Open areas (mm^2) of the intake and the exhausts, measured on the parts (plate cut volume / thickness)."""
    z0 = Z_BOT - BOT_PLATE_T
    inlet = sum(v.Volume() for v in fan_grille(z0, Z_BOT).solids().vals()) / BOT_PLATE_T
    slot = VENT_W * (VENT_Z[1] - VENT_Z[0] - VENT_W) + math.pi * VENT_W**2 / 4
    tslots = sum(VENT_W * (z1 - z0 - VENT_W) + math.pi * VENT_W**2 / 4 for _, z0, z1 in transition_vents())
    lslot = VENT_W * (VENT_LANE[1] - VENT_LANE[0] - VENT_W) + math.pi * VENT_W**2 / 4
    out = {
        "inlet_grille_mm2": round(inlet),
        "exhaust_side_covers_mm2": round(sum(v.Volume() for sx in (-1, 1) for v in cover_vents(sx).solids().vals()) / COVER_T),
        "exhaust_front_walls_mm2": round(4 * len(VENT_FRONT_X) * slot),
        "lane_plate_mm2": round(4 * len(VENT_FRONT_X) * lslot),
        "exhaust_transition_mm2": round(2 * tslots),
        "chimney_height_mm": round(TRANSITION_VENT_Z[1] - (Z_BOT - BOT_PLATE_T), 1),
        "fan": f"{FAN['size']:g} x {FAN['size']:g} x {FAN['t']:g} mm, {FAN['screw']}",
    }
    return out


# ---------------------------------------------------------------------------------------------------------------
def build() -> dict:
    g = {}
    g.update(servos())
    g.update(idlers_and_strands())
    g["fan"] = fan()
    g["tip_bearings"] = tip_bearings()
    g["sheaths"] = sheaths_in_bay()
    printed = {
        "spine": spine(),
        "frame_A": channel_frame(+1),
        "frame_B": channel_frame(-1),
        "beam_A": tab_beam(+1),
        "beam_B": tab_beam(-1),
        "plate_bottom": plate_bottom(),
        "transition": transition(),
        "transition_cover": transition_cover(),
        "cover_L": side_cover(-1),
        "cover_R": side_cover(+1),
    }
    g["fan_sheaths"] = fan_sheaths()
    g["cables"] = cables()
    return g, printed


if __name__ == "__main__":
    import sys

    OUT.mkdir(parents=True, exist_ok=True)
    g, printed = build()
    info = {}
    for name, wp in printed.items():
        v = wp.val()
        info[name] = {
            "valid": v.isValid(),
            "solids": len(wp.solids().vals()),
            "vol_cm3": round(v.Volume() / 1000, 1),
        }
        ww = wp.translate(TO_WORLD)
        cq.exporters.export(ww, str(OUT / f"{name}.step"))
        cq.exporters.export(ww, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)
    for name, shp in g.items():
        cq.exporters.export(
            cq.Workplane().add(shp.translate(TO_WORLD)), str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2
        )
    asm = cq.Assembly(name="forearm_bay", loc=cq.Location(TO_WORLD))
    for name, wp in printed.items():
        asm.add(wp, name=name)
    for name, shp in g.items():
        asm.add(cq.Workplane().add(shp), name=name)
    asm.save(str(OUT / "forearm_bay.step"))
    summary = {
        "printed": info,
        "bay_frame": {"z_bottom": round(Z_BOT - BOT_PLATE_T, 2), "z_top": round(Z_TOP + PLATE_T, 2)},
        "wrist_frame": {
            "BAY_Z0": round(BAY_Z0, 2),
            "forearm_bottom_z": round(Z_BOT - BOT_PLATE_T + BAY_Z0, 2),
            "lane_plate_top_z": round(FAN_Z0 + BAY_Z0, 2),
            "interface_z": WP.FRAME_Z_BOTTOM,
            "comb_z": WP.Z_COMB,
        },
        "section_mm": [round(2 * (X_SIDE + 2.0), 1), round(2 * FRONT_Y[1], 1)],
        "layout": {k: round(v, 2) for k, v in LY.check(SL).items()},
        "cables_spare_outside": {r["name"]: round(r["spare_outside"], 1) for r in cable_routes()},
        "ventilation": ventilation(printed),
        "assignment": LY.ASSIGNMENT,
        "params": P.summary(),
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary["printed"], indent=1), summary["bay_frame"], summary["section_mm"])
    sys.exit(0 if all(v["valid"] and v["solids"] == 1 for v in info.values()) else 1)
