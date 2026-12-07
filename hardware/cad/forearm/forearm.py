"""Tendra Hand forearm, servo bay (CadQuery). Run: uv run --no-project --python 3.12 --with cadquery python forearm.py

Builds the 16-servo bay in the **bay frame** (wrist-frame axes, z = 0 at the lowest left spools). The files are
written in the **V1 world frame** (like the palm and the wrist): world = bay + TO_WORLD. It exports
STEP + STL per group to out/bay/, plus out/bay/summary.json. The fan and the wrist transition are added once the
wrist's frame (FRAME_Z_BOTTOM, opening) is final.

Printed parts (PETG or PA-CF, 0.2 mm layers):
- spine: the bar between the two servo columns; the inner tabs of every servo screw to its sides
- frame_A / frame_B: per column the outer tab beam, two idler ladders (one per side) and the front wall
- plate_bottom, plate_top (the "lane plate": every sheath passes it in its own hole)
Bought: 16 x HLS3606M, 32 x MR63ZZ, 32 x 3 x 6 steel dowel, 64 x M2 x 8 self-tapping, M2.5 x 10 self-tapping.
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
SLOT_W = P.IDLER["B"] + 2 * 0.3  # idler slot in a ladder
WALL_IN = (P.COL_FLEX - SLOT_W / 2 - 2.0, P.COL_FLEX - SLOT_W / 2)  # |x| of the inner ladder wall
WALL_MID = (P.COL_FLEX + SLOT_W / 2, P.COL_EXT - SLOT_W / 2)
WALL_OUT = (P.COL_EXT + SLOT_W / 2, P.COL_EXT + 3.0 + 0.55)  # holds the 6 mm dowel of the ext lane
DOWEL_L = 6.0
SPOOL_CUT_R = P.CUP_R + 1.0  # ladders keep this far from every spool axis
SLOT_Y_END = P.ROW_MAX + P.TUBE_OD / 2 + 0.3  # slots end here (outer rows + sheath)
FRONT_T = 3.0
FRONT_Y = (SLOT_Y_END, SLOT_Y_END + FRONT_T)
LADDER_Y0 = P.ROW0 - 2 * P.IDLER_R - 1.0  # inner end of the ladders
SPINE_HALF_Y = P.SHAFT_Y + P.HLS_X0 - CLR  # the cases' inner ends at +-5.79
TAB_FACE = P.CASE_HALF + P.HLS_TAB_Z[0]  # 6.75: |x| of the tab face (toward the middle) on the beams
BEAM_Y = (P.SHAFT_Y + P.HLS_X1 + CLR, SLOT_Y_END)  # outer tab beam (y range, + side)
PILOT_M2 = 1.6  # M2 self-tapping pilot
PILOT_M25 = 2.1
PLATE_T = 3.0
SHEATH_HOLE = P.TUBE_OD + 0.3

SL = LY.slots()
LANES = LY.lane_strands()
Z_SERVO = [s["origin"][2] for s in SL]
Z_BOT = min(Z_SERVO) - P.CUP_R - 1.0  # top face of the bottom plate
Z_TOP = LY.z_free(SL)  # bottom face of the lane plate
X_SIDE = P.BAY_HALF_X  # inner face of the side covers
COVER_T = 2.0
CORNER_R = 4.0
COVER_SCREW_Z = (Z_BOT + 8.0, Z_TOP - 8.0)

# Placing the bay under the wrist (wrist frame = bay frame + BAY_Z0 in z). The fan starts on the lane plate
# and ends under the wrist's comb; the transition reaches from the lane plate up to the wrist's interface plate.
FAN_Z0 = Z_TOP + PLATE_T
BAY_Z0 = (WP.Z_COMB - WP.COMB_T - LY.FAN_H) - FAN_Z0
Z_COMB = WP.Z_COMB - BAY_Z0  # comb top face, bay frame
Z_IF = WP.FRAME_Z_BOTTOM - BAY_Z0  # wrist interface plate underside, bay frame
TO_WORLD = cq.Vector(WP.W[0], WP.W[1], WP.W[2] + BAY_Z0)  # bay frame -> V1 world frame
FLANGE_T = 4.0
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
        for k in ("hub", "tensioner", "washer", "centre_screw"):
            out["spools"].append(place(sp[k], s))
    return {k: cq.Compound.makeCompound(v) for k, v in out.items()}


def idlers_and_strands() -> dict:
    idl = PT.idler()
    idlers, dowels, strands = [], [], []
    for s in SL:
        for kind, ln in s["lanes"].items():
            c = ln["idler"]
            idlers.append(idl.val().translate(cq.Vector(*c)))
            x0 = ln["x"] - DOWEL_L / 2
            dowels.append(xcyl(P.IDLER["d"] / 2, x0, x0 + DOWEL_L, c[1], c[2]).val())
            strands.append(seg_tube(LY.strand_polyline(ln, s["sign"]), 0.25))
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
    b = PT.box(-TAB_FACE, TAB_FACE, -SPINE_HALF_Y, SPINE_HALF_Y, Z_BOT, Z_TOP)
    for y, z, sx in _tab_holes(None, None, 0):
        x0 = sx * TAB_FACE
        b = b.cut(xcyl(PILOT_M2 / 2, min(x0, x0 - sx * 7), max(x0, x0 - sx * 7), y, z))
    for z in (Z_BOT, Z_TOP):  # plate screws, into the ends
        b = b.cut(PT.cyl(PILOT_M25 / 2, z - 10 if z == Z_TOP else z, z + 10 if z == Z_BOT else z))
    return b


def _ladder(sx: int, sy: int) -> cq.Workplane:
    """Three walls (inner, middle, outer) along z with the two lane slots between them, one stop shelf per lane
    and level, Dowel holes for the idlers. Built for +x/+y, then mirrored."""
    y0, y1 = LADDER_Y0, SLOT_Y_END
    walls = None
    for w in (WALL_IN, WALL_MID, WALL_OUT):
        b = PT.box(w[0], w[1], y0, y1, Z_BOT, Z_TOP)
        walls = b if walls is None else walls.union(b)
    shelves = None
    holes = []
    for s in SL:
        if (1 if s["side"] == "R" else -1) != sx or s["sign"] != sy:
            continue
        for kind, ln in s["lanes"].items():
            cx = abs(ln["x"])
            row = abs(ln["y"])
            z0 = ln["z_stop"]
            sh = PT.box(
                cx - SLOT_W / 2 - 0.01,
                cx + SLOT_W / 2 + 0.01,
                row - 2 * P.IDLER_R - 0.5,
                row + 1.3,
                z0,
                z0 + P.STOP_T,
            )
            shelves = sh if shelves is None else shelves.union(sh)
            holes.append(PT.cyl(P.SHEATH_BORE / 2 + 0.05, z0 + 1.5, z0 + P.STOP_T + 0.1, cx, row))
            holes.append(PT.cyl(1.1 / 2, z0 - 0.1, z0 + 1.6, cx, row))
            c = ln["idler"]
            holes.append(
                xcyl(P.IDLER["d"] / 2 - 0.05, cx - 3.0, cx + 3.0, abs(c[1]), c[2])
            )  # press fit
    lad = walls.union(shelves)
    for h in holes:
        lad = lad.cut(h)
    # keep clear of the spools of this side and column
    for s in SL:
        if (1 if s["side"] == "R" else -1) != sx or s["sign"] != sy:
            continue
        lad = lad.cut(
            xcyl(SPOOL_CUT_R, P.CASE_HALF, X_SIDE + 5, abs(s["origin"][1]), s["origin"][2])
        )
    return lad


def channel_frame(sy: int) -> cq.Workplane:
    """Outer tab beam + both ladders + the front wall of one column (printed upright, one part). Built at +y
    and mirrored for column B; each ladder is built from its own lanes (column B's shelves sit at the other
    spool side, see layout.slots)."""
    beam = PT.box(-TAB_FACE, TAB_FACE, BEAM_Y[0], BEAM_Y[1] + 0.01, Z_BOT, Z_TOP)
    front = PT.box(-X_SIDE, X_SIDE, FRONT_Y[0], FRONT_Y[1], Z_BOT, Z_TOP)
    f = beam.union(front).union(_ladder(+1, sy)).union(_ladder(-1, sy).mirror("YZ"))
    for y, z, sx in _tab_holes(None, sy, 1):
        x0 = sx * TAB_FACE
        f = f.cut(xcyl(PILOT_M2 / 2, min(x0, x0 - sx * 7), max(x0, x0 - sx * 7), abs(y), z))
    for x, y in _plate_screws():
        if y > 0:
            for z, d in ((Z_BOT, 1), (Z_TOP, -1)):
                f = f.cut(PT.cyl(PILOT_M25 / 2, min(z, z + 10 * d), max(z, z + 10 * d), x, y))
    for sx in (-1, 1):  # side cover screws, into the front wall's ends
        for z in COVER_SCREW_Z:
            x0 = sx * X_SIDE
            f = f.cut(xcyl(PILOT_M25 / 2, min(x0, x0 - sx * 8), max(x0, x0 - sx * 8), sum(FRONT_Y) / 2, z))
    return f.mirror("XZ") if sy < 0 else f


def _plate_screws():
    pts = [(0.0, 0.0)]
    for sy in (1, -1):
        pts.append((0.0, sy * (BEAM_Y[0] + BEAM_Y[1]) / 2))
        for x in (-sum(WALL_MID) / 2, sum(WALL_MID) / 2):
            pts.append((x, sy * (LADDER_Y0 + 1.5)))
    return pts


def plate(top: bool) -> cq.Workplane:
    """The bottom plate (the top one is the floor of the transition)."""
    hx, hy = X_SIDE + COVER_T, FRONT_Y[1]
    z0, z1 = (Z_TOP, Z_TOP + PLATE_T) if top else (Z_BOT - PLATE_T, Z_BOT)
    p = PT.box(-hx, hx, -hy, hy, z0, z1).edges("|Z").fillet(CORNER_R)
    for x, y in _plate_screws():
        p = p.cut(PT.cyl(2.7 / 2, z0 - 1, z1 + 1, x, y))
    if top:
        for s in SL:
            for ln in s["lanes"].values():
                p = p.cut(PT.cyl(SHEATH_HOLE / 2, z0 - 1, z1 + 1, ln["x"], ln["y"]))
    return p


def side_cover(sx: int) -> cq.Workplane:
    """Spool access: one screw-on cover per side (4 x M2.5 into the front walls' ends). Take it off to turn a
    tensioner with a 12 mm socket."""
    x0, x1 = sorted((sx * X_SIDE, sx * (X_SIDE + COVER_T)))
    c = PT.box(x0, x1, -FRONT_Y[1], FRONT_Y[1], Z_BOT, Z_TOP).edges("|X").fillet(0.8)
    for sy in (-1, 1):
        for z in COVER_SCREW_Z:
            c = c.cut(xcyl(2.8 / 2, x0 - 1, x1 + 1, sy * sum(FRONT_Y) / 2, z))
    return c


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
    out = cq.Solid.makeLoft([_rrect(-hb, hb, -yb, yb, CORNER_R, zb), _rrect(-ht, ht, y0t, y1t, CORNER_R, zt)], True)
    zi0, zi1 = zb + PLATE_T, zt - FLANGE_T
    f0 = (zi0 - zb) / (zt - zb)
    f1 = (zi1 - zb) / (zt - zb)

    def lerp(a, b, f):
        return a + (b - a) * f

    inner = cq.Solid.makeLoft(
        [
            _rrect(lerp(-hb, -ht, f) + t, lerp(hb, ht, f) - t, lerp(-yb, y0t, f) + t, lerp(yb, y1t, f) - t,
                   CORNER_R - t, z)
            for f, z in ((f0, zi0), (f1, zi1))
        ],
        True,
    )  # fmt: skip
    w = cq.Workplane().add(out).cut(cq.Workplane().add(inner))
    ox, oy, orr = WP.INTERFACE_OPEN
    w = w.cut(cq.Workplane().add(cq.Solid.makeLoft(
        [_rrect(-ox, ox, -oy, oy, orr, zi1 - 1), _rrect(-ox, ox, -oy, oy, orr, zt + 1)], True)))  # fmt: skip
    for x, y in WP.INTERFACE_BOLTS:
        w = w.cut(PT.cyl(3.4 / 2, zi1 - 1, zt + 1, x, y))
    for x, y in _plate_screws():
        w = w.cut(PT.cyl(2.7 / 2, zb - 1, zi0 + 1, x, y))
    for s in SL:
        for ln in s["lanes"].values():
            w = w.cut(PT.cyl(SHEATH_HOLE / 2, zb - 1, zi0 + 1, ln["x"], ln["y"]))
    w = w.cut(_window(0.0))
    return w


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
    t = WP.SHELL_T
    hb, yb = X_SIDE + COVER_T, FRONT_Y[1]
    ht, (y0t, y1t) = WP.SHELL_HALF_X, WP.SHELL_Y
    out = cq.Solid.makeLoft([_rrect(-hb, hb, -yb, yb, CORNER_R, Z_TOP), _rrect(-ht, ht, y0t, y1t, CORNER_R, Z_IF)], True)
    inner = cq.Solid.makeLoft(
        [_rrect(-hb + t, hb - t, -yb + t, yb - t, CORNER_R - t, Z_TOP),
         _rrect(-ht + t, ht - t, y0t + t, y1t - t, CORNER_R - t, Z_IF)], True)  # fmt: skip
    return cq.Workplane().add(out).cut(cq.Workplane().add(inner))


def fan_sheaths() -> cq.Shape:
    """Lane plate -> comb: the shared S-profile (layout.fan_routes), then straight through the comb."""
    sol = []
    for sn, p in LY.fan_routes(SL, FAN_Z0).items():
        top = np.array([[p[-1][0], p[-1][1], Z_COMB]])
        sol.append(seg_tube(np.vstack([p, top]), P.TUBE_OD / 2))
    return cq.Compound.makeCompound(sol)


# ---------------------------------------------------------------------------------------------------------------
def build() -> dict:
    g = {}
    g.update(servos())
    g.update(idlers_and_strands())
    g["sheaths"] = sheaths_in_bay()
    printed = {
        "spine": spine(),
        "frame_A": channel_frame(+1),
        "frame_B": channel_frame(-1),
        "plate_bottom": plate(False),
        "transition": transition(),
        "transition_cover": transition_cover(),
        "cover_L": side_cover(-1),
        "cover_R": side_cover(+1),
    }
    g["fan_sheaths"] = fan_sheaths()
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
        "bay_frame": {"z_bottom": round(Z_BOT - PLATE_T, 2), "z_top": round(Z_TOP + PLATE_T, 2)},
        "wrist_frame": {
            "BAY_Z0": round(BAY_Z0, 2),
            "forearm_bottom_z": round(Z_BOT - PLATE_T + BAY_Z0, 2),
            "lane_plate_top_z": round(FAN_Z0 + BAY_Z0, 2),
            "interface_z": WP.FRAME_Z_BOTTOM,
            "comb_z": WP.Z_COMB,
        },
        "section_mm": [round(2 * (X_SIDE + 2.0), 1), round(2 * FRONT_Y[1], 1)],
        "layout": {k: round(v, 2) for k, v in LY.check(SL).items()},
        "assignment": LY.ASSIGNMENT,
        "params": P.summary(),
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary["printed"], indent=1), summary["bay_frame"], summary["section_mm"])
    sys.exit(0 if all(v["valid"] and v["solids"] == 1 for v in info.values()) else 1)
