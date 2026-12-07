"""Tendra Hand palm (2026-12-03): CadQuery model built from params.py and the sheath routes.

Parts (all in the V1 world frame, mm):
- palm_chassis   PETG: palm wall, side walls, wrist base, knuckle posts with the ears and socket pockets,
                 thenar tower for the thumb mount (V2 thumb, 2 x 6704 bearings, 3 x M3 heat-set inserts)
- palm_cover     PETG: dorsal cover, 4 x M2 screws (take it off to fit or replace sheaths)
- thumb_base:    the cmc_rot base (printed part, thumb_base.py); its bearings press into the palm
- preview only:  PTFE sheaths, steel guide tubes, bearings, cmc_rot idlers and strands

Run (about 2-4 min):
    uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/palm/palm.py
Options: --no-thumb (skip the V2 thumb in the assembly), --quick (no tube clearance cuts).
Outputs: hardware/cad/palm/out/ palm_chassis.step/.stl, palm_cover.step/.stl, palm_assembly.step,
         routes.json, palm_summary.json
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
from cadquery import Vector
from shapely.geometry import Polygon

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as P  # noqa: E402
import routing as R  # noqa: E402
import thumb_base as TB  # noqa: E402

OUT = HERE / "out"
BIG = 400.0


# --- small helpers ------------------------------------------------------------------------------------


def prism(points3d, vec) -> cq.Solid:
    """Extrude a closed planar polygon (3D points) along vec."""
    w = cq.Wire.makePolygon([Vector(*p) for p in points3d], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), Vector(*vec))


def xz_prism(pts_xz, y0, y1) -> cq.Solid:
    return prism([(x, y0, z) for x, z in pts_xz], (0, y1 - y0, 0))


def yz_prism(pts_yz, x0, x1) -> cq.Solid:
    return prism([(x0, y, z) for y, z in pts_yz], (x1 - x0, 0, 0))


def box(x0, x1, y0, y1, z0, z1) -> cq.Solid:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def cyl(p0, d, r, length) -> cq.Solid:
    d = np.asarray(d, float) / np.linalg.norm(d)
    return cq.Solid.makeCylinder(r, length, Vector(*p0), Vector(*d))


def offset_xz(pts, dist):
    """Inward (dist < 0) offset of a 2D polygon, mitred corners (stays prismatic)."""
    poly = Polygon(pts).buffer(dist, join_style=2, mitre_limit=5.0)
    return list(poly.exterior.coords)[:-1]


def fuse(*shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


def cut(base, *tools):
    out = base
    for t in tools:
        out = out.cut(t)
    return out


# --- profiles ------------------------------------------------------------------------------------------


def back_y(z: float) -> float:
    z0, z1 = P.BACK_SLOPE_Z
    if z <= z0:
        return P.BACK_Y
    if z >= z1:
        return P.KNUCKLE_BACK_Y
    return P.BACK_Y + (P.KNUCKLE_BACK_Y - P.BACK_Y) * (z - z0) / (z1 - z0)


def side_profile(face_y, back_off, z_lo, z_hi=120.0):
    """YZ profile: palm face at face_y, back line offset inward by back_off."""
    z0, z1 = P.BACK_SLOPE_Z
    return [
        (face_y, z_lo),
        (P.BACK_Y - back_off, z_lo),
        (P.BACK_Y - back_off, z0),
        (P.KNUCKLE_BACK_Y - back_off, z1),
        (P.KNUCKLE_BACK_Y - back_off, z_hi),
        (face_y, z_hi),
    ]


# --- knuckle posts -------------------------------------------------------------------------------------


def ear_profile(xf, za):
    """One ear's outline (x, z) for a finger whose abd pivot is at (xf, za); notch cut separately."""
    h = P.SEAT_W / 2
    bot = za - P.PLATE_TOP_BELOW_ABD - 0.5
    return [
        (xf - h, bot),
        (xf + h, bot),
        (xf + h, za + P.OUTER_CHAMFER_Z),
        (xf + P.PRONG_TIP_X, za + P.EAR_TOP_ABOVE_ABD),
        (xf - P.PRONG_TIP_X, za + P.EAR_TOP_ABOVE_ABD),
        (xf - h, za + P.OUTER_CHAMFER_Z),
    ]


def notch_profile(xf, za):
    s, tip = P.NOTCH_SLOT_HALF, P.PRONG_TIP_X
    zc, zf, zt = za + P.NOTCH_DZ, za + P.NOTCH_FLARE_Z, za + P.EAR_TOP_ABOVE_ABD + 1.0
    return [(xf - s, zc), (xf + s, zc), (xf + s, zf), (xf + tip, zt), (xf - tip, zt), (xf - s, zf)]


def knuckle_post(finger):
    xf, za = P.FINGER_ABD[finger]
    h = P.SEAT_W / 2
    pb, pt = P.plate_z(finger)
    z_bot = P.socket_bottom_z(finger)
    block = box(xf - h, xf + h, P.PALM_FACE_Y, P.EAR_Y[1][1], z_bot, pt)
    ears = [xz_prism(ear_profile(xf, za), y0, y1) for y0, y1 in P.EAR_Y]
    post = fuse(block, *ears)
    # pin notch: circle + slot + flare, through both ears
    notch = fuse(
        xz_prism(notch_profile(xf, za), P.PALM_FACE_Y - 1, P.EAR_Y[1][1] + 1),
        cyl((xf, P.PALM_FACE_Y - 1, za + P.NOTCH_DZ), (0, 1, 0), P.NOTCH_R, 20),
    )
    post = post.cut(notch)
    return post


def socket_tools(finger):
    """Cutting tools for one finger: per sheath a stepped hole (2.0 bore from the post's bottom face with a
    lead-in chamfer, a flat stop shoulder, a 1.1 strand hole), and the plate openings above the shoulder."""
    xf, za = P.FINGER_ABD[finger]
    pb, pt = P.plate_z(finger)
    zs_top, zs_bot = P.socket_top_z(finger), P.socket_bottom_z(finger)
    rb = (P.SHEATH_BORE + P.HOLE_ALLOW) / 2
    rs = (P.STRAND_HOLE + P.HOLE_ALLOW) / 2
    c = P.BORE_CHAMFER
    tools = []
    for dx, y in P.SOCKETS.values():
        x = xf + dx
        tools.append(cyl((x, y, zs_bot - 1.0), (0, 0, 1), rb, zs_top - zs_bot + 1.0))  # sheath bore
        tools.append(cq.Solid.makeCone(rb + c + 1.0, rb, c + 1.0, Vector(x, y, zs_bot - 1.0), Vector(0, 0, 1)))
        tools.append(cyl((x, y, zs_top - 0.1), (0, 0, 1), rs, pt - zs_top + 1.0))  # strand hole
    hx = P.PLATE_OPENING_HALF_X
    zo = pt - P.PLATE_OPENING_DEPTH
    tools.append(box(xf - hx, xf + hx, P.EAR_Y[0][1], P.EAR_Y[1][0], zo, pt + 1))  # one opening, ear to ear
    return tools


# --- thumb mount -----------------------------------------------------------------------------------------


def a1():
    return np.array(P.THUMB_A1) / np.linalg.norm(P.THUMB_A1)


def on_axis(s):
    return np.array(P.THUMB_P) + s * a1()


def perp_frame(axis):
    axis = np.asarray(axis, float)
    ref = np.array((1.0, 0.0, 0.0)) if abs(axis[0]) < 0.9 else np.array((0.0, 1.0, 0.0))
    u = np.cross(axis, ref)
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    return u, v


def octagon_prism(centre, axis, r_flat, length):
    u, v = perp_frame(axis)
    rc = r_flat / math.cos(math.pi / 8)
    pts = [
        tuple(np.asarray(centre) + rc * (math.cos(a) * u + math.sin(a) * v))
        for a in (math.pi / 8 + k * math.pi / 4 for k in range(8))
    ]
    return prism(pts, tuple(np.asarray(axis) * length))


def seat_s():
    return P.MOUNT_FLANGE["z"][0]  # flange seat face, along a1 from P


# --- wrist base and heel ---------------------------------------------------------------------------------


def W(dx, dy, dz):
    return (P.WRIST_X + dx, P.WRIST_Y + dy, P.WRIST_Z + dz)


def heel_tools():
    """Keep-out of V2 report 03: the palm must not hit the forearm-side wrist lugs at flex +-50 deg."""
    H = P.HEEL
    tools = []
    # |dx| < x_half, dz < z_top: keep only r <= 18 about the flex axis, or the +-20 deg wedge about +Z
    xh = H["x_half"]
    zone = box(
        P.WRIST_X - xh,
        P.WRIST_X + xh,
        P.WRIST_Y - 40,
        P.WRIST_Y + 40,
        P.WRIST_Z - 40,
        P.WRIST_Z + H["z_top"],
    )
    keep = cyl(W(-xh - 1, 0, 0), (1, 0, 0), H["r"], 2 * xh + 2)
    t = P.wedge_tan()
    zt = H["z_top"] + 1
    wedge = yz_prism(
        [
            (P.WRIST_Y, P.WRIST_Z),
            (P.WRIST_Y + zt * t, P.WRIST_Z + zt),
            (P.WRIST_Y - zt * t, P.WRIST_Z + zt),
        ],
        P.WRIST_X - xh - 1,
        P.WRIST_X + xh + 1,
    )
    tools.append(zone.cut(keep).cut(wedge))
    # |dx| < x_half_low, dz < z_low: r <= 18 only
    xl = H["x_half_low"]
    zone2 = box(
        P.WRIST_X - xl,
        P.WRIST_X + xl,
        P.WRIST_Y - 40,
        P.WRIST_Y + 40,
        P.WRIST_Z - 40,
        P.WRIST_Z + H["z_low"],
    )
    tools.append(zone2.cut(cyl(W(-xl - 1, 0, 0), (1, 0, 0), H["r"], 2 * xl + 2)))
    # x_band, dz < z_low: only |dy| <= band_y
    b0, b1 = H["x_band"]
    for sx in (-1, 1):
        xa, xb = sorted((P.WRIST_X + sx * b0, P.WRIST_X + sx * b1))
        zone3 = box(xa, xb, P.WRIST_Y - 40, P.WRIST_Y + 40, P.WRIST_Z - 40, P.WRIST_Z + H["z_low"])
        tools.append(
            zone3.cut(
                box(
                    xa - 1,
                    xb + 1,
                    P.WRIST_Y - H["band_y"],
                    P.WRIST_Y + H["band_y"],
                    P.WRIST_Z - 41,
                    P.WRIST_Z + H["z_low"] + 1,
                )
            )
        )
    return tools


def base_tools():
    wx, wy, r = P.BUNDLE_WINDOW
    win = (
        cq.Workplane("XY")
        .workplane(offset=P.Z_BASE - 1)
        .center(P.WRIST_X, P.WRIST_Y)
        .rect(wx, wy)
        .extrude(P.BASE_T + 2)
        .edges("|Z")
        .fillet(r)
        .val()
    )
    bolts = []
    for dx, dy in P.FLANGE_BOLTS:
        bolts += bolt_tools(dx, dy)
    return [win, *bolts]


bolt_access_dir = R.bolt_access_dir
key_length = R.key_length


def bolt_tools(dx, dy):
    """Clearance hole through the base, a free seat for the head, and the hex key's channel (to the open back)."""
    x, y = P.WRIST_X + dx, P.WRIST_Y + dy
    top = P.Z_BASE + P.BASE_T
    d, h = P.BOLT_HEAD_SEAT
    return [
        cyl((x, y, P.Z_BASE - 1), (0, 0, 1), P.BOLT_CLEAR_D / 2, P.BASE_T + 2),
        cyl((x, y, top), (0, 0, 1), d / 2, h),
        cyl((x, y, top + 2.0), bolt_access_dir(dx, dy), P.BOLT_KEY_D / 2, key_length(dx, dy)),
    ]



def heel_chamfers():
    c = P.HEEL_CHAMFER
    zb = P.Z_BASE
    x0, x1 = -150, 100
    front = yz_prism(
        [
            (P.PALM_FACE_Y - 1, zb - 1),
            (P.PALM_FACE_Y + c + 1, zb - 1),
            (P.PALM_FACE_Y - 1, zb + c + 1),
        ],
        x0,
        x1,
    )
    back = yz_prism(
        [(P.BACK_Y + 1, zb - 1), (P.BACK_Y - c - 1, zb - 1), (P.BACK_Y + 1, zb + c + 1)], x0, x1
    )
    return [front, back]


# --- tubes -----------------------------------------------------------------------------------------------


def path_wire(b: R.Bend) -> cq.Wire:
    edges = []
    for kind, d in b.segments():
        if kind == "line":
            a, c = d
            if np.linalg.norm(c - a) > 1e-4:
                edges.append(cq.Edge.makeLine(Vector(*a), Vector(*c)))
        else:
            edges.append(cq.Edge.makeThreePointArc(Vector(*d[0]), Vector(*d[1]), Vector(*d[2])))
    return cq.Wire.assembleEdges(edges)


def tube_solid(b: R.Bend, r_out: float, r_in: float = 0.0) -> cq.Solid:
    wire = path_wire(b)
    p0, d0 = b.p0, b.d0
    outer = cq.Wire.makeCircle(r_out, Vector(*p0), Vector(*d0))
    inner = [cq.Wire.makeCircle(r_in, Vector(*p0), Vector(*d0))] if r_in > 0 else []
    return cq.Solid.sweep(outer, inner, wire, makeSolid=True, isFrenet=False, transitionMode="transformed")


# --- build -----------------------------------------------------------------------------------------------


def build(routes, quick=False, log=print):
    zb = P.Z_BASE
    outline = P.OUTLINE_XZ
    env = xz_prism(outline, P.PALM_FACE_Y, P.BACK_Y).intersect(
        yz_prism(side_profile(P.PALM_FACE_Y, 0.0, zb), -200, 100)
    )
    log("envelope ok")
    # cavity: inside the side walls, above the base, behind the palm wall, open to the back (the cover closes it)
    inner_xz = offset_xz(outline, -P.WALL)
    inner_xz = [(x, max(z, zb + P.BASE_T)) for x, z in inner_xz]
    cav = xz_prism(inner_xz, P.PALM_FACE_Y + P.WALL, P.BACK_Y + 1).intersect(
        yz_prism(side_profile(P.PALM_FACE_Y + P.WALL, -1.0, zb + P.BASE_T), -200, 100)
    )
    chassis = env.cut(cav)
    log("shell ok")
    # cover screw bosses (fused to the nearest wall), 8 mm deep under the cover
    bosses = []
    for x, z in P.COVER_SCREWS:
        by = back_y(z) - P.COVER_T
        bosses.append(cyl((x, by - 8.0, z), (0, 1, 0), P.BOSS_D / 2, 8.0).intersect(env))
    chassis = fuse(chassis, *bosses)
    # thenar tower (clipped to above the base face and behind... it may stand proud of the palm face: thenar)
    # The thenar may stand a little past the back (a copy of the palm sets THENAR_BACK_Y); the cover does not.
    back_lim = getattr(P, "THENAR_BACK_Y", P.BACK_Y - P.COVER_T)
    blk = [b.intersect(box(-200, 200, -100, back_lim, zb, 200)) for b in TB.block_solids()]
    chassis = fuse(chassis, *blk)
    log("tower ok")
    # knuckle posts
    for f in P.FINGERS:
        chassis = chassis.fuse(knuckle_post(f))
    chassis = chassis.clean()
    log("posts ok")
    # thenar facet: one flat face in the plane of the housing top, on the thumb side of the index post
    F = R.base_frame()
    side = box(P.THENAR_FACET_X, 200, -100, 200, -100, 200)
    above = cq.Solid.makeBox(400, 400, 200, Vector(-200, -200, P.BLOCK_TOP)).moved(TB._loc(F["P"], F["t"], F["a1"]))
    slab = cq.Solid.makeBox(400, 400, P.WALL, Vector(-200, -200, P.BLOCK_TOP - P.WALL)).moved(
        TB._loc(F["P"], F["t"], F["a1"])
    )
    keep = cq.Compound.makeCompound(TB.block_solids()[1:])  # the stop posts stand above the facet
    chassis = chassis.cut(above.intersect(side).cut(keep))
    chassis = chassis.fuse(env.intersect(slab).intersect(side)).clean()
    log("thenar facet ok")
    # cuts
    tools = []
    for f in P.FINGERS:
        tools += socket_tools(f)
    tools += TB.palm_tools() + base_tools() + heel_tools() + heel_chamfers()
    for x, z in P.COVER_SCREWS:
        tools.append(cyl((x, back_y(z) - P.COVER_T + 0.01, z), (0, -1, 0), P.BOSS_HOLE_D / 2, 7.0))
    chassis = cut(chassis, *tools)
    log("cuts ok")
    if not quick:
        clear = []
        for b in routes.values():
            r = b.od / 2 + (0.3 if b.kind == "ptfe" else 0.25)
            try:
                clear.append(tube_solid(b, r))
            except Exception as e:  # noqa: BLE001
                log(f"  tube clearance failed for {b.name}: {e}")
        chassis = cut(chassis, *clear)
        log("tube clearances ok")
    # dorsal cover: the back skin inside the side walls, up to where the back meets the knuckle line
    cover_zone = xz_prism(
        [(x, min(z, P.BACK_SLOPE_Z[1])) for x, z in inner_xz], P.PALM_FACE_Y, P.BACK_Y + 1
    )
    skin = env.cut(yz_prism(side_profile(P.PALM_FACE_Y - 1, P.COVER_T, zb - 1), -200, 100))
    cover = skin.intersect(cover_zone)
    for x, z in P.COVER_SCREWS:
        cover = cover.cut(cyl((x, 20.0, z), (0, 1, 0), 1.1, 30.0))
    cover = cut(cover, *heel_tools(), *heel_chamfers(), *TB.palm_tools()[:5])
    log("cover ok")
    return chassis.clean(), cover.clean()


def preview_parts(routes, with_thumb=True, log=print):
    parts = {}
    for n, b in routes.items():
        try:
            if b.kind == "ptfe":
                parts[f"sheath_{n}"] = tube_solid(b, P.TUBE_OD / 2, P.TUBE_ID / 2)
            else:
                parts[f"guide_{n}"] = tube_solid(b, P.GUIDE_OD / 2, P.GUIDE_ID / 2)
        except Exception as e:  # noqa: BLE001
            log(f"  preview tube failed for {n}: {e}")
    if with_thumb:  # the thumb base only (the thumb itself is the V2 study's and not shown)
        parts["thumb_base"] = TB.base_part()
        parts["neck_eyelet"] = TB.neck_eyelet()
        for k, b in enumerate(TB.bearings()):
            parts[f"bearing_{k}"] = b
        for k, b in enumerate(TB.idler_parts()):
            parts[f"{'idler' if k % 2 == 0 else 'dowel'}_{k // 2}"] = b
        for k, b in enumerate(TB.rot_strand_parts()):
            parts[f"rot_strand_{k}"] = b
        log("thumb base parts ok")
    return parts


def summary(routes, chassis, cover):
    def mass(shape, dens=1.27, infill=0.4):  # g, PETG; walls ~ solid, so infill matters little here
        return shape.Volume() / 1000 * dens

    rows = R.report(routes)
    clear = R.clearances(routes)
    bb = chassis.BoundingBox()
    return {
        "wrist_to_middle_mcp_mm": P.WRIST_TO_MIDDLE_MCP,
        "wrist_centre": [round(v, 2) for v in (P.WRIST_X, P.WRIST_Y, P.WRIST_Z)],
        "palm_base_z": P.Z_BASE,
        "chassis_bbox_mm": [
            [round(bb.xmin, 1), round(bb.ymin, 1), round(bb.zmin, 1)],
            [round(bb.xmax, 1), round(bb.ymax, 1), round(bb.zmax, 1)],
        ],
        "chassis_volume_cm3": round(chassis.Volume() / 1000, 1),
        "chassis_mass_g_solid_petg": round(mass(chassis), 1),
        "cover_volume_cm3": round(cover.Volume() / 1000, 1),
        "chassis_valid": chassis.isValid(),
        "cover_valid": cover.isValid(),
        "ptfe_min_bend_r": round(
            min(min(b.r1, b.r2) for b in routes.values() if b.kind == "ptfe"), 2
        ),
        "ptfe_total_length_mm": round(
            sum(b.length() for b in routes.values() if b.kind == "ptfe"), 0
        ),
        "tube_pairs_touching": sum(1 for r in clear if P.TOUCH_OK <= r[0] < 0),
        "tube_clashes": sum(1 for r in clear if r[0] < P.TOUCH_OK),
        "worst_gap_mm": round(clear[0][0], 2) if clear else None,
        "routes": rows,
    }


def main():
    quick = "--quick" in sys.argv
    OUT.mkdir(exist_ok=True)
    routes = R.route_all()
    (OUT / "routes.json").write_text(json.dumps(R.to_json(routes), indent=1))
    chassis, cover = build(routes, quick=quick)
    for name, shp in (("palm_chassis", chassis), ("palm_cover", cover)):
        cq.exporters.export(cq.Workplane().add(shp), str(OUT / f"{name}.step"))
        cq.exporters.export(
            cq.Workplane().add(shp), str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2
        )
    parts = preview_parts(routes, with_thumb="--no-thumb" not in sys.argv)
    if "thumb_base" in parts:
        for ext in ("step", "stl"):
            cq.exporters.export(cq.Workplane().add(parts["thumb_base"]), str(OUT / f"thumb_base.{ext}"))
    asm = cq.Assembly(name="tendra_palm")
    asm.add(chassis, name="palm_chassis", color=cq.Color(0.80, 0.80, 0.78))
    asm.add(cover, name="palm_cover", color=cq.Color(0.55, 0.62, 0.70, 0.6))
    for n, s in parts.items():
        col = (
            cq.Color(0.95, 0.95, 0.95)
            if n.startswith("sheath")
            else cq.Color(0.6, 0.6, 0.65)
            if n.startswith(("guide", "idler", "bearing", "dowel"))
            else cq.Color(0.15, 0.15, 0.15)
            if n.startswith(("rot_strand", "neck"))
            else cq.Color(0.85, 0.72, 0.55)
        )
        asm.add(s, name=n, color=col)
    asm.save(str(OUT / "palm_assembly.step"))
    s = summary(routes, chassis, cover)
    (OUT / "palm_summary.json").write_text(json.dumps(s, indent=1))
    print(json.dumps({k: v for k, v in s.items() if k != "routes"}, indent=1))


if __name__ == "__main__":
    main()
