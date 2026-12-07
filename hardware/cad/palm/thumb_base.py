"""Thumb base for the Tendra Hand palm (2026-12-03): the cmc_rot joint, built into the palm.

Owner's brief: "way smaller and cleaner, fewer parts; the rotation tendons come in on the back side".

- The fixed half is part of the palm: a prismatic thenar block with the bearing bore (2 x 6701ZZ pressed in),
  the two stop posts on its top face, and, on the back side, two idler pockets (U623ZZ on a 3 mm dowel) and
  the sockets of the two cmc_rot PTFE sheaths. palm.py fuses `block_solids()` and cuts `palm_tools()`.
- The moving half is one printed part, the base: a 12 mm sleeve in the bearings, the rot drum (r 7) with
  its two grooves and crimp pockets, and the yoke whose cheeks carry the cmc_flex pins. The lower bearing's
  inner race is pressed on the sleeve, the PTFE neck eyelet is pressed into the sleeve end: no cap, no screws.
- cmc_rot strands: they leave the drum tangentially on the BACK side (direction t, see routing.base_frame),
  run in an open-top slot to their idler, turn ROT_WRAP_DEG down toward the wrist and enter their PTFE sheath.
  The tangent geometry means the strand length changes exactly by r * angle: no coupling to other joints.

The base keeps the V2 thumb's frame, cheeks, pins, stop lug and strand bores (cloud-claude study
2026-11-09, cad/thumb.py), which is imported for those numbers; the thumb above the base is that study's.
Frame here: "C" = origin P, x = a2 (cmc_flex axis), z = a1 (cmc_rot axis); levels = C z.
"""

from __future__ import annotations

import importlib
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as P  # noqa: E402
import routing as R  # noqa: E402

STUDY_CAD = HERE.parents[2] / "cloud-claude" / "2026-11-09-v2-hand-cad" / "cad"
V = cq.Vector


def study():
    """The V2 study's thumb module, imported without clashing with this folder's `params` module."""
    if "_v2_thumb" in sys.modules:
        return sys.modules["_v2_thumb"]
    saved = {
        k: sys.modules.pop(k) for k in ("params", "thumb", "thumb_kinematics") if k in sys.modules
    }
    sys.path.insert(0, str(STUDY_CAD))
    try:
        mod = importlib.import_module("thumb")
    finally:
        sys.path.remove(str(STUDY_CAD))
        for k in ("params", "thumb", "thumb_kinematics"):
            sys.modules.pop(k, None)
        sys.modules.update(saved)
    sys.modules["_v2_thumb"] = mod
    return mod


def v2_point(p) -> np.ndarray:
    """V2-frame point -> V1 world. A pure shift, unless a copy of the palm sets params.map_v2."""
    p = np.asarray(p, float)
    fn = getattr(P, "map_v2", None)
    return np.asarray(fn(p), float) if fn is not None else p + np.asarray(P.V2_TO_V1, float)


def shift(shape):
    """V2 world -> V1 world (the thumb is placed by a pure shift, see params.V2_TO_V1)."""
    fn = getattr(P, "map_v2_shape", None)
    return fn(shape) if fn is not None else shape.moved(cq.Location(V(*P.V2_TO_V1)))


def frame_C():
    F = R.base_frame()
    return F["P"], F["x"], F["y"], F["a1"]


def _loc(o, x, z):
    """cq.Location whose local x / z axes are x / z at origin o."""
    return cq.Location(cq.Plane(origin=tuple(o), xDir=tuple(x), normal=tuple(z)))


def in_c(shape):
    o, x, y, z = frame_C()
    return shape.moved(_loc(o, x, z))


def base_angle(v_world) -> float:
    """Angle (deg) of a world direction in the base frame's (x, y) plane."""
    o, x, y, z = frame_C()
    return math.degrees(math.atan2(float(np.dot(v_world, y)), float(np.dot(v_world, x))))


# --- the moving base (one printed part) -------------------------------------------------------------
def anchor_angles() -> dict[str, float]:
    """Crimp-pocket angle (deg, base frame, q = 0) per rot strand: 25 deg of wrap left at the far limit."""
    F = R.base_frame()
    th_t = base_angle(
        F["t"]
    )  # the strands leave along t; flex touches at -lat (-90), ext at +lat (+90)
    lo, hi = P.ROT_RANGE
    return {"flex": th_t - 90.0 - (25.0 + hi), "ext": th_t + 90.0 + 25.0 - lo}


def base_part():
    T = study()
    br = P.BEARING
    z_top = T.PLATE_Z[0]  # -12.6: drum top = yoke bottom
    s = T.fuse(
        T.cyl_z(br["id"] / 2, P.SLEEVE_END, P.BEAR_LEVELS[1] + 0.01),  # sleeve in both inner races
        T.cyl_z(P.DRUM_FLANGE_R, P.BEAR_LEVELS[1], z_top),  # rot drum (flanges, strand on r 7)
        T.box(-T.CHEEK_CMC[1], T.CHEEK_CMC[1], -7.0, 7.0, z_top, T.PLATE_Z[1]),  # yoke plate
    )
    for sgn in (1, -1):  # cheeks with round tops about the cmc_flex axis
        x0, x1 = (T.CHEEK_CMC[0], T.CHEEK_CMC[1]) if sgn > 0 else (-T.CHEEK_CMC[1], -T.CHEEK_CMC[0])
        s = s.fuse(T.fuse(T.box(x0, x1, -7.0, 7.0, z_top, 0.0), T.cyl_x(7.0, x0, x1)))
    s = s.fuse(
        T.sector_z(
            P.LUG_R[0],
            P.LUG_R[1],
            *P.LUG_LEVELS,
            P.LUG_REST_DEG - P.LUG_HALF,
            P.LUG_REST_DEG + P.LUG_HALF,
        )
    )
    tools = [
        T.cyl_z(
            2.0, P.SLEEVE_END - 0.01, P.SLEEVE_END + 1.2
        ),  # neck eyelet seat (PTFE Ø4 x 1.2, press)
        T.cyl_z(1.2, P.SLEEVE_END + 1.19, T.PLATE_Z[1] + 0.01),  # strands up the axis
        T.cyl_x(
            T.HUB_CMC_R + 0.3, -T.CHEEK_CMC[0], T.CHEEK_CMC[0]
        ),  # metacarpal hub between the cheeks
    ]
    for x0, x1 in (
        (T.CHEEK_CMC[0] - 0.1, T.CHEEK_CMC[1] + 0.1),
        (-T.CHEEK_CMC[1] - 0.1, -T.CHEEK_CMC[0] + 0.1),
    ):
        tools.append(
            T.cyl_x(T.STUB_CMC[2] / 2 + T.P.PRESS_FIT / 2, x0, x1)
        )  # Ø3 steel pins, press fit
    ang = anchor_angles()
    for side in ("flex", "ext"):
        h = P.ROT_LEVELS[side]
        tools.append(T.ring_z(T.GROOVE_FLOOR, 9.6, h - 0.5, h + 0.5))  # 1 mm groove, floor r 6.82
        a = math.radians(ang[side])
        d = np.array([math.cos(a), math.sin(a), 0.0])
        tools.append(
            T.cyl_ab(np.array([0, 0, h]) + 4.6 * d, np.array([0, 0, h]) + 9.4 * d, T.POCKET_D / 2)
        )
    # strand bores above the neck (to the cmc_flex drum and the on-axis crossings), as in the V2 base
    segs = []
    for st in T.STRANDS.values():
        if st["joint"] == "cmc_rot":
            continue
        t0 = T.node(st, "neck")["p"]
        if st["joint"] == "cmc_flex":
            _, tw, *_ = T.drum_segment(st, t0, T.body_transforms({}), {})
            segs.append((t0, tw))
        else:
            segs.append((t0, T.node(st, "cmc_cross")["p"]))
    tools += T._local_strand_bores(T.J0["C"], segs, 0.75)
    s = T.cut(s, *tools)
    return in_c(s)


def neck_eyelet():
    T = study()
    return in_c(
        T.cut(
            T.cyl_z(2.0, P.SLEEVE_END, P.SLEEVE_END + 1.2),
            T.cyl_z(0.6, P.SLEEVE_END - 1, P.SLEEVE_END + 2),
        )
    )


def bearings():
    T = study()
    lo, hi = P.BEAR_LEVELS
    br = P.BEARING
    return [
        in_c(T.ring_z(br["id"] / 2, br["od"] / 2, lo, lo + br["w"])),
        in_c(T.ring_z(br["id"] / 2, br["od"] / 2, hi - br["w"], hi)),
    ]


# --- the fixed half: palm material and palm cuts ------------------------------------------------------
def _box_ta(F, u0, u1, v0, v1, s0, s1):
    """Box in the (t, lat, a1) frame of the rot strands, around P (u along t, v along lat, s along a1)."""
    T = study()
    return T.box(u0, u1, v0, v1, s0, s1).moved(_loc(F["P"], F["t"], F["a1"]))


def post_angles() -> list[tuple[float, float]]:
    """(centre, half-width) in deg of the two stop posts: the lug touches them POST_MARGIN past each limit."""
    half = math.degrees(1.75 / np.mean(P.POST_R))
    lo, hi = P.ROT_RANGE
    m = P.POST_MARGIN_DEG
    return [(P.LUG_REST_DEG + hi + P.LUG_HALF + half + m, half), (P.LUG_REST_DEG + lo - P.LUG_HALF - half - m, half)]


def block_solids():
    """Palm material: the thenar housing (one prism: an octagon round the bearings and the tail behind it, along
    t, that holds the two idlers; one outline with chamfered corners, extruded along a1) and the two stop posts
    (above BLOCK_TOP only outside the cheek sweep, r >= POST_R[0])."""
    from shapely.geometry import Polygon, box as sbox

    T = study()
    F = R.base_frame()
    th, tl = P.THENAR_HOUSING, P.THENAR_TAIL
    rc = th["r_flat"] / math.cos(math.pi / 8)
    octo = Polygon([(rc * math.cos(a), rc * math.sin(a)) for a in (math.pi / 8 + k * math.pi / 4 for k in range(8))])
    c = th["chamfer"]
    tail = Polygon([(0, -tl["side"]), (tl["back"] - c, -tl["side"]), (tl["back"], -tl["side"] + c),
                    (tl["back"], tl["side"] - c), (tl["back"] - c, tl["side"]), (0, tl["side"])])
    outline_full = octo.union(tail).simplify(0.01)

    def extrude(poly, z0, z1):
        pts = list(poly.exterior.coords)[:-1]
        w = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()
        return w.moved(_loc(F["P"], F["t"], F["a1"]))

    upper = extrude(outline_full, P.BLOCK_TOP - tl["depth"], P.BLOCK_TOP)  # housing + tail, one prism
    lower = extrude(octo, P.BLOCK_TOP - th["depth"], P.BLOCK_TOP - tl["depth"] + 0.01)  # bearing seat below
    posts = []
    for a, half in post_angles():
        top = T.sector_z(P.POST_R[0], P.POST_R[1], P.BLOCK_TOP - 0.01, P.POST_TOP, a - half, a + half)
        foot = T.sector_z(P.POST_FOOT["r_in"], P.POST_R[1], P.BLOCK_TOP - P.POST_FOOT["depth"], P.BLOCK_TOP, a - half, a + half)
        posts.append(in_c(top.fuse(foot)))
    return [upper.fuse(lower).clean(), *posts]


def palm_tools():
    """Cuts in the palm: bearing bore, drum clearance, strand fan, axial strand bores, rot strand slots,
    idler pockets and dowel holes, the strand bore from each idler to its sheath socket."""
    T = study()
    F = R.base_frame()
    br = P.BEARING
    lo, hi = P.BEAR_LEVELS
    tools = [
        in_c(
            T.cyl_z(br["od"] / 2 + P.BEAR_FIT / 2, lo, hi + 0.01)
        ),  # both bearings, pressed in from the top
        in_c(T.cyl_z(P.DRUM_CLEAR_R, hi, P.POST_TOP + 30.0)),  # drum + everything above the block
        in_c(
            T.cyl_z(P.BEAR_SHOULDER_R, P.SLEEVE_END - 0.4, lo + 0.01)
        ),  # sleeve end below the shoulder
        in_c(T.cyl_z(P.FAN_R, -31.5, P.SLEEVE_END - 0.39)),  # the 6 strands converge to the neck
    ]
    # rotating base sweep above the block: no palm within the lug/cheek radius above BLOCK_TOP (posts kept)
    sweep = in_c(T.ring_z(P.DRUM_CLEAR_R - 0.1, P.BASE_SWEEP_R, P.BLOCK_TOP, P.POST_TOP + 40.0))
    sweep = sweep.cut(cq.Compound.makeCompound(block_solids()[1:]))
    # A copy of the palm can keep this cut out of the palm body: the base never swings through it,
    # and the full ring opens a hole in the palm face.
    if getattr(P, "SWEEP_CLIP", False):
        sweep = sweep.cut(P.sweep_envelope())
    tools.append(sweep)
    # axial strands: from the fan cavity to the start of each steel guide
    ts = R.thumb_starts()
    for n, st in T.STRANDS.items():
        if st["joint"] == "cmc_rot":
            continue
        neck = v2_point(T.node(st, "neck")["p"])
        p0, d0 = ts[f"thumb_{n}"]
        a = neck - 1.0 * F["a1"]
        tools.append(
            cq.Solid.makeCylinder(
                0.8, float(np.linalg.norm(p0 - a)) + 0.5, V(*a), V(*R.unit(p0 - a))
            )
        )
    # cmc_rot strands: open-top slot drum -> idler, idler pocket (open top) + dowel hole, bore idler -> socket
    ri = P.ROT_IDLER
    for side, g in R.rot_geometry().items():
        h = P.ROT_LEVELS["flex" if side.endswith("flex") else "ext"]
        v = float(np.dot(g["T"] - F["P"], F["lat"]))
        tools.append(
            _box_ta(
                F, 0.0, ri["d"], v - P.ROT_SLOT / 2, v + P.ROT_SLOT / 2, h - 1.0, P.POST_TOP + 30.0
            )
        )
        ax = g["axis"]
        c = g["c"]
        tools.append(
            cq.Solid.makeCylinder(
                ri["pocket_r"], ri["pocket_w"], V(*(c - ax * ri["pocket_w"] / 2)), V(*ax)
            )
        )
        tools.append(
            _box_ta(
                F,
                ri["d"] - ri["pocket_r"],
                ri["d"] + ri["pocket_r"],
                v - ri["pocket_w"] / 2,
                v + ri["pocket_w"] / 2,
                float(np.dot(c - F["P"], F["a1"])),
                P.POST_TOP + 30.0,
            )
        )
        sgn = 1.0 if v > 0 else -1.0  # dowel from the block's side face in to 3 mm past the idler
        a0 = c - sgn * ax * (ri["pocket_w"] / 2 + 3.0)
        tools.append(
            cq.Solid.makeCylinder(P.ROT_IDLER_AXLE_D / 2 - 0.05, 20.0, V(*a0), V(*(sgn * ax)))
        )
        e = g["E"] - 0.5 * g["dout"]  # strand hole from the idler to the sheath's stop (as under the fingers)
        tools.append(
            cq.Solid.makeCylinder(
                (P.STRAND_HOLE + P.HOLE_ALLOW) / 2, float(np.linalg.norm(g["p0"] - e)) + 0.3, V(*e), V(*g["dout"])
            )
        )
    return tools


def idler_parts():
    """The two cmc_rot idlers (params.ROT_IDLER) and their Ø3 dowels, for the preview."""
    ri = P.ROT_IDLER
    out = []
    for g in R.rot_geometry().values():
        ax, c = g["axis"], g["c"]
        wheel = cq.Solid.makeCylinder(ri["od"] / 2, ri["w"], V(*(c - ax * ri["w"] / 2)), V(*ax))
        groove = (
            cq.Solid.makeTorus(ri["od"] / 2, 1.0, V(*c), V(*ax))
            if hasattr(cq.Solid, "makeTorus") and ri.get("name", "").startswith("U")
            else None
        )
        wheel = wheel.cut(
            cq.Solid.makeCylinder(1.5, ri["w"] + 1, V(*(c - ax * (ri["w"] / 2 + 0.5))), V(*ax))
        )
        if groove is not None:
            wheel = wheel.cut(groove)
        out.append(wheel)
        v = float(np.dot(c - R.base_frame()["P"], R.base_frame()["lat"]))
        sgn = 1.0 if v > 0 else -1.0
        out.append(
            cq.Solid.makeCylinder(
                1.5, 10.0, V(*(c - sgn * ax * (ri["w"] / 2 + 2.5))), V(*(sgn * ax))
            )
        )
    return out


def rot_strand_parts(r=0.25):
    """The two cmc_rot strands from their drum anchor... drawn from the tangent point over the idler to the
    sheath socket (thin rods, for the preview)."""
    out = []
    ri = P.ROT_IDLER
    for g in R.rot_geometry().values():
        top = g["c"] + ri["r"] * R.thumb_a1()
        for a, b in ((g["T"], top), (g["E"], g["p0"])):
            out.append(
                cq.Solid.makeCylinder(r, float(np.linalg.norm(b - a)), V(*a), V(*R.unit(b - a)))
            )
    return out
