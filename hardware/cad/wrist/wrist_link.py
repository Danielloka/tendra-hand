"""Wrist link: one rigid, hollow part between the forearm's transition and the palm (owner, 2026-12-26).

It stands in for the real wrist held straight (q = 0): the palm base sits exactly as far above the transition as on
the real wrist (Z_IF -68 .. PALM_BASE 15 in the wrist frame = 83 mm), and the 32 tubes leave the transition's guide in the
same 9 x 4 grid on the same axis, so tubes and tendons keep their lengths when the real wrist replaces it.

Made for the owner's newest parts in Fusion (exports in ref/, their mating faces are measured, not assumed):
- transition ("Tendra Forearm"): top face 78.8 x 49.4, 4 x 3.4 holes at (+-9.5, +-19.5), 4 mm flange;
- palm ("Palm and Fingers", palm_chassis): base face 58 x 26, 4 x 3.4 holes at (+-19, -7.5 / +7), 4 mm plate,
  19 x 16 tube window. Its base is 20 mm lower in that file than the old palm's; here it is put on the link's top.

Palm joint (owner, 2026-12-26: no inserts): M3 x 12 from inside the palm, straight into 2.8 holes in the link, where it
cuts its own thread (8 mm). Forearm joint: M3 heat-set inserts in the link, M3 x 8 from below through the 4 mm flange. Printed palm face down, no supports.

Run: uv run --no-project --python 3.12 --with cadquery python hardware/cad/wrist/wrist_link.py
Writes out/link/wrist_link.step (wrist frame), summary.json and the print STL (print pose).
"""

from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq

import wrist_params as P

HERE = Path(__file__).resolve().parent
OUT = HERE / "out" / "link"
PRINT = HERE.parents[1] / "print" / "forearm" / "wrist_link"

Z0, Z1 = P.FRAME_Z_BOTTOM, P.PALM_BASE_DZ  # -68 .. 15
FOOT = (-39.4, 39.4, -25.4, 24.0, 6.0)  # x0, x1, y0, y1, corner r: the transition's top outline
HEAD = (-29.0, 29.0, -13.75, 12.25, 1.5)  # the palm's base face
FOOT_H, HEAD_H = 9.0, 9.0  # straight ends (full wall round the inserts), tapered between
WALL = 3.0
PALM_BOLTS = [(-19.0, -7.5), (-19.0, 7.0), (19.0, -7.5), (19.0, 7.0)]
FORE_BOLTS = P.INTERFACE_BOLTS
INSERT_D, HOLE_DEPTH = P.INSERT_M3[0], 7.0  # forearm end: 5.7 insert + room for the screw tip
PALM_HOLE_D = 2.8  # palm end: an M3 screw cuts its thread here (printed holes come out ~0.1-0.2 smaller); open at the bottom
WINDOW = (9.4, 7.9, 2.0)  # half x, half y, r: 0.1 inside the palm's, so a tube pushed up never meets an edge
FUNNEL = (13.0, 10.0, 3.0)  # the window's lower end
BOSS_HALF, BOSS_Y = 4.5, 15.0  # rib round each lower insert: half width x, inner face |y|
SIDE_WIN = (8.0, -50.0, -8.0)  # side windows: half y, z0, z1 (45 deg pointed ends: print without support)
SCREW_L, PALM_SCREW_L, PLATE = 8.0, 12.0, 4.0
GRID = [((i - 4) * P.CELL_PITCH, (j - 1.5) * P.CELL_PITCH) for i in range(9) for j in range(4)]  # tube guide cells


def rect(z, x0, x1, y0, y1, r):
    w = cq.Workplane("XY", origin=((x0 + x1) / 2, (y0 + y1) / 2, z)).rect(x1 - x0, y1 - y0).extrude(1)
    return w.edges("|Z").fillet(r).faces("<Z").wires().val()


def grow(s, d):
    return (s[0] + d, s[1] - d, s[2] + d, s[3] - d, max(s[4] - d, 1.0))


def loft(*secs):
    return cq.Workplane(obj=cq.Solid.makeLoft([rect(*s) for s in secs], True))


def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def make_link():
    outer = loft((Z0, *FOOT), (Z0 + FOOT_H, *FOOT), (Z1 - HEAD_H, *HEAD), (Z1, *HEAD))
    fi, hi = grow(FOOT, WALL), grow(HEAD, WALL)
    cavity = loft((Z0 - 1, *fi), (Z0 + FOOT_H, *fi), (Z1 - HEAD_H, *hi))
    body = outer.cut(cavity)
    for x, y in FORE_BOLTS:  # ribs for the lower inserts, growing out of the wall at 45 deg
        s = 1 if y > 0 else -1
        a, b = s * BOSS_Y, s * 30.0
        rib = (cq.Workplane("YZ", origin=(x - BOSS_HALF, 0, 0))
               .polyline([(a, Z0), (b, Z0), (b, Z0 + FOOT_H + 15.0), (a, Z0 + FOOT_H)]).close().extrude(2 * BOSS_HALF))  # fmt: skip
        body = body.union(rib.intersect(outer))
    wx, wy, wr = WINDOW
    fx, fy, fr = FUNNEL
    body = body.cut(loft((Z1 - 2, -wx, wx, -wy, wy, wr), (Z1 + 1, -wx, wx, -wy, wy, wr)))
    body = body.cut(loft((Z1 - HEAD_H - 0.01, -fx, fx, -fy, fy, fr), (Z1 - 2, -wx, wx, -wy, wy, wr)))
    for x, y in PALM_BOLTS:
        body = body.cut(cyl(x, y, Z1 - HEAD_H - 4, Z1 + 1, PALM_HOLE_D))
    for x, y in FORE_BOLTS:
        body = body.cut(cyl(x, y, Z0 - 1, Z0 + HOLE_DEPTH, INSERT_D))
    h, a, b = SIDE_WIN
    win = (cq.Workplane("YZ", origin=(-60, 0, 0)).polyline([(0, a), (h, a + h), (h, b - h), (0, b), (-h, b - h), (-h, a + h)])
           .close().extrude(120).edges("|X").fillet(2.0))  # fmt: skip
    return body.cut(win).clean()


def flat_faces(s, up, amin=100.0):
    return [f for f in s.Faces() if f.geomType() == "PLANE" and f.normalAt().z * up > 0.99 and f.Area() > amin]


def common_area(a, b):
    """Area where two flat faces at (almost) the same height lie on each other."""
    dz = b.Center().z - a.Center().z
    return sum(f.Area() for f in a.translate(cq.Vector(0, 0, dz)).intersect(b).Faces())


def ref(name, dz):
    s = max(cq.importers.importStep(str(HERE / "ref" / f"fusion_{name}.step")).solids().vals(), key=lambda q: q.Volume())
    return s.translate(cq.Vector(-P.W[0], -P.W[1], -P.W[2] + dz))


def main():
    link = make_link()
    s = link.val()
    vol = lambda a, b: round(sum(q.Volume() for q in a.intersect(b).Solids()), 3)  # noqa: E731
    palm = ref("palm_chassis", 0)
    palm_up = Z1 - min(f.Center().z for f in flat_faces(palm, -1))  # the palm's base face goes on the link's top
    palm = palm.translate(cq.Vector(0, 0, palm_up))
    trans, guide = ref("transition", 0), ref("tube_guide", 0)
    top = max(f.Center().z for f in flat_faces(trans, 1))
    fus = cq.Vector(0, 0, Z0 - top)  # the Fusion file's own height offset
    trans, guide = trans.translate(fus), guide.translate(fus)
    screws = {"palm": [], "forearm": []}
    for x, y in PALM_BOLTS:  # shank + head + straight 2.5 key (40 long) from above
        z = Z1 + PLATE + 0.03
        screws["palm"].append(cyl(x, y, z - PALM_SCREW_L, z, 3).union(cyl(x, y, z, z + 3, 5.5)).union(cyl(x, y, z + 3, z + 43, 2.9)).val())
    for x, y in FORE_BOLTS:  # from below
        z = Z0 - PLATE
        screws["forearm"].append(cyl(x, y, z, z + SCREW_L, 3).union(cyl(x, y, z - 3, z, 5.5)).union(cyl(x, y, z - 30, z - 3, 2.9)).val())
    # tubes: straight from their guide cell to their place in the palm window (squeezed from pitch 2.6 to 2.04 in x)
    gap = 1e9
    for x, y in GRID:
        xt = x * 2.04 / P.CELL_PITCH
        ln = cq.Wire.makePolygon([cq.Vector(x, y, Z0), cq.Vector(xt, y, Z1 - 4), cq.Vector(xt, y, Z1 + PLATE)])
        gap = min(gap, ln.distance(s) - 1.0, ln.distance(palm) - 1.0)
    hole_wall = {}
    for n, z, bolts, d in (("palm", Z1 - 3, PALM_BOLTS, PALM_HOLE_D), ("forearm", Z0 + 5.7, FORE_BOLTS, INSERT_D)):
        sec = s.intersect(cq.Workplane("XY", origin=(0, 0, z)).rect(200, 200).extrude(0.01).val())
        ws = []
        for x, y in bolts:
            c = cq.Edge.makeCircle(d / 2, cq.Vector(x, y, z + 0.005))
            others = [f for f in sec.Faces() if abs(f.normalAt().z) < 0.9 and not (f.geomType() == "CYLINDER" and abs(f.Center().x - x) < 1e-3 + 2 and abs(f.Center().y - y) < 2 + 1e-3)]
            ws.append(min(c.distance(f) for f in others))
        hole_wall[n] = round(min(ws), 2)
    # plastic all round each palm hole: length of a thin ring (d 3.4) round it that lies in the link
    ring = [cyl(x, y, Z1 - 20, Z1, 3.4).cut(cyl(x, y, Z1 - 20, Z1, 3.0)).val() for x, y in PALM_BOLTS]
    hole_len = min(vol(q, s) for q in ring) / (3.14159 / 4 * (3.4**2 - 3.0**2))
    r = {
        "valid": s.isValid(), "solids": len(link.solids().vals()), "length_mm": round(Z1 - Z0, 3),
        "volume_mm3": round(s.Volume(), 1), "mass_g_pla_solid": round(s.Volume() * 1.24e-3, 1),
        "palm_moved_up_from_its_file_mm": round(palm_up, 2),
        "insert_wall_min_mm": hole_wall, "palm_hole_d_mm": PALM_HOLE_D,
        "palm_screw_thread_mm": round(PALM_SCREW_L - PLATE, 1), "palm_hole_solid_mm": round(hole_len, 2), "tube_gap_min_mm": round(gap, 2),
        "overlap_mm3": {"palm": vol(s, palm), "transition": vol(s, trans), "tube_guide": vol(s, guide),
                        "palm_screws_and_key_x_palm": [vol(q, palm) for q in screws["palm"]],
                        "forearm_screws_and_key_x_transition": [vol(q, trans) for q in screws["forearm"]],
                        "forearm_screws_x_guide": [vol(q, guide) for q in screws["forearm"]]},
        "contact_mm2": {
            "palm": round(sum(common_area(f, g) for f in flat_faces(s, 1) for g in flat_faces(palm, -1) if abs(f.Center().z - g.Center().z) < 0.05)),
            "transition": round(sum(common_area(f, g) for f in flat_faces(s, -1) for g in flat_faces(trans, 1) if abs(f.Center().z - g.Center().z) < 0.05))},
        "fusion_shift_xyz": [round(v, 4) for v in (P.W[0], P.W[1], P.W[2] - fus.z)],
        # the check can fail: the palm turned half round must no longer fit its screws
        "control_palm_turned_overlap": max(vol(q, palm.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180)) for q in screws["palm"]),
    }  # fmt: skip
    print(json.dumps(r, indent=1))
    OUT.mkdir(parents=True, exist_ok=True)
    PRINT.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(link, str(OUT / "wrist_link.step"))
    up = link.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, Z1))
    cq.exporters.export(up, str(PRINT / "wrist_link.stl"), tolerance=0.02, angularTolerance=0.1)
    (OUT / "summary.json").write_text(json.dumps(r, indent=1) + "\n")


if __name__ == "__main__":
    main()
