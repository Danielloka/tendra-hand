"""A copy of the palm with the thumb base seated in the palm.

The palm in params.py is unchanged. This builds a second one:

- cmc_rot axis 45° out of the palm, straight toward the front (no sideways tilt)
- CMC centre (5, 10, 38) mm, so the bearings sit in the palm thickness
- the rotation range twisted 30° so the pad pinches are off the stop
- a thenar lip on the thumb side, the sweep cut kept out of the palm face

Outputs: hardware/cad/palm/out_seat/  (open palm_chassis.step in Fusion)

    uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/palm/build_seat.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as P  # noqa: E402
import routing as R  # noqa: E402

OUT = HERE / "out_seat"

# The V2 thumb at q = 0, before it is seated on this palm.
A1_0 = np.array(P.THUMB_A1, float)
A2_0 = np.array(P.THUMB_A2, float)
P0 = np.array(P.THUMB_P_V2, float)
EXITS_V2 = {k: np.array(v[0], float) for k, v in P.THUMB_EXITS_V2.items()}

SEAT_P = np.array((5.0, 10.0, 38.0))
SEAT_TWIST_DEG = 30.0  # about the new axis; moves the pad pinches off the -31° stop


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rot(axis, ang):
    x, y, z = unit(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def rot_align(a, b):
    a, b = unit(a), unit(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    s = float(np.linalg.norm(v))
    if s < 1e-8:
        return np.eye(3) if c > 0 else rot((1.0, 0.0, 0.0), math.pi)
    return rot(v, math.atan2(s, c))


def seat():
    """Aim the rotation axis 45° out of the palm and put the CMC centre at SEAT_P."""
    a1 = np.array((0.0, -math.sin(math.pi / 4), math.cos(math.pi / 4)))
    R = rot(a1, math.radians(SEAT_TWIST_DEG)) @ rot_align(A1_0, a1)

    def apply(p):
        return SEAT_P + R @ (np.asarray(p, float) - P0)

    P.THUMB_A1 = tuple(R @ A1_0)
    P.THUMB_A2 = tuple(R @ A2_0)
    P.THUMB_P = tuple(SEAT_P)
    P.THUMB_EXITS_V2 = {k: (tuple(apply(p) - np.array(P.V2_TO_V1)), None) for k, p in EXITS_V2.items()}
    P.map_v2 = apply
    # Thenar lip: the housing is 21 mm across and the old edge is only at x = 12.
    P.OUTLINE_XZ = [
        (x, z) if abs(x - P.RADIAL_X) > 0.1 else None
        for x, z in P.OUTLINE_XZ
    ]
    P.OUTLINE_XZ = [p for p in P.OUTLINE_XZ if p is not None]
    # Splice the lip in where the radial edge was, between the heel and the index post.
    lip = [(19.0, 18.0), (19.0, 42.0), (12.0, 46.0)]
    out = []
    inserted = False
    for x, z in P.OUTLINE_XZ:
        if not inserted and z >= 46.0 and x < 0:
            out.extend(lip)
            inserted = True
        out.append((x, z))
    P.OUTLINE_XZ = out
    P.SWEEP_CLIP = True
    print("seat P", tuple(round(float(x), 2) for x in SEAT_P),
          "a1", tuple(round(float(x), 3) for x in unit(P.THUMB_A1)))


def _score_route():
    R._PTS.clear()
    routes = R.route_all()
    rots = [b for n, b in routes.items() if "cmc_rot" in n]
    ok = all(b.ok for b in rots)
    rmin = min(min(b.r1, b.r2) for b in rots)
    rows = R.report(routes)
    gaps = [r["mount_gap"] for r in rows if r["mount_gap"] is not None]
    mount = min(gaps) if gaps else 9.0
    clear = R.clearances(routes)
    worst = clear[0][0] if clear else 9.0
    return ok, rmin, worst, mount


def choose_rot_route():
    """Departure angle and idler wrap. PTFE first; steel guides if a sheath cannot make the bend."""
    tried = []
    for beta in range(0, 111, 15):
        for wrap in (60.0, 90.0, 120.0):
            P.ROT_DIR_BETA = float(beta)
            P.ROT_WRAP_DEG = wrap
            ok, rmin, worst, mount = _score_route()
            tried.append((worst, mount, rmin, ok, beta, wrap, "ptfe"))
    tried.sort(reverse=True)
    print("best ptfe tries:")
    for row in tried[:6]:
        print(" ", row)
    good = [t for t in tried if t[3] and t[2] >= P.R_MIN_PTFE - 1e-6 and t[0] >= P.TOUCH_OK and t[1] >= 0.4]
    if good:
        _, _, _, _, beta, wrap, _ = good[0]
        kind = "ptfe"
    else:
        orig = R.route_guide

        def steel(name, p0, d0, cell):
            if "cmc_rot" in name:
                return R.Bend(name, "steel", p0, d0, cell, R.DOWN, P.R_GUIDE, P.R_GUIDE, lead=P.GUIDE_LEAD).solve()
            return orig(name, p0, d0, cell)

        R.route_guide = steel
        tried = []
        for beta in (0.0, 20.0, 40.0, 70.0, 90.0):
            for wrap in (90.0, 120.0, 140.0):
                P.ROT_DIR_BETA = float(beta)
                P.ROT_WRAP_DEG = wrap
                ok, rmin, worst, mount = _score_route()
                tried.append((worst if ok else -99, mount, rmin, ok, beta, wrap))
        tried.sort(reverse=True)
        print("best steel tries:")
        for row in tried[:6]:
            print(" ", row)
        ok_rows = [t for t in tried if t[3] and t[0] >= -0.7 and t[1] >= 0.0]
        if not ok_rows:
            raise SystemExit("no cmc_rot route cleared the finger sheaths")
        _, _, _, _, beta, wrap = ok_rows[0]
        kind = "steel"
    P.ROT_DIR_BETA = float(beta)
    P.ROT_WRAP_DEG = float(wrap)
    print(f"cmc_rot route: {kind}, departure {beta}°, wrap {wrap}°")
    return beta, wrap


def housing_back():
    """How far the bearing housing reaches toward the back, so the bore is not clipped flat."""
    a1 = unit(P.THUMB_A1)
    centre = np.array(P.THUMB_P)
    tmp = np.array((1.0, 0.0, 0.0)) if abs(a1[0]) < 0.9 else np.array((0.0, 0.0, 1.0))
    u = unit(np.cross(tmp, a1))
    v = np.cross(a1, u)
    ys = []
    for s in (-30.0, -22.0, -16.0, -14.0):
        for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            p = centre + s * a1 + 11.4 * (math.cos(ang) * u + math.sin(ang) * v)
            ys.append(p[1])
    return float(max(ys))


def main():
    seat()
    beta, wrap = choose_rot_route()
    back = housing_back()
    P.THENAR_BACK_Y = max(P.BACK_Y - P.COVER_T, back + 0.4)
    print(f"thenar back y {P.THENAR_BACK_Y:.1f} (palm back {P.BACK_Y})")
    print("outline", P.OUTLINE_XZ)

    import cadquery as cq  # noqa: E402

    import palm as palm_mod  # noqa: E402

    def envelope():
        y0 = P.PALM_FACE_Y - 1.0
        h = P.BACK_Y - y0 + 1.0
        pts = [cq.Vector(x, y0, z) for x, z in P.OUTLINE_XZ]
        wire = cq.Wire.makePolygon(pts, close=True)
        return cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(0, h, 0))

    P.sweep_envelope = envelope
    R._PTS.clear()
    routes = R.route_all()
    OUT.mkdir(exist_ok=True)
    (OUT / "routes.json").write_text(json.dumps(R.to_json(routes), indent=1))
    (OUT / "seat.json").write_text(
        json.dumps(
            {
                "P_mm": [round(float(x), 2) for x in P.THUMB_P],
                "a1": [round(float(x), 4) for x in unit(P.THUMB_A1)],
                "a2": [round(float(x), 4) for x in unit(P.THUMB_A2)],
                "twist_deg": SEAT_TWIST_DEG,
                "rot_dir_beta_deg": beta,
                "rot_wrap_deg": wrap,
                "thenar_back_y": round(P.THENAR_BACK_Y, 2),
                "note": "Copy of the palm. The palm in params.py is the previous seat.",
            },
            indent=1,
        )
    )
    chassis, cover = palm_mod.build(routes, quick=False)
    # The shell build leaves a few specks (a cover-boss sliver the original palm has too). Keep the palm.
    solids = sorted(chassis.Solids(), key=lambda s: -s.Volume())
    dropped = len(solids) - 1
    chassis = solids[0]
    print(f"chassis {chassis.Volume() / 1000:.2f} cm3, dropped {dropped} speck(s), valid {chassis.isValid()}")
    for name, shp in (("palm_chassis", chassis), ("palm_cover", cover)):
        cq.exporters.export(cq.Workplane().add(shp), str(OUT / f"{name}.step"))
        cq.exporters.export(cq.Workplane().add(shp), str(OUT / f"{name}.stl"), tolerance=0.08, angularTolerance=0.25)
    parts = palm_mod.preview_parts(routes, with_thumb=True)
    if "thumb_base" in parts:
        cq.exporters.export(cq.Workplane().add(parts["thumb_base"]), str(OUT / "thumb_base.step"))
        cq.exporters.export(
            cq.Workplane().add(parts["thumb_base"]), str(OUT / "thumb_base.stl"), tolerance=0.08, angularTolerance=0.25
        )
    asm = cq.Assembly(name="tendra_palm_seat")
    asm.add(chassis, name="palm_chassis", color=cq.Color(0.80, 0.80, 0.78))
    asm.add(cover, name="palm_cover", color=cq.Color(0.55, 0.62, 0.70, 0.6))
    for n, s in parts.items():
        asm.add(s, name=n, color=cq.Color(0.75, 0.72, 0.66))
    asm.save(str(OUT / "palm_assembly.step"))
    summary = palm_mod.summary(routes, chassis, cover)
    summary["seat"] = json.loads((OUT / "seat.json").read_text())
    (OUT / "palm_summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: v for k, v in summary.items() if k != "routes"}, indent=1))


if __name__ == "__main__":
    main()
