"""Rigid wrist spacer: a stand-in for the whole wrist, for testing the hand and forearm without it (owner, 2026-12-13).

One printed column replaces the wrist's forearm top, cardan, flange and actuator modules, locked straight (q = 0):

- bottom: the forearm top's comb plate (z -68..-64, wrist frame), the same 36 comb holes and the same 4 M3 inserts
  from below at INTERFACE_BOLTS (in bosses: the inserts are longer than the plate), so it bolts onto the bay's transition like the real wrist;
- top: the palm flange's clamp pocket (the same clamp plates and lid fit) and the 4 palm-bolt inserts at FLANGE_BOLTS
  on the palm base face (z 15), so the palm sits exactly where the real wrist holds it at q = 0;
- between: a hollow column the 32 sheaths run straight through (their q = 0 path), with a window front and back to
  thread them;
- two side plugs close the transition's openings for the actuator modules (MODULE_CUT): three walls standing on the
  lane plate, closed on top by the comb plate, flush with the shell: a lip on each side lies in a rebate of the
  shell, screwed with 4 x M2 x 8 into bosses inside the transition (2026-12-14; the modules' foot screws had no
  holes in the lane plate).

Swap back to the real wrist: unbolt the palm (4 x M3), take out the clamp stack, unbolt the spacer (4 x M3 from below)
and the plugs (4 x M2 each). The sheaths, comb and clamp are the same parts.

Run in hardware/cad/wrist:
    uv run --no-project --with cadquery --with numpy --with shapely python -u rigid_spacer.py
Writes out/rigid/{wrist_spacer,side_plug_R,side_plug_L}.step/.stl (V1 world frame) and checks clearances.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import cadquery as cq

import kinematics as K
import wrist as Wr

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "forearm"))
import forearm as FA  # noqa: E402  (the transition's shell, vents and plug screws)
import wrist_params as P
from wrist import box, cyl_x, cyl_y, cyl_z, fuse, prism, rrect_pts

HERE = Path(__file__).resolve().parent
OUT = HERE / "out" / "rigid"
FORE = HERE.parent / "forearm" / "out" / "bay"

COL_HALF = (
    26.8,
    12.0,
)  # column outer half width x / y (x: the palm bolts at 23.4 + insert + wall; y: +-8 + 4)
COL_R = 3.0
COL_T = 2.4
TOP_T = 5.5  # solid top: z 9.5..15 (the flange's lug-top plate height)
WINDOW = (7.0, -56.0, -8.0)  # threading windows front and back: half x, z0, z1 (round ends)
PLUG_T = 2.4
PLUG_GAP = 0.3  # the plug is 0.3 smaller than MODULE_CUT each way, like the module
PLUG_TOP = P.FRAME_Z_BOTTOM - 0.3  # under the comb plate
PLUG_BOTTOM = Wr.MODULE_BOTTOM


def make_spacer():
    X, (yf, yb) = P.SHELL_HALF_X, P.SHELL_Y
    zb0, zb1 = P.FRAME_Z_BOTTOM, P.Z_COMB
    zt = P.FLANGE_Z[1]
    hx, hy = COL_HALF
    outer = prism("z", zb1 - 0.01, zt, rrect_pts(hx, hy, COL_R))
    inner = prism("z", zb1 - 1, P.FLANGE_Z[0], rrect_pts(hx - COL_T, hy - COL_T, COL_R - 1.0))
    xi, xo, yi0, yi1, yo0, yo1, zf = Wr.pocket_box()
    bosses = [cyl_z(zb1 - 0.01, zb0 + P.INSERT_M3[1] + 1.2, bx, by, P.INSERT_M3[0] / 2 + 1.6) for bx, by in P.INTERFACE_BOLTS]
    body = fuse(box(-X, X, yf, yb, zb0, zb1), outer.cut(inner), box(-xo, xo, yo0, yo1, zf, zt), *bosses)
    # threading windows (front and back), round-ended slots
    wx, wz0, wz1 = WINDOW
    for sy in (-1, 1):
        y0, y1 = sorted((sy * (hy - COL_T - 0.5), sy * (hy + 1)))
        body = body.cut(box(-wx, wx, y0, y1, wz0 + wx, wz1 - wx))
        for z in (wz0 + wx, wz1 - wx):
            body = body.cut(cyl_y(y0, y1, 0.0, z, wx))
    # clamp pocket and its floor holes
    body = body.cut(box(-xi, xi, yi0, yi1, P.CLAMP_Z[0], zt + 1))
    for c in K.bundle_cells():
        body = body.cut(cyl_z(zf - 1, P.CLAMP_Z[0] + 0.1, c[0], c[1], P.COMB_HOLE / 2))
        body = body.cut(cyl_z(zb0 - 0.1, zb1 + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for bx, by in P.FLANGE_BOLTS:  # palm: M3 inserts from the top
        body = body.cut(cyl_z(zt - P.INSERT_M3[1], zt + 0.1, bx, by, P.INSERT_M3[0] / 2))
    for bx, by in P.INTERFACE_BOLTS:  # bay transition: M3 inserts from below
        body = body.cut(cyl_z(zb0 - 0.1, zb0 + P.INSERT_M3[1], bx, by, P.INSERT_M3[0] / 2))
    return body.clean()


# Palm v2 (the owner's Fusion "Palm v2" / palm_chassis, the 2026-12-04 palm): 4 x M3 at (+-19, -7.5 / +7) from the
# wrist centre, a 16 x 16 window (r 2) for the sheaths, no clamp pocket. Same base face (z 15), same bay interface.
PALM_V2_BOLTS = [(-19.0, -7.5), (-19.0, 7.0), (19.0, -7.5), (19.0, 7.0)]
PALM_V2_WINDOW = (10.0, 8.0, 2.0)  # half x, half y, corner r (20 x 16: widened 2026-12-13; Palm v2 itself is 19 x 16)
COL_HALF_V2 = COL_HALF  # as built in Fusion (2026-12-13): the same column, only the top changed


def make_spacer_palm_v2():
    """The spacer for Palm v2: the same comb plate and column, the top a solid plate (z 9.5..15) with Palm v2's
    window and bolt inserts. The 9 x 4 sheaths converge from the comb into the 16 x 16 window over the column."""
    X, (yf, yb) = P.SHELL_HALF_X, P.SHELL_Y
    zb0, zb1 = P.FRAME_Z_BOTTOM, P.Z_COMB
    zt = P.FLANGE_Z[1]
    hx, hy = COL_HALF_V2
    outer = prism("z", zb1 - 0.01, zt, rrect_pts(hx, hy, COL_R))
    inner = prism("z", zb1 - 1, P.FLANGE_Z[0], rrect_pts(hx - COL_T, hy - COL_T, COL_R - 1.0))
    bosses = [cyl_z(zb1 - 0.01, zb0 + P.INSERT_M3[1] + 1.2, bx, by, P.INSERT_M3[0] / 2 + 1.6) for bx, by in P.INTERFACE_BOLTS]
    xi, xo, yi0, yi1, yo0, yo1, zf = Wr.pocket_box()  # the filled pocket block (as in Fusion), cut by the window
    body = fuse(box(-X, X, yf, yb, zb0, zb1), outer.cut(inner), box(-xo, xo, yo0, yo1, zf, zt), *bosses)
    wx, wz0, wz1 = WINDOW
    for sy in (-1, 1):
        y0, y1 = sorted((sy * (hy - COL_T - 0.5), sy * (hy + 1)))
        body = body.cut(box(-wx, wx, y0, y1, wz0 + wx, wz1 - wx))
        for z in (wz0 + wx, wz1 - wx):
            body = body.cut(cyl_y(y0, y1, 0.0, z, wx))
    whx, why, wr = PALM_V2_WINDOW
    body = body.cut(prism("z", zf - 1, zt + 1, rrect_pts(whx, why, wr)))
    for c in K.bundle_cells():
        body = body.cut(cyl_z(zb0 - 0.1, zb1 + 0.1, c[0], c[1], P.COMB_HOLE / 2))
    for bx, by in PALM_V2_BOLTS:  # palm: M3 inserts from the top
        body = body.cut(cyl_z(zt - P.INSERT_M3[1], zt + 0.1, bx, by, P.INSERT_M3[0] / 2))
    for bx, by in P.INTERFACE_BOLTS:  # bay transition: M3 inserts from below
        body = body.cut(cyl_z(zb0 - 0.1, zb0 + P.INSERT_M3[1], bx, by, P.INSERT_M3[0] / 2))
    return body.clean()


def make_plug(s: int = 1):
    """Three walls in the module opening (outer wall + front and back walls) and a lip on each side (an L in
    section; owner 2026-12-14): the outer wall and the lips follow the shell's outer face, flush with it, the lips
    lying in the shell's rebates beside the opening (FA.plug_rebates), so the plug drops in from outside, locates
    itself and the forearm reads as one smooth surface. 4 x M2 x 8 self-tapping through the lips into bosses inside
    the transition (FA.plug_screws), clear of the side vents; the lips have the shell's vent slots."""
    x0, x1, y0, y1, _, _ = P.MODULE_CUT
    g, t = PLUG_GAP, PLUG_T
    xa = x0 + g
    ya, yb = y0 + g, y1 - g
    z0, z1 = PLUG_BOTTOM, PLUG_TOP
    dz = cq.Vector(0, 0, FA.BAY_Z0)  # bay frame -> wrist frame
    env = FA.shell_envelope().translate(dz)

    def skin(depth: float, ylo: float, yhi: float):
        return box(25.0, 60.0, ylo, yhi, z0, z1).intersect(env.cut(FA.shell_envelope(depth).translate(dz)))

    p = fuse(
        skin(t, ya, yb),  # outer wall, flush with the shell
        FA.side_lips(z0 - FA.BAY_Z0, z1 - FA.BAY_Z0, abs(ya) - 1.0).translate(dz),  # lips in the shell's rebates
        box(xa, 60.0, ya, ya + t, z0, z1).intersect(env),
        box(xa, 60.0, yb - t, yb, z0, z1).intersect(env),
    )
    p = p.clean()
    return p if s > 0 else Wr.mirror_x(p)


def load(path: Path):
    wp = cq.importers.importStep(str(path))
    s = cq.Compound.makeCompound(wp.vals()) if len(wp.vals()) > 1 else wp.val()
    return s.moved(cq.Location(cq.Vector(-P.W[0], -P.W[1], -P.W[2])))


def overlap(a, b) -> float:
    """Common volume, solid by solid; pairs whose bounding boxes don't meet are skipped (they can't overlap), so the
    exact boolean only runs where two parts are really close. -1 if a boolean fails."""
    tot, ba = 0.0, a.BoundingBox()
    for o in b.Solids():
        bo = o.BoundingBox()
        lo = [max(ba.xmin, bo.xmin), max(ba.ymin, bo.ymin), max(ba.zmin, bo.zmin)]
        hi = [min(ba.xmax, bo.xmax), min(ba.ymax, bo.ymax), min(ba.zmax, bo.zmax)]
        if any(h - l <= 0 for l, h in zip(lo, hi)):
            continue
        try:
            tot += a.intersect(o).Volume()
        except Exception:  # noqa: BLE001
            return -1.0
    return tot


def sheath_clearance(part, z_max: float = 1e9) -> float:
    """Smallest gap (mm) between a part and the 32 q = 0 sheaths: distance to each tube's centre line minus its radius.
    (2026-12-22: before, the swept tubes were intersected with the part; the kernel needed > 10 min for tubes lying in
    snug comb holes, and 8 of the 32 sweeps failed and were left out.) z_max: only the tubes below this height."""
    gaps = []
    for tube in K.bundle_tubes(0.0, 0.0, 25):
        pts = [cq.Vector(*map(float, q)) for q in tube if q[2] <= z_max]
        gaps.append(part.distance(cq.Wire.makePolygon(pts)) - P.TUBE_OD / 2)
    return min(gaps)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    only = sys.argv[1:]  # e.g. `palm_v2`: build only that spacer (and keep the other outputs as they are)
    makers = {
        "wrist_spacer": make_spacer,
        "wrist_spacer_palm_v2": make_spacer_palm_v2,
        "side_plug_R": lambda: make_plug(1),
        "side_plug_L": lambda: make_plug(-1),
    }
    if only:
        makers = {k: v for k, v in makers.items() if any(k.endswith(o) for o in only)}
    parts = {k: f() for k, f in makers.items()}
    report = {}
    for k, s in parts.items():
        report[k] = {
            "valid": s.isValid(),
            "volume_mm3": round(s.Volume(), 1),
            "mass_g_petg": round(s.Volume() * 1.27e-3, 1),
        }
        print(k, report[k])
    # neighbours: the bay parts, the palm, the clamp stack, the q = 0 sheaths
    others = {}
    for f in (
        "lane_plate",
        "transition",
        "spine",
        "frame_A",
        "frame_B",
        "cover_L",
        "cover_R",
        "transition_cover",
    ):
        p = FORE / f"{f}.step"
        if p.exists():
            others[f] = load(p)
    palm = Wr.load_palm() if "wrist_spacer" in parts else None  # the repo palm; Palm v2 sits on z >= 15 (Fusion)
    if palm is not None:
        others["palm_chassis"] = palm
    others.update(Wr.make_clamp_plates())
    clashes = {}
    for k, s in parts.items():
        for n, o in others.items():
            if k.startswith("wrist_spacer") and n.startswith("clamp_"):
                continue  # the stack is pressed into the pocket along y (CLAMP_PRESS), exactly as in the palm flange
            t0 = time.perf_counter()
            v = overlap(s, o)
            if (dt := time.perf_counter() - t0) > 3:
                print(f"  {k} x {n}: {dt:.0f} s", flush=True)
            if v != 0.0 and v > 0.05 or v < 0:
                clashes[f"{k} x {n}"] = round(v, 3)
    for k, s in parts.items():
        # Palm v2's own window is narrower than the modelled 9 x 4 bundle (its sheaths converge in the column), so
        # that spacer is only compared below the window block
        gap = sheath_clearance(s, Wr.pocket_box()[-1] - 2.0 if k == "wrist_spacer_palm_v2" else 1e9)
        report[k]["sheath_gap_mm"] = round(gap, 2)
        print(k, "sheath gap", round(gap, 2))
        if gap < 0:
            clashes[f"{k} x sheaths (mm gap)"] = round(gap, 3)
    for a in ("wrist_spacer", "wrist_spacer_palm_v2"):
        for b in ("side_plug_R", "side_plug_L"):
            if a not in parts or b not in parts:
                continue
            v = overlap(parts[a], parts[b])
            if v > 0.05:
                clashes[f"{a} x {b}"] = round(v, 3)
    print("clashes (mm3 > 0.05):", clashes or "none")
    old = json.loads((OUT / "summary.json").read_text()) if (OUT / "summary.json").exists() else {}
    old_clashes = {c: v for c, v in old.get("clashes", {}).items() if not any(c.startswith(k + " ") for k in parts)}
    report = {**old, **report, "clashes": {**old_clashes, **clashes}}
    w = cq.Vector(*P.W)
    for k, s in parts.items():
        sw = s.translate(w)
        cq.exporters.export(sw, str(OUT / f"{k}.step"))
        cq.exporters.export(sw, str(OUT / f"{k}.stl"), tolerance=0.05, angularTolerance=0.2)
    (OUT / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print("->", OUT)


if __name__ == "__main__":
    main()
