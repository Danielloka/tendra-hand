"""Spools-outside forearm CAD (concept study, 2026-12-19): levels, face covers, top plate, bottom cap, transition.

Run:  uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python \
          hardware/cad/forearm_outside/build.py --parts      (printed parts, ~1 min)
      ... build.py --asm                                       (assembly + display + summary)

Outputs in out/ (V1 world frame, like the palm, wrist and the other forearms):
  parts/<name>.step/.stl   one copy of every printed part, in place: level (level 0), cover (+X face), top_plate,
                           bottom_cap, transition
  assembly.step            printed parts (all copies), servos + spool units, tubes and strands
  display/*.stl            for views
Read params.py first (concept, frames), then layout.py (module path, fan).
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import layout as L  # noqa: E402
import params as P  # noqa: E402

OUT = HERE / "out"
SPOOL_PARTS = HERE.parent / "forearm" / "out" / "parts"
SPOOL_FILES = ["hls3606m", "horn", "hub", "tensioner", "tip_bearing"]
W = np.array(P.W)
GRIP_BORE, STRAND_BORE, PILOT = 2.1, 1.2, 1.8
HOLE_M2 = 2.4  # clearance in the covers


# -----------------------------------------------------------------------------------------------------
# helpers
# -----------------------------------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(p0, d, r) -> cq.Shape:
    d = np.asarray(d, float)
    h = float(np.linalg.norm(d))
    return cq.Solid.makeCylinder(r, h, cq.Vector(*map(float, p0)), cq.Vector(*(d / h)))


def rz(shape, k: int):
    return shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90.0 * k) if k % 4 else shape


def tz(shape, z: float):
    return shape.translate(cq.Vector(0, 0, z))


def union(shapes):
    shapes = [s for s in shapes if s is not None]
    out = shapes[0]
    if len(shapes) > 1:
        out = out.fuse(*shapes[1:]).clean()
    return out


def rounded_rect_wire(hx, y0, y1, z, r):
    f = cq.Sketch().rect(2 * hx, y1 - y0).vertices().fillet(r)
    return f._faces.Faces()[0].outerWire().translate(cq.Vector(0, (y0 + y1) / 2, z))


def rounded_square(half, r, z0, z1):
    return (
        cq.Workplane("XY", origin=(0, 0, z0))
        .rect(2 * half, 2 * half)
        .extrude(z1 - z0)
        .edges("|Z")
        .fillet(r)
        .val()
    )


def to_world(shape):
    return shape.translate(cq.Vector(*W))


def sweep_tube(pts, r):
    pts = np.asarray(pts, float)
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 0.4:
            keep.append(i)
    pts = pts[keep]
    if len(pts) == 2:
        return cyl(pts[0], pts[1] - pts[0], r)
    try:
        path = cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*p) for p in pts])])
        t0 = pts[1] - pts[0]
        prof = cq.Wire.makeCircle(r, cq.Vector(*pts[0]), cq.Vector(*(t0 / np.linalg.norm(t0))))
        return cq.Solid.sweep(prof, [], path, True, True)
    except Exception:  # noqa: BLE001
        segs = [cyl(a, b - a, r) for a, b in zip(pts[:-1], pts[1:]) if np.linalg.norm(b - a) > 1e-3]
        return cq.Compound.makeCompound(segs)


# -----------------------------------------------------------------------------------------------------
# bought parts (S0, level-local)
# -----------------------------------------------------------------------------------------------------
def servo_loc() -> cq.Location:
    """Servo frame -> S0: origin on the shaft at the case top, z = shaft (+x), x = toward the case's long end (+y)."""
    return cq.Location(
        cq.Plane(origin=(P.CASE_TOP_X, P.SHAFT_Y, 0), xDir=(0, 1, 0), normal=(1, 0, 0))
    )


def spool_unit_s0():
    loc = servo_loc()
    return [
        (f"{i + 1}_{n}", cq.importers.importStep(str(SPOOL_PARTS / f"{n}.step")).val().moved(loc))
        for i, n in enumerate(SPOOL_FILES)
    ]


# -----------------------------------------------------------------------------------------------------
# the level (S0 features, turned 4 times)
# -----------------------------------------------------------------------------------------------------
S = P.SKIN
ZL0, ZL1 = -P.PITCH / 2, P.PITCH / 2


def block_s0(side: str) -> tuple:
    """Stop block of one strand (S0, level-local): solid prism (from the skin out to 2.3 past the groove plane) and
    its bores (1.2 strand hole through the 1.5 shoulder, 2.1 grip for 6 mm)."""
    m = L.MOD
    b0, b1 = m["block"]
    d = m["dir"]
    n = np.array([d[1], -d[0]]) * P.BLOCK_W / 2
    quad = [b0 + n, b1 + n, b1 - n, b0 - n]
    sg = P.SIDE[side]
    pts = [(P.SHAFT_Y + sg * q[0], q[1]) for q in quad]
    x0, x1 = S[1], P.G[side] + P.BLOCK_W / 2
    prism = cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0).val()
    # above the level's top the block hangs over the next level's skin: keep 0.15 off it
    prism = prism.cut(box(S[1] - 1, S[1] + 0.15, -50, 50, ZL1 - 0.05, 50))
    a0 = L.face_to_s0(m["block"][0], side)[0]
    a_sh = L.face_to_s0(m["block"][0] + P.STOP_SHOULDER * d, side)[0]
    a1 = L.face_to_s0(m["block"][1], side)[0]
    ax = (a1 - a0) / np.linalg.norm(a1 - a0)
    bores = [
        cyl(a0 - 0.5 * ax, (a_sh - a0) + 0.5 * ax, STRAND_BORE / 2),
        cyl(a_sh, (a1 - a_sh) + 0.5 * ax, GRIP_BORE / 2),
    ]
    return prism, bores


def post_s0() -> cq.Shape:
    """Corner post (+x, +y corner): carries the stacking rod and the cover screws. Leaves 0.8 to the outermost
    A tube (y <= 38.8 at x 38.1 .. 40.1)."""
    lo = S[1]
    p = union([box(30.0, P.COVER_IN, P.POST0, P.COVER_IN, ZL0, ZL1),  # along the +Y face (no tubes at x > 8)
               box(30.0, lo + 0.01, lo - 0.01, P.POST0, ZL0, ZL1),  # joins the +Y wall / the floor
               box(41.5, P.COVER_IN, lo, P.POST0, ZL0, ZL1)])
    return p.intersect(rounded_square(P.COVER_IN, P.CORNER_R - P.COVER_T, ZL0 - 1, ZL1 + 1))


def post_holes_s0() -> list:
    r = P.ROD
    u = P.COVER_SCREW_U
    return [
        cyl((r, r, ZL0 - 1), (0, 0, P.PITCH + 2), P.ROD_HOLE / 2),
        cyl((P.COVER_IN + 0.01, u, 0), (-8.0, 0, 0), PILOT / 2),  # +X cover
        cyl((u, P.COVER_IN + 0.01, 0), (0, -8.0, 0), PILOT / 2),
    ]  # +Y cover


def pillar_s0() -> cq.Shape:
    pl = P.PILLAR
    y0, y1 = P.SHAFT_Y - pl["dy"], P.SHAFT_Y + pl["dy"]
    neck = box(S[1], pl["head_x"][0] + 0.01, y0, y1, *pl["neck_z"])
    head = box(pl["head_x"][0], pl["head_x"][1], y0, y1, *pl["head_z"])
    return union([neck, head])


def level() -> cq.Shape:
    """One level (level-local): floor, tab pads, 4 face walls (window + pocket), 8 stop blocks, 4 pillars, 4 corner
    posts. Prints floor down."""
    fz = P.FLOOR_Z
    floor = union(
        [box(-S[1], S[1], -S[1], S[1], *fz)]
        + [rz(post_s0(), d).intersect(box(-60, 60, -60, 60, *fz)) for d in range(4)]
    )
    parts = [floor]
    cuts = [box(-P.CH, P.CH, -P.CH, P.CH, fz[0] - 1, fz[1] + 1)]
    ty = (P.CASE_Y[0] + P.CASE_Y[1]) / 2
    for d in range(4):
        skin = box(S[0], S[1], -S[1], S[1], ZL0, ZL1)
        pads = [
            box(
                P.PAD_X[0],
                P.PAD_X[1],
                P.CASE_Y[0] - P.TAB_OUT,
                P.CASE_Y[0],
                fz[1] - 0.01,
                P.CASE_W / 2,
            ),
            box(
                P.PAD_X[0],
                P.PAD_X[1],
                P.CASE_Y[1],
                P.CASE_Y[1] + P.TAB_OUT,
                fz[1] - 0.01,
                P.CASE_W / 2,
            ),
        ]
        blocks = []
        for side in ("A", "B"):
            prism, bores = block_s0(side)
            blocks.append(prism)
            cuts += [rz(b, d) for b in bores]
        parts += [rz(s, d) for s in [skin, *pads, *blocks, pillar_s0(), post_s0()]]
        wz = P.WINDOW[1]
        c = [
            box(S[0] - 0.5, S[1] + 0.5, P.WINDOW[0], 60, -wz, wz),  # own servo out through here
            box(
                S[0] - 0.5, S[1] + 0.5, -60, -(P.TAB_X[0] - 0.5), -wz, wz
            ),  # the neighbour's tab path
            cyl((S[0] - 0.5, P.SHAFT_Y, 0), (S[1] - S[0] + 1, 0, 0), P.POCKET_R),
        ]
        for yy in (ty - P.TAB_HOLE_PITCH / 2, ty + P.TAB_HOLE_PITCH / 2):
            for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
                c.append(cyl((P.PAD_X[1] + 0.01, yy, zz), (-7.0, 0, 0), PILOT / 2))
        pl = P.PILLAR
        c.append(
            cyl((pl["head_x"][1] + 0.01, P.SHAFT_Y, sum(pl["neck_z"]) / 2), (-6.5, 0, 0), PILOT / 2)
        )
        c += post_holes_s0()
        cuts += [rz(x, d) for x in c]
    lv = union(parts)
    # the window cut must not take the own blocks / pillar: they are above the window band anyway (z >= 9)
    return lv.cut(union(cuts))


def top_plate() -> cq.Shape:
    """Closes the top level (level-3 local z 12.5 .. 16.5) and carries the wrist's two actuator modules on hollow
    stands (STACK_DROP tall)."""
    z0, z1 = ZL1, ZL1 + P.TOP_PLATE_T
    p = union(
        [box(-S[1], S[1], -S[1], S[1], z0, z1)]
        + [
            rz(
                post_s0()
                .translate(cq.Vector(0, 0, P.PITCH))
                .intersect(box(-60, 60, -60, 60, z0, z1)),
                d,
            )
            for d in range(4)
        ]
    )
    # stands for the wrist's two actuator modules: hollow boxes from the plate to the modules' floor (wrist -130),
    # inside the modules' footprint (MODULE_CUT less 0.5)
    mc = P.WP.MODULE_CUT
    zs = L.MODULE_FLOOR - L.LEVEL_Z[-1]
    stands = []
    for sx in (-1, 1):
        a, b_ = sorted((sx * (mc[0] + 0.5), sx * (mc[1] - 0.5)))
        o = box(a, b_, mc[2] + 0.5, mc[3] - 0.5, z0, zs)
        i = box(a + P.STAND_T, b_ - P.STAND_T, mc[2] + 0.5 + P.STAND_T, mc[3] - 0.5 - P.STAND_T, z1, zs + 1)
        stands.append(o.cut(i))
    p = union([p] + stands)
    cuts = [box(-P.CH, P.CH, -P.CH, P.CH, z0 - 1, z1 + 1)]
    for d in range(4):
        cuts.append(rz(cyl((P.ROD, P.ROD, z0 - 1), (0, 0, 10), P.ROD_HOLE / 2), d))
    return p.cut(union(cuts))


def cover() -> cq.Shape:
    """Face cover (+X face, wrist frame z): plate over the whole face, the 4 MR128ZZ bosses (tip bearings), 3 screws
    into the pillars, 4 into the corner posts (levels 0 and 3). Owns its +y corner (pinwheel: one part x 4)."""
    zb, zt = L.BOTTOM, L.TOP_PLATE[1]
    x0, x1 = P.COVER_IN, P.HALF
    plate = box(x0, x1, -P.COVER_IN, P.HALF, zb, zt).intersect(
        rounded_square(P.HALF, P.CORNER_R, zb - 1, zt + 1)
    )
    bx0 = P.CASE_TOP_X + P.BOSS_Z[0]
    parts = [plate]
    cuts = []
    for k, zc in enumerate(L.LEVEL_Z):
        parts.append(cyl((bx0, P.SHAFT_Y, zc), (x0 - bx0 + 0.01, 0, 0), P.BOSS_D / 2))
        cuts.append(
            cyl((bx0 - 0.01, P.SHAFT_Y, zc), (P.TIP_BEARING["B"] + 0.01, 0, 0), P.BEAR_POCKET_D / 2)
        )
        cuts.append(cyl((bx0, P.SHAFT_Y, zc), (x1 - bx0 + 1, 0, 0), P.SHOULDER_HOLE_D / 2))
        if k < P.N_LEVELS - 1:
            cuts.append(
                cyl(
                    (x1 + 0.1, P.SHAFT_Y, zc + sum(P.PILLAR["neck_z"]) / 2),
                    (-(P.COVER_T + 0.2), 0, 0),
                    HOLE_M2 / 2,
                )
            )
        if k in (0, P.N_LEVELS - 1):
            for u in (-P.COVER_SCREW_U, P.COVER_SCREW_U):
                cuts.append(cyl((x1 + 0.1, u, zc), (-(P.COVER_T + 0.2), 0, 0), HOLE_M2 / 2))
        # vent slots beside each boss (warm air from the servo windows)
        for yv in (-24.0, -20.0, 30.0, 34.0):
            cuts.append(box(x0 - 1, x1 + 1, yv, yv + 2.0, zc - 8.0, zc + 8.0))
    return union(parts).cut(union(cuts))


def bottom_cap() -> cq.Shape:
    """Under level 0 (wrist z): 5 mm plate with the cable exit, the rod nuts and a rim the covers stand on."""
    z1 = L.BOTTOM
    z0 = z1 - 5.0
    c = rounded_square(P.HALF, P.CORNER_R, z0, z1)
    cuts = [box(-P.CH, P.CH, -P.CH, P.CH, z0 - 1, z1 + 1)]
    for d in range(4):
        cuts.append(rz(cyl((P.ROD, P.ROD, z0 - 1), (0, 0, 7), P.ROD_HOLE / 2), d))
        cuts.append(
            rz(
                cq.Workplane("XY", origin=(P.ROD, P.ROD, z0 - 1))
                .polygon(6, 6.4)
                .extrude(3.5)
                .val(),
                d,
            )
        )
        for i in range(-2, 3):  # intake slots under each face's spools
            cuts.append(
                rz(box(40.0, 52.0, P.SHAFT_Y + 5 * i - 1, P.SHAFT_Y + 5 * i + 1, z0 - 1, z1 + 1), d)
            )
    return c.cut(union(cuts))


def transition() -> cq.Shape:
    """Shell from the top plate (wrist z -130) to the wrist interface (-68), open at the sides for the actuator
    modules, top flange with the 4 M3 bolts (as the radial study's)."""
    z0, z1 = L.TOP_PLATE[1], P.WP.FRAME_Z_BOTTOM
    t = P.WP.SHELL_T
    y0t, y1t = P.WP.SHELL_Y
    hx1 = P.WP.SHELL_HALF_X
    outer = cq.Solid.makeLoft(
        [
            rounded_rect_wire(P.HALF, -P.HALF, P.HALF, z0, P.CORNER_R),
            rounded_rect_wire(hx1, y0t, y1t, z1, 3.0),
        ]
    )
    inner = cq.Solid.makeLoft(
        [
            rounded_rect_wire(P.HALF - t, -P.HALF + t, P.HALF - t, z0 - 0.01, P.CORNER_R - t),
            rounded_rect_wire(hx1 - t, y0t + t, y1t - t, z1 + 0.01, 1.0),
        ]
    )
    sh = outer.cut(inner)
    mc = P.WP.MODULE_CUT
    for sx in (-1, 1):
        a, b = sorted((sx * mc[0], sx * (mc[1] + 6)))
        sh = sh.cut(box(a, b, mc[2], mc[3], L.MODULE_FLOOR - 1, z1 + 1))  # open beside the modules only
    fl = (
        cq.Workplane("XY", origin=(0, (y0t + y1t) / 2, z1 - 4))
        .rect(2 * hx1 - 2 * t + 0.02, (y1t - y0t) - 2 * t + 0.02)
        .extrude(4)
        .val()
    )
    io = P.WP.INTERFACE_OPEN
    fl = fl.cut(box(-io[0], io[0], -io[1], io[1], z1 - 5, z1 + 1))
    for sx in (-1, 1):
        a, b = sorted((sx * mc[0], sx * (mc[1] + 6)))
        fl = fl.cut(box(a, b, mc[2], mc[3], z1 - 5, z1 + 1))
    for bx, by in P.WP.INTERFACE_BOLTS:
        fl = fl.cut(cyl((bx, by, z1 - 5), (0, 0, 6), 1.7))
    # base: 4 M2 into the corner posts' tops (through a 3 mm foot ring)
    foot = rounded_square(P.HALF, P.CORNER_R, z0, z0 + 3.0).cut(
        rounded_square(P.HALF - 4.0, 4.0, z0 - 1, z0 + 4)
    )
    for d in range(4):
        foot = foot.cut(rz(cyl((P.ROD, P.ROD, z0 - 1), (0, 0, 5), 3.5), d))  # room for the rod nut
    return union([sh, fl, foot])


# -----------------------------------------------------------------------------------------------------
# assembly
# -----------------------------------------------------------------------------------------------------
def tubes_strands_world() -> tuple[list, list]:
    sl = L.slots()
    fan, _ = L.fan_routes(sl)
    a = L.load_assignment(sl)
    strands, tubes = [], []
    for s in sl:
        joint, flip = a[s["name"]]
        names = (joint + "_flex", joint + "_ext")[:: -1 if flip else 1]
        for side, nm in zip(("A", "B"), names):
            strands.append(s[side]["strand"])
            tubes.append(np.vstack([s[side]["tube"], fan[nm][1:]]))
    return strands, tubes


def export(shape, name, folder):
    folder.mkdir(parents=True, exist_ok=True)
    w = to_world(shape)
    cq.exporters.export(w, str(folder / f"{name}.step"))
    cq.exporters.export(w, str(folder / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)


def printed_parts() -> dict:
    return {
        "level": tz(level(), L.LEVEL_Z[0]),
        "cover": cover(),
        "top_plate": tz(top_plate(), L.LEVEL_Z[-1]),
        "bottom_cap": bottom_cap(),
        "transition": transition(),
    }


def main():
    t0 = time.time()
    force = "--force" in sys.argv
    if "--parts" in sys.argv:
        for n, fn in [
            ("level", lambda: tz(level(), L.LEVEL_Z[0])),
            ("cover", cover),
            ("top_plate", lambda: tz(top_plate(), L.LEVEL_Z[-1])),
            ("bottom_cap", bottom_cap),
            ("transition", transition),
        ]:
            f = OUT / "parts" / f"{n}.step"
            if f.exists() and not force:
                continue
            s = fn()
            print(
                n,
                "valid",
                s.isValid(),
                "solids",
                len(s.Solids()),
                round(s.Volume() / 1000, 1),
                "cm3",
                round(time.time() - t0, 1),
                flush=True,
            )
            export(s, n, OUT / "parts")
    if "--asm" in sys.argv:
        imp = lambda n: (
            cq.importers.importStep(str(OUT / "parts" / f"{n}.step"))
            .val()
            .translate(cq.Vector(*-W))
        )  # noqa: E731
        lv, cv, tp = imp("level"), imp("cover"), imp("top_plate")
        shapes = []
        for k, z in enumerate(L.LEVEL_Z):
            shapes.append(lv.translate(cq.Vector(0, 0, z - L.LEVEL_Z[0])))
        shapes += [rz(cv, d) for d in range(4)] + [tp, imp("bottom_cap"), imp("transition")]
        su = spool_unit_s0()
        bought = []
        for z in L.LEVEL_Z:
            for d in range(4):
                bought += [rz(tz(s, z), d) for _, s in su]
        strands, tubes = tubes_strands_world()
        disp = OUT / "display"
        disp.mkdir(parents=True, exist_ok=True)
        tube_sh = [sweep_tube(t, P.TUBE_OD / 2) for t in tubes]
        strand_sh = [cyl(s[0], s[-1] - s[0], 0.2) for s in strands]
        for n, shs in (("tubes", tube_sh), ("strands", strand_sh), ("bought", bought)):
            cq.exporters.export(
                to_world(cq.Compound.makeCompound(shs)),
                str(disp / f"{n}.stl"),
                tolerance=0.1,
                angularTolerance=0.3,
            )
        asm = cq.Compound.makeCompound([to_world(s) for s in shapes + bought + tube_sh + strand_sh])
        cq.exporters.export(asm, str(OUT / "assembly.step"))
        _, m = L.fan_routes()
        summ = {"layout": L.report(), "fan": m, "build_s": round(time.time() - t0)}
        (OUT / "summary.json").write_text(json.dumps(summ, indent=1, default=float))
        print(json.dumps(summ, indent=1, default=float))


if __name__ == "__main__":
    main()
