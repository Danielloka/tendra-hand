"""Bending rig for the finger wires: one real tray, turned by a micro servo. Seven prints, 1 x MR128ZZ, 2 x M3 x 30, 2 x M2 x 8, 3 x M2 x 6.

uv run --no-project --with cadquery python hardware/cad/wire_tray/rig.py     # builds, checks, writes out/*.stl + .step
"""

import json
import math
from pathlib import Path

import cadquery as cq
import params as p

HERE = Path(__file__).parent


def cyl(r: float, z0: float, z1: float) -> cq.Workplane:
    return cq.Workplane("XY", (0, 0, z0)).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY", ((x0 + x1) / 2, (y0 + y1) / 2, z0)).rect(x1 - x0, y1 - y0).extrude(z1 - z0)


def hole(x, y, d, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY", (x, y, z0)).circle(d / 2).extrude(z1 - z0)


def groove(length: float, z0: float, z1: float) -> cq.Workplane:
    """Wire groove from the origin along +y, its mouth flared by two arcs so no wire bends over a sharp edge."""
    w, e = p.GROOVE / 2, p.EDGE
    c = e * math.sqrt(0.5)
    return (
        cq.Workplane("XY", (0, 0, z0))
        .moveTo(-w - e, -0.5)
        .lineTo(-w - e, 0)
        .threePointArc((-w - e + c, e - c), (-w, e))
        .lineTo(-w, length)
        .lineTo(w, length)
        .lineTo(w, e)
        .threePointArc((w + e - c, e - c), (w + e, 0))
        .lineTo(w + e, -0.5)
        .close()
        .extrude(z1 - z0)
    )


def fixed(s: cq.Workplane) -> cq.Workplane:
    """Along +y from the origin -> along the wires as they leave the fixed clamp."""
    return s.rotate((0, 0, 0), (0, 0, 1), p.PARENT_DEG - 90).translate((*p.PARENT, 0))


def base() -> cq.Workplane:
    zb = -p.PED - p.PLATE
    s = box(-36, 22, -26, 24, zb, -p.PED)
    s = s.union(cyl(p.R_OUT, -p.PED, p.Z_WALL))
    s = s.union(fixed(box(-6.5, 6.5, 0, 18, -p.PED, p.Z_WALL)))
    s = s.cut(cyl(p.R_IN, p.Z_FLOOR, 9))
    # the wall is open where the moving arm sweeps
    a = math.degrees(math.atan2(p.CHILD[1], p.CHILD[0]))
    a0, a1 = a + p.Q[0] - 45, a + p.Q[1] + 45
    pts = [(12 * math.cos(math.radians(a0 + (a1 - a0) * i / 12)), 12 * math.sin(math.radians(a0 + (a1 - a0) * i / 12))) for i in range(13)]
    s = s.cut(cq.Workplane("XY", (0, 0, p.Z_FLOOR)).polyline([(0, 0), *pts]).close().extrude(9))
    s = s.cut(fixed(groove(30, p.Z_FLOOR, 9)))
    for x in (-4, 4):
        s = s.cut(fixed(hole(x, 12, p.PILOT2, p.Z_WALL - p.TAP_DEPTH, 9)))
    for x, w in p.POSTS:
        s = s.union(box(x - w / 2, x + w / 2, -p.POST_Y / 2, p.POST_Y / 2, -p.PED, p.Z_BEAM))
        s = s.cut(hole(x, 0, p.M3, zb - 1, p.Z_BEAM + 1))
        s = s.cut(cq.Workplane("XY", (x, 0, zb)).polygon(6, p.M3_NUT).extrude(4))
    for x in (6, 12):  # cable tie: the wires' way out
        s = s.cut(box(x, x + 2, -23, -19, zb - 1, 0))
    return s


def fixed_clamp() -> cq.Workplane:
    s = box(-6.5, 6.5, 6.5, 18, p.Z_WALL, p.Z_WALL + p.CLAMP_T)
    s = s.union(box(-p.RIB_W / 2, p.RIB_W / 2, 9, 17, p.Z_WALL - p.RIB, p.Z_WALL + 0.1))
    for x in (-4, 4):
        s = s.cut(hole(x, 12, p.SCREW2, 0, 9))
    return fixed(s).cut(cyl(p.R_OUT + 0.6, 0, 9))


def lid() -> cq.Workplane:
    z0 = p.Z_WALL + p.RIG_GAP
    top = p.Z_BEAM - 1.0
    cx, cy = p.CHILD
    zc = p.Z_FLOOR + p.RIG_GAP  # the arm reaches down beside the wires
    s = cyl(p.R_OUT, z0, top)
    arm = box(cx - p.ARM_W / 2, cx + p.ARM_W / 2, cy, p.ARM_R, zc, top)
    s = s.union(arm).cut(groove(40, zc - 1, zc + p.WIRE).translate((cx, cy, 0)))
    for x in (-3, 3):
        s = s.cut(hole(cx + x, 15.5, p.PILOT2, zc - 1, top + 1))
    s = s.union(cyl(4.75, top, p.Z_BEAM - 0.5)).union(cyl(p.HUB / 2, top, p.Z_BEAM - 0.5 + p.BRG_W - 0.1))
    return s.cut(hole(0, 0, p.PILOT2, z0 + 1.2, 20))


def arm_clamp() -> cq.Workplane:
    cx = p.CHILD[0]
    zc = p.Z_FLOOR + p.RIG_GAP
    s = box(cx - p.ARM_W / 2, cx + p.ARM_W / 2, 11.5, p.ARM_R, zc - p.CLAMP_T, zc)
    s = s.union(box(cx - p.RIB_W / 2, cx + p.RIB_W / 2, 12.5, 19, zc - 0.1, zc + p.RIB))
    for x in (-3, 3):
        s = s.cut(hole(cx + x, 15.5, p.SCREW2, -9, 9))
    return s


def bridge() -> cq.Workplane:
    x0, x1 = p.POSTS[1][0] - p.POSTS[1][1] / 2, p.POSTS[0][0] + p.POSTS[0][1] / 2
    s = box(x0, x1, -p.POST_Y / 2, p.POST_Y / 2, p.Z_BEAM, p.Z_BEAM + p.BEAM).union(cyl(9, p.Z_BEAM, p.Z_BEAM + p.BEAM))
    s = s.cut(cyl(p.BRG_OD / 2 + p.BRG_FIT / 2, 0, p.Z_BEAM - 0.5 + p.BRG_W)).cut(cyl(5.4, 0, 20))
    for x, _ in p.POSTS:
        s = s.cut(hole(x, 0, p.M3, 0, 20))
    return s


Z_DOG = p.Z_BEAM - 0.5 + p.BRG_W


def dog() -> cq.Workplane:
    """Sits on the bearing's inner ring, holds the lid up with one screw, and is pushed round by the servo's horn."""
    z = Z_DOG + 1.4
    s = cyl(4.5, Z_DOG, z).union(cyl(p.HORN_LEN / 2, z, z + 7))
    s = s.cut(box(-20, 20, -p.HORN_W / 2, p.HORN_W / 2, z + 2, 40))
    return s.cut(hole(0, 0, p.SCREW2, 0, 40)).cut(hole(0, 0, 4.4, z + 0.5, 40))


Z_DECK = Z_DOG + 1.4 + 4.5 + p.TAB_TO_HORN  # the tabs rest here


def deck() -> cq.Workplane:
    x0, x1 = p.POSTS[1][0] - p.POSTS[1][1] / 2, p.POSTS[0][0] + p.POSTS[0][1] / 2
    s = box(x0, x1, -10, 10, Z_DECK - 4, Z_DECK)
    for x, w in p.POSTS:
        s = s.union(box(x - w / 2, x + w / 2, -p.POST_Y / 2, p.POST_Y / 2, p.Z_BEAM + p.BEAM, Z_DECK))
        s = s.cut(hole(x, 0, p.M3, 0, 60)).cut(hole(x, 0, p.M3_HEAD, m3_seat(), 60))
    e = p.SERVO_AXIS + 0.2
    s = s.cut(box(e - p.SERVO_L, e, -p.SERVO_W / 2, p.SERVO_W / 2, 0, 60))
    mid = p.SERVO_AXIS - (p.SERVO_L - 0.4) / 2
    for d in (-1, 1):
        s = s.cut(hole(mid + d * p.SERVO_HOLES / 2, 0, 1.6, Z_DECK - 9, Z_DECK + 1))
    return s


def m3_seat() -> float:
    """Head seat so that M3 x 30 ends flush in the nut pocket (0.5 short of the table)."""
    return -p.PED - p.PLATE + 0.5 + 30


PARTS = {f.__name__: f for f in (base, fixed_clamp, lid, arm_clamp, bridge, dog, deck)}


def arm_screws() -> cq.Workplane:
    z = p.Z_FLOOR + p.RIG_GAP - p.CLAMP_T  # under the clamp plate: head below, tip up
    a, b = (hole(p.CHILD[0] + x, 15.5, 2.0, z, z + p.L_ARM).union(hole(p.CHILD[0] + x, 15.5, 4.0, z - 1.6, z)) for x in (-3, 3))
    return a.union(b)


def check(s: dict) -> None:
    def vol(a, b) -> float:
        return a.intersect(b).val().Volume() if a.intersect(b).vals() else 0.0

    for n, w in s.items():
        assert w.val().isValid() and w.solids().size() == 1, f"{n}: not one valid solid"
    still = [s[k] for k in ("base", "fixed_clamp", "bridge", "deck")]
    names = list(s)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            v = vol(s[a], s[b])
            assert v < 0.01, f"{a} and {b} overlap by {v:.2f} mm3"
    for q in (-5, 20, 45, 70, 95):
        for k, w in (*((k, s[k]) for k in ("lid", "arm_clamp", "dog")), ("arm screws", arm_screws())):
            m = w.rotate((0, 0, 0), (0, 0, 1), q)
            for o in still:
                v = vol(m, o)
                assert v < 0.01, f"{k} hits a fixed part at {q} deg: {v:.2f} mm3"
    assert p.L_FIXED - p.CLAMP_T <= p.TAP_DEPTH, "fixed clamp's screws bottom out"
    tip = Z_DOG + 1.4 + 0.5 - p.L_CENTRE
    assert tip > p.Z_WALL + p.RIG_GAP + 1.2 + 0.3, "centre screw bottoms out before it clamps"
    # the calculated wire shapes, as 0.8 wide strips, must pass through the tray without touching anything
    f = HERE / "wire_shapes.json"
    d = json.loads(f.read_text())
    worst = 0.0
    for q, pts in zip(d["q_deg"], d["points"], strict=True):
        moving = s["lid"].rotate((0, 0, 0), (0, 0, 1), q)
        for x, y in pts[2:-2:3]:
            c = cq.Workplane("XY", (x, y, p.Z_FLOOR + 0.02)).circle(0.2).extrude(p.WIRE - 0.04)
            worst = max(worst, vol(c, s["base"]), vol(c, moving))
    print(f"wire path: largest touch {worst:.3f} mm3")
    assert worst < 0.02
    print("all checks pass: valid, no overlap, free over -5..95 deg")


if __name__ == "__main__":
    s = {k: f() for k, f in PARTS.items()}
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    asm = cq.Assembly()
    for k, w in s.items():
        cq.exporters.export(w, str(out / f"{k}.stl"), tolerance=0.02, angularTolerance=0.15)
        asm.add(w, name=k)
    asm.export(str(out / "rig.step"))
    for k, w in s.items():
        b = w.val().BoundingBox()
        print(f"{k:12s} {b.xlen:5.1f} x {b.ylen:5.1f} x {b.zlen:5.1f}  {w.val().Volume() / 1000 * 1.27:5.1f} g")
    print("M3 head seat z", m3_seat(), "deck", Z_DECK)
    check(s)
