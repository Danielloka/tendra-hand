"""Print files for the ratchet spool test set (2026-12-07; v2 2026-12-10: spool r 5 and the hat + one screw of the
newest spool; v3 2026-12-11: the hat is the journal of a tip bearing, + a test boss).

Writes oriented STLs and one Bambu-ready 3MF plate to `hardware/print/forearm/spool_test/`:

- `hub.stl`: printed plate-down (as it sits on the horn), x2.
- `tensioner_pt10/12/14.stl`: printed hat-down, pawls on top (flexures in the layer plane = strongest).
  Pawl arm 1.0 / 1.2 (design) / 1.4 mm: pick the one with the best clicks.
- `tip_boss_test.stl` (2026-12-11): a piece of side cover with one bearing boss. Press an MR128ZZ in, then slide
  it over the tensioner's hat on the stand: the hat must slide in without play, the spool must turn freely.
- `lock_screw_print.stl` (2026-12-15): the M2 x 8 lock screw as a printed pin (shank 1.6, head 3.8), x3. It goes
  through the hat and pushes into the post's pilot by friction, so the spool can be tested without buying screws.
- `test_stand.stl`: stands in for the servo + horn (no servo yet): the horn's hub boss, 4 printed drive pins
  where the M2 set screws go, a pilot for the centre screw (M2 or M2.3 x 20 self-tapping, through the
  tensioner's hat), and a tie block 40 mm away with one hole per strand. Hub on the pins, tensioner on the post,
  screw in; tie both strands to the block and wind the tensioner with a 12 mm socket or spanner: the loop gets
  tight and stays tight.

Run:  uv run --no-project --python 3.12 --with cadquery --with trimesh --with networkx --with lxml python hardware/cad/forearm/print_spools.py
"""

from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq

import params as P
import parts as S

OUT = Path(__file__).resolve().parents[2] / "print" / "forearm" / "spool_test"

PAWL_VARIANTS = {"tensioner_pt10": 1.0, "tensioner_pt12": 1.2, "tensioner_pt14": 1.4}

# Test stand (servo frame: z = 0 is the case top; the stand's top face is the horn disc top)
STAND_TOP = P.HORN_DISC_TOP  # 3.3: the hub sits on this face, as on the horn
STAND_BOT = STAND_TOP - 10.0
PIN_PRINT_D = 1.9  # printed pin; the hub hole is 2.1
BOSS_PRINT_D = P.HORN["hub_d"] - 0.1  # the hub recess is 7.4
PILOT = 1.7  # M2 / M2.3 self-tapping into PLA (stands in for the servo shaft's thread)
TIE_X = 40.0  # tie block (strand ends) 40 mm from the shaft
TIE_HOLE_D = 1.2
# Printed stand-in for the M2 x 8 lock screw (owner 2026-12-15: print it for the test instead of buying). No thread:
# a smooth pin that slides through the hat (2.6) and pushes into the post's 1.8 pilot (prints ~1.65) by friction.
LOCK_PRINT_D = 1.6  # shank (the real screw is 2.0)
LOCK_PRINT_HEAD = (3.8, P.HEAD[1])  # head dia, height: sits in the hat's 4.4 recess (real pan head 4.0)
LOCK_PRINT_COPIES = 3  # thin pins: print spares


def test_stand() -> cq.Workplane:
    base = S.box(-14, TIE_X + 6, -14, 14, STAND_BOT, STAND_TOP)
    base = base.edges("|Z").fillet(4)
    boss = S.cyl(BOSS_PRINT_D / 2, STAND_TOP - 0.01, P.HORN_HUB_TOP)
    out = base.union(boss)
    for x, y in S._pin_xy():
        out = out.union(S.cyl(PIN_PRINT_D / 2, STAND_TOP - 0.01, STAND_TOP + P.PIN["up"], x, y))
    out = out.cut(S.cyl(PILOT / 2, STAND_BOT + 1.5, P.HORN_HUB_TOP + 1))
    # tie block: strands leave the grooves tangentially at y = +-SPOOL_R; one hole per groove and side,
    # so either wrap direction works (the tensioner strand must pull it the locked way: see the README)
    top = P.EXT_GROOVE_Z + 4
    block = S.box(TIE_X, TIE_X + 6, -12, 12, STAND_TOP - 0.01, top)
    block = block.edges("|X and >Z").fillet(2)
    out = out.union(block)
    for zc in (P.FLEX_GROOVE_Z, P.EXT_GROOVE_Z):
        for yc in (P.SPOOL_R, -P.SPOOL_R):
            hole = cq.Workplane("YZ").workplane(offset=TIE_X - 1).center(yc, zc)
            out = out.cut(hole.circle(TIE_HOLE_D / 2).extrude(8))
    # labels on the block's face toward the spool: H = hub groove, T = tensioner groove
    for zc, txt in ((P.FLEX_GROOVE_Z, "H"), (P.EXT_GROOVE_Z, "T")):
        lab = (
            cq.Workplane("YZ")
            .workplane(offset=TIE_X - 0.01)
            .center(0, zc)
            .text(txt, 3.0, 0.4, combine=False, halign="center", valign="center")
        )
        out = out.cut(lab)
    return out


def lock_screw_print() -> cq.Workplane:
    """The lock screw as a printable pin: head on the bed, shank up, chamfered tip so it starts in the pilot."""
    head = S.cyl(LOCK_PRINT_HEAD[0] / 2, 0, LOCK_PRINT_HEAD[1]).edges(">Z").chamfer(0.3)
    shank = S.cyl(LOCK_PRINT_D / 2, LOCK_PRINT_HEAD[1] - 0.01, LOCK_PRINT_HEAD[1] + P.LOCK_SCREW_L)
    shank = shank.faces(">Z").edges().chamfer(0.3)
    return head.union(shank)


def tip_boss_test() -> cq.Workplane:
    """A 24 x 24 piece of side cover with one bearing boss (servo frame, the boss pointing down at the hat)."""
    z0, z1 = P.BOSS_Z[0], P.BOSS_Z[1] + 2.0  # boss bottom -> outside of the 2 mm cover
    plate = S.box(-12, 12, -12, 12, P.BOSS_Z[1], z1).edges("|Z").fillet(2)
    boss = S.cyl(P.BOSS_D / 2, z0, P.BOSS_Z[1] + 0.01).faces("<Z").edges().chamfer(0.5)
    out = plate.union(boss)
    out = out.cut(S.cyl(P.BEAR_POCKET_D / 2, z0 - 1, P.Z["bearing"][1]))
    return out.cut(S.cyl(P.SHOULDER_HOLE_D / 2, P.Z["bearing"][1] - 1, z1 + 1))


def on_bed(wp: cq.Workplane, flip: bool) -> cq.Workplane:
    """Rotate (flip about X if asked) and drop onto z = 0, centred in x/y."""
    if flip:
        wp = wp.rotate((0, 0, 0), (1, 0, 0), 180)
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def main() -> None:
    import trimesh

    OUT.mkdir(parents=True, exist_ok=True)
    parts = {"hub": (S.hub(), False), "test_stand": (test_stand(), False), "tip_boss_test": (tip_boss_test(), True),
             "lock_screw_print": (lock_screw_print(), False)}
    for name, t in PAWL_VARIANTS.items():
        parts[name] = (S.tensioner(pawl_t=t), True)  # hat down

    info, meshes = {}, {}
    for name, (wp, flip) in parts.items():
        wp = on_bed(wp, flip)
        s = wp.val()
        bb = s.BoundingBox()
        info[name] = {
            "valid": s.isValid(),
            "solids": len(wp.solids().vals()),
            "volume_mm3": round(s.Volume(), 1),
            "size_mm": [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
        }
        path = OUT / f"{name}.stl"
        cq.exporters.export(wp, str(path), tolerance=0.01, angularTolerance=0.05)
        meshes[name] = trimesh.load(path)

    # one plate: 2 hubs, the 3 tensioners, the stand (Bambu Studio opens it as separate objects)
    layout = [
        ("hub", (-30, 30)),
        ("hub", (-6, 30)),
        ("tensioner_pt10", (-30, 6)),
        ("tensioner_pt12", (-6, 6)),
        ("tensioner_pt14", (18, 6)),
        ("test_stand", (0, -30)),
        ("tip_boss_test", (42, 30)),
    ] + [("lock_screw_print", (34 + 6 * i, 0)) for i in range(LOCK_PRINT_COPIES)]
    scene = trimesh.Scene()
    for i, (name, (x, y)) in enumerate(layout):
        m = meshes[name].copy()
        m.apply_translation((x, y, 0))
        scene.add_geometry(m, node_name=f"{name}_{i}", geom_name=f"{name}_{i}")
    (OUT / "spool_test_plate.3mf").write_bytes(trimesh.exchange.threemf.export_3MF(scene))

    info["_note"] = {
        "pawl_force_stall_N": P.summary()["pawl_force_stall_N"],
        "ratchet_step_deg": 360 / P.TEETH_N / P.PAWLS,
        "screw": P.LOCK_SCREW,
        "spool": S.spool_checks(),
    }
    (OUT / "print_info.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))
    ok = all(v["valid"] and v["solids"] == 1 for k, v in info.items() if not k.startswith("_"))
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
