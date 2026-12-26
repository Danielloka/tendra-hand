"""Build and check the v3 wrench-tip prototype. Parts are built side by side (3 processes); the curved offsets are cached.

uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip_v3/tip.py
"""

import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ["TENDRA_TIP"] = "v2"
sys.path.insert(0, str(HERE.parent / "fingertip"))
import cadquery as cq  # noqa: E402
import fingertip as F  # noqa: E402  (its round_solid = the outer shape, offset inward)

import importlib.util  # noqa: E402

_s = importlib.util.spec_from_file_location("tip_params", HERE / "params.py")  # (fingertip has a params.py too)
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)
V, box = cq.Vector, F.box
Z_OPEN = -40.0


def cyl(p, d, dia, h):
    return cq.Solid.makeCylinder(dia / 2, h, V(*p), V(*d))


def steps(shrink=0.0):
    """The cavity (shrink 0) or its copy with a gap all round (the bone)."""
    out = []
    for hw, y0, y1, z1 in (P.CAV_MAIN, P.CAV_FRONT, P.CAV_UPPER, P.CAV_TOP):
        lo = y0 + shrink if (hw, y0) != P.CAV_UPPER[:2] and (hw, y0) != P.CAV_TOP[:2] else y0 - shrink
        out.append(box(-hw + shrink, hw - shrink, lo, y1 - shrink, Z_OPEN, z1 - shrink))
    return out


def pad_box(c, size, n, t=P.PAD_T):
    (x, y, z), (a, b) = c, size
    if n == "x":
        return box(x - t / 2, x + t / 2, y - a / 2, y + a / 2, z - b / 2, z + b / 2)
    if n == "y":
        return box(x - a / 2, x + a / 2, y - t / 2, y + t / 2, z - b / 2, z + b / 2)
    return box(x - a / 2, x + a / 2, y - b / 2, y + b / 2, z - t / 2, z + t / 2)


def shape(d):
    """The outer shape offset inward by d, cached as BREP (6 s to build)."""
    f = HERE / "out/.cache" / f"round_{d:.3f}.brep"
    if not f.exists():
        f.parent.mkdir(parents=True, exist_ok=True)
        F.round_solid(d).exportBrep(str(f))
    return cq.Shape.importBrep(str(f))


def cavity():
    hw, y0, y1, z1 = P.CAV_BOARD
    return F.fuse(*steps(), box(-hw, hw, y0, y1, Z_OPEN, z1)).clean()


def prism(pts, across=None):
    """Triangle extruded along z over the cavity (pts = x, y), or along x from -across to across (pts = z, y)."""
    if across is None:
        w = cq.Wire.makePolygon([V(x, y, 0) for x, y in pts], close=True)
        return cq.Solid.extrudeLinear(w, [], V(0, 0, P.Z_CAV))
    w = cq.Wire.makePolygon([V(-across, y, z) for z, y in pts], close=True)
    return cq.Solid.extrudeLinear(w, [], V(2 * across, 0, 0))


def rib_and_tabs():
    z0, z1, y = P.RIB
    t = P.TAB
    a, b, c = P.CAV_UPPER[0] + 0.3, P.CAV_UPPER[2], P.CAV_TOP[2] + 0.3  # 0.3 into the shell, to fuse
    w, h = P.LEAD  # the rib's lower edge is chamfered so it slides past the axial pad
    out = [
        box(-a, a, y, b, z0, z1).cut(prism([(z1, y), (z1, y + h), (z1 - w, y)], across=a + 1)),
        box(-P.CAV_TOP[0] - 0.3, P.CAV_TOP[0] + 0.3, b - 0.3, c, z0, z1),
    ]
    out += [
        box(min(sx * t["x"][0], sx * t["x"][1]), max(sx * t["x"][0], sx * t["x"][1]), t["y"], P.Y_SPLIT + 0.7, *t["z"])
        for sx in (1, -1)
    ]
    return out


def shell_half(upper):
    y0, y1 = (P.Y_SPLIT, 12) if upper else (-12, P.Y_SPLIT)
    s, (z0, z1, dep) = P.SCREW, P.THREAD
    tools = [cavity()]
    pins = [(sx * P.PIN[2], P.Y_SPLIT, s["z"] - 0.6) for sx in (1, -1)]
    if upper:
        head_y, r, rc = P.Y_SPLIT + s["under"], s["head"] / 2, s["clear"] / 2
        tools += [cyl((0, 0, s["z"]), (0, 1, 0), s["clear"], 12)]
        tools += [cq.Solid.makeCone(rc, r, r - rc, V(0, head_y, s["z"]), V(0, 1, 0))]
        tools += [cyl((0, head_y + r - rc, s["z"]), (0, 1, 0), s["head"], 12)]
        # the head's bore is open toward the tip: no feather edge where it would break out
        tools += [box(-r, r, head_y + r - rc, 12, s["z"], 40)]
        tools += [cyl(p, (0, 1, 0), P.PIN[0] + 0.2, P.PIN[1] + 0.2) for p in pins]
        hw, (w, h) = P.CAV_UPPER[0], P.LEAD
        tools += [prism([(sx * hw, y0), (sx * hw, y0 + h), (sx * (hw + w), y0)]) for sx in (1, -1)]
    else:
        tools.append(cyl((0, P.Y_SPLIT, s["z"]), (0, -1, 0), s["pilot"], s["depth"]))
        hw, (w, h) = P.CAV_MAIN[0], P.LEAD
        tools += [prism([(sx * hw, y1), (sx * hw, y1 - h), (sx * (hw + w), y1)]) for sx in (1, -1)]
        tools.append(prism([(P.Z_CAV, y1), (P.Z_CAV, y1 - h), (P.Z_CAV + w, y1)], across=3.6))
    # thread groove: the slab between the outer shape and its copy `dep` deeper
    tools.append(box(-9, 9, -12, 12, z0, z1).cut(shape(P.SKIN + dep)))
    out = shape(P.SKIN).intersect(box(-9, 9, y0, y1, P.Z_SHELL, 40)).cut(*tools)
    if not upper:
        out = out.fuse(*[cyl(p, (0, 1, 0), P.PIN[0], P.PIN[1]) for p in pins])
    else:
        out = out.fuse(*rib_and_tabs())
    return out


def environment():
    env = {"pad_" + n: pad_box(*v) for n, v in P.PADS.items()}
    y, (a, b, h) = P.BOARD_FLOOR + P.BOARD[1] + P.SOLDER, P.CHIP
    if hasattr(P, "CHIPS_AT"):  # full tip
        for i, ((x, z, _), (hx, hz)) in enumerate(zip(P.CHIPS_AT, P.HALLS, strict=True)):
            env[f"mag_{i}"] = cyl((hx, P.MAG_Y, hz), (0, 1, 0), *P.MAGNET)
            env[f"chip_{i}"] = box(x - a / 2, x + a / 2, y, y + h, z - b / 2, z + b / 2)
        for i, (x, z) in enumerate(P.SMALL):
            env[f"small_{i}"] = box(x - 0.28, x + 0.28, y, y + 0.55, z - 0.55, z + 0.55)
    for x in () if hasattr(P, "CHIPS_AT") else (-P.CHIP_X, P.CHIP_X):
        for z in P.CHIP_Z:
            env[f"mag_{x:+.0f}_{z:.0f}"] = cyl((math.copysign(P.MAG_X, x), P.BONE_MAG_Y, z), (0, 1, 0), *P.MAGNET)
            env[f"chip_{x:+.0f}_{z:.0f}"] = box(x - a / 2, x + a / 2, y, y + h, z - b / 2, z + b / 2)
    w = P.BOARD[0] / 2
    y0, y1 = P.BOARD_FLOOR, P.BOARD_FLOOR + P.BOARD[1]
    env["board"] = (
        box(-w, w, y0, y1, -4, P.BOARD[2]).fuse(box(-P.TAIL[0], P.TAIL[0], y0, y1, P.TAIL[2], P.TAIL[1])).clean()
    )
    env["plug"] = box(-P.PLUG[0], P.PLUG[0], y1, y1 + P.PLUG[1], P.PLUG[2], P.PLUG[3])
    return env


def bone():
    g, e = P.STOP, P.BASE
    boss = getattr(P, "BOSS", (2.9, -5.25, 7.75, 9.25))
    add = steps(g) + [
        box(-boss[0], boss[0], boss[1], -4.0, *boss[2:]),  # boss that presses the joint-end pad on the board
        box(-1.6, 1.6, 2.0, P.CAV_TOP[2] - g, Z_OPEN, P.BONE_END),
        box(-e["x"], e["x"], *e["y"], e["z"][0], e["z"][1]),
    ]
    cuts = [box(-14, 14, -12, e["y"][0], -60, e["z"][1]), box(-14, 14, -20, 20, -60, e["z"][0])]
    cuts += [cyl((x * e["hole_x"], -12, z), (0, 1, 0), e["hole"], 30) for x in (-1, 1) for z in e["hole_z"]]
    for x0, x1, gy0, gy1, z0, z1 in P.GROOVES:
        # the board-side groove must not reach the boss, the side grooves stop at the block
        cuts.append(box(x0, x1, gy0, gy1, z0, z1))
        if x0 > 0:
            cuts.append(box(-x1, -x0, gy0, gy1, z0, z1))
    z0, z1, y = P.NOTCH
    cuts += [box(-9, 9, y, 9, z0, z1), box(-2.0, 2.0, y, 9, *P.AXIAL_GROOVE)]
    cuts += [box(-9, -P.TAB_NOTCH[0], P.TAB_NOTCH[1], 9, z0, z1), box(P.TAB_NOTCH[0], 9, P.TAB_NOTCH[1], 9, z0, z1)]
    hw, y, z = P.PLUG_RELIEF
    cuts.append(box(-hw, hw, -9, y, -60, z))
    cuts += [
        cyl((x, P.BONE_MAG_Y - 1, z), (0, 1, 0), P.MAG_HOLE, 1 + P.MAGNET[1] + 0.05 + getattr(P, "MAG_Y", P.BONE_MAG_Y) - P.BONE_MAG_Y)
        for x, z in getattr(P, "HALLS", [(x, z) for x in (-P.MAG_X, P.MAG_X) for z in P.CHIP_Z])
    ]
    if hasattr(P, "RELIEF"):
        hw, y, z0, z1 = P.RELIEF
        cuts.append(box(-hw, hw, -9, y, z0, z1))
    return F.fuse(*add).clean().cut(*cuts)


def wall():
    """Volume of the cavity that comes closer than WALL_MIN to the shell's outer surface."""
    c = cavity().intersect(box(-9, 9, -12, 12, P.Z_SHELL, 40))
    return round(c.cut(shape(round(P.SKIN + P.WALL_MIN, 3))).Volume(), 4)


def screw_wall():
    """Volume of the screw's pilot hole closer than 0.45 to the pad side's outer surface (it must not break out)."""
    s = P.SCREW
    return round(
        cyl((0, P.Y_SPLIT, s["z"]), (0, -1, 0), s["pilot"], s["depth"]).cut(shape(P.SKIN + P.THREAD[2])).Volume(), 4
    )


def job(name):
    t = time.time()
    if name == "wall":
        r = {"cavity_past_min_wall_mm3": wall(), "screw_near_surface_mm3": screw_wall()}
    else:
        s = {"shell_pad": lambda: shell_half(False), "shell_nail": lambda: shell_half(True), "bone": bone}[name]()
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"out/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"out/{name}.step"))
        r = {name: {"solids": len(s.Solids()), "valid": s.isValid(), "cm3": round(s.Volume() / 1000, 3)}}
        if name == "bone":
            r |= clearance(s)
    return r | {f"seconds_{name}": round(time.time() - t, 1)}


def clearance(b):
    """The shell's inside IS the cavity, so 'touches the shell' = 'sticks out of the cavity' (flat faces, exact)."""
    env, cav = environment(), cavity().cut(*rib_and_tabs())
    inside = b.intersect(box(-9, 9, -12, 12, P.Z_SHELL, 40))
    group = lambda k: cq.Compound.makeCompound([v for n, v in env.items() if n.startswith(k)])  # noqa: E731
    # each pad grown sideways by 0.3 (the bulge when squeezed 20-30 %) must still be clear of the bone
    roomy = cq.Compound.makeCompound(
        [pad_box(c, (a + 0.6, w + 0.6), n) for k, (c, (a, w), n) in P.PADS.items() if k != "pad_joint"]
    )
    pads, chips, board = group("pad_"), group("chip_"), env["board"]
    if hasattr(P, "CHIPS_AT"):
        chips = cq.Compound.makeCompound([v for n, v in env.items() if n.startswith(("chip_", "small_"))])
    r = {
        "pads_in_shell_mm3": round(pads.cut(cav).Volume(), 4),
        "pads_in_bone_mm3": round(pads.intersect(b).Volume(), 4),
        "pads_in_board_mm3": round(pads.intersect(board).Volume(), 4),
        "board_and_chips_in_shell_mm3": round(
            cq.Compound.makeCompound([board, chips]).intersect(box(-9, 9, -12, 12, P.Z_SHELL, 40)).cut(cav).Volume(), 4
        ),
        "chip_to_magnet_or_bone_mm": round(chips.distance(cq.Compound.makeCompound([b, group("mag_")])), 3),
        "plug_to_block_mm": round(env["plug"].distance(b), 3),
        "board_to_bone_mm": round(board.distance(b), 3),
        "bone_area_mm2": {
            z: round(b.intersect(box(-9, 9, -9, 9, z - 0.05, z + 0.05)).Volume() / 0.1, 1) for z in (9.7, 13.5, 18.5)
        },
        "pads_with_room_mm3": round(roomy.intersect(b).Volume(), 4),
    }
    t = 0.3
    moves = {
        "rest": (0, 0, 0),
        "+x": (t, 0, 0),
        "-x": (-t, 0, 0),
        "+y": (0, t, 0),
        "-y": (0, -t, 0),
        "+z": (0, 0, t),
        "-z": (0, 0, -t),
    }
    solid = cq.Compound.makeCompound([board, chips])
    r["touch_when_moved_0.3_mm3"] = {
        n: round((lambda q: q.cut(cav).Volume() + q.intersect(solid).Volume())(inside.translate(V(*d))), 4)
        for n, d in moves.items()
    }
    e = cq.Compound.makeCompound(list(env.values()))
    cq.exporters.export(cq.Workplane(obj=e), str(HERE / getattr(P, "OUT_DIR", "out") / "env.stl"), tolerance=0.02, angularTolerance=0.3)
    return r


if __name__ == "__main__":
    t0 = time.time()
    with ProcessPoolExecutor(3) as ex:
        list(ex.map(shape, (P.SKIN, P.SKIN + P.THREAD[2], round(P.SKIN + P.WALL_MIN, 3))))
        r = {}
        for q in ex.map(job, ("shell_pad", "shell_nail", "bone", "wall")):
            r |= q
    zero = [r["cavity_past_min_wall_mm3"], r["screw_near_surface_mm3"], *r["touch_when_moved_0.3_mm3"].values()]
    zero.append(r["pads_with_room_mm3"])
    zero += [
        v
        for k, v in r.items()
        if k.endswith("_in_shell_mm3") or k.endswith("_in_bone_mm3") or k.endswith("_in_board_mm3")
    ]
    r["PASS"] = max(zero) < 0.01 and all(
        r[k]["solids"] == 1 and r[k]["valid"] for k in ("shell_pad", "shell_nail", "bone")
    )
    (HERE / "out/checks.json").write_text(json.dumps(r, indent=1), newline="\n")
    print(json.dumps(r, indent=1), f"\ntotal {time.time() - t0:.0f} s")
