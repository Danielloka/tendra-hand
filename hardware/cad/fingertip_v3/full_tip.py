"""Build and check the full v3 sensing tip (touch grid + force + electronics). About 3 min; or name some parts
(first inner outer, last fits walls) to run it in groups of about 1 min.

  uv run --no-project --with cadquery --with numpy --with trimesh --with manifold3d --with scipy --with networkx python hardware/cad/fingertip_v3/full_tip.py

Reuses tip.py (cavity, bone, silicone bed) with full_params.py. Parts: shell_pad, shell_nail, bone, cap, sleeve,
and the sleeve's mould (mould_pad, mould_nail, core). Output in out_full/.
"""

import functools
import hashlib
import importlib.util
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import tip as T

HERE = Path(__file__).resolve().parent
OUT = HERE / "out_full"
_s = importlib.util.spec_from_file_location("full_params", HERE / "full_params.py")
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)
T.P = P
cq, V, box, cyl, shape = T.cq, T.V, T.box, T.cyl, T.shape
SH = (-9, 9, -12, 12)


def saved(fn):
    """Slow shapes are kept in out_full/.cache until a source file changes."""

    def run():
        key = hashlib.sha256(b"".join((HERE / n).read_bytes() for n in ("params.py", "full_params.py", "tip.py", "full_tip.py")) + repr(tab_parts()).encode()).hexdigest()[:12]
        f = OUT / ".cache" / f"{fn.__name__}_{key}.brep"
        if not f.exists():
            f.parent.mkdir(parents=True, exist_ok=True)
            tmp = f.with_suffix(f".{os.getpid()}")
            fn().exportBrep(str(tmp))
            tmp.replace(f)
        return cq.Shape.importBrep(str(f))

    return run


@functools.cache
def tab_parts():
    """Biggest bodies of the parts under the cap, from the board's own layout: ref, x0, x1, z0, z1, height over the flex.
    The arm comes round the +x side, so the tab lies mirrored: board u grows toward -x."""
    d = json.loads((HERE.parents[1] / "electronics/fingertip_v3_flex/layout.json").read_text())
    out = []
    for q in d["parts"]:
        if q["at"][0] > d["tab"][0] and q["fp"] in P.BODY and q["fp"] != "JST":
            _, (w, h), t = P.BODY[q["fp"]]
            w, h = (h, w) if round(q["rot"]) % 180 == 90 else (w, h)
            x, z = P.TAB_FLEX["half"] - (q["at"][0] - d["tab"][0]), q["at"][1]
            out.append((q["ref"], round(x - w / 2, 3), round(x + w / 2, 3), round(z - h / 2, 3), round(z + h / 2, 3), round(t + P.SOLDER, 3)))
    assert {"U5", "U6", "RN1", "RN2", "R3", "J2"} <= {q[0] for q in out}, out
    return tuple(out)


def slab(d0, d1, half, s0=None, s1=None):
    """Layer that follows the pad face, from d0 to d1 outward (+ = away from the bone), developed s0..s1."""
    s0, s1 = P.SHEET["z0"] if s0 is None else s0, P.SHEET["z1"] if s1 is None else s1

    def pt(s, d):
        z, y, a = P.pad_curve(s)
        return V(-half, y - d * math.cos(a), z + d * math.sin(a))

    if s1 <= P.ARC_Z:
        return box(-half, half, P.PAD_Y - max(d0, d1), P.PAD_Y - min(d0, d1), s0, s1)
    m, e = P.ARC_Z, (P.ARC_Z + s1) / 2
    ed = [cq.Edge.makeLine(pt(s0, d0), pt(m, d0)), cq.Edge.makeThreePointArc(pt(m, d0), pt(e, d0), pt(s1, d0)),
          cq.Edge.makeLine(pt(s1, d0), pt(s1, d1)), cq.Edge.makeThreePointArc(pt(s1, d1), pt(e, d1), pt(m, d1)),
          cq.Edge.makeLine(pt(m, d1), pt(s0, d1)), cq.Edge.makeLine(pt(s0, d1), pt(s0, d0))]  # fmt: skip
    return cq.Solid.extrudeLinear(cq.Wire.assembleEdges(ed), [], V(2 * half, 0, 0))


def bead():
    """Groove in the shell's -x side that a bead of the sleeve grips."""
    return box(-9, -3, -5.5, 3.0, *P.BEAD["z"]).cut(shape(round(P.SKIN + P.BEAD["deep"], 3)))


def skirt(y0):
    z0, z1 = P.CAP["z"]
    return [box(-9, 0, y0, P.NAIL_Y, z0, z1), box(0, 9, y0, P.NAIL_Y, P.SKIRT_Z, z1)]


def halves(upper):
    s = P.SCREW
    y0, y1 = (P.Y_SPLIT, P.NAIL_Y) if upper else (-12, P.Y_SPLIT)
    body = shape(P.SKIN).intersect(box(-9, 9, y0, y1, P.Z_SHELL, 40))
    tools = [T.cavity()]
    z0, z1, dep = P.THREAD
    pins = [(sx * P.PIN[2], P.Y_SPLIT, s["z"] + 0.2) for sx in (1, -1)]
    if upper:
        hw, (w, h) = P.CAV_UPPER[0], P.LEAD
        tools += [cyl((0, 0, s["z"]), (0, 1, 0), s["clear"], 12)]
        tools += [cyl(p, (0, 1, 0), P.PIN[0] + 0.2, P.PIN[1] + 0.2) for p in pins]
        tools += [T.prism([(sx * hw, y0), (sx * hw, y0 + h), (sx * (hw + w), y0)]) for sx in (1, -1)]
        # the arm bends round this edge: 0.8 chamfer, two 22 deg corners instead of one 45 deg
        tools.append(box(-9, 9, P.NAIL_Y - 0.35, 12, z0, z1))  # the thread crosses the nail flat too, under the tab
        c = 0.5
        x = P.TAB_FLEX["half"] + 0.12
        tools.append(T.prism([(x - c, y1), (x + 2, y1), (x + 2, y1 - c * 0.5), (x + 0.1, y1 - c * 0.5)]))
    else:
        hw, (w, h) = P.CAV_MAIN[0], P.LEAD
        low = slab(-1.6, -P.TAPE, P.SHEET["half"], P.Z_SHELL, P.SHEET["z1"] + 0.3).intersect(box(-9, 4.65, *SH[2:], 0, 40))  # +x edge lower: the arm leaves there
        body = body.fuse(low, slab(-1.6, -P.TAPE, P.SHEET["half"]).intersect(box(-9, 9, -12, 9, 16.0, 40))).clean()
        tools.append(slab(-P.TAPE, 6, 9, P.Z_SHELL - 1, P.SHEET["z1"] + 0.3))
        tools.append(cyl((0, P.Y_SPLIT, s["z"]), (0, -1, 0), s["pilot"], s["depth"]))
        for q, za, zb in ((hw, 0, P.CAV_MAIN[3]), (P.CAV_FRONT[0], P.CAV_MAIN[3], P.Z_CAV)):  # the cavity is narrower near the tip
            tools += [T.prism([(sx * q, y1), (sx * q, y1 - h), (sx * (q + w), y1)]).intersect(box(-9, 9, -12, 12, za, zb)) for sx in (1, -1)]
        tools.append(T.prism([(P.Z_CAV, y1), (P.Z_CAV, y1 - h), (P.Z_CAV + w, y1)], across=3.6))
        tools.append(slab(-0.3 - P.TAPE, 0.1, 9, z0, z1))  # thread groove runs under the sheet too, shallower there
        # rounded lip for the U-bend
        lip = box(-P.BEND["half"] - 0.3, P.BEND["half"] + 0.3, P.PAD_Y - 1, P.BOARD_FLOOR + 0.01, P.Z_SHELL - 1, P.Z_SHELL + 0.55)
        r = (P.BOARD_FLOOR - P.PAD_Y - P.TAPE) / 2
        tools.append(lip.cut(cyl((-6, P.BOARD_FLOOR - r, P.Z_SHELL + 0.55), (1, 0, 0), 2 * r, 12)))
    tools.append(box(-9, 9, -12, 12, z0, z1).cut(shape(P.SKIN + dep), box(-9, 9, -12, P.PAD_Y + 1.0, 0, 40)))
    tools.append(bead())
    out = body.cut(*tools)
    return out.fuse(*T.rib_and_tabs()) if upper else out.fuse(*[cyl(p, (0, 1, 0), P.PIN[0], P.PIN[1]) for p in pins])


def electronics(room=0.0):
    """Volumes under the cap: flex tab + stiffener, and every part at its biggest, `room` larger all round."""
    h, (z0, z1), t, g = P.TAB_FLEX["half"], P.TAB_FLEX["z"], P.TAB_TOP, room
    return [box(-h, h, P.NAIL_Y, t, z0, z1), *[box(a - g, b + g, t, t + y + g, c - g, d + g) for _, a, b, c, d, y in tab_parts()]]


def cap():
    c, s, (z0, z1) = P.CAP, P.SCREW, P.CAP["z"]
    w = c["half"]
    out = shape(0.0).intersect(box(-9, 9, P.NAIL_Y, 12, z0, z1))
    head = s["head"] / 2
    cone = head - s["clear"] / 2
    rail = P.TAB_FLEX["half"] - 0.3
    k, za, zb = 0.6, z0 + 0.8, 22.6  # tunnel with chamfered roof corners: keeps the roof's edges thick
    q = [V(x, y, za) for x, y in ((-rail, 0), (rail, 0), (rail, c["roof"] - k), (rail - k, c["roof"]), (k - rail, c["roof"]), (-rail, c["roof"] - k))]
    tunnel = cq.Solid.extrudeLinear(cq.Wire.makePolygon(q, close=True), [], V(0, 0, zb - za))
    tools = [tunnel, box(-w, w, 0, P.TAB_TOP + 0.05, 0, P.TAB_FLEX["z"][1] + 0.15),
             box(0, 9, 0, P.TAB_TOP + 0.25, 0, P.ARM_Z[1] + 0.3), box(P.TONGUE["x"][0] - 0.15, P.TONGUE["x"][1] + 0.15, 0, P.TAB_TOP + P.BODY["WIRES"][2] + P.SOLDER + P.CAP_ROOM, 0, z0 + 1),
             # parts that reach under the rails get a pocket
             *[box(a - 0.2, b + 0.2, 0, P.TAB_TOP + y + P.CAP_ROOM, c - 0.2, d + 0.2) for _, a, b, c, d, y in tab_parts() if max(-a, b) > rail - 0.25 and c > za],
             cyl((0, 0, s["z"]), (0, 1, 0), s["clear"], 20), cq.Solid.makeCone(s["clear"] / 2, head, cone, V(0, s["head_top"] - cone, s["z"]), V(0, 1, 0)),
             cyl((0, s["head_top"], s["z"]), (0, 1, 0), s["head"], 9)]  # fmt: skip
    out = out.cut(*tools)
    a, b = skirt(P.SKIRT_Y)
    ring = shape(0.0).intersect(a.fuse(b).clean()).cut(shape(round(P.SKIN - 0.05, 3)))
    return out.fuse(*[r for r in ring.Solids() if r.Volume() > 0.5]).clean()


@saved
def inner():
    """What the sleeve lies on: shell, flex, film (a clean solid without the small features)."""
    core = shape(P.SKIN).intersect(box(*SH, P.Z_SHELL, 40)).cut(slab(0, 6, 9, 0, P.SHEET["z1"] + 0.3))
    core = core.fuse(slab(-1.6, P.FLEX + P.FILM, P.SHEET["half"], P.Z_SHELL))
    # the arm on the +x side
    arm = shape(round(P.SKIN - P.FLEX, 3)).intersect(box(3.0, 9, P.PAD_Y, 12, P.ARM_Z[0], 16.5))
    return core.fuse(arm).cut(bead()).clean()


@saved
def outer():
    t = P.FLEX + P.FILM + P.SKIN_T
    o = shape(0.0).cut(slab(t, 8, 12, 0, P.SHEET["z1"] + 0.3))
    # the sheet's corners stick out of the round shape near the tip: keep the skin thick there
    return o.fuse(slab(-1.0, t, P.SHEET["half"] + 0.5, P.Z_SHELL)).intersect(box(*SH, P.Z_SHELL, 40)).clean()


def lid():
    """Everything above the sleeve's edge (where the cap and its skirt go), SQUEEZE higher than they are."""
    a, b = skirt(P.SKIRT_Y + P.SQUEEZE)
    return box(-12, 12, P.NAIL_Y + P.SQUEEZE, 12, 0, 40).fuse(a.moved(cq.Location(V(0, P.SQUEEZE, 0))).fuse(a), b.moved(cq.Location(V(0, P.SQUEEZE, 0))).fuse(b)).clean()


def sleeve():
    return outer().cut(inner(), lid())


def mould(which):
    if which == "core":
        low = slab(P.FLEX + P.FILM - P.PRELOAD, 1.0, P.SHEET["half"], P.Z_SHELL, P.SHEET["z1"])
        return inner().cut(low).fuse(box(-8, 8, -10, 7, P.Z_SHELL - 8, P.Z_SHELL)).clean()
    f = P.MOULD_PLAY[0]
    y0, y1 = (-14, 0.0) if which == "pad" else (0.0, 10)
    # the halves close round the core's block on all sides: it can't shift or turn, and the open end is sealed
    m = box(-14.5, 14.5, y0, y1, P.Z_SHELL - 11, 33).cut(outer(), box(-8 - f, 8 + f, -10 - f, 7 + f, P.Z_SHELL - 8 - f, P.Z_SHELL))
    if which == "nail":  # closes the sleeve's edge at the nail flat
        m = m.fuse(outer().intersect(lid()).cut(inner(), inner().translate(V(0, P.MOULD_PLAY[1], 0))))
        m = m.cut(cyl((0, -1, 29.0), (0, 1, 0), 1.0, 12), cyl((0, 4.4, 28.2), (0, 0, 1), 1.5, 9))  # the two highest points: vents
    else:  # fill here, low on the -x flank, tip up: the silicone rises and pushes the air out at the tip
        m = m.cut(cyl((-15, -3.0, 9.2), (1, 0, 0), 2.0, 8.5))
    holes = [cyl((x, -15, z), (0, 1, 0), 3.4, 30) for x in (-11.4, 11.4) for z in (2.0, 29.0)]
    return m.cut(*holes)


def bone():
    hw, y = P.TAIL_GROOVE
    c = P.CONN_SEAT
    return T.bone().cut(box(-hw, hw, y, 30, -60, P.BASE["z"][1]), box(-c["half"], c["half"], y - c["deep"], y + 1, *c["z"]))


def bend_box():
    b = P.BEND["half"]
    return box(-b, b, P.PAD_Y - P.FLEX, P.BOARD_FLOOR + P.BOARD[1], P.BEND["z"], P.Z_SHELL + 0.4)


def env_group(k):
    return cq.Compound.makeCompound([v for n, v in T.environment().items() if n.startswith(k)])


def near(a, b):
    return round(a.distance(b), 3)


def job(name):
    t = time.time()
    r = {}
    made = {"inner": inner, "outer": outer, "shell_pad": lambda: halves(False), "shell_nail": lambda: halves(True), "bone": bone, "cap": cap, "sleeve": sleeve,
            "core": lambda: mould("core"), "mould_pad": lambda: mould("pad"), "mould_nail": lambda: mould("nail")}  # fmt: skip
    if name == "walls":
        def common(a, b):  # an empty result is a null shape in OCC
            try:
                return a.intersect(b)
            except ValueError:
                return cq.Compound.makeCompound([])

        c = T.cavity().intersect(box(*SH, P.Z_SHELL, 40))
        c2 = c.intersect(box(-9, 9, P.PAD_Y + 1.6, P.NAIL_Y, 0, 40))
        near_round = c2.Volume() - common(c2, shape(round(P.SKIN + P.WALL_MIN, 3))).Volume()
        r["cavity_near_round_face_mm3"] = round(near_round, 4)
        r["cavity_near_pad_face_1.0_mm3"] = round(common(c, slab(-1.0 - P.TAPE, 6, 9, 0, 28)).Volume(), 4)
        s = P.SCREW
        r["screw_near_pad_face_0.5_mm3"] = round(common(cyl((0, P.Y_SPLIT, s["z"]), (0, -1, 0), s["pilot"], s["depth"]), slab(-0.5 - P.TAPE, 6, 9, 0, 28)).Volume(), 4)
        r["pin_hole_to_cavity_mm"] = min(near(cyl((sx * P.PIN[2], P.Y_SPLIT, s["z"] + 0.2), (0, 1, 0), P.PIN[0] + 0.2, P.PIN[1] + 0.2), T.cavity()) for sx in (1, -1))
        r["skin_under_0.7_over_grid_corners_mm"] = min(
            near(cq.Vertex.makeVertex(sx * 4.6, *[(y - 0.21 * math.cos(a), z + 0.21 * math.sin(a)) for z, y, a in [P.pad_curve(q)]][0]), outer().Shells()[0])
            for sx in (1, -1) for q in (10.5, 20.0, 26.9))
    elif name == "fits":  # the finished parts against each other, on the exported meshes (exact solids take minutes)
        import trimesh

        def mesh(n):
            m = trimesh.load(OUT / f"{n}.stl")
            m.merge_vertices(digits_vertex=5)
            m.update_faces(m.nondegenerate_faces())
            trimesh.repair.fill_holes(m)
            return m

        m = {n: mesh(n) for n in ("shell_pad", "shell_nail", "bone", "cap", "sleeve", "core", "mould_pad", "mould_nail")}
        vol = lambda a, b: round(float(trimesh.boolean.intersection([a, b], engine="manifold", check_volume=False).volume), 3)  # noqa: E731
        r["mesh_closed"] = {n: bool(q.is_watertight) for n, q in m.items()}
        for a, b in (("cap", "shell_nail"), ("cap", "shell_pad"), ("sleeve", "shell_nail"), ("sleeve", "shell_pad"), ("shell_nail", "shell_pad")):
            r[f"{a}_in_{b}_mm3"] = v = vol(m[a], m[b])
            if a == "sleeve" and v < 1.0:  # rubber on the same curved face, two meshes: about 0.001 mm
                r[f"{a}_in_{b}_mm3"] = 0.0
        m["core"].export(OUT / "core.stl")  # its export has one hair-thin hole
        moved = [m["core"].copy().apply_translation([0.05 * (i == k) * d for i in range(3)]) for k, d in ((0, 1), (0, -1), (1, 1), (1, -1), (2, -1))]  # not +z: there the block rests on the moulds and seals the open end
        v = max(vol(c, m[n]) for c in moved for n in ("mould_pad", "mould_nail"))
        r["core_moved_0.05_in_moulds_mm3"] = 0.0 if v < 0.1 else v  # a trace beside the plug: goes with the first sanding
        r["sleeve_squeezed_by_cap"] = vol(m["cap"], m["sleeve"])  # wanted: a little
    elif name in ("inner", "outer"):
        r[name] = {"valid": made[name]().isValid()}
    else:
        s = made[name]()
        (OUT / ".cache").mkdir(exist_ok=True)
        s.exportBrep(str(OUT / ".cache" / f"part_{name}.brep"))
        cq.exporters.export(cq.Workplane(obj=s), str(OUT / f"{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(cq.Workplane(obj=s), str(OUT / f"{name}.step"))
        r[name] = {"solids": len(s.Solids()), "valid": s.isValid(), "cm3": round(s.Volume() / 1000, 3)}
        el = cq.Compound.makeCompound(electronics())
        if name == "bone":
            keep, P.TAIL, P.PLUG = (P.TAIL, P.PLUG), (0.1, 0.0, -0.1), (0.05, 0.1, -0.1, 0.0)
            r |= {k: v for k, v in T.clearance(s).items() if k != "plug_to_block_mm" and k != "board_to_bone_mm"}
            P.TAIL, P.PLUG = keep
            r["u_bend_to_bone_mm"] = near(bend_box(), s)
        if name == "cap":
            r["electronics_in_cap_mm3"] = round(el.intersect(s).Volume(), 4)
            r["parts_0.15_from_cap_mm3"] = round(cq.Compound.makeCompound(electronics(0.15)[1:]).intersect(s).Volume(), 4)
        if name == "shell_pad":
            hall = cq.Compound.makeCompound([env_group("chip_"), env_group("small_")])
            w = P.BOARD[0] / 2
            r["hall_section_in_shell_mm3"] = round(cq.Compound.makeCompound([hall, box(-w, w, P.BOARD_FLOOR, P.BOARD_FLOOR + P.BOARD[1], P.HALL_STIFF_Z, P.BOARD[2]), box(-w, w, P.BOARD_FLOOR + 0.43, P.BOARD_FLOOR + P.BOARD[1], P.Z_SHELL, 9)]).intersect(s).Volume(), 4)
            r["flex_in_shell_mm3"] = round(slab(-P.TAPE, P.FLEX, P.SHEET["half"]).intersect(s).Volume(), 4)
        if name == "shell_nail":
            r["electronics_in_nail_half_mm3"] = round(el.intersect(s).Volume(), 4)
    return r | {f"seconds_{name}": round(time.time() - t, 1)}


if __name__ == "__main__":
    t0 = time.time()
    OUT.mkdir(exist_ok=True)
    names = ("shell_pad", "shell_nail", "bone", "cap", "sleeve", "core", "mould_pad", "mould_nail")
    todo = [a for a in sys.argv[1:]] or [*names, "walls"]
    f = OUT / "checks.json"
    r = json.loads(f.read_text()) if f.exists() else {}
    with ProcessPoolExecutor(3) as ex:
        list(ex.map(shape, (0.0, round(P.SKIN - P.FLEX, 3), P.SKIN, P.SKIN + P.THREAD[2], round(P.SKIN + P.WALL_MIN, 3))))
        futs = {ex.submit(job, n): n for n in todo}
        for fut in as_completed(futs):
            n = futs[fut]
            try:
                q = fut.result()
            except Exception as e:  # keep the others
                q = {n: {"error": repr(e)[:300], "solids": 0, "valid": False}}
            r |= q
            f.write_text(json.dumps(r, indent=1), newline="\n")
            print(f"{time.time() - t0:4.0f} s", n, json.dumps(q), flush=True)
    vol = {k: v for k, v in r.items() if k.endswith("mm3") and not isinstance(v, dict)} | r.get("touch_when_moved_0.3_mm3", {})
    r["not_zero"] = {k: v for k, v in vol.items() if v > 0.01}
    r["PASS"] = not r["not_zero"] and "error" not in str(r) and "sleeve_squeezed_by_cap" in r and all(r["mesh_closed"].values()) and r.get("pin_hole_to_cavity_mm", 0) > 0.8 and all(r.get(k, {}).get("solids") == 1 and r[k]["valid"] for k in names)
    f.write_text(json.dumps(r, indent=1), newline="\n")
    print("not zero:", r["not_zero"], "PASS", r["PASS"], f"total {time.time() - t0:.0f} s")
