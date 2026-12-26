"""Checks for the sensing fingertip (builds the model fresh from params.py, then measures it).

Run (TT5 ~35 min from scratch, a few minutes once fingertip.py's stages are cached; prefix TENDRA_TIP=v2 for v2):
    uv run --no-project --with cadquery --with numpy python hardware/cad/fingertip/check_fingertip.py
Writes hardware/cad/fingertip/out/checks.json (v2: out_v2/) and prints a report. Exit code 1 if a hard check fails.

What it checks:
 1. interference between every pair of parts (core, boards, chips, caps, flex, magnets, shell, soft, nail,
    screws, brass tube), and between the mould parts and the casts
 2. printed walls around the core's holes (>= MIN_WALL), and the core's narrowest cross-section
 3. magnets on their chip axes (lateral offset <= 0.1) and the real magnet -> chip gap
 4. DIP sweep vs the middle phalanx: rigid overlap must be 0 inside the joint's mechanical range; silicone
    overlap <= 0.3 mm is reported as acceptable
 5. wire length change over the sweep
 6. skin thickness over the whole outer surface (>= SKIN_MIN), flange thickness and clamp area
"""

from __future__ import annotations

import gc
import itertools
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from cadquery import Vector
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fingertip as F  # noqa: E402

G, P = F.G, F.P
TOL_VOL = 0.01  # mm3: below this an intersection counts as touching
FAILS: list[str] = []
REPORT: dict = {}


def dist(a, b) -> float:
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return float(d.Value())


def vol(a, b) -> tuple[float, object]:
    # boxes that don't meet can't overlap: skips most pairs' booleans (they are slow and memory-hungry on the
    # round shape's curved skins)
    ba, bb = a.BoundingBox(), b.BoundingBox()
    if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin
            or ba.zmax < bb.zmin or bb.zmax < ba.zmin):
        return 0.0, None
    i = a.intersect(b)
    # solids only: where two parts just share a curved surface the result can be loose faces with a bogus volume
    v = float(sum(x.Volume() for x in i.Solids()))
    gc.collect()
    return v, i


def check(ok: bool, msg: str) -> str:
    if not ok:
        FAILS.append(msg)
    return ("PASS " if ok else "FAIL ") + msg


def compound(shapes):
    import cadquery as cq

    return cq.Compound.makeCompound(list(shapes))


# --------------------------------------------------------------------------------------------------
# 1. interference
# --------------------------------------------------------------------------------------------------


SILICONE = ["skin_sleeve", "skin_cover", "skin_soft"] if P.V2 else ["skin_shell", "skin_soft"]


def check_interference(parts: dict) -> None:
    names = [
        "core",
        "env_pad_board",
        "env_tip_board",
        "env_chips",
        "env_caps",
        "env_flex",
        "env_tail",
        "env_magnets",
        "skin_shell",
        "skin_soft",
        "nail",
        "env_board_screw",
        "env_nail_screws",
        "env_brass_tube",
    ]
    if P.V2:
        names = [n for n in names if n not in ("skin_shell", "env_board_screw")]
        names += ["skin_sleeve", "skin_cover", "env_sheet", "env_mcu_tab", "env_mcu_chips"]
    print(
        "\n1. Interference between parts (mm3; screws are modelled at their pilot / core diameter)"
    )
    worst = []
    for a, b in itertools.combinations(names, 2):
        v, _ = vol(parts[a], parts[b])
        if v > TOL_VOL:
            worst.append((v, a, b))
    REPORT["interference"] = [dict(a=a, b=b, mm3=round(v, 4)) for v, a, b in worst]
    print(
        "  "
        + check(
            not worst,
            f"{len(names)} parts, {len(names) * (len(names) - 1) // 2} pairs: "
            + ("no overlaps" if not worst else ", ".join(f"{a}/{b} {v:.3f}" for v, a, b in worst)),
        )
    )
    # moulds vs casts
    mp = ["mould_pad_half", "mould_back_half"]
    if P.V2:
        ma = ["mould_soft_pad_half", "mould_soft_back_half"]
        pairs = [(m, c) for m in mp for c in SILICONE] + [("mould_pad_half", "mould_back_half")]
        pairs += [("mould_insert_sleeve", x) for x in (*mp, "skin_sleeve")]
        inside_a = ["skin_soft", "core", "env_sheet", "env_magnets", "env_pad_board", "env_tip_board", "env_chips",
                    "env_caps", "env_flex", "env_tail", "env_mcu_tab", "env_mcu_chips", "env_brass_tube"]
        pairs += [(m, c) for m in ma for c in inside_a] + [tuple(ma)]
    else:
        pairs = [(m, c) for m in mp for c in ("skin_shell", "skin_soft")]
        pairs += [("mould_pad_half", "mould_back_half")]
        pairs += [("mould_insert_cast1", x) for x in (*mp, "skin_shell")]
        pairs += [
            ("mould_dummy_core_cast2", x) for x in (*mp, "skin_shell", "skin_soft", "env_magnets")
        ]
    bad = []
    for a, b in pairs:
        v, _ = vol(parts[a], parts[b])
        if v > TOL_VOL:
            bad.append((v, a, b))
    REPORT["mould_interference"] = [dict(a=a, b=b, mm3=round(v, 4)) for v, a, b in bad]
    print(
        "  "
        + check(
            not bad,
            f"moulds vs casts, {len(pairs)} pairs: "
            + ("no overlaps" if not bad else ", ".join(f"{a}/{b} {v:.3f}" for v, a, b in bad)),
        )
    )
    # the cavity is completely filled by shell + insert (cast 1) and shell + soft + magnets + dummy (cast 2)
    cap_env = REPORT_EXTRA["cap_env"]
    if P.V2:  # cast A: the soft layer round the real core, flex, sheet, magnets; cast B: the sleeve on its former
        rigid = ["core", "env_pad_board", "env_tip_board", "env_chips", "env_caps", "env_flex", "env_tail",
                 "env_magnets", "env_sheet"]  # the MCU tab and chips lie in the pocket, part of the voids
        fills = {
            "cast A": [parts["skin_soft"], *[parts[n] for n in rigid], REPORT_EXTRA["voids"],
                       parts["mould_soft_pad_half"], parts["mould_soft_back_half"], REPORT_EXTRA["channels"]],
            "cast B": [parts["skin_sleeve"], parts["mould_insert_sleeve"], parts["mould_back_half"]],
        }
        cavities = {"cast A": REPORT_EXTRA["cap_a"], "cast B": cap_env}
    else:
        fills = {
            "cast 1": [parts["skin_shell"], parts["mould_insert_cast1"], parts["mould_back_half"]],
            "cast 2": [
                parts["skin_shell"],
                parts["skin_soft"],
                parts["env_magnets"],
                parts["mould_dummy_core_cast2"],
                parts["mould_back_half"],
                REPORT_EXTRA["channels"],
            ],
        }
        cavities = {k: cap_env for k in fills}
    for name, fill in fills.items():
        cap_env = cavities[name]
        if P.V2:  # cavity minus what each part fills (the parts don't overlap: checked above); chained cuts on
            # coincident curved faces failed silently and left the whole former "unfilled"
            m = float(cap_env.Volume()) - sum(vol(cap_env, f)[0] for f in fill)
            if name == "cast A":  # the pour / vent channels reach into the soft layer: that part was counted twice
                m += vol(cap_env.intersect(REPORT_EXTRA["channels"]), parts["skin_soft"])[0]
        else:
            miss = cap_env
            for f in fill:
                miss = miss.cut(f)
            m = float(miss.Volume())
        REPORT[f"{name.replace(' ', '')}_unfilled_mm3"] = round(m, 3)
        print("  " + check(-3.0 < m < 1.0, f"{name}: cavity {cap_env.Volume():.0f} mm3, unfilled {m:.2f} mm3 "
                           "(pour / vent holes excluded)"))


REPORT_EXTRA: dict = {}

# --------------------------------------------------------------------------------------------------
# 2. walls
# --------------------------------------------------------------------------------------------------


def face_points(f, n=3):
    """A few points that really lie on a (trimmed) face: centroids of its first mesh triangles."""
    v, t = f.tessellate(0.01, 0.2)
    pts = []
    for tri in t[: max(1, len(t))][:: max(1, len(t) // n)][:n]:
        a, b, c = (v[k] for k in tri)
        pts.append(((a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3))
    return pts


def on_shape(f, shape_faces, tol=0.02) -> bool:
    import cadquery as cq

    pts = face_points(f)
    return bool(pts) and all(dist(cq.Vertex.makeVertex(*p), shape_faces) < tol for p in pts)


def smooth_neighbours(faces, all_faces, max_deg=5.0) -> list:
    """Faces sharing an edge with one of faces where the surface continues without a crease."""
    out = []
    for f in faces:
        fe = {e.hashCode(): e for e in f.Edges()}
        for g in all_faces:
            if g.hashCode() == f.hashCode():
                continue
            for e in g.Edges():
                if e.hashCode() in fe:
                    p = e.positionAt(0.5)
                    n1, n2 = f.normalAt(p), g.normalAt(p)
                    if abs(n1.dot(n2)) > math.cos(math.radians(max_deg)):
                        out.append(g)
                    break
    return out


def check_walls(core, tools: dict, nail=None) -> None:
    """Each group of holes we cut (conduit = wire channel + turn cavity + tube bore; pilots) vs every face of the
    core that is not part of that group and does not touch it (touching faces = the hole's own opening)."""
    print(f"\n2. Printed walls around the core's holes (min {P.MIN_WALL} mm)")
    tools = {k: v for k, v in tools.items() if k not in ("arm_grooves", "arm_notches", "boss_tongues")}  # by design
    if P.V2 and "mcu_pocket" in tools:  # the fins cut off beside the pocket's top are part of the same opening
        import cadquery as cq

        # (lifted 0.01 so the wall's own flat top, on the fins' bottom face, still counts as a wall surface)
        fins = F.pocket_fins().translate(cq.Vector(0, 0.01, 0))
        tools["mcu_pocket"] = cq.Compound.makeCompound([tools["mcu_pocket"], fins])
    tool_faces = {k: compound(v.Faces()) for k, v in tools.items()}
    groups: dict[str, list] = {k: [] for k in tools}
    for f in core.Faces():
        for k, tf in tool_faces.items():
            if on_shape(f, tf):
                groups[k].append(f)
                break
    res = {}
    all_faces = core.Faces()
    for k, hole in groups.items():
        if not hole:
            res[k] = None
            continue
        # the wire channel opens into the service pocket: one cavity, so neither counts as the other's wall
        joined = {"conduit": "tail_pocket", "tail_pocket": "conduit"}.get(k)
        edges = {e.hashCode() for f in hole for e in f.Edges()}
        ids = {f.hashCode() for f in hole} | {f.hashCode() for f in groups.get(joined, [])}
        # the faces the hole opens into, and faces that continue them smoothly (the round shape's surface is a
        # prism and a loft meeting tangentially at Z_ARC0: one surface, so the seam is not a wall)
        opening = [f for f in all_faces if f.hashCode() not in ids and any(e.hashCode() in edges for e in f.Edges())]
        ids |= {f.hashCode() for f in smooth_neighbours(opening, all_faces)}
        others = [
            f
            for f in all_faces
            if f.hashCode() not in ids and not any(e.hashCode() in edges for e in f.Edges())
        ]
        hole_c = compound(hole)
        if P.V2 and k == "mcu_pocket":  # above the nail edge the pocket has no printed side wall (fins cut off, the
            # boss + flange are there): measure below it, else the fin cut's corners read as thin walls
            hole_c = hole_c.intersect(F.box(-F.XB, F.XB, -F.XB, G.NAIL_EDGE_Y - 0.05, -F.XB, F.BIG))
        d = BRepExtrema_DistShapeShape(hole_c.wrapped, compound(others).wrapped)
        d.Perform()
        w = float(d.Value())
        q = d.PointOnShape1(1)
        res[k] = dict(mm=round(w, 3), at=[round(q.X(), 2), round(q.Y(), 2), round(q.Z(), 2)])
        # the conduit crosses the reference hub (z < Z_KEEP): its 5 mm tongue also holds a tendon slot, so the
        # limit there is 0.8 (2 perimeters); everything else gets MIN_WALL
        lim = 0.8 if k == "conduit" else P.MIN_WALL
        note = " (hub; limit 0.8)" if k == "conduit" else ""
        if P.V2 and k.startswith("nail_pilot"):  # blind pilot: its bottom is FLOOR_KEEP above the pad pocket floor
            lim, note = P.FLOOR_KEEP, f" (blind pilot over the pad pocket; limit FLOOR_KEEP {P.FLOOR_KEEP})"
        print("  " + check(w >= lim - 1e-3, f"{k}: {w:.2f} mm at ({q.X():.1f}, {q.Y():.1f}, {q.Z():.1f})" + note))
    REPORT["walls"] = res
    # core thickness behind the pad and tip pockets, and the narrowest cross-section up to the fold corner
    areas = []
    for z in np.arange(P.Z_KEEP, float(G.QB[1]) + 0.01, 0.5):
        s = core.intersect(F.box(-F.XB, F.XB, -F.XB, F.BIG, z, z + 0.02))
        areas.append((float(s.Volume() / 0.02), float(z)))
    a_min = min(areas)
    tip_t = float(np.dot(G.NAIL_EDGE - G.STEP_P, G.N_TIP))
    REPORT["core_min_section"] = dict(mm2=round(a_min[0], 1), at_z=a_min[1], step_wall_height_mm=round(tip_t, 2))
    boss_carries = P.V2 and nail is not None and P.NAIL_BOSS_CLR_Z == 0
    if not boss_carries:
        print("  " + check(a_min[0] >= 60, f"core bridge: narrowest section between the hub and the fold "
                           f"{a_min[0]:.0f} mm2 at z {a_min[1]:.1f} (reference neck z 0.5..5: ~70 mm2)"))
    else:  # v2: the screwed nail's boss presses on the MCU pocket's end walls, so core + nail carry the bending
        z = a_min[1]
        a_nail = float(nail.intersect(F.box(-F.XB, F.XB, -F.XB, F.BIG, z, z + 0.02)).Volume() / 0.02)
        REPORT["core_min_section"]["with_nail_mm2"] = round(a_min[0] + a_nail, 1)
        print("  " + check(a_min[0] + a_nail >= 60, f"core bridge with the nail + its press-fit boss: "
                           f"{a_min[0] + a_nail:.0f} mm2 at z {z:.1f} (reference neck z 0.5..5: ~70 mm2)"))
        print(f"  info: core alone {a_min[0]:.0f} mm2 there (print the core with walls along z; bench-test bending)")


# --------------------------------------------------------------------------------------------------
# 3. magnets over chips
# --------------------------------------------------------------------------------------------------


def check_taxels(env, outer=None) -> None:
    print("\n3. Magnets over their chips")
    rows = []
    if outer is not None:  # silicone over each magnet's outer rim, measured to the (curved) outer surface
        import cadquery as cq

        faces = compound(outer.Faces())
        for t, (_, m_in, n) in zip(G.taxels(), G.magnets()):
            u = np.cross(n, [1.0, 0, 0]) if abs(n[0]) < 0.9 else np.cross(n, [0, 1.0, 0])
            u /= np.linalg.norm(u)
            w = np.cross(n, u)
            c = m_in + P.MAG_T * n
            rim = [c + G.R_MAG * (np.cos(a) * u + np.sin(a) * w) for a in np.linspace(0, 2 * np.pi, 16, endpoint=False)]
            cov = min(dist(cq.Vertex.makeVertex(*map(float, q)), faces) for q in rim)
            REPORT.setdefault("magnet_cover_mm", {})[t.name] = round(cov, 3)
            print("  " + check(cov >= P.SKIN_MIN - 1e-3, f"{t.name:11s} cover over the magnet's rim: min {cov:.2f} mm"))
    # v2: the magnets tilt with the sheet (6.5 deg on the pad), so the rim comes up to ~0.11 closer to the chip
    lat_max, gap_tol = (0.15, 0.15) if P.V2 else (0.1, 0.01)
    for t, m, c in zip(G.taxels(), env["magnet_list"], env["chip_list"]):
        cm, cc = m.Center(), c.Center()
        off = np.array([cm.x - cc.x, cm.y - cc.y, cm.z - cc.z])
        lat = float(np.linalg.norm(off - np.dot(off, t.normal) * t.normal))
        gap = dist(m, c)
        rows.append(
            dict(taxel=t.name, lateral_mm=round(lat, 4), gap_mm=round(gap, 4), polarity=t.polarity)
        )
        print(
            "  "
            + check(
                lat <= lat_max and abs(gap - P.SOFT_GAP) < gap_tol,
                f"{t.name:11s} lateral offset {lat:.3f} mm, magnet->chip gap {gap:.3f} mm (param {P.SOFT_GAP})",
            )
        )
    REPORT["taxels"] = rows


# --------------------------------------------------------------------------------------------------
# 4. DIP sweep
# --------------------------------------------------------------------------------------------------


def pen_depth(inter, mid_faces) -> float:
    """Max distance of the intersection's vertices from the middle's surface (= how deep we go in)."""
    best = 0.0
    for v in inter.Vertices():
        best = max(best, dist(v, mid_faces))
    return best


def check_sweep(parts, extra) -> None:
    print(
        f"\n4. DIP sweep vs the middle phalanx (flexion +, {P.SWEEP_DEG[0]}..{P.SWEEP_DEG[-1]} deg; "
        f"mechanical stops of the reference pair {P.DIP_STOPS_DEG[0]:.0f}..{P.DIP_STOPS_DEG[1]:.0f} deg)"
    )
    mid = extra["mid"]
    mid_faces = compound(mid.Faces())
    groups = {
        "reference distal": extra["dist"],
        "core": parts["core"],
        "nail": parts["nail"],
        "skin": [parts[n] for n in SILICONE],  # measured part by part (fusing them can fail on shared faces)
    }
    o = Vector(0, 0, 0)
    ax = Vector(1, 0, 0)
    rows = []
    print("  angle | reference | core      | nail      | skin (depth)")
    worst_rigid_in, worst_skin_in = 0.0, 0.0
    for a in P.SWEEP_DEG:
        r = {"deg": a}
        for k, s in groups.items():
            total, depth = 0.0, 0.0
            for part in s if isinstance(s, list) else [s]:
                v, i = vol(part.rotate(o, ax, a), mid)
                total += v
                if k == "skin" and v > TOL_VOL:
                    depth = max(depth, pen_depth(i, mid_faces))
            r[k] = round(total, 3)
            if depth > 0:
                r["skin_depth"] = round(depth, 3)
        rows.append(r)
        inside = P.DIP_STOPS_DEG[0] <= a <= P.DIP_STOPS_DEG[1]
        if inside:
            worst_rigid_in = max(worst_rigid_in, r["core"], r["nail"])
            worst_skin_in = max(worst_skin_in, r.get("skin_depth", 0.0))
        print(
            f"  {a:5.0f} | {r['reference distal']:9.3f} | {r['core']:9.3f} | {r['nail']:9.3f} | "
            f"{r['skin']:7.3f} ({r.get('skin_depth', 0):.2f})"
            + ("" if inside else "   <- outside the stops")
        )
    REPORT["sweep"] = rows
    print(
        "  "
        + check(
            worst_rigid_in <= TOL_VOL,
            f"rigid parts inside the stops: max overlap {worst_rigid_in:.3f} mm3 (touch <= {TOL_VOL})",
        )
    )
    print(
        "  "
        + check(
            worst_skin_in <= 0.3,
            f"silicone inside the stops: max depth {worst_skin_in:.2f} mm (<= 0.3 ok)",
        )
    )
    out_rows = [r for r in rows if not P.DIP_STOPS_DEG[0] <= r["deg"] <= P.DIP_STOPS_DEG[1]]
    worse = [r["deg"] for r in out_rows if r["core"] > r["reference distal"] + 0.05]
    print(
        "  "
        + check(
            not worse,
            "outside the stops the core never overlaps more than the reference part did"
            + (f" (worse at {worse})" if worse else ""),
        )
    )
    tv, _ = vol(parts["env_brass_tube"], mid)
    REPORT["tube_vs_unmodified_middle_mm3"] = round(tv, 3)
    print(
        f"  note: brass tube vs the UNMODIFIED middle phalanx {tv:.2f} mm3 = the 4.1 mm hole to add in its "
        f"{'-x' if P.TUBE_SIDE < 0 else '+x'} cheek (x {P.TUBE_SIDE * 5.5:.1f}..{P.TUBE_SIDE * 6.5:.1f})"
    )


# --------------------------------------------------------------------------------------------------
# 5. wire length
# --------------------------------------------------------------------------------------------------


def check_wire() -> None:
    print("\n5. Wire length over the DIP sweep")
    w = G.sweep_wire()
    b = G.sweep_wire(G.wire_length_back_exit)
    dw = max(w.values()) - min(w.values())
    db = max(b.values()) - min(b.values())
    REPORT["wire"] = dict(
        chosen_mm=round(min(w.values()), 2),
        change_mm=round(dw, 4),
        back_exit_change_mm=round(db, 2),
    )
    print(
        "  "
        + check(
            dw < 0.1,
            f"chosen route (hollow pin on the axis): {min(w.values()):.1f} mm, change {dw:.3f} mm",
        )
    )
    print(f"  for comparison, leaving the hub's back (r 7.5): change {db:.1f} mm")


# --------------------------------------------------------------------------------------------------
# 6. skin thickness, flange
# --------------------------------------------------------------------------------------------------


def check_skin(parts, extra) -> None:
    print(f"\n6. Skin (min {P.SKIN_MIN} mm everywhere)")
    import cadquery as cq

    shell, nail = parts[F.SKIN_OUTER], parts["nail"]
    outer = extra["outer"]
    outer_faces = compound(outer.Faces())
    rigid = cq.Compound.makeCompound(
        [
            parts[n]
            for n in (
                "core",
                "env_pad_board",
                "env_tip_board",
                "env_chips",
                "env_caps",
                "env_flex",
                "env_tail",
                *(("env_sheet",) if P.V2 else ("env_board_screw",)),
            )
        ]
    )
    pts = []
    for f in shell.Faces():
        if not on_shape(f, outer_faces, tol=0.02):
            continue  # not on the outer surface
        for u in np.linspace(0.05, 0.95, 7):
            for v in np.linspace(0.05, 0.95, 7):
                q = f.positionAt(float(u), float(v))
                pts.append(cq.Vertex.makeVertex(q.x, q.y, q.z))
    near_nail = 0
    thick = []
    for p in pts:
        if (
            dist(p, nail) < 1.5
        ):  # at the nail edge the skin dives under the nail: measured as the flange
            near_nail += 1
            continue
        thick.append((dist(p, rigid), p))
    tmin, pmin = min(thick, key=lambda t: t[0])
    c = pmin.Center()
    REPORT["skin_min_mm"] = dict(
        value=round(tmin, 3), at=[round(c.x, 2), round(c.y, 2), round(c.z, 2)], samples=len(thick)
    )
    print(
        "  "
        + check(
            tmin >= P.SKIN_MIN - 1e-3,
            f"over the outer surface ({len(thick)} samples): min {tmin:.2f} mm at "
            f"({c.x:.1f}, {c.y:.1f}, {c.z:.1f})",
        )
    )
    # flange: thickness between the core and the nail, and the area clamped by the nail
    # (no flange-volume boolean here: flange_zone ∩ sleeve was the one step that ran out of memory, twice)
    clamp = 0.0
    nail_faces = compound(nail.Faces())
    for f in shell.Faces():
        if on_shape(f, nail_faces, tol=0.02):
            clamp += f.Area()
    REPORT["flange"] = dict(
        thickness_mm=P.FLANGE_T,
        squeeze_mm=P.FLANGE_SQUEEZE,
        clamp_area_mm2=round(clamp, 1),
    )
    print(
        "  "
        + check(
            P.FLANGE_T >= P.SKIN_MIN,
            f"flange {P.FLANGE_T} mm thick (cast {P.FLANGE_T + P.FLANGE_SQUEEZE}, "
            f"squeezed {P.FLANGE_SQUEEZE}), clamped area under the nail {clamp:.0f} mm2",
        )
    )
    # tip taxel vs nail and mould seam
    tip = [t for t in G.taxels() if t.name == "tip"][0]
    d_nail = dist(cq.Vertex.makeVertex(*map(float, tip.surface)), nail)
    REPORT["tip_surface_to_nail_mm"] = round(d_nail, 2)
    print(
        "  "
        + check(
            d_nail >= P.MAG_D / 2 + 2.0,
            f"nail edge {d_nail:.1f} mm from the tip taxel's surface point",
        )
    )


# --------------------------------------------------------------------------------------------------


def main(sections: set[int] | None = None) -> int:
    """sections: the check numbers to run (0..6); None = all. Running them in separate processes (e.g. `0 1`, then
    `2 3 4 5 6`) keeps the peak memory lower on a 16 GB machine; the build comes from the cache each time."""
    run = (lambda k: True) if not sections else (lambda k: k in sections)
    t0 = time.time()
    print(f"Building ({P.VERSION}) ...")
    res = F.build(moulds=True, log=lambda *a: None)
    parts, extra = res["parts"], res["extra"]
    REPORT_EXTRA["cap_env"] = extra["moulds"]["_cap_env"]
    REPORT_EXTRA["channels"] = extra["moulds"]["_channels"]
    REPORT_EXTRA["cap_a"] = extra["moulds"].get("_cap_a")
    REPORT_EXTRA["voids"] = extra["voids"]
    print(f"built in {time.time() - t0:.0f} s")
    if run(0):
        check_single(parts)
    if run(1):
        check_interference(parts)
    if run(2):
        check_walls(parts["core"], extra["void_tools"], parts["nail"])
    if run(3):
        check_taxels(extra["env"], extra["outer"])
    if run(4):
        check_sweep(parts, extra)
    if run(5):
        check_wire()
    if run(6):
        check_skin(parts, extra)
    REPORT["summary"] = G.summary()
    REPORT["fails"] = FAILS
    F.OUT.mkdir(exist_ok=True)
    name = "checks.json" if not sections else "checks_" + "".join(map(str, sorted(sections))) + ".json"
    (F.OUT / name).write_text(json.dumps(REPORT, indent=2))
    print(
        f"\n{len(FAILS)} failed check(s) in {time.time() - t0:.0f} s" + ("" if not FAILS else ":")
    )
    for f in FAILS:
        print("  - " + f)
    return 1 if FAILS else 0


def check_single(parts) -> None:
    print("\n0. Single solids")
    for n, s in parts.items():
        k = len(s.Solids())
        expect = {"env_chips": 6 if P.V2 else 5, "env_caps": len(P.CAPS), "env_magnets": 5, "env_nail_screws": 2,
                  "env_sheet": 2, "env_mcu_chips": len(P.MCU_CHIPS)}.get(n, 1)
        if k != expect:
            print("  " + check(False, f"{n}: {k} solids (expected {expect})"))
        if not s.isValid():
            print("  " + check(False, f"{n}: invalid solid (a boolean went wrong)"))
    print(f"  {len(parts)} parts checked")


if __name__ == "__main__":
    sys.exit(main({int(a) for a in sys.argv[1:]} or None))
