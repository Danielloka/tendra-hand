"""Small ratchet tensioner spool for the test motor (28BYJ-48, 2026-12-10).

The forearm spool (`forearm/parts.py`: hub + ratchet cup + tensioner with flexure pawls, ORCA-style) scaled down
to sit straight on the test motor's shaft, with a smaller spool radius (more pull, less speed):

| | forearm (HLS3606M) | this one (28BYJ-48) |
|---|---|---|
| spool radius (strand centre line) | 6.5 mm | **5.0 mm** (`--radius`) |
| outer diameter (ratchet cup) | 21 mm | 16 mm |
| height hub + tensioner (with its hat) | ~15 mm (+ screw) | 13.5 mm |
| hex key | 12 mm | 8 mm |
| teeth / pawls / step | 30 / 3 / 4 deg (0.45 mm) | 24 / 3 / 5 deg (0.44 mm at r 5) |
| mount | horn + 4 pins + M2.3 screw | double-D bore, 4 mm deep (5 mm shaft, flats 3 mm) |

Parts (frame: shaft axis = +Z, z = 0 = the hub's bottom face, which faces the motor):

- **hub**: double-D bore 4 mm deep, flexor groove, ratchet cup (24 internal teeth), post (r 2) for the tensioner.
- **tensioner**: 3 flexure pawls (staggered by 1/3 tooth -> 5 deg clicks), extensor groove, 8 mm hex with an
  It turns on the post. On top of the hex: a small **hat** (owner, 2026-12-10) that goes over the top 1 mm of
  the post, with a hole of the same size as the post's screw pilot (1.8 mm) and the tightening arrow
  (anticlockwise seen from the top). The hat's roof rests on the post top; an **M2 x 6 self-tapping screw** goes
  through it into the post and screws the tensioner to the hub. Screw it snug to lock, back it off a little to
  re-tension. The bottom 1 mm of the post is solid (no hole), 1.5 mm above the shaft.

Both strands of a joint's loop are tied in their groove's anchor (a small chord tunnel + knot pocket). Wind the
tensioner with an 8 mm socket or spanner: the loop gets tight and the pawls hold it.

Run:  uv run --no-project --python 3.12 --with cadquery --with trimesh --with networkx --with lxml python hardware/cad/spool_ratchet_v0.py
      (add --radius 3.5 for an even smaller spool; the groove floor must stay >= 1.1 mm outside the bore)
Output: hardware/print/v0/ratchet_spool/ (oriented STLs, one 3MF plate, print_info.json)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cadquery as cq

OUT = Path(__file__).resolve().parents[1] / "print" / "v0" / "ratchet_spool"

# --- motor shaft (28BYJ-48 output) ---------------------------------------------------------------
SHAFT_D, SHAFT_FLATS = 5.0, 3.0  # round 5 mm, flats 3 mm apart (owner, 2026-12-10)
SHAFT_DEPTH = 4.0  # how far the shaft goes into the hub (owner)
BORE_FITS = {"f05": 0.05, "f15": 0.15}  # added to the bore (owner 2026-12-10: a little tighter than 0.10/0.20)

# --- spool -----------------------------------------------------------------------------------------
STRAND_D = 0.40
SPOOL_R = 5.0  # strand centre line (owner 2026-12-10; forearm: 6.5)
GROOVE_W = 1.6  # 4 strand widths
FLANGE_EXTRA = 1.6  # flange radius = groove floor + this
FLANGE_T = 0.8

# --- ratchet ---------------------------------------------------------------------------------------
TEETH_N = 24
PAWLS = 3
# owner 2026-12-10: the whole part 2 mm wider (cup 14 -> 16 mm)
TEETH_TIP_R = 6.3  # internal teeth: tip (innermost)
TEETH_ROOT_R = 7.0
CUP_R = 8.0
CUP_FLOOR_T = 1.4  # above the shaft: 0.5 of floor, then POST_SOLID of solid post
CUP_DEPTH = 2.0
PAWL_T = 1.0  # design value; the test plate has 0.8 / 1.0 / 1.2
PAWL_ROOT_R = 3.1
POST_R = 2.0
PILOT_D = 1.8  # M2 self-tapping into PLA/PETG (owner: a little wider than 1.6)
POST_SOLID = 1.0  # the post's bottom 1 mm has no hole (owner)
ANCHOR_BRIDGE = 0.9  # material between the strand tunnel and the groove floor (owner: deeper, so it won't break)
ANCHOR_HOLE_D = 0.8
CLEAR_TURN = 0.2  # running clearance tensioner <-> hub (radial and axial)
HEX_AF, HEX_H = 8.0, 2.0
HAT_D = 7.4  # hat on the tensioner: < the 8 mm hex, so the socket still goes on
HAT_ROOF = 0.8  # roof above the post top (owner: hat 1.5 mm max above the hex)
HAT_GRIP = 0.7  # how far the post reaches up into the hat
HAT_HOLE_D = PILOT_D  # owner: the same hole as the post's
SCREW_L = 6.0  # M2 x 6: 5.2 mm into the post (x 8 would bottom out in the shorter pilot)
HEAD = (3.8, 1.3)  # M2 pan head


def cyl(r: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def poly(pts, z0: float, z1: float) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


class Spool:
    """All derived numbers for one spool radius."""

    def __init__(self, spool_r: float = SPOOL_R):
        self.r = spool_r
        self.groove_r = spool_r - STRAND_D / 2
        self.flange_r = self.groove_r + FLANGE_EXTRA
        z = {}
        z["flange0"] = (0.0, FLANGE_T)
        z["flex_groove"] = (z["flange0"][1], z["flange0"][1] + GROOVE_W)
        z["flange1"] = (z["flex_groove"][1], z["flex_groove"][1] + FLANGE_T)
        z["cup_floor"] = (z["flange1"][1], z["flange1"][1] + CUP_FLOOR_T)
        z["cup_top"] = z["cup_floor"][1] + CUP_DEPTH
        z["pawl"] = (z["cup_floor"][1] + CLEAR_TURN, z["cup_top"] - CLEAR_TURN)
        z["t_flange0"] = (z["cup_top"] + CLEAR_TURN, z["cup_top"] + CLEAR_TURN + FLANGE_T)
        z["ext_groove"] = (z["t_flange0"][1], z["t_flange0"][1] + GROOVE_W)
        z["t_flange1"] = (z["ext_groove"][1], z["ext_groove"][1] + FLANGE_T)
        z["hex"] = (z["t_flange1"][1], z["t_flange1"][1] + HEX_H)
        z["post_top"] = z["hex"][1] + HAT_GRIP
        z["hat"] = (z["hex"][1], z["post_top"] + HAT_ROOF)  # the roof rests on the post top
        z["pilot"] = (z["cup_floor"][1] + POST_SOLID, z["post_top"])
        z["head"] = (z["hat"][1], z["hat"][1] + HEAD[1])
        self.z = z

    def checks(self, fit: float) -> dict:
        bore_r = (SHAFT_D + fit) / 2
        roof = self.z["pilot"][0] - SHAFT_DEPTH - 0.1
        t_wall = self.groove_r - (POST_R + CLEAR_TURN)
        mid = self.anchor_mid()
        out = {
            "groove_wall_hub_mm": round(self.groove_r - bore_r, 2),
            "groove_wall_tensioner_mm": round(t_wall, 2),
            "bore_roof_mm": round(roof, 2),
            "anchor_bridge_mm": ANCHOR_BRIDGE,
            "anchor_wall_to_hub_bore_flat_mm": round(mid - ANCHOR_HOLE_D / 2 - (SHAFT_FLATS + fit) / 2, 2),
            "anchor_wall_to_tensioner_bore_mm": round(mid - ANCHOR_HOLE_D / 2 - POST_R - CLEAR_TURN, 2),
            "anchor_chord_deg": round(self.anchor_chord(), 1),
            "screw_in_post_mm": round(SCREW_L - HAT_ROOF, 1),
            "pilot_depth_mm": round(self.z["pilot"][1] - self.z["pilot"][0], 2),
            "hex_vs_flange_ok": HEX_AF / 2 <= self.flange_r + 0.5,
        }
        assert out["groove_wall_hub_mm"] >= 1.0, out
        assert t_wall >= 1.2, out
        assert roof >= 1.4, out
        assert out["anchor_wall_to_tensioner_bore_mm"] >= 0.6, out
        assert out["pilot_depth_mm"] > out["screw_in_post_mm"], out
        assert TEETH_N % PAWLS == 0
        return out

    def anchor_mid(self) -> float:
        """Distance of the anchor tunnel's middle from the axis."""
        return self.groove_r - ANCHOR_BRIDGE - ANCHOR_HOLE_D / 2

    def anchor_chord(self) -> float:
        return 2 * math.degrees(math.acos(self.anchor_mid() / self.groove_r))


def _anchor(sp: Spool, z_mid: float, ang_mid: float) -> cq.Workplane:
    """Strand anchor: a chord tunnel through the groove core (its middle ANCHOR_BRIDGE below the groove floor)
    plus a knot pocket at the exit. Centred on `ang_mid`."""
    r = sp.groove_r
    chord = sp.anchor_chord()
    a0, a1 = math.radians(ang_mid - chord / 2), math.radians(ang_mid + chord / 2)
    p0 = cq.Vector(r * math.cos(a0), r * math.sin(a0), z_mid)
    p1 = cq.Vector(r * math.cos(a1), r * math.sin(a1), z_mid)
    d = (p1 - p0).normalized()
    tunnel = cq.Workplane(cq.Plane(origin=p0 - d * 0.5, xDir=(0, 0, 1), normal=d)).circle(ANCHOR_HOLE_D / 2)
    tunnel = tunnel.extrude((p1 - p0).Length + 1.0)
    knot = cq.Workplane(cq.Plane(origin=p1 - d * 0.8, xDir=(0, 0, 1), normal=d)).circle(0.75)
    return tunnel.union(knot.extrude(1.8))


def _double_d(fit: float, z0: float, z1: float) -> cq.Workplane:
    r = (SHAFT_D + fit) / 2
    f = (SHAFT_FLATS + fit) / 2
    return cyl(r, z0, z1).intersect(box(-f, f, -r - 1, r + 1, z0 - 1, z1 + 1))


def teeth_cavity(z0: float, z1: float) -> cq.Workplane:
    """Sawtooth inside the cup: radial locking faces facing +theta; the tensioner turns freely in +theta."""
    pts = []
    for i in range(TEETH_N):
        a = 2 * math.pi * i / TEETH_N
        pts.append((TEETH_TIP_R * math.cos(a), TEETH_TIP_R * math.sin(a)))
        pts.append((TEETH_ROOT_R * math.cos(a + 1e-3), TEETH_ROOT_R * math.sin(a + 1e-3)))
    return poly(pts, z0, z1)


def hub(sp: Spool, fit: float) -> cq.Workplane:
    z = sp.z
    out = cyl(sp.flange_r, *z["flange0"])
    out = out.union(cyl(sp.groove_r, z["flex_groove"][0] - 0.01, z["flex_groove"][1] + 0.01))
    out = out.union(cyl(sp.flange_r, *z["flange1"]))
    cup = cyl(CUP_R, z["cup_floor"][0] - 0.01, z["cup_top"])
    out = out.union(cup.cut(teeth_cavity(z["cup_floor"][1], z["cup_top"] + 1)))
    out = out.union(cyl(POST_R, z["cup_floor"][1] - 0.01, z["post_top"]))
    out = out.cut(_double_d(fit, -1, SHAFT_DEPTH + 0.1))
    out = out.cut(cyl(PILOT_D / 2, z["pilot"][0], z["post_top"] + 1))  # bottom POST_SOLID of the post is solid
    # anchor centred opposite a flat of the bore, where the groove core is thickest
    out = out.cut(_anchor(sp, sum(z["flex_groove"]) / 2, 180.0))
    # index mark on the cup rim, in line with the flats (servo/stepper zero reference)
    out = out.cut(box(CUP_R - 0.5, CUP_R + 1, -0.25, 0.25, z["cup_top"] - 0.5, z["cup_top"] + 1))
    return out


def _pawl_pts(k: int, pawl_t: float, n: int = 24):
    """Spiral flexure arm from the tensioner ring out to the tooth root, running in -theta from root to tip so
    the locking load compresses it; thicker at the root."""
    pitch = 360.0 / TEETH_N
    tip_a = math.radians(k * (360.0 / PAWLS + pitch / PAWLS) + 0.6)
    sweep = math.radians(95.0)
    r_tip = TEETH_ROOT_R - 0.1
    outer, inner = [], []
    for i in range(n + 1):
        t = i / n
        a = tip_a + sweep * (1 - t)
        r = PAWL_ROOT_R + (r_tip - PAWL_ROOT_R) * t**1.3
        th = pawl_t * (1.0 + 0.6 * (1 - t))
        outer.append((r * math.cos(a), r * math.sin(a)))
        inner.append(((r - th) * math.cos(a), (r - th) * math.sin(a)))
    return outer + inner[::-1]


def _tighten_arrow(z_top: float, depth: float = 0.4, r: float = 2.4) -> cq.Workplane:
    w, n = 0.5, 16
    a0, a1 = math.radians(150.0), math.radians(240.0)
    arc = [a0 + (a1 - a0) * i / n for i in range(n + 1)]
    outer = [((r + w / 2) * math.cos(a), (r + w / 2) * math.sin(a)) for a in arc]
    inner = [((r - w / 2) * math.cos(a), (r - w / 2) * math.sin(a)) for a in arc]
    body = poly(outer + inner[::-1], z_top - depth, z_top + 1)
    tip = a1 + math.radians(18.0)
    head = [
        ((r + 0.65) * math.cos(a1), (r + 0.65) * math.sin(a1)),
        (r * math.cos(tip), r * math.sin(tip)),
        ((r - 0.65) * math.cos(a1), (r - 0.65) * math.sin(a1)),
    ]
    return body.union(poly(head, z_top - depth, z_top + 1))


def tensioner(sp: Spool, pawl_t: float = PAWL_T) -> cq.Workplane:
    z = sp.z
    zp0, zp1 = z["pawl"]
    out = cyl(PAWL_ROOT_R + 0.1, zp0, z["t_flange0"][0] + 0.01)
    for k in range(PAWLS):
        out = out.union(poly(_pawl_pts(k, pawl_t), zp0, zp1))
    out = out.union(cyl(sp.flange_r, *z["t_flange0"]))
    out = out.union(cyl(sp.groove_r, z["ext_groove"][0] - 0.01, z["ext_groove"][1] + 0.01))
    out = out.union(cyl(sp.flange_r, *z["t_flange1"]))
    hexb = (
        cq.Workplane("XY")
        .workplane(offset=z["hex"][0] - 0.01)
        .polygon(6, HEX_AF / math.cos(math.pi / 6))
    )
    out = out.union(hexb.extrude(z["hex"][1] - z["hex"][0] + 0.01))
    hat = cyl(HAT_D / 2, z["hat"][0] - 0.01, z["hat"][1]).faces(">Z").edges().chamfer(0.3)
    out = out.union(hat)
    out = out.cut(cyl(POST_R + CLEAR_TURN, zp0 - 1, z["post_top"]))  # bore up to the hat's roof
    out = out.cut(cyl(HAT_HOLE_D / 2, z["post_top"] - 1, z["hat"][1] + 1))
    out = out.cut(_anchor(sp, sum(z["ext_groove"]) / 2, 55.0))
    return out.cut(_tighten_arrow(z["hat"][1], depth=0.25))  # thin roof: shallow arrow


def on_bed(wp: cq.Workplane, flip: bool) -> cq.Workplane:
    if flip:
        wp = wp.rotate((0, 0, 0), (1, 0, 0), 180)
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def _vol(wp: cq.Workplane) -> float:
    return sum(v.Volume() for v in wp.solids().vals())


def interference(sp: Spool) -> tuple[float, float]:
    """Volume shared at rest: (everything except the pawl layer, must be 0; hub/tensioner inside the pawl layer =
    the pawl tips resting on a tooth slope, i.e. the flexure preload, small)."""
    h, t = hub(sp, 0.15), tensioner(sp)
    zp0, zp1 = sp.z["pawl"]
    band = box(-20, 20, -20, 20, zp0, zp1)
    ht = h.intersect(t)
    in_band = _vol(ht.intersect(band)) if ht.solids().vals() else 0.0
    clash = _vol(ht) - in_band
    return clash, in_band


def main() -> None:
    import trimesh

    ap = argparse.ArgumentParser()
    ap.add_argument("--radius", type=float, default=SPOOL_R)
    args = ap.parse_args()
    sp = Spool(args.radius)

    OUT.mkdir(parents=True, exist_ok=True)
    parts = {f"hub_{k}": (hub(sp, v), False) for k, v in BORE_FITS.items()}
    for t in (0.8, 1.0, 1.2):
        parts[f"tensioner_pt{round(t * 10):02d}"] = (
            tensioner(sp, t),
            True,
        )  # hat down, pawls on top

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

    scene = trimesh.Scene()
    for i, name in enumerate(parts):
        m = meshes[name].copy()
        m.apply_translation(((i % 3) * 20 - 20, (i // 3) * 20 - 10, 0))
        scene.add_geometry(m, node_name=f"{name}_{i}", geom_name=f"{name}_{i}")
    (OUT / "ratchet_spool_plate.3mf").write_bytes(trimesh.exchange.threemf.export_3MF(scene))

    step = 360 / TEETH_N / PAWLS
    info["_design"] = {
        "spool_r_mm": sp.r,
        "flange_r_mm": round(sp.flange_r, 2),
        "outer_d_mm": 2 * CUP_R,
        "height_mm_total": round(sp.z["hat"][1], 2),
        "ratchet_step_deg": step,
        "ratchet_step_strand_mm": round(math.radians(step) * sp.r, 3),
        "strand_mm_per_output_rev": round(2 * math.pi * sp.r, 1),
        "pull_vs_10mm_spool": round(10.0 / sp.r, 2),
        "hub_tensioner_overlap_mm3": round(interference(sp)[0], 4),
        "pawl_preload_overlap_mm3": round(interference(sp)[1], 3),
        **sp.checks(min(BORE_FITS.values())),
        "screw": f"M2 x {SCREW_L:g} self-tapping (pan head) through the tensioner's hat into the post",
    }
    (OUT / "print_info.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))
    ok = all(v["valid"] and v["solids"] == 1 for k, v in info.items() if not k.startswith("_"))
    ok = ok and info["_design"]["hub_tensioner_overlap_mm3"] < 1e-3
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
