"""Single parts of the forearm, each in its own local frame (CadQuery).

- `hls3606m()`: the Feetech HLS3606M as **one solid** (case, tabs with the 4 holes, boss, spline), servo frame
  (origin on the shaft axis in the case top face, +Z out of the shaft, +X along the case to its long end).
- `horn()`: the aluminium horn that comes with it (disc, hub, 8 x M2 on PCD 12).
- Spool (ORCA-style tensioner, see README; 2026-12-10: r 5 and the hat of the newest spool,
  `../spool_ratchet_v0.py`): `hub()` on the horn (flexor groove + ratchet cup + post), `tensioner()` (3 flexure
  pawls + extensor groove + 12 mm hex + a hat over the post top), `centre_screw()`, `pins()`.
  All in the servo frame, so they drop straight onto `hls3606m()`.
- `rod()`: the 2 mm aluminium turning rod, local frame: axis along +X, centred.
"""

from __future__ import annotations

import math

import cadquery as cq

import params as P


def cyl(r: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def poly(pts, z0: float, z1: float) -> cq.Workplane:
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


def ring(r0: float, r1: float, z0: float, z1: float) -> cq.Workplane:
    return cyl(r1, z0, z1).cut(cyl(r0, z0 - 1, z1 + 1))


# -----------------------------------------------------------------------------------------------------
# HLS3606M
# -----------------------------------------------------------------------------------------------------
def hls3606m() -> cq.Workplane:
    h = P.HLS
    hw = P.HLS_HALF_W
    case = box(P.HLS_X0, P.HLS_X1, -hw, hw, -h["H"], 0.0).edges("|Z").fillet(0.6)
    tz0, tz1 = P.HLS_TAB_Z
    tabs = (
        box(P.HLS_TAB_X[0], P.HLS_TAB_X[1], -hw, hw, tz0, tz1)
        .edges("|Z")
        .fillet(h["tab_corner_r"] - 0.01)
    )
    body = case.union(tabs)
    for x in P.HLS_HOLE_X:
        for y in (-h["tab_hole_y"], h["tab_hole_y"]):
            body = body.cut(cyl(h["tab_hole_d"] / 2, tz0 - 1, tz1 + 1, x, y))
    body = body.union(cyl(h["boss_d"] / 2, -0.1, h["boss_h"]))
    body = body.union(cyl(h["spline_d"] / 2, h["boss_h"] - 0.1, h["boss_h"] + h["spline_h"]))
    return body


def hls_keepout() -> cq.Workplane:
    """Cable exit at the long end (not dimensioned in the drawing): keep this free."""
    x0, x1, y0, y1, z0, z1 = P.HLS["cable_exit"]
    return box(x1, x1 + 5.0, y0, y1, -P.HLS["H"] + z0, -P.HLS["H"] + z1)


def horn() -> cq.Workplane:
    h = P.HORN
    disc = cyl(h["d"] / 2, P.HORN_Z0, P.HORN_DISC_TOP)
    hub = cyl(h["hub_d"] / 2, P.HORN_DISC_TOP - 0.1, P.HORN_HUB_TOP)
    out = disc.union(hub)
    out = out.cut(cyl(4.4 / 2, P.HORN_HUB_TOP - 2.0, P.HORN_HUB_TOP + 1))  # screw head recess
    out = out.cut(cyl(2.4 / 2, P.HORN_Z0 - 1, P.HORN_HUB_TOP + 1))
    spline_top = P.HLS["boss_h"] + P.HLS["spline_h"]
    out = out.cut(cyl(P.HLS["spline_d"] / 2, P.HORN_Z0 - 1, spline_top))  # 25T spline bore
    for i in range(h["holes"]):
        a = math.radians(45 * i)
        out = out.cut(
            cyl(
                0.8,
                P.HORN_Z0 - 1,
                P.HORN_DISC_TOP + 1,
                h["pcd"] / 2 * math.cos(a),
                h["pcd"] / 2 * math.sin(a),
            )
        )
    return out


# -----------------------------------------------------------------------------------------------------
# Spool
# -----------------------------------------------------------------------------------------------------
PIN_ANGLES = (45.0, 135.0, 225.0, 315.0)  # 4 of the horn's 8 holes


def _pin_xy():
    r = P.HORN["pcd"] / 2
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in PIN_ANGLES]


def _anchor(z_mid: float, ang_mid: float) -> cq.Workplane:
    """Strand anchor (newest spool, 2026-12-10): a chord tunnel through the groove core, its middle ANCHOR_BRIDGE
    below the groove floor (the old tunnel ran at the surface and its skin broke), plus a knot pocket at the exit.
    Centred on `ang_mid`. The strand is threaded in and knotted."""
    r = P.GROOVE_R
    mid = anchor_mid()
    chord = 2 * math.acos(mid / r)
    a0, a1 = math.radians(ang_mid) - chord / 2, math.radians(ang_mid) + chord / 2
    p0 = cq.Vector(r * math.cos(a0), r * math.sin(a0), z_mid)
    p1 = cq.Vector(r * math.cos(a1), r * math.sin(a1), z_mid)
    d = (p1 - p0).normalized()
    tunnel = cq.Workplane(cq.Plane(origin=p0 - d * 0.5, xDir=(0, 0, 1), normal=d))
    tunnel = tunnel.circle(P.ANCHOR_HOLE_D / 2).extrude((p1 - p0).Length + 1.0)
    knot = cq.Workplane(cq.Plane(origin=p1 - d * 0.8, xDir=(0, 0, 1), normal=d)).circle(0.75)
    return tunnel.union(knot.extrude(1.8))


def anchor_mid() -> float:
    """Distance of the anchor tunnel's middle from the spool axis."""
    return P.GROOVE_R - P.ANCHOR_BRIDGE - P.ANCHOR_HOLE_D / 2


def teeth_cavity(z0: float, z1: float) -> cq.Workplane:
    """The space inside the ratchet cup: a sawtooth (radial locking faces at angle i * pitch, facing +theta,
    a slope from the root back to the tip over one pitch). Free direction of the tensioner: +theta."""
    n = P.TEETH_N
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        pts.append((P.TEETH_TIP_R * math.cos(a), P.TEETH_TIP_R * math.sin(a)))
        pts.append((P.TEETH_ROOT_R * math.cos(a + 1e-3), P.TEETH_ROOT_R * math.sin(a + 1e-3)))
    return poly(pts, z0, z1)


def hub() -> cq.Workplane:
    z = P.Z
    plate = cyl(P.FLANGE_R, z["hub0"], z["hub1"])
    core = cyl(P.GROOVE_R, z["flex_groove"][0] - 0.01, z["flex_groove"][1] + 0.01)
    flange = cyl(P.FLANGE_R, z["flange1"][0], z["flange1"][1])
    cup = cyl(P.CUP_R, z["cup_floor"][0] - 0.01, z["cup_top"])
    cup = cup.cut(teeth_cavity(z["cup_floor"][1], z["cup_top"] + 1))
    post = cyl(P.POST_R, z["cup_floor"][1] - 0.01, z["post_top"]).faces(">Z").edges().chamfer(0.3)
    out = plate.union(core).union(flange).union(cup).union(post)
    # underside: horn hub recess, pin holes (blind, 0.5 roof), centre screw bore
    out = out.cut(cyl(P.HORN["hub_d"] / 2 + 0.2, z["hub0"] - 1, P.HORN_HUB_TOP + 0.2))
    for x, y in _pin_xy():
        out = out.cut(
            cyl(P.PIN["d"] / 2 + 0.05, z["hub0"] - 1, z["hub0"] + P.PIN["up"] + 0.1, x, y)
        )
    out = out.cut(cyl(P.SCREW_BORE_D / 2, z["hub0"] - 1, z["post_top"] + 1))
    out = out.cut(_anchor(sum(z["flex_groove"]) / 2, 180.0))
    # a printed index mark on the cup rim (lines the spool up with the servo's centre position)
    out = out.cut(box(P.CUP_R - 0.6, P.CUP_R + 1, -0.3, 0.3, z["cup_top"] - 0.6, z["cup_top"] + 1))
    return out


def _pawl_pts(k: int, n: int = 24, pawl_t: float | None = None):
    """One flexure pawl: a spiral arm from the central ring (r 5) out to the tip (near the tooth root),
    running in -theta from root to tip so the locking load compresses it."""
    pitch = 360.0 / P.TEETH_N
    tip_a = math.radians(k * (360.0 / P.PAWLS + pitch / P.PAWLS) + 0.6)  # staggered by 1/3 tooth
    sweep = math.radians(95.0)
    r_root, r_tip = 4.9, P.TEETH_ROOT_R - 0.1
    outer, inner = [], []
    for i in range(n + 1):
        t = i / n
        a = tip_a + sweep * (1 - t)  # t = 0 at the root (larger angle), 1 at the tip
        r = r_root + (r_tip - r_root) * t**1.3
        th = (pawl_t or P.PAWL_T) * (1.0 + 0.6 * (1 - t))  # thicker at the root
        outer.append((r * math.cos(a), r * math.sin(a)))
        ri = r - th
        inner.append((ri * math.cos(a), ri * math.sin(a)))
    # tip: flat radial face (bears on the tooth's radial face)
    return outer + inner[::-1]


def _tighten_arrow(z_top: float, depth: float = 0.25) -> cq.Workplane:
    """A curved arrow engraved in the hat's top: the direction to turn the tensioner to tighten (+theta, i.e.
    anticlockwise seen from outside the spool). The other way it does not turn."""
    r, w = 3.15, 0.5
    a0, a1 = math.radians(150.0), math.radians(240.0)
    n = 16
    outer = [((r + w / 2) * math.cos(a0 + (a1 - a0) * i / n), (r + w / 2) * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    inner = [((r - w / 2) * math.cos(a0 + (a1 - a0) * i / n), (r - w / 2) * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    body = poly(outer + inner[::-1], z_top - depth, z_top + 1)
    tip = a1 + math.radians(18.0)
    head = [
        ((r + 0.6) * math.cos(a1), (r + 0.6) * math.sin(a1)),
        (r * math.cos(tip), r * math.sin(tip)),
        ((r - 0.6) * math.cos(a1), (r - 0.6) * math.sin(a1)),
    ]
    return body.union(poly(head, z_top - depth, z_top + 1))


def tensioner(pawl_t: float | None = None) -> cq.Workplane:
    """`pawl_t`: pawl arm thickness (default P.PAWL_T); thicker = stiffer clicks and more holding force."""
    z = P.Z
    bore = P.POST_R + P.CLEAR_TURN
    zp0, zp1 = z["pawl"]
    hubring = cyl(5.2, zp0, z["t_flange0"][0] + 0.01)
    out = hubring
    for k in range(P.PAWLS):
        out = out.union(poly(_pawl_pts(k, pawl_t=pawl_t), zp0, zp1))
    out = out.union(cyl(P.FLANGE_R, z["t_flange0"][0], z["t_flange0"][1]))
    out = out.union(cyl(P.GROOVE_R, z["ext_groove"][0] - 0.01, z["ext_groove"][1] + 0.01))
    out = out.union(cyl(P.FLANGE_R, z["t_flange1"][0], z["t_flange1"][1]))
    hexb = (
        cq.Workplane("XY")
        .workplane(offset=z["hex"][0] - 0.01)
        .polygon(6, P.HEX_AF / math.cos(math.pi / 6))
    )
    out = out.union(hexb.extrude(z["hex"][1] - z["hex"][0] + 0.01))
    hat = cyl(P.HAT_D / 2, z["hat"][0] - 0.01, z["hat"][1]).faces(">Z").edges().chamfer(0.3)
    out = out.union(hat)
    out = out.cut(cyl(bore, zp0 - 1, z["post_top"]))  # bore up to the hat's roof
    out = out.cut(cyl(P.SCREW_BORE_D / 2, z["post_top"] - 1, z["hat"][1] + 1))
    out = out.cut(cyl(P.HEAD_RECESS_D / 2, z["roof"][1], z["hat"][1] + 1))  # the screw head sinks into the hat
    out = out.cut(_anchor(sum(z["ext_groove"]) / 2, 20.0))
    out = out.cut(_tighten_arrow(z["hat"][1]))
    return out


def wrist_drum() -> cq.Workplane:
    """Plain two-groove drum of the wrist servos 17/18 (one print, no ratchet): the hub's plate on the horn (same
    4 pins), groove 1 (r WRIST_SPOOL_R) at the hub groove's height, a solid r 6 section, groove 2 at the tensioner
    groove's height, a top section and the hat for the cover's tip bearing. The centre screw as on the hand spools.
    Each strand is knotted in an axial hole beside its groove: groove 1 down through the plate (the knot sits in the
    horn hub recess), groove 2 up to the top face (knot pocket). Tension is set at the wrist's dead-end screws."""
    z = P.Z
    rg, rd = P.WRIST_GROOVE_R, P.WRIST_DRUM_R
    out = cyl(P.FLANGE_R, z["hub0"], z["hub1"])
    out = out.union(cyl(rg, z["flex_groove"][0] - 0.01, z["flex_groove"][1] + 0.01))
    out = out.union(cyl(rd, z["flange1"][0], z["t_flange0"][1]))
    out = out.union(cyl(rg, z["ext_groove"][0] - 0.01, z["ext_groove"][1] + 0.01))
    out = out.union(cyl(rd, z["t_flange1"][0], z["hex"][1]).faces(">Z").edges().chamfer(0.4))
    out = out.union(cyl(P.HAT_D / 2, z["hat"][0] - 0.01, z["hat"][1]).faces(">Z").edges().chamfer(0.3))
    out = out.cut(cyl(P.HORN["hub_d"] / 2 + 0.2, z["hub0"] - 1, P.HORN_HUB_TOP + 0.2))
    for x, y in _pin_xy():
        out = out.cut(cyl(P.PIN["d"] / 2 + 0.05, z["hub0"] - 1, z["hub0"] + P.PIN["up"] + 0.1, x, y))
    out = out.cut(cyl(P.SCREW_BORE_D / 2, z["hub0"] - 1, z["hat"][1] + 1))
    out = out.cut(cyl(P.HEAD_RECESS_D / 2, z["roof"][1], z["hat"][1] + 1))
    r1, r2 = P.WRIST_ANCHOR_R
    a1, a2 = math.radians(180.0), math.radians(20.0)
    x1, y1, x2, y2 = r1 * math.cos(a1), r1 * math.sin(a1), r2 * math.cos(a2), r2 * math.sin(a2)
    out = out.cut(cyl(P.ANCHOR_HOLE_D / 2, z["hub0"] - 1, z["flex_groove"][0] + 0.5, x1, y1))
    out = out.cut(cyl(P.KNOT_POCKET[0] / 2, z["hub0"] - 1, z["hub0"] + P.KNOT_POCKET[1], x1, y1))  # knot pocket
    out = out.cut(cyl(P.ANCHOR_HOLE_D / 2, z["ext_groove"][1] - 0.5, z["hex"][1] + 1, x2, y2))
    out = out.cut(cyl(P.KNOT_POCKET[0] / 2, z["hex"][1] - P.KNOT_POCKET[1], z["hex"][1] + 1, x2, y2))  # knot pocket
    return out


def centre_screw() -> cq.Workplane:
    head = cyl(P.HEAD[0] / 2, P.Z["head"][0], P.Z["head"][1])
    shank = cyl(2.3 / 2, P.HLS["boss_h"] + P.HLS["spline_h"] - 4.0, P.Z["head"][0] + 0.01)
    return head.union(shank)


def tip_bearing() -> cq.Workplane:
    """MR128ZZ on the hat (bought part; it sits in the side cover's boss)."""
    b = P.TIP_BEARING
    return ring(b["d"] / 2, b["D"] / 2, *P.Z["bearing"])


def pins() -> cq.Workplane:
    out = None
    for x, y in _pin_xy():
        c = cyl(
            P.PIN["d"] / 2, P.HORN_DISC_TOP - P.PIN["in_horn"], P.HORN_DISC_TOP + P.PIN["up"], x, y
        )
        out = c if out is None else out.union(c)
    return out


def rod() -> cq.Workplane:
    L = P.ROD["len"]
    return cq.Workplane("YZ").circle(P.ROD_R).extrude(L).translate((-L / 2, 0, 0))


def _vol(wp: cq.Workplane) -> float:
    return sum(v.Volume() for v in wp.solids().vals())


def spool_checks() -> dict:
    """Walls and fits of the spool (asserted), and the hub/tensioner overlap at rest: 0 outside the pawl layer;
    inside it only the pawl tips resting on a tooth slope (the flexure preload, small)."""
    z = P.Z
    t_bore = P.POST_R + P.CLEAR_TURN
    mid = anchor_mid()
    head_bottom = z["head"][0]
    thread_top = P.HLS["boss_h"] + P.HLS["spline_h"]
    out = {
        "groove_wall_hub_mm": round(P.GROOVE_R - P.SCREW_BORE_D / 2, 2),
        "groove_wall_tensioner_mm": round(P.GROOVE_R - t_bore, 2),
        "post_wall_mm": round(P.POST_R - P.SCREW_BORE_D / 2, 2),
        "hat_wall_mm": round(P.HAT_D / 2 - t_bore, 2),
        "anchor_bridge_mm": P.ANCHOR_BRIDGE,
        "anchor_wall_to_hub_bore_mm": round(mid - P.ANCHOR_HOLE_D / 2 - P.SCREW_BORE_D / 2, 2),
        "anchor_wall_to_tensioner_bore_mm": round(mid - P.ANCHOR_HOLE_D / 2 - t_bore, 2),
        "anchor_chord_deg": round(2 * math.degrees(math.acos(mid / P.GROOVE_R)), 1),
        "hat_wall_at_head_mm": round((P.HAT_D - P.HEAD_RECESS_D) / 2, 2),
        "hat_in_bearing_mm": round(P.Z["bearing"][1] - P.Z["bearing"][0], 2),
        "head_below_hat_top_mm": round(z["hat"][1] - z["head"][1], 2),
        "hat_inside_hex": P.HAT_D < P.HEX_AF,
        "screw_len_to_4mm_in_shaft_mm": round(head_bottom - (thread_top - 4.0), 1),
        "spool_top_mm": round(P.SPOOL_TOP, 2),
    }
    assert out["groove_wall_tensioner_mm"] >= 1.2, out
    assert out["post_wall_mm"] >= 1.0, out
    assert out["anchor_wall_to_tensioner_bore_mm"] >= 0.6, out
    assert out["anchor_wall_to_hub_bore_mm"] >= 0.6, out
    assert out["hat_inside_hex"], out
    assert out["hat_wall_at_head_mm"] >= 1.5, out
    h, t = hub(), tensioner()
    zp0, zp1 = z["pawl"]
    ht = h.intersect(t)
    total = _vol(ht) if ht.solids().vals() else 0.0
    band = ht.intersect(box(-20, 20, -20, 20, zp0, zp1)) if total else None
    in_band = _vol(band) if band is not None and band.solids().vals() else 0.0
    out["hub_tensioner_clash_mm3"] = round(total - in_band, 4)
    out["pawl_preload_overlap_mm3"] = round(in_band, 3)
    assert out["hub_tensioner_clash_mm3"] < 1e-3, out
    return out


def spool_parts() -> dict:
    return {
        "hub": hub(),
        "tensioner": tensioner(),
        "centre_screw": centre_screw(),
        "pins": pins(),
        "horn": horn(),
        "wrist_drum": wrist_drum(),
    }


if __name__ == "__main__":
    import json
    import sys
    from pathlib import Path

    out = Path(__file__).parent / "out" / "parts"
    out.mkdir(parents=True, exist_ok=True)
    parts = {"hls3606m": hls3606m(), **spool_parts(), "rod": rod(), "tip_bearing": tip_bearing()}
    info = {}
    for name, wp in parts.items():
        s = wp.val()
        info[name] = {
            "valid": s.isValid(),
            "solids": len(wp.solids().vals()),
            "vol": round(s.Volume(), 2),
        }
        cq.exporters.export(wp, str(out / f"{name}.step"))
        cq.exporters.export(wp, str(out / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)
    info["_spool"] = spool_checks()
    (out / "spool_checks.json").write_text(json.dumps(info["_spool"], indent=1))
    print(json.dumps(info, indent=1))
    sys.exit(
        0 if all(v["valid"] and v["solids"] == 1 for k, v in info.items() if k not in ("pins", "_spool")) else 1
    )
