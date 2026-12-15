"""Single parts of the forearm, each in its own local frame (CadQuery).

- `hls3606m()`: the Feetech HLS3606M as **one solid** (case, tabs with the 4 holes, boss, spline), servo frame
  (origin on the shaft axis in the case top face, +Z out of the shaft, +X along the case to its long end).
- `horn()`: the aluminium horn that comes with it (disc, hub, 8 x M2 on PCD 12).
- Spool (ORCA-style tensioner, see README; 2026-12-10: r 5 and the hat of the newest spool,
  `../spool_ratchet_v0.py`): `hub()` on the horn (flexor groove + ratchet cup + post), `tensioner()` (3 flexure
  pawls + extensor groove + 12 mm hex + a hat over the post top), `centre_screw()` (the stock horn screw and the
  M2 lock screw), `pins()`.
  All in the servo frame, so they drop straight onto `hls3606m()`.
- `idler()`: the MR63ZZ turning idler and `dowel()` its 3 mm axle, local frame: axis along +X, centred.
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
    return body.union(grommet())


def grommet() -> cq.Workplane:
    """The cable grommet on the shaft end, near the case bottom (owner, measured 2026-12-15)."""
    c = P.CABLE
    z0 = -P.HLS["H"] + c["grommet_z0"]
    return box(P.HLS_X0 - c["grommet_out"], P.HLS_X0 + 0.01, -c["grommet_w"] / 2, c["grommet_w"] / 2, z0, z0 + c["grommet_h"])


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
    # underside: horn hub recess with room for the stock horn screw's head, pin holes (blind, 0.5 roof); post top:
    # the lock screw's pilot
    out = out.cut(cyl(P.HORN["hub_d"] / 2 + 0.2, z["hub0"] - 1, P.HORN_HUB_TOP + 0.2))
    out = out.cut(cyl(P.HORN_SCREW[0] / 2 + 0.3, P.HORN_HUB_TOP, horn_head_top() + 0.3))
    for x, y in _pin_xy():
        out = out.cut(
            cyl(P.PIN["d"] / 2 + 0.05, z["hub0"] - 1, z["hub0"] + P.PIN["up"] + 0.1, x, y)
        )
    out = out.cut(cyl(P.LOCK_PILOT_D / 2, lock_tip() - 0.5, z["post_top"] + 1))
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
    out = out.cut(cyl(P.LOCK_CLEAR_D / 2, z["post_top"] - 1, z["hat"][1] + 1))
    out = out.cut(cyl(P.HEAD_RECESS_D / 2, z["roof"][1], z["hat"][1] + 1))  # the screw head sinks into the hat
    out = out.cut(_anchor(sum(z["ext_groove"]) / 2, 20.0))
    out = out.cut(_tighten_arrow(z["hat"][1]))
    return out


def horn_head_top() -> float:
    return P.HORN_HUB_TOP + P.HORN_SCREW[1]


def lock_tip() -> float:
    """Tip of the M2 lock screw (its head bottom is the hat roof's top)."""
    return P.Z["head"][0] - P.LOCK_SCREW_L


def centre_screw() -> cq.Workplane:
    """The two screws on the spool axis (one solid each): the servo's stock M2.3 x 5 holding the horn on the shaft,
    and the M2 x 8 lock screw through the hat into the hub post."""
    d, h, L = P.HORN_SCREW
    horn_s = cyl(d / 2, P.HORN_HUB_TOP, horn_head_top()).union(cyl(2.3 / 2, P.HORN_HUB_TOP - L, P.HORN_HUB_TOP + 0.01))
    lock = cyl(P.HEAD[0] / 2, P.Z["head"][0], P.Z["head"][1]).union(cyl(1.0, lock_tip(), P.Z["head"][0] + 0.01))
    return horn_s.union(lock)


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


def idler() -> cq.Workplane:
    d, D, B = P.IDLER["d"], P.IDLER["D"], P.IDLER["B"]
    return cq.Workplane("YZ").circle(D / 2).circle(d / 2).extrude(B).translate((-B / 2, 0, 0))


def dowel() -> cq.Workplane:
    L = P.DOWEL_L
    return cq.Workplane("YZ").circle(P.IDLER["d"] / 2).extrude(L).translate((-L / 2, 0, 0))


def _vol(wp: cq.Workplane) -> float:
    return sum(v.Volume() for v in wp.solids().vals())


def spool_checks() -> dict:
    """Walls and fits of the spool (asserted), and the hub/tensioner overlap at rest: 0 outside the pawl layer;
    inside it only the pawl tips resting on a tooth slope (the flexure preload, small)."""
    z = P.Z
    t_bore = P.POST_R + P.CLEAR_TURN
    mid = anchor_mid()
    out = {
        "groove_wall_hub_mm": round(P.GROOVE_R - (P.HORN_SCREW[0] / 2 + 0.3), 2),
        "groove_wall_tensioner_mm": round(P.GROOVE_R - t_bore, 2),
        "post_wall_mm": round(P.POST_R - P.LOCK_PILOT_D / 2, 2),
        "hat_wall_mm": round(P.HAT_D / 2 - t_bore, 2),
        "anchor_bridge_mm": P.ANCHOR_BRIDGE,
        "anchor_wall_to_hub_bore_mm": round(mid - P.ANCHOR_HOLE_D / 2 - (P.HORN_SCREW[0] / 2 + 0.3), 2),
        "solid_between_horn_head_and_pilot_mm": round(lock_tip() - 0.5 - (horn_head_top() + 0.3), 2),
        "anchor_wall_to_tensioner_bore_mm": round(mid - P.ANCHOR_HOLE_D / 2 - t_bore, 2),
        "anchor_chord_deg": round(2 * math.degrees(math.acos(mid / P.GROOVE_R)), 1),
        "hat_wall_at_head_mm": round((P.HAT_D - P.HEAD_RECESS_D) / 2, 2),
        "hat_in_bearing_mm": round(P.Z["bearing"][1] - P.Z["bearing"][0], 2),
        "head_below_hat_top_mm": round(z["hat"][1] - z["head"][1], 2),
        "hat_inside_hex": P.HAT_D < P.HEX_AF,
        "lock_screw_in_post_mm": round(z["post_top"] - lock_tip(), 1),
        "spool_top_mm": round(P.SPOOL_TOP, 2),
    }
    assert out["groove_wall_tensioner_mm"] >= 1.2, out
    assert out["post_wall_mm"] >= 1.0, out
    assert out["anchor_wall_to_tensioner_bore_mm"] >= 0.6, out
    assert out["anchor_wall_to_hub_bore_mm"] >= 0.6, out
    assert out["hat_inside_hex"], out
    assert out["hat_wall_at_head_mm"] >= 1.5, out
    assert out["solid_between_horn_head_and_pilot_mm"] >= 1.0, out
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
    }


if __name__ == "__main__":
    import json
    import sys
    from pathlib import Path

    out = Path(__file__).parent / "out" / "parts"
    out.mkdir(parents=True, exist_ok=True)
    parts = {"hls3606m": hls3606m(), **spool_parts(), "idler": idler(), "dowel": dowel(), "tip_bearing": tip_bearing()}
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
        0 if all(v["valid"] and v["solids"] == 1 for k, v in info.items() if k not in ("pins", "centre_screw", "_spool")) else 1
    )
