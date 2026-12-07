"""Single parts of the forearm, each in its own local frame (CadQuery).

- `hls3606m()`: the Feetech HLS3606M as **one solid** (case, tabs with the 4 holes, boss, spline), servo frame
  (origin on the shaft axis in the case top face, +Z out of the shaft, +X along the case to its long end).
- `horn()`: the aluminium horn that comes with it (disc, hub, 8 x M2 on PCD 12).
- Spool (ORCA-style tensioner, see README): `hub()` on the horn (flexor groove + ratchet cup + post),
  `tensioner()` (3 flexure pawls + extensor groove + 12 mm hex), `washer()`, `centre_screw()`, `pins()`.
  All in the servo frame, so they drop straight onto `hls3606m()`.
- `idler()`: MR63ZZ, local frame: axis along +X, centred.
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


def _anchor(z_mid: float, ang: float) -> cq.Workplane:
    """Strand anchor: a 0.9 mm chord tunnel through the groove core (in at one point of the groove, out at
    another 70 deg further) plus a 2 mm knot pocket at the exit. The strand is threaded in and knotted."""
    r = P.GROOVE_R
    a0, a1 = math.radians(ang), math.radians(ang + 70)
    p0 = cq.Vector(r * math.cos(a0), r * math.sin(a0), z_mid)
    p1 = cq.Vector(r * math.cos(a1), r * math.sin(a1), z_mid)
    d = p1 - p0
    tunnel = cq.Workplane(
        cq.Plane(origin=p0 - d.normalized() * 0.6, xDir=(0, 0, 1), normal=d.normalized())
    )
    tunnel = tunnel.circle(0.45).extrude(d.Length + 1.2)
    knot = cq.Workplane(
        cq.Plane(origin=p1 - d.normalized() * 1.0, xDir=(0, 0, 1), normal=d.normalized())
    )
    knot = knot.circle(0.9).extrude(2.0)
    return tunnel.union(knot)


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
    post = cyl(P.POST_R, z["cup_floor"][1] - 0.01, z["post_top"])
    out = plate.union(core).union(flange).union(cup).union(post)
    # underside: horn hub recess, pin holes (blind, 0.5 roof), centre screw bore
    out = out.cut(cyl(P.HORN["hub_d"] / 2 + 0.2, z["hub0"] - 1, P.HORN_HUB_TOP + 0.2))
    for x, y in _pin_xy():
        out = out.cut(
            cyl(P.PIN["d"] / 2 + 0.05, z["hub0"] - 1, z["hub0"] + P.PIN["up"] + 0.1, x, y)
        )
    out = out.cut(cyl(1.3, z["hub0"] - 1, z["post_top"] + 1))
    out = out.cut(_anchor(sum(z["flex_groove"]) / 2, 200.0))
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


def _tighten_arrow(z_top: float, depth: float = 0.4) -> cq.Workplane:
    """A curved arrow engraved in the hex top: the direction to turn the tensioner to tighten (+theta, i.e.
    anticlockwise seen from outside the spool). The other way it does not turn."""
    r, w = 5.0, 0.7
    a0, a1 = math.radians(150.0), math.radians(240.0)
    n = 16
    outer = [((r + w / 2) * math.cos(a0 + (a1 - a0) * i / n), (r + w / 2) * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    inner = [((r - w / 2) * math.cos(a0 + (a1 - a0) * i / n), (r - w / 2) * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    body = poly(outer + inner[::-1], z_top - depth, z_top + 1)
    tip = a1 + math.radians(14.0)
    head = [
        ((r + 0.85) * math.cos(a1), (r + 0.85) * math.sin(a1)),
        (r * math.cos(tip), r * math.sin(tip)),
        ((r - 0.85) * math.cos(a1), (r - 0.85) * math.sin(a1)),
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
    out = out.cut(cyl(bore, zp0 - 1, z["hex"][1] + 1))
    out = out.cut(_anchor(sum(z["ext_groove"]) / 2, 20.0))
    out = out.cut(_tighten_arrow(z["hex"][1]))
    return out


def washer() -> cq.Workplane:
    od, idd, t = P.WASHER
    return ring(idd / 2, od / 2, P.Z["washer"][0], P.Z["washer"][1])


def centre_screw() -> cq.Workplane:
    head = cyl(P.HEAD[0] / 2, P.Z["head"][0], P.Z["head"][1])
    shank = cyl(2.3 / 2, P.HLS["boss_h"] + P.HLS["spline_h"] - 4.0, P.Z["head"][0] + 0.01)
    return head.union(shank)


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
    r = cq.Workplane("YZ").circle(D / 2).circle(d / 2).extrude(B).translate((-B / 2, 0, 0))
    return r


def spool_parts() -> dict:
    return {
        "hub": hub(),
        "tensioner": tensioner(),
        "washer": washer(),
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
    parts = {"hls3606m": hls3606m(), **spool_parts()}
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
    print(json.dumps(info, indent=1))
    sys.exit(
        0 if all(v["valid"] and v["solids"] == 1 for k, v in info.items() if k != "pins") else 1
    )
