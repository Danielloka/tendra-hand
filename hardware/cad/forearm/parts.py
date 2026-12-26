"""Single parts of the forearm, each in its own local frame (CadQuery).

- `hls3606m()`: the Feetech HLS3606M as **one solid** (case, tabs with the 4 holes, boss, spline), servo frame
  (origin on the shaft axis in the case top face, +Z out of the shaft, +X along the case to its long end).
- `horn()`: the aluminium horn that comes with it (disc, hub, 8 x M2 on PCD 12).
- Spool (ORCA-style tensioner, see README; 2026-12-10: r 5 and the hat of the newest spool,
  `../spool_ratchet_v0.py`): `hub()` on the horn (flexor groove + ratchet cup + post), `tensioner()` (3 flexure
  pawls + extensor groove + a hat with key slots over the post top), `centre_screw()` (the stock horn screw and the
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
    hub = cyl(
        h["hub_d"] / 2, P.HORN_Z0, P.HORN_DISC_Z0 + 0.1
    )  # collar on the spline, under the disc
    disc = cyl(h["d"] / 2, P.HORN_DISC_Z0, P.HORN_DISC_TOP)
    out = disc.union(hub)
    out = out.cut(cyl(2.4 / 2, P.HORN_Z0 - 1, P.HORN_HUB_TOP + 1))
    spline_top = P.HLS["boss_h"] + P.HLS["spline_h"]
    out = out.cut(cyl(P.HLS["spline_d"] / 2, P.HORN_Z0 - 1, spline_top))  # 25T spline bore
    for i in range(h["holes"]):
        a = math.radians(45 * i)
        out = out.cut(
            cyl(
                0.8,
                P.HORN_DISC_Z0 - 1,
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


def _anchor(z_mid: float, ang: float, turn: int) -> cq.Workplane:
    """OLD strand anchor, off the spool since 2026-12-26 (owner); only the tooth-spool concept still uses it.
    An open keyhole in the groove floor. The knot sits in a pocket centred at angle
    `ang`; the strand leaves it through a slit toward +theta (turn = +1) or -theta (-1), straight along the tangent
    at the knot, until it comes out on the groove floor. Everything is open outward: drop it in, no threading.
    `turn` must follow the pull: the hub is pulled to +theta, the tensioner to -theta (its ratchet locks that way)."""
    r, hw = P.GROOVE_R, P.GROOVE_W / 2
    r0 = r - P.KNOT_DEPTH
    rk = (r + r0) / 2  # strand height at the knot's middle
    reach = math.sqrt(r**2 - (rk - P.SLIT_W / 2) ** 2) + 0.3  # the slit's floor meets the groove floor
    pocket = box(r0, r + 0.5, -P.KNOT_L / 2, P.KNOT_L / 2, z_mid - hw, z_mid + hw)
    slit = box(rk - P.SLIT_W / 2, r + 0.5, *sorted((0.0, turn * reach)), z_mid - P.SLIT_W / 2, z_mid + P.SLIT_W / 2)
    # break the corner where the slit's floor comes out on the groove floor (~39 deg, sharp on the strand)
    xf = rk - P.SLIT_W / 2
    ye = math.sqrt(r**2 - xf**2)
    a = math.atan2(ye, xf) + 0.8 / r
    tri = [(xf, turn * (ye - 0.8)), (r * math.cos(a), turn * r * math.sin(a)), (r + 0.5, turn * ye)]
    slit = slit.union(poly(tri, z_mid - P.SLIT_W / 2, z_mid + P.SLIT_W / 2))
    return pocket.union(slit).rotate((0, 0, 0), (0, 0, 1), ang)


def tunnel_mid() -> float:
    """Distance of the anchor tunnel's axis from the spool axis."""
    return P.GROOVE_R - P.TUNNEL_BRIDGE - P.TUNNEL_D / 2


def _tunnel(z_mid: float, ang: float, turn: int) -> cq.Workplane:
    """The strand anchor (owner, 2026-12-26): a straight hole through the groove core, its middle at angle `ang`. The
    strand goes in at the pull side (`turn`, as in `_anchor`) and is knotted at the other end, where the knot is pulled
    onto the shoulder of a pocket (open outward, so the knot can be seen and the turns wind flat over it)."""
    r, rt, mid, rk = P.GROOVE_R, P.TUNNEL_D / 2, tunnel_mid(), P.TUNNEL_KNOT_D / 2
    end = math.sqrt(r**2 - (mid - rt) ** 2) + 0.3  # both mouths, past the groove floor
    out = cq.Workplane("XZ").center(mid, z_mid).circle(rt).extrude(end, both=True)
    s0, s1 = sorted((-turn * P.TUNNEL_KNOT_S, -turn * end))
    pocket = cq.Workplane("XZ", origin=(0, s1, 0)).center(mid, z_mid).circle(rk).extrude(s1 - s0)  # XZ extrudes to -Y
    pocket = pocket.union(box(mid, r + 0.5, s0, s1, z_mid - rk, z_mid + rk))
    # break the corner the strand bends over at the pull side (43 deg), as in the keyhole
    xf = mid - rt
    ye = math.sqrt(r**2 - xf**2)
    a = math.atan2(ye, xf) + 0.8 / r
    tri = [(xf, turn * (ye - 0.8)), (r * math.cos(a), turn * r * math.sin(a)), (r + 0.5, turn * ye)]
    lead = poly(tri, z_mid - rt, z_mid + rt)
    return out.union(pocket).union(lead).rotate((0, 0, 0), (0, 0, 1), ang)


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
    # underside: horn hub recess with room for the stock horn screw's head, pin holes (through to the strand groove); post top:
    # the lock screw's pilot
    out = out.cut(
        cyl(P.HORN_SCREW[0] / 2 + 0.3, z["hub0"] - 1, horn_head_top() + 0.3)
    )  # horn screw head
    for x, y in _pin_xy():
        out = out.cut(
            cyl(P.PIN["d"] / 2 + 0.05, z["hub0"] - 1, z["hub1"] + 0.1, x, y)
        )
    out = out.cut(cyl(P.LOCK_PILOT_D / 2, lock_tip() - 0.5, z["post_top"] + 1))
    out = out.cut(_tunnel(sum(z["flex_groove"]) / 2, 0.0, +1))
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


def tighten_arrow(r: float, w: float, z0: float, z1: float) -> cq.Workplane:
    """A curved arrow (mean radius r, line width w, z0..z1) to engrave round a cover hole: the direction to turn the
    tensioner to tighten (+theta = anticlockwise seen from outside, in every slot). The other way it does not turn."""
    a0, a1 = math.radians(120.0), math.radians(215.0)
    n = 16

    def arc(rr):
        return [(rr * math.cos(a0 + (a1 - a0) * i / n), rr * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]

    tip = a1 + 1.6 * w / r + 0.1
    head = [((r + 1.4 * w) * math.cos(a1), (r + 1.4 * w) * math.sin(a1)), (r * math.cos(tip), r * math.sin(tip)),
            ((r - 1.4 * w) * math.cos(a1), (r - 1.4 * w) * math.sin(a1))]  # fmt: skip
    return poly(arc(r + w / 2) + head + arc(r - w / 2)[::-1], z0, z1)


def key_cross(w: float, r: float, z0: float, z1: float) -> cq.Workplane:
    """KEY_N radial bars of width w out to radius r (the hat's slots; the key's lugs)."""
    out = None
    for i in range(P.KEY_N):
        b = box(0.0, r, -w / 2, w / 2, z0, z1).rotate((0, 0, 0), (0, 0, 1), 360.0 / P.KEY_N * i)
        out = b if out is None else out.union(b)
    return out


# Tension key (2026-12-26, owner: comfortable, and room for the lock screw in the middle). Hollow all the way: the screw
# stays in, and a screwdriver reaches it through the key. The cover's hole (dia 10.2) limits the barrel, nothing limits
# the handle (free above the cover in the owner's Fusion forearm, checked at all 16 spools).
KEY = {
    "lug_r": (2.3, 3.75),  # inside: clear of the screw head (r 2.0); outside: 0.25 clear of the tip bearing's bore (r 4)
    "barrel_d": 9.6,
    "barrel_h": 12.0,  # hat top -> handle: finger room above the cover
    "bore_d": 5.2,  # screwdriver; 4.6 at the lugs
    "handle_d": 32.0,
    "handle_h": 20.0,
    "flutes": 8,  # finger scoops, 1.5 deep; a lobe (and a tick on top) sits over every lug
    "bowl_d": 16.0,  # the screwdriver's own handle drops in here, so a short screwdriver reaches the screw
    "bowl_h": 8.0,
}


def tension_key() -> cq.Workplane:
    """The tensioning key (printed tool, servo frame, engaged): 4 lugs into the hat's slots, a barrel that is centred by
    the cover's hole, a fluted handle, and a bore + bowl for the screwdriver to the lock screw. Print it handle down,
    no supports (all inner steps are 45 deg cones)."""
    K = KEY
    z = P.Z["hat"][1]
    z1 = z + K["barrel_h"]  # handle underside
    z2 = z1 + K["handle_h"]  # handle top (on the bed)
    r = K["handle_d"] / 2
    h = cyl(r, z1, z2)
    for i in range(K["flutes"]):
        a = 2 * math.pi * (i + 0.5) / K["flutes"]
        h = h.cut(cyl(5.0, z1 - 1, z2 + 1, (r + 3.5) * math.cos(a), (r + 3.5) * math.sin(a)))
    h = h.edges("|Z").fillet(2.0)
    # rounded ends: a turned outline (r 4 below, 45 deg chamfer on the bed); fillets on the scoops gave a leaky mesh
    turned = (
        cq.Workplane("XZ").moveTo(0, z1).lineTo(r - 4, z1).radiusArc((r, z1 + 4), -4.0).lineTo(r, z2 - 2)
        .lineTo(r - 2, z2).lineTo(0, z2).close().revolve(360, (0, 0, 0), (0, 1, 0))
    )  # fmt: skip
    h = h.intersect(turned)
    out = h.union(cyl(K["barrel_d"] / 2, z + 0.1, z1 + 1).faces("<Z").edges().chamfer(0.3))
    # bore: 4.6 through the lugs' roots, 45 deg out to 5.2, then a 45 deg funnel into the bowl
    r0, rb, rw = K["lug_r"][0], K["bore_d"] / 2, K["bowl_d"] / 2
    zc = z2 - K["bowl_h"]
    prof = [(0, z - 5), (r0, z - 5), (r0, z + 1.5), (rb, z + 1.5 + rb - r0), (rb, zc - (rw - rb)), (rw, zc),
            (rw, z2 - 1.0), (rw + 1.5, z2 + 0.5), (0, z2 + 0.5)]  # fmt: skip
    out = out.cut(cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    z_lug = z - P.KEY_SLOT_H + 0.15
    for i in range(P.KEY_N):
        w = P.KEY_SLOT_W / 2 - P.KEY_LUG_CLR
        lug = box(r0, K["lug_r"][1], -w, w, z_lug, z + 0.3).faces("<Z").edges("|X").chamfer(0.3)
        a = 360.0 / P.KEY_N * i
        out = out.union(lug.rotate((0, 0, 0), (0, 0, 1), a))
        out = out.cut(box(12.8, 14.6, -0.5, 0.5, z2 - 0.6, z2 + 1).rotate((0, 0, 0), (0, 0, 1), a))  # tick over the lug
    return out.cut(tighten_arrow(11.2, 1.1, z2 - 0.6, z2 + 1))


def key_checks() -> dict:
    """The key on the tensioner, in the side cover's hole, with the lock screw in and with it backed out 1 mm."""
    k, z = tension_key(), P.Z

    def clash(o: cq.Workplane) -> float:
        c = k.intersect(o)
        return round(_vol(c), 4) if c.solids().vals() else 0.0

    head = cyl(P.HEAD[0] / 2, z["head"][0], z["head"][1] + 1.0)
    cover = ring(P.SHOULDER_HOLE_D / 2, 40.0, z["bearing"][1], P.SPOOL_TOP + P.COVER_OUT)
    lug_area = P.KEY_N * (P.KEY_SLOT_W - 2 * P.KEY_LUG_CLR) * (KEY["lug_r"][1] - KEY["lug_r"][0])
    torque = 20.0 * lug_area * sum(KEY["lug_r"]) / 2 / 1000  # N m, at 20 MPa between layers (assumed, printed PLA/PETG)
    # free turn (deg) before a lug meets its slot wall: must be > 0 both ways, and it must then drive the tensioner
    t = tensioner()
    turned = k.rotate((0, 0, 0), (0, 0, 1), 8.0).intersect(t)
    out = {
        "clash_tensioner_mm3": clash(t),
        "clash_bearing_mm3": clash(tip_bearing()),
        "clash_cover_mm3": clash(cover),
        "clash_screw_backed_out_1mm_mm3": clash(head),
        "clash_screwdriver_d4_mm3": clash(cyl(2.0, z["head"][1], P.SPOOL_TOP + 60)),
        "engages_when_turned": bool(turned.solids().vals()),
        "lug_to_bearing_bore_mm": round(P.TIP_BEARING["d"] / 2 - KEY["lug_r"][1], 2),
        "lug_to_screw_head_mm": round(KEY["lug_r"][0] - P.HEAD[0] / 2, 2),
        "lug_shear_torque_Nm": round(torque, 2),
        "tendon_pull_at_that_torque_N": round(torque / (P.SPOOL_R / 1000)),
        "screwdriver_shaft_min_mm": round(KEY["barrel_h"] + KEY["handle_h"] + z["hat"][1] - z["head"][1], 1),
    }
    assert all(v == 0.0 for n, v in out.items() if n.startswith("clash")), out
    assert out["engages_when_turned"] and out["lug_to_bearing_bore_mm"] >= 0.2 and out["lug_to_screw_head_mm"] >= 0.25, out
    return out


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
    hat = cyl(P.HAT_D / 2, z["hat"][0] - 0.01, z["hat"][1]).faces(">Z").edges().chamfer(0.3)
    out = out.union(hat)
    out = out.cut(cyl(bore, zp0 - 1, z["post_top"]))  # bore up to the hat's roof
    out = out.cut(cyl(P.LOCK_CLEAR_D / 2, z["post_top"] - 1, z["hat"][1] + 1))
    out = out.cut(cyl(P.HEAD_RECESS_D / 2, z["roof"][1], z["hat"][1] + 1))  # the screw head sinks into the hat
    out = out.cut(_tunnel(sum(z["ext_groove"]) / 2, 200.0, -1))
    out = out.cut(key_cross(P.KEY_SLOT_W, P.HAT_D / 2 + 1, z["hat"][1] - P.KEY_SLOT_H, z["hat"][1] + 1))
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
    out = {
        "groove_wall_hub_mm": round(P.GROOVE_R - (P.HORN_SCREW[0] / 2 + 0.3), 2),
        "groove_wall_tensioner_mm": round(P.GROOVE_R - t_bore, 2),
        "pin_hole_depth_mm": round(P.PLATE_T, 2),
        "pin_below_groove_mm": round(P.PLATE_T - P.PIN["up"], 2),
        "web_groove_to_cup_mm": round(z["cup_floor"][1] - z["flex_groove"][1], 2),
        "post_wall_mm": round(P.POST_R - P.LOCK_PILOT_D / 2, 2),
        "hat_wall_mm": round(P.HAT_D / 2 - t_bore, 2),
        "solid_between_horn_head_and_pilot_mm": round(lock_tip() - 0.5 - (horn_head_top() + 0.3), 2),
        "tunnel_to_tensioner_bore_mm": round(tunnel_mid() - P.TUNNEL_D / 2 - t_bore, 2),
        "tunnel_pocket_to_tensioner_bore_mm": round(
            math.hypot(tunnel_mid() - P.TUNNEL_KNOT_D / 2, P.TUNNEL_KNOT_S) - t_bore, 2
        ),
        "tunnel_knot_above_groove_mm": round(math.hypot(tunnel_mid(), P.TUNNEL_KNOT_S + 0.7) + 0.7 - P.GROOVE_R, 2),
        "key_slot_above_roof_mm": round(z["hat"][1] - P.KEY_SLOT_H - z["roof"][1], 2),
        "hat_wall_at_head_mm": round((P.HAT_D - P.HEAD_RECESS_D) / 2, 2),
        "hat_in_bearing_mm": round(P.Z["bearing"][1] - P.Z["bearing"][0], 2),
        "head_below_hat_top_mm": round(z["hat"][1] - z["head"][1], 2),
        "lock_screw_in_post_mm": round(z["post_top"] - lock_tip(), 1),
        "spool_top_mm": round(P.SPOOL_TOP, 2),
    }
    assert out["groove_wall_tensioner_mm"] >= 1.2, out
    assert out["post_wall_mm"] >= 1.0, out
    assert out["pin_below_groove_mm"] >= 0.3 and out["web_groove_to_cup_mm"] >= 1.0, out
    assert out["tunnel_to_tensioner_bore_mm"] >= 0.6, out
    assert out["tunnel_pocket_to_tensioner_bore_mm"] >= 0.6, out
    assert out["tunnel_knot_above_groove_mm"] <= 0.1, out  # 1.4 mm knot
    assert out["key_slot_above_roof_mm"] >= 0.8, out
    assert out["hat_wall_at_head_mm"] >= 1.5, out
    assert out["solid_between_horn_head_and_pilot_mm"] >= 1.0, out
    h, t = hub(), tensioner()
    zp0, zp1 = z["pawl"]
    ht = h.intersect(t)
    total = _vol(ht) if ht.solids().vals() else 0.0
    band = ht.intersect(box(-20, 20, -20, 20, zp0, zp1)) if total else None
    in_band = _vol(band) if band is not None and band.solids().vals() else 0.0
    out["key"] = key_checks()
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
    parts = {"hls3606m": hls3606m(), **spool_parts(), "idler": idler(), "dowel": dowel(), "tip_bearing": tip_bearing(),
             "tension_key": tension_key()}  # fmt: skip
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
