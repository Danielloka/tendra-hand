"""Straight-tendon forearm, CAD. Local frame of ../../forearm_outside (spool faces +-x, y across, z along).
python cad.py NAME [NAME ...]  builds out/parts/<NAME>.step + .stl (world frame);  python cad.py list"""
from __future__ import annotations
import json, sys, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
FO = HERE.parents[1] / "forearm_outside"
sys.path.insert(0, str(FO))
import params as P  # noqa: E402
P.STACK_DROP = 0.0
P.SIDE_Y = (37.0, 39.4)  # no tubes outside the spools any more: flush with the wrist (78.8 wide)
P.HALF_Y = 39.4
P.BEAM_Y = (29.8, 36.0)  # rail set back: the servos' cable grommets (4 mm) pass in front of it when a servo is lifted out
import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402
import build as B  # noqa: E402
import layout as L  # noqa: E402
box, cyl, union, csk, pilot, rz = B.box, B.cyl, B.union, B.csk, B.pilot, B.rz
OUT = HERE / "out"
S, SY, ZB, ZTP = P.SKIN, P.SIDE_Y, L.BOTTOM, L.TOP_PLATE
ROD_Z = -121.0
ROD_R = 2.0
ZJ = -113.0  # walls and covers end here, the transition starts
FY = SY[0] - P.FACE_CLR
R = json.loads((HERE / "routes.json").read_text())
JO = ["index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "thumb_cmc_rot", "middle_pip",
      "middle_mcp_flex", "middle_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd", "little_pip", "little_mcp_flex", "little_mcp_abd"]
RIB_X, RIB_Y = 14.4, 10.1  # rib between the horns that holds the dowels over 8.2 mm
LUG_Y, LUG_Z = (11.2, 16.2), (ROD_Z - 7.4, ROD_Z + 4.5)
ROD_X = {k: P.G[k] - .25 - ROD_R for k in "AB"}
BR_X = (32.3, 34.3)  # bridge plate
POST = (-1.0, -204.0)
BR_SCREWS = [(-13.7, ROD_Z - 5.0), (13.7, ROD_Z - 5.0), POST]
LIP_X, LIP_LOW, LIP_HIGH = 19.95, -128.1, -76.0  # the wrist modules' lips and their screws
FAN_H, FAN_SCREWS = 18.0, [(sx * 16.5, sy * 26.5) for sx in (-1, 1) for sy in (-1, 1)]
P.COVER_CLR = .15
END = .15  # clearance of the walls at each end
SCREWS = {"top_plate": [(-29.0, ZTP[0] + 7.5), (29.0, ZTP[0] + 7.5), (-22.5, ZTP[0] + 7.5), (22.5, ZTP[0] + 7.5)],
          "bottom_rim": [(-33.5, ZB + 2.5), (33.5, ZB + 2.5), (-20.0, ZB + 2.5), (6.0, ZB + 2.5)],
          "side_pads": [(34.3, ZB + 24.5), (34.3, ZB + 74.5), (-34.3, ZB + 37.0), (-34.3, ZB + 87.0)]}  # heights without a tab block
PILLARS = [(s * 33.8, z) for s in (-1, 1) for z in (ZB + 12.0, ZTP[0] - 6.0)]
B.face_screws = lambda row: SCREWS[row]
B.ZC = ZJ
B.TBLOCK = {"x": (23.0, 30.0), "y": (31.5, P.HALF_Y - 2.4 - 0.15), "h": 8.0}
B.TSCREW_Z = ZJ + 4.0
B.BEAM_END_X = (-2.2, 2.2)
B.SIDE_SCREWS = (B.SIDE_SCREWS[0], (ZTP[0] + 1.9, 17.3))
L.TRANS_BASE_T = 2.4
L.FAN_START = ZJ + 9.0 - L.TRANS_STRAIGHT


def own(w, F):
    """wrist frame -> the face's own local frame."""
    return np.array([w[1], -w[0], w[2]]) if F == "P" else np.array([-w[1], w[0], w[2]])


def strands(F):
    return [dict(v, name=n, idler=own(v["idler"], F), pts=[own(p, F) for p in v["pts"]]) for n, v in R.items() if v["face"] == F]


def face(F):
    """Face wall: spool pockets, a rib between the horns for the pins, U-slots (open outward) for the two exit rods, a post and
    the lugs for the bridge plate, cover pillars."""
    zc = ROD_Z - ROD_R - 1.0
    parts = [box(S[0], S[1], -FY, FY, ZB + END, ZJ - END), box(RIB_X, S[0] + .01, -RIB_Y, RIB_Y, ZB + B.RIM_T + .3, zc)]
    cuts = [box(S[0] - 1, S[1] + 1, -LUG_Y[0] + .3, LUG_Y[0] - .3, zc, ZJ + 1)]  # strands turn inward over the rods here
    cuts += [box(S[0] - 1, S[1] + 1, *sorted((s * 31.2, s * 40)), ZJ - 8.3, ZJ + 1) for s in (-1, 1)]  # past the side walls' blocks
    for j, z in enumerate(L.SUB_Z):
        cuts.append(cyl((S[0] - .5, L.col_y(j), z), (S[1] - S[0] + 1, 0, 0), P.POCKET_R))
    for s in (-1, 1):
        a, b = sorted((s * LUG_Y[0], s * LUG_Y[1])); parts.append(box(S[0], BR_X[0], a, b, *LUG_Z))
        parts.append(box(16.6, S[0] + .01, *sorted((s * 11.0, s * 15.8)), ROD_Z - 2.9, ROD_Z + 4.4))  # plastic behind rod A
        e = sorted((s * (LUG_Y[0] - 1), s * (LUG_Y[1] - 1.0)))
        cuts += [box(ROD_X["A"], 60, *e, ROD_Z - ROD_R - .05, ROD_Z + ROD_R + .05), cyl((ROD_X["A"], e[0], ROD_Z), (0, e[1] - e[0], 0), ROD_R + .05)]
    parts.append(box(S[1] - .01, BR_X[0], POST[0] - 4, POST[0] + 4, POST[1] - 4, POST[1] + 4))
    for y, z in BR_SCREWS: cuts.append(cyl((BR_X[0] + .01, y, z), (-6.5, 0, 0), P.PILOT / 2))
    for t in strands(F):
        _, y, z = t["idler"]; cuts.append(cyl((RIB_X - 1, y, z), (12, 0, 0), 1.5 + .03))
        if t["layer"] == "A" and t["bearing"]:  # bearing right on the wall: a ring pocket so only its inner ring touches
            cuts += [cyl((S[1] - .8, y, z), (2, 0, 0), 4.0).cut(cyl((S[1] - 1, y, z), (4, 0, 0), 2.2)), cyl((S[1] - .25, y, z), (2, 0, 0), 4.0)]
    for y, z in PILLARS:
        parts.append(box(S[1] - .01, P.COVER_IN, y - 2.9, y + 2.9, z - 4, z + 4)); cuts.append(cyl((P.COVER_IN + .01, y, z), (-6.5, 0, 0), P.PILOT / 2))
    for row in SCREWS.values():
        for y, z in row: cuts += csk((S[1], y, z), (-1, 0, 0), S[1] - S[0])
    o = union(parts).cut(union(cuts))
    return o if F == "P" else rz(o, 180)


def slots(F, layer):
    """Exit y of a layer's strands on the rods, and the slot width that leaves a 0.45 fin between neighbours."""
    ys = sorted(float(t["pts"][3][1]) for t in strands(F) if t["layer"] == layer)
    return [(y, min(.9, 2 * (min([abs(y - q) for q in ys if q != y]) / 2 - .225))) for y in ys]


def bridge(F):
    """Plate that holds the outer ends of all outer-layer dowels and both rods; its teeth keep the outer layer's strands in place
    on their rod. 3 x M2 x 8. Off for laying tendons in; stays on for a spool change."""
    x0, x1 = BR_X
    parts = [box(x0, x1, -8.8, 8.8, POST[1] - 4, LUG_Z[0] + .6), box(x0, x1, -LUG_Y[1], LUG_Y[1], LUG_Z[0], LUG_Z[1])]
    xr = ROD_X["B"] + ROD_R  # rod B's outer side
    for s in (-1, 1): parts.append(box(xr + .05, x0 + .01, *sorted((s * (LUG_Y[0] + .15), s * (LUG_Y[1] - 1.2))), ROD_Z - 1.85, ROD_Z + 1.85))
    parts.append(box(xr + .15, x0 + .01, -LUG_Y[0] + .4, LUG_Y[0] - .4, ROD_Z - 1.0, ROD_Z + 1.0))
    cuts = [box(xr - 1, xr + .65, y - w / 2, y + w / 2, ROD_Z - 3, ROD_Z + 3) for y, w in slots(F, "B")]
    for t in strands(F):
        if t["layer"] == "B": _, y, z = t["idler"]; cuts.append(cyl((x0 - 1, y, z), (5, 0, 0), 1.57))
    for y, z in BR_SCREWS: cuts += [cyl((x0 - 1, y, z), (5, 0, 0), P.CSK["clear_d"] / 2)]
    o = union(parts).cut(union(cuts))
    return o if F == "P" else rz(o, 180)


def rod_comb(F):
    """Spacer between the two rods in the lugs' slots; its teeth keep the inner layer's strands in place on their rod."""
    a, b = ROD_X["A"] + ROD_R + .05, ROD_X["B"] - ROD_R - .05
    o = box(a, b, -LUG_Y[1] + 1.2, LUG_Y[1] - 1.2, ROD_Z - 1.85, ROD_Z + 1.85)
    o = o.cut(union([box(a - 1, a + .6, y - w / 2, y + w / 2, ROD_Z - 3, ROD_Z + 3) for y, w in slots(F, "A")]))
    return o if F == "P" else rz(o, 180)


def top_plate():
    """The box's top plate with a notch on each face (the dowel ribs run up through it) and pilots for the wrist modules' lips."""
    o = B.top_plate().cut(union([box(*sorted((s * (RIB_X - .3), s * 30)), -RIB_Y - .3, RIB_Y + .3, ZTP[0] - 1, ZTP[1] + 9) for s in (-1, 1)]))
    return o.cut(union([cyl((x, s * (SY[0] + .01), LIP_LOW), (0, -s * 6, 0), P.PILOT / 2) for x in (-17.5, 17.5) for s in (-1, 1)]))


def side():
    parts, cuts = [box(-P.COVER_IN, P.COVER_IN, SY[0], SY[1], ZB + END, ZJ - END)], []
    cuts.append(box(-15.2, 15.2, SY[0] - 1, SY[1] + 1, L.MODULE_FLOOR, ZJ + 1))  # the wrist module closes this
    cuts.append(box(-LIP_X, LIP_X, SY[1] - 1.35, SY[1] + 1, L.MODULE_FLOOR, ZJ + 1))  # its lips lie in this rebate
    t = B.TBLOCK
    for sx in (-1, 1):
        a, b = sorted((sx * t["x"][0], sx * t["x"][1])); parts.append(box(a, b, t["y"][0], t["y"][1], ZJ - 8, ZJ + 8))
        parts.append(box(a, b, t["y"][0], SY[0] + .01, ZJ - 8, ZJ))
        cuts += [pilot((sx * sum(t["x"]) / 2, t["y"][1], B.TSCREW_Z), (0, -1, 0), 4.6), cyl((sx * 17.5, SY[0] - 1, LIP_LOW), (0, 5, 0), P.CSK["clear_d"] / 2)]
    for sx, y, z in B.both_faces(SCREWS["side_pads"]):
        if y > 0:
            a, b = sorted((sx * 14.0, sx * S[0])); parts.append(box(a, b, 32.0, SY[0] + .01, z - 4, z + 4)); cuts.append(pilot((sx * S[0], y, z), (-sx, 0, 0), 6.0))
    cuts.append(box(-7, 7, SY[0] - 1, SY[1] + 1, ZB + B.RIM_T, ZB + B.RIM_T + 13.5))
    for i in range(4): cuts.append(box(-11.5 + 7 * i, -9.5 + 7 * i, SY[0] - 1, SY[1] + 1, ZTP[0] - 36, ZTP[0] - 6))
    for zz, xs in B.SIDE_SCREWS:
        for x in (-xs, xs): cuts += csk((x, SY[1], zz), (0, -1, 0), SY[1] - SY[0])
    return union(parts).cut(union(cuts))


def transition():
    """The box's transition (wrist frame) + rebates and bosses for the wrist modules' lips."""
    o = B.transition(); hx = P.HALF_Y
    add = [box(*sorted((s * 31.5, s * (hx - 1.4))), *sorted((q * 15.3, q * 20.0)), LIP_HIGH - 3, LIP_HIGH + 4.1) for s in (-1, 1) for q in (-1, 1)]
    cut = [box(*sorted((s * (hx - 1.35), s * (hx + 5))), -LIP_X, LIP_X, ZJ - 1, P.WP.FRAME_Z_BOTTOM + 1) for s in (-1, 1)]
    cut += [cyl((s * (hx - 1.3), q * 17.5, LIP_HIGH), (-s * 6, 0, 0), P.PILOT / 2) for s in (-1, 1) for q in (-1, 1)]
    env = box(-hx, hx, *P.WP.SHELL_Y, ZJ, P.WP.FRAME_Z_BOTTOM)
    return union([o] + [a.intersect(env) for a in add]).cut(union(cut))


BLK_Y = 33.0  # tab blocks' screws into the rail


def beam():
    """+y rail, plain: the servos' outer tabs screw onto 8 loose tab blocks, which screw onto this."""
    y0, y1 = P.BEAM_Y; c = P.BEAM_CORE_X; cuts = []
    for j, z in enumerate(L.SUB_Z):
        sx = 1 if j % 2 == 0 else -1
        cuts += [cyl((sx * (c + .01), BLK_Y, z + q), (-sx * 4.5, 0, 0), P.PILOT / 2) for q in (-3.25, 3.25)]  # M2 x 6
    for (zz, dz), x in zip(((B.BEAM_Z[0] - .01, 6.0), (B.BEAM_Z[1] + .01, -6.0)), B.BEAM_END_X): cuts.append(cyl((x, (y0 + y1) / 2, zz), (0, 0, dz), P.PILOT / 2))
    return box(-c, c, y0, y1, *B.BEAM_Z).cut(union(cuts))


def tab_block(z=None):
    """Under one servo's outer tab; comes out together with the servo. Part shown at sub-level 0, +x face."""
    z = L.SUB_Z[0] if z is None else z; c = P.BEAM_CORE_X; _, yo = B.tab_holes_y(0)
    o = box(-c, P.TAB_X[0], 25.65, 29.6, z - 6, z + 6).fuse(box(c + .02, P.TAB_X[0], 29.5, 36.0, z - 6, z + 6)).clean()
    return o.cut(union([cyl((P.TAB_X[0] + .01, yo, z + q * P.TAB_HOLE_Z), (-5.0, 0, 0), P.PILOT / 2) for q in (-1, 1)] +
                       [cyl((c - 1, BLK_Y, z + q), (5, 0, 0), P.CSK["clear_d"] / 2) for q in (-3.25, 3.25)]))


def blocks():
    """All 16 tab blocks where they sit: {'P0': solid ...}."""
    return {f"{'PN'[d]}{j}": B.place_servo(tab_block(0.0), j, d) for j in range(P.N_SUB) for d in range(2)}


def bottom_cap():
    """The box's bottom cap + air slots under the servos' shaft sides and the cable rooms, and pilots for the fan base."""
    c = [box(*sorted((s * 14.3, s * 19.8)), a, b, ZB - 5, ZB + 6) for s in (-1, 1) for a, b in ((-18, -9), (-6.5, 4), (8, 20) if s > 0 else (8, 18))]
    c = [box(*sorted((s * 14.3, s * 19.8)), *sorted((s * a, s * b)), ZB - 5, ZB + 6) for s in (-1, 1) for a, b in ((-17.5, -8.5), (-7, 3.5), (8.5, 21.5))]
    c += [box(*sorted((q * 5.2, q * 9.8)), *sorted((s * 32.4, s * 36.2)), ZB - 5, ZB + 6) for s in (-1, 1) for q in (-1, 1)]
    c += [cyl((x, y, ZB - 4.01), (0, 0, 7), P.PILOT / 2) for x, y in FAN_SCREWS]
    keep, P.TAB_X = P.TAB_X, (P.BEAM_CORE_X, P.TAB_X[1])  # the rail has no pads any more
    o = B.bottom_cap(); P.TAB_X = keep
    return o.cut(union(c))


def fan_base():
    """Foot under the bottom cap: a 40 x 40 x 10 fan blowing up into a shallow air box that feeds all the cap's slots. 4 x M2."""
    z1 = ZB - 4.0; z0 = z1 - FAN_H; hx, hy, w = P.HALF_X, P.HALF_Y, 2.4
    parts = [B.rounded_box(hx, hy, z0, z1, .6).cut(box(-hx + w, hx - w, -hy + w, hy - w, z0 + w, z1 + 1))]
    parts += [box(x - 3.5, x + 3.5, y - 3.5, y + 3.5, z0 + 1, z1) for x, y in FAN_SCREWS]
    cuts = [c for x, y in FAN_SCREWS for c in (cyl((x, y, z0 - 1), (0, 0, FAN_H + 2), 1.3), cyl((x, y, z0 - .01), (0, 0, FAN_H - 4), 2.3))]
    ring = cyl((0, 0, z0 - 1), (0, 0, w + 2), 19.0); bars = [box(-20, 20, q - .8, q + .8, z0, z0 + w) for q in (-12, -6, 0, 6, 12)] + [box(-.8, .8, -20, 20, z0, z0 + w)]
    cuts += [ring.cut(union(bars))] + [cyl((sx * 16, sy * 16, z0 - 1), (0, 0, w + 2), 1.7) for sx in (-1, 1) for sy in (-1, 1)]
    cuts.append(box(-3, 3, hy - w - 1, hy + 1, z0 + 6, z0 + 10))  # fan cable
    return union(parts).cut(union(cuts))


def cover(F):
    x0, x1, c = P.COVER_IN, P.HALF_X, P.COVER_CLR
    bx0, e1 = P.CASE_TOP_X + P.BOSS_Z[0], P.CASE_TOP_X + P.Z["bearing"][1]
    parts, cuts = [box(x0, x1, -P.HALF_Y, P.HALF_Y, ZB + c, ZJ - c)], []
    ids = {v["slot"]: JO.index(n.rsplit("_", 1)[0]) + 1 for n, v in R.items() if v["face"] == F}
    arrow = B.FPT.tighten_arrow(6.6, .7, 0.0, B.ENGRAVE + 1).val()
    for j, z in enumerate(L.SUB_Z):
        y = L.col_y(j); parts.append(cyl((bx0, y, z), (x0 - bx0 + .01, 0, 0), P.BOSS_D / 2))
        cuts += [cyl((bx0 - .01, y, z), (e1 - bx0 + .01, 0, 0), P.BEAR_POCKET_D / 2), cyl((bx0, y, z), (x1 - bx0 + 1, 0, 0), P.SHOULDER_HOLE_D / 2)]
        pl = cq.Plane(origin=(x1 - B.ENGRAVE, y, z), xDir=(0, 1, 0), normal=(1, 0, 0)); cuts.append(arrow.moved(cq.Location(pl)))
        cuts += cq.Workplane(pl).center(0, B.LABEL_DZ).text(str(ids[j]), B.LABEL_H, B.ENGRAVE + 1, combine=False).solids().vals()
    for y, z in PILLARS: cuts += csk((x1, y, z), (-1, 0, 0), P.COVER_T)
    for y, z in BR_SCREWS: cuts.append(cyl((x0 - .01, y, z), (1.8, 0, 0), 2.4))  # room for the bridge's screw heads
    for y, z in sum(SCREWS.values(), []): cuts.append(cyl((x0 - 1, y, z), (6, 0, 0), 2.4))  # driver holes: the face comes off as one piece
    o = union(parts)
    for k in cuts: o = o.cut(k)
    return o if F == "P" else rz(o, 180)


def metal(F):
    """Bought: pins, dowels + spacers + 683ZZ bearings, rods."""
    o = []
    for t in strands(F):
        _, y, z = t["idler"]; tube = lambda x, l, r: cyl((x, y, z), (l, 0, 0), r).cut(cyl((x - 1, y, z), (l + 2, 0, 0), 1.5))
        o.append(cyl((RIB_X, y, z), (12.5 if t["layer"] == "A" else 20, 0, 0), 1.5))
        if t["layer"] == "A" and t["bearing"]: o += [tube(22.35, 3.0, 3.5), tube(25.45, 1.2, 2.5)]
        elif t["layer"] == "A": o.append(tube(25.2, 1.2, 2.5))
        elif t["bearing"]: o += [tube(S[1], 6.4, 2.0), tube(29.05, 3.0, 3.5)]
    for k in "AB": o.append(cyl((ROD_X[k], -LUG_Y[1] + 1.1, ROD_Z), (0, 2 * LUG_Y[1] - 2.2, 0), ROD_R))
    return [rz(s, 0 if F == "P" else 180) for s in o]


def lines(F):
    return [rz(cyl(a, b - a, .25), 0 if F == "P" else 180) for t in strands(F) for a, b in zip(t["pts"][:-1], t["pts"][1:]) if np.linalg.norm(b - a) > .05]


PARTS = {"spine": (B.spine, True), "beam": (beam, True), "tab_block": (tab_block, True), "face_P": (lambda: face("P"), True), "face_N": (lambda: face("N"), True), "side": (side, True),
         "cover_P": (lambda: cover("P"), True), "cover_N": (lambda: cover("N"), True), "top_plate": (top_plate, True), "bottom_cap": (bottom_cap, True), "fan_base": (fan_base, True), "bridge_P": (lambda: bridge("P"), True), "bridge_N": (lambda: bridge("N"), True),
         "rod_comb_P": (lambda: rod_comb("P"), True), "rod_comb_N": (lambda: rod_comb("N"), True),
         "transition": (transition, False)}


CORNER = 5.0  # outside corners; the walls keep >= 1.4 mm there


def soft(fn, wrist=False):
    """Part cut to the rounded outside shape (wrist = the transition, in the wrist frame)."""
    def f():
        s = fn()
        if not wrist: return s.intersect(B.rounded_box(P.HALF_X, P.HALF_Y, ZB - 40, ZJ + 20, CORNER))
        z, z1, y = ZJ + 9.0, P.WP.FRAME_Z_BOTTOM, P.WP.SHELL_Y
        return s.intersect(union([B.rounded_box(P.HALF_Y, P.HALF_X, ZJ - 1, z, CORNER), cq.Solid.makeLoft([
            B.rounded_rect_wire(P.HALF_Y, -P.HALF_X, P.HALF_X, z - .001, CORNER), B.rounded_rect_wire(P.WP.SHELL_HALF_X, y[0], y[1], z1, CORNER)])]))
    return f


for _n in ("side", "cover_P", "cover_N", "bottom_cap", "fan_base", "transition"):
    PARTS[_n] = (soft(PARTS[_n][0], _n == "transition"), PARTS[_n][1])


def load(n):
    return rz(cq.importers.importStep(str(OUT / "parts" / f"{n}.step")).val().translate(cq.Vector(*-B.W)), -90)


if __name__ == "__main__":
    import slayout as Y
    assert np.allclose(Y.heights(dict(Y.CFG))[0], L.SUB_Z) and abs(Y.heights(dict(Y.CFG))[1] - ZTP[1]) < 1e-6, (Y.heights(dict(Y.CFG)), L.SUB_Z, ZTP)
    for n in sys.argv[1:]:
        t = time.time(); s = PARTS[n][0](); bb = s.BoundingBox()
        print(f"{n:11s} valid {s.isValid()} solids {len(s.Solids())} {s.Volume() / 1000:.1f} cm3  {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}  z {bb.zmin:.1f}..{bb.zmax:.1f}  {time.time() - t:.0f} s", flush=True)
        B.export(s, n, OUT / "parts", PARTS[n][1])
