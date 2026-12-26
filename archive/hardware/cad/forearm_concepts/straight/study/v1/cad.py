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
CAP_X = 32.0  # the cover's bosses hold the idler dowels' outer ends from here
LUG_Y = (11.2, 15.6)
SCREWS = {"top_plate": [(-33.5, ZTP[0] + 7.5), (33.5, ZTP[0] + 7.5), (-12.9, ZTP[0] + 7), (12.9, ZTP[0] + 7)],
          "bottom_rim": [(-33.5, ZB + 2.5), (33.5, ZB + 2.5), (-20.0, ZB + 2.5), (6.0, ZB + 2.5)],
          "side_pads": [(s * 34.3, ZB + z) for s in (-1, 1) for z in (38.0, 74.0)]}
PILLARS = [(s * 33.8, z) for s in (-1, 1) for z in (ZB + 12.0, ZTP[0] - 6.0)]
B.face_screws = lambda row: SCREWS[row]
B.ZC = ZJ
B.TBLOCK = {"x": (15.3, 20.0), "y": (31.5, P.HALF_Y - 2.4 - 0.15), "h": 8.0}
B.TSCREW_Z = ZJ + 4.0
L.TRANS_BASE_T = 2.4
L.FAN_START = ZJ + 9.0 - L.TRANS_STRAIGHT


def own(w, F):
    """wrist frame -> the face's own local frame."""
    return np.array([w[1], -w[0], w[2]]) if F == "P" else np.array([-w[1], w[0], w[2]])


def strands(F):
    return [dict(v, name=n, idler=own(v["idler"], F), pts=[own(p, F) for p in v["pts"]]) for n, v in R.items() if v["face"] == F]


def face(F):
    zc = ROD_Z - ROD_R - 1.0
    parts = [box(S[0], S[1], -FY, FY, ZB, ZJ), box(RIB_X, S[0] + .01, -RIB_Y, RIB_Y, ZB + B.RIM_T + .3, zc)]
    cuts = [box(S[0] - 1, S[1] + 1, -LUG_Y[0] + .3, LUG_Y[0] - .3, zc, ZJ + 1)]  # strands turn inward over the rods here
    for j, z in enumerate(L.SUB_Z):
        cuts.append(cyl((S[0] - .5, L.col_y(j), z), (S[1] - S[0] + 1, 0, 0), P.POCKET_R))
    for s in (-1, 1):  # lugs for the two exit rods, pushed in from one side
        a, b = sorted((s * LUG_Y[0], s * LUG_Y[1])); parts.append(box(S[0], P.G["B"] + .9, a, b, ROD_Z - 3.5, ROD_Z + 4.5))
    for g in P.G.values():
        cuts.append(cyl((g - .25 - ROD_R, -LUG_Y[1] + .8, ROD_Z), (0, 40, 0), ROD_R + .05))
    for t in strands(F):
        _, y, z = t["idler"]; cuts.append(cyl((RIB_X - 1, y, z), (12, 0, 0), 1.5 + .03))
        if t["layer"] == "A" and t["bearing"]:  # bearing right on the wall: a ring pocket so only its inner ring touches
            cuts.append(cyl((S[1] - .3, y, z), (1, 0, 0), 4.0).cut(cyl((S[1] - 1, y, z), (3, 0, 0), 2.2)))
    for y, z in PILLARS:
        parts.append(box(S[1] - .01, P.COVER_IN, y - 2.5, y + 2.5, z - 2.5, z + 2.5)); cuts.append(cyl((P.COVER_IN + .01, y, z), (-6.5, 0, 0), P.PILOT / 2))
    for row in SCREWS.values():
        for y, z in row: cuts += csk((S[1], y, z), (-1, 0, 0), S[1] - S[0])
    o = union(parts).cut(union(cuts))
    return o if F == "P" else rz(o, 180)


def top_plate():
    """The box's top plate with a notch on each face: the faces' dowel ribs run up through it."""
    return B.top_plate().cut(union([box(*sorted((s * (RIB_X - .3), s * 30)), -RIB_Y - .3, RIB_Y + .3, ZTP[0] - 1, ZTP[1] + 9) for s in (-1, 1)]))


def side():
    parts, cuts = [box(-P.COVER_IN, P.COVER_IN, SY[0], SY[1], ZB, ZJ)], []
    cuts.append(box(-15.2, 15.2, SY[0] - 1, SY[1] + 1, L.MODULE_FLOOR, ZJ + 1))  # the wrist module closes this
    t = B.TBLOCK
    for sx in (-1, 1):
        a, b = sorted((sx * t["x"][0], sx * t["x"][1])); parts.append(box(a, b, t["y"][0], t["y"][1], ZJ - 8, ZJ + 8))
        parts.append(box(a, b, t["y"][0], SY[0] + .01, ZJ - 8, ZJ))
        cuts.append(pilot((sx * sum(t["x"]) / 2, t["y"][1], B.TSCREW_Z), (0, -1, 0), 4.6 if t["y"][1] - t["y"][0] < 5.4 else 5.0))
    for sx, y, z in B.both_faces(SCREWS["side_pads"]):
        if y > 0:
            a, b = sorted((sx * 14.0, sx * S[0])); parts.append(box(a, b, 32.0, SY[0] + .01, z - 4, z + 4)); cuts.append(pilot((sx * S[0], y, z), (-sx, 0, 0), 6.0))
    cuts.append(box(-7, 7, SY[0] - 1, SY[1] + 1, ZB + B.RIM_T, ZB + B.RIM_T + 13.5))
    for i in range(4): cuts.append(box(-11.5 + 7 * i, -9.5 + 7 * i, SY[0] - 1, SY[1] + 1, ZTP[0] - 36, ZTP[0] - 6))
    for zz, xs in B.SIDE_SCREWS:
        for x in (-xs, xs): cuts += csk((x, SY[1], zz), (0, -1, 0), SY[1] - SY[0])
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
    for t in strands(F):
        if t["layer"] == "B":
            _, y, z = t["idler"]; parts.append(cyl((CAP_X, y, z), (x0 - CAP_X + .01, 0, 0), 3.2)); cuts.append(cyl((CAP_X - .01, y, z), (2.7, 0, 0), 1.56))
    for y, z in PILLARS: cuts += csk((x1, y, z), (-1, 0, 0), P.COVER_T)
    o = union(parts)
    for k in cuts: o = o.cut(k)
    return o if F == "P" else rz(o, 180)


def metal(F):
    """Bought: pins, idler dowels + spacers + bearings, rods (compound)."""
    o = []
    for t in strands(F):
        _, y, z = t["idler"]
        if t["layer"] == "A" and t["bearing"]: o += [cyl((RIB_X, y, z), (12, 0, 0), 1.5), cyl((S[1] + .02, y, z), (2.5, 0, 0), 3.0).cut(cyl((S[1] - 1, y, z), (4, 0, 0), 1.5))]
        elif t["layer"] == "A": o += [cyl((RIB_X, y, z), (12, 0, 0), 1.5), cyl((25.2, y, z), (1.2, 0, 0), 2.5).cut(cyl((25, y, z), (2, 0, 0), 1.5))]
        elif not t["bearing"]: o += [cyl((RIB_X, y, z), (20, 0, 0), 1.5)]
        else:
            o += [cyl((RIB_X, y, z), (20, 0, 0), 1.5), cyl((S[1], y, z), (6.65, 0, 0), 2.0).cut(cyl((S[1] - 1, y, z), (9, 0, 0), 1.5)),
                  cyl((29.3, y, z), (2.5, 0, 0), 3.0).cut(cyl((29, y, z), (4, 0, 0), 1.5))]
    for g in P.G.values(): o.append(cyl((g - .25 - ROD_R, -LUG_Y[1] + .85, ROD_Z), (0, 30, 0), ROD_R))
    return [rz(s, 0 if F == "P" else 180) for s in o]


def lines(F):
    return [rz(cyl(a, b - a, .25), 0 if F == "P" else 180) for t in strands(F) for a, b in zip(t["pts"][:-1], t["pts"][1:]) if np.linalg.norm(b - a) > .05]


PARTS = {"spine": (B.spine, True), "beam": (B.beam, True), "face_P": (lambda: face("P"), True), "face_N": (lambda: face("N"), True), "side": (side, True),
         "cover_P": (lambda: cover("P"), True), "cover_N": (lambda: cover("N"), True), "top_plate": (top_plate, True), "bottom_cap": (B.bottom_cap, True),
         "transition": (B.transition, False)}


def load(n):
    return rz(cq.importers.importStep(str(OUT / "parts" / f"{n}.step")).val().translate(cq.Vector(*-B.W)), -90)


if __name__ == "__main__":
    import slayout as Y
    assert np.allclose(Y.heights(dict(Y.CFG))[0], L.SUB_Z) and abs(Y.heights(dict(Y.CFG))[1] - ZTP[1]) < 1e-6, (Y.heights(dict(Y.CFG)), L.SUB_Z, ZTP)
    for n in sys.argv[1:]:
        t = time.time(); s = PARTS[n][0](); bb = s.BoundingBox()
        print(f"{n:11s} valid {s.isValid()} solids {len(s.Solids())} {s.Volume() / 1000:.1f} cm3  {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}  z {bb.zmin:.1f}..{bb.zmax:.1f}  {time.time() - t:.0f} s", flush=True)
        B.export(s, n, OUT / "parts", PARTS[n][1])
