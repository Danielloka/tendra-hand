"""Bench rig: one planar finger (MCP + PIP), two HLS3606M, two one-way capstan units, the tip presses on a kitchen scale.

World: X toward the fingertip, Z up, axes along Y, MCP axis at the origin. Flexion bends the finger DOWN (-Z).
Servo 1 (-Y side) pulls the SHARED loop: over a free r 7 pulley on the MCP pin, on to the r 6 drum of the PIP.
Servo 2 (+Y side) pulls the MCP loop: r 7 drum on the proximal link. Same grooves, spools and radii as the hand.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import cadquery as cq

from unit import Unit, box, vol

HERE = Path(__file__).parent
FA = HERE.parents[1] / "forearm"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    sys.modules[name] = m
    spec.loader.exec_module(m)
    return m


FP = _load("params", FA / "params.py")
PT = _load("parts", FA / "parts.py")

U = Unit("bench")
TOP = 24.5  # |y| of the servo case tops
Y_F, Y_E = TOP - FP.FLEX_GROOVE_Z, TOP - FP.EXT_GROOVE_Z  # |y| of the flexor / extensor grooves
R1, R2, L1, L2 = 7.0, 6.0, 40.0, 34.4
XS = -104.0  # spool axis
XC = -78.0  # sheave axis of the units
ZC = -R1 + U.R  # unit turned over: its +y face looks down, the finger strand is at z = ZC - R = -7
ZS = ZC - U.y_out + FP.SPOOL_R  # spool bottom on the line of the unit's outgoing strand
PIN1, PIN2 = 5.0, 5.0
FLOOR = -62.0  # table; the finger can swing down in front of the base
BASE_T = 6.0


def ycyl(r, y0, y1, x=0.0, z=0.0):
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(r).extrude(-(y1 - y0))


def ring_groove(r_line, y, depth=3.0):
    """Solid of revolution to cut: a 1.2 wide groove, floor at r_line - 0.2, 45 deg mouth."""
    r = r_line - 0.2
    p = [(r, -0.6), (r + depth, -0.6 - 0.3 * depth), (r + depth, 0.6 + 0.3 * depth), (r, 0.6)]
    return cq.Workplane("XY").polyline(p).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((0, y, 0))


def drum(r_line, y0, y1, ys, anchor):
    d = ycyl(r_line + 1.6, y0, y1)
    for y in ys:
        d = d.cut(ring_groove(r_line, y))
        if anchor:  # both strands tie off at the front: a 1.2 hole 0.8 under the groove floor, out to the drum's face
            s = 1 if y > 0 else -1
            a = math.radians(35 if abs(y) == Y_F else -35)
            rh = r_line - 1.6
            x, z = rh * math.cos(a), rh * math.sin(a)
            d = d.cut(ycyl(0.6, min(y, s * 30), max(y, s * 30), x, z))
            v = cq.Vector(math.cos(a), 0, math.sin(a))
            d = d.cut(cq.Workplane(cq.Plane(origin=(x, y, z), normal=v)).circle(0.55).extrude(3.0))
    return d


def proximal():
    b = ycyl(8.6, -4.5, 4.5).union(ycyl(7.6, -4.5, 4.5, L1)).union(box(0, L1, -4.5, 4.5, -6, 6))
    b = b.union(drum(R1, 4.4, 17.8, (Y_E, Y_F), True))
    for x in (17.0, 25.0):  # two M3 for the outer arm's bridge
        b = b.cut(cq.Workplane("XY", origin=(x, 0, -3)).circle(1.25).extrude(20))
    return b.cut(ycyl(PIN1 / 2 + 0.1, -10, 20)).cut(ycyl(PIN2 / 2 + 0.05, -10, 20, L1))


def prox_arm():
    """Outer support of both pins on the shared-loop side, screwed on top of the proximal link."""
    y0, y1 = -22.0, -18.4
    a = ycyl(6.0, y0, y1).union(ycyl(6.0, y0, y1, L1)).union(box(0, L1, y0, y1, -5, 5))
    a = a.union(box(12.5, 29.5, y0, 4.5, 9.0, 13.0)).union(box(12.5, 29.5, y0, y1, 4, 13)).union(box(12.5, 29.5, -4.5, 4.5, 6.0, 9.1))
    for x in (17.0, 25.0):
        a = a.cut(cq.Workplane("XY", origin=(x, 0, 0)).circle(1.7).extrude(20))
    return a.cut(ycyl(PIN1 / 2 + 0.1, -30, 0)).cut(ycyl(PIN2 / 2 + 0.05, -30, 0, L1))


def idler_pulley():
    return drum(R1, -18.0, -4.9, (-Y_E, -Y_F), False).cut(ycyl(PIN1 / 2 + 0.15, -30, 0))


def distal():
    """Frame: PIP axis at the origin."""
    d = drum(R2, -18.0, -4.9, (-Y_E, -Y_F), True)
    arm = box(4.0, L2, -13.0, -4.9, -5, 5).union(box(9.5, L2, -13.0, 5.0, -5, 5))
    keep = box(8.2, 100, -30, 30, -30, 30).union(ycyl(R2 + 1.6, -18.0, -4.9))
    arm = arm.intersect(keep).union(box(3.0, 9.0, -10.9, -9.9, -5, 5))
    d = d.union(arm)
    d = d.union(ycyl(6.0, -5.0, 5.0, L2, -2.0))  # round tip pad on the scale
    return d.cut(ycyl(PIN2 / 2 + 0.15, -30, 10))


def base():
    zf = FLOOR
    x0, x1 = XS - 26.0, 12.0
    b = box(x0, x1, -36, 36, zf, zf + BASE_T).edges("|Z").fillet(4)
    # fork for the MCP pin
    for y0, y1 in ((-30.0, -22.5), (18.4, 26.0)):
        b = b.union(box(-9, 9, y0, y1, zf + 1, 0)).union(ycyl(9.0, y0, y1))
        web = cq.Workplane("XZ", origin=(0, y0, 0)).polyline([(-8, -8), (-8, zf + 1), (-34, zf + 1)]).close().extrude(-(y1 - y0))
        b = b.union(web)
    b = b.cut(ycyl(PIN1 / 2 + 0.05, -40, 40))
    # pedestal under the two units (their +y faces look down)
    top = ZC - U.y1
    ux0, ux1 = XC + U.x0, XC + U.x1
    b = b.union(box(ux0, ux1, -30, 27, zf + 1, top))
    b = b.cut(box(ux0 + 4, ux1 - 4, -26, 23, zf - 1, top - 5))
    for y in (-Y_F, Y_F):
        for x in (U.x0 + 7.0, U.x1 - 9.0):
            b = b.cut(cq.Workplane("XY", origin=(XC + x, y + (U.zb + 5.0), top - 20)).circle(1.7).extrude(40))
    # middle post: tip bearings of both spools
    b = b.union(box(XS - 9, XS + 9, -5.7, 5.7, zf + 1, ZS)).union(ycyl(9.0, -5.7, 5.7, XS, ZS))
    b = b.cut(ycyl(FP.BEAR_POCKET_D / 2, -6, -2.1, XS, ZS)).cut(ycyl(FP.BEAR_POCKET_D / 2, 2.1, 6, XS, ZS))
    b = b.cut(ycyl(5.1, -6, 6, XS, ZS))
    # screw holes for the two servo cheeks, from below
    for y in (-31.5, 31.5):
        for x in (XS - 18.0, XS - 6.0, XS + 6.0):
            b = b.cut(cq.Workplane("XY", origin=(x, y, zf - 1)).circle(1.7).extrude(20))
            b = b.cut(cq.Workplane("XY", origin=(x, y, zf - 1)).circle(3.1).extrude(1 + 2.6))
    return b


def servo_loc(side):
    """side -1: servo 1 (shaft toward +Y), +1: servo 2 (shaft toward -Y). Case long end points to -X."""
    ez = cq.Vector(0, -side, 0)
    return cq.Location(cq.Plane(origin=(XS, side * TOP, ZS), xDir=(-1, 0, 0), normal=ez))


def cheek(side):
    """Stands on the base; the servo goes in from outside, its tabs screw onto the outer face."""
    h = FP.HLS
    yo, yi = TOP - FP.HLS_TAB_Z[1], TOP - 1.5  # tab face / inner face (|y|)
    ya, yb = sorted((side * yo, side * yi))
    zb = FLOOR + BASE_T
    c = box(XS - 24.5, XS + 11.5, ya, yb, zb, ZS + 9)
    fa, fb = sorted((side * 36.0, side * yi))
    c = c.union(box(XS - 24.5, XS + 11.5, fa, fb, zb, zb + 7))
    for x in (XS - 24.5, XS + 8.0):
        rib = cq.Workplane("YZ", origin=(x, 0, 0)).polyline([(side * yo, zb), (side * 36, zb), (side * yo, zb + 26)]).close().extrude(3.5)
        c = c.union(rib)
    c = c.cut(box(XS - FP.HLS_X1 - 0.25, XS - FP.HLS_X0 + 0.25, -60, 60, ZS - 6.25, ZS + 6.25).intersect(box(-300, 300, *sorted((side * 10, side * 60)), -100, 100)))
    for hx in FP.HLS_HOLE_X:
        for dz in (-h["tab_hole_y"], h["tab_hole_y"]):
            c = c.cut(ycyl(0.9, ya - 1, yb + 1, XS - hx, ZS + dz))
    for x in (XS - 18.0, XS - 6.0, XS + 6.0):
        c = c.cut(cq.Workplane("XY", origin=(x, side * 31.5, zb - 1)).circle(1.25).extrude(9))
    return c


def unit_loc(side):
    # turned over about X: local +y -> -Z, local +z -> +Y
    return cq.Location(cq.Plane(origin=(XC, side * Y_F, ZC), xDir=(1, 0, 0), normal=(0, 1, 0)))


def place(w, loc):
    return cq.Workplane(obj=w.val().moved(loc))


def finger(q1=0.0, q2=0.0):
    rot = lambda w, a: w.rotate((0, 0, 0), (0, 1, 0), a)  # noqa: E731  (+ about +Y takes +X to -Z: flexion)
    pip = cq.Workplane(obj=distal().val())
    return {"proximal": rot(_c("prox", proximal), q1), "prox_arm": rot(_c("arm", prox_arm), q1),
            "distal": rot(rot(_c("dist", distal), q2).translate((L1, 0, 0)), q1)} if pip else {}  # fmt: skip


_CACHE: dict = {}


def _c(k, f):
    if k not in _CACHE:
        _CACHE[k] = f()
    return _CACHE[k]


def pin(r, y0, y1, x=0.0):
    return ycyl(r, y0, y1, x)


def straight(y, x0, z0, x1, z1):
    v = cq.Vector(x1 - x0, 0, z1 - z0)
    return cq.Workplane(cq.Plane(origin=(x0, y, z0), normal=v.normalized())).circle(0.2).extrude(v.Length)


def strands():
    out = {}
    for s in (-1, 1):
        n = 1 if s < 0 else 2
        # straight runs outside the unit (inside it: checked in unit.py; a swept strand makes the booleans very slow)
        out[f"flexor{n}_front"] = straight(s * Y_F, XC + U.xi, -R1, 0, -R1)
        out[f"flexor{n}_back"] = straight(s * Y_F, XS, ZC - U.y_out, XC, ZC - U.y_out)
        # extensor: spool top -> top of the MCP pulley (tangent points taken as straight up: < 0.2 mm error)
        out[f"extensor{n}"] = straight(s * Y_E, XS, ZS + FP.SPOOL_R, 0, R1)
    for y, z in ((-Y_F, -1), (-Y_E, 1)):
        out[f"shared_{'flexor' if z < 0 else 'extensor'}_finger"] = straight(y, 0, z * R1, L1, z * R2)
    return out


def static_parts():
    P = {"base": base(), "idler_pulley": idler_pulley(), "pin_mcp": pin(PIN1 / 2, -30, 26)}
    for s in (-1, 1):
        n = 1 if s < 0 else 2
        P[f"cheek{n}"] = cheek(s)
        loc = servo_loc(s)
        for k, w in {"servo": PT.hls3606m(), "horn": PT.horn(), "hub": PT.hub(), "tensioner": PT.tensioner(), "tip_bearing": PT.tip_bearing()}.items():
            P[f"{k}{n}"] = place(w, loc)
        for k, w in U.parts().items():
            P[f"unit{n}_{k}"] = place(w, unit_loc(s))
    return P


def bb(w):
    return w.val().BoundingBox()


def hit(a, b):
    A, B = bb(a), bb(b)
    if A.xmin > B.xmax or B.xmin > A.xmax or A.ymin > B.ymax or B.ymin > A.ymax or A.zmin > B.zmax or B.zmin > A.zmax:
        return 0.0
    return vol(a.intersect(b))


def predict(eta=0.93):
    """Tip force on the scale, straight finger. eta: unit's idler + clutch drag [G]."""
    T = 0.75 * 588.4 / 5 * eta
    lm, lp = L1 + L2, L2
    res = {"servo 2 alone, PIP pinned straight (= today's MCP)": R1 * T / lm,
           "both servos, shared loop": min(2 * R1 * T / lm, R2 * T / lp)}
    return {k: round(v, 1) for k, v in res.items()} | {"kg_on_scale": round(res["both servos, shared loop"] / 9.81, 2)}


if __name__ == "__main__":
    for nm, fn in (("base", base), ("cheek", lambda: cheek(1)), ("prox", proximal), ("arm", prox_arm), ("dist", distal), ("strands", strands)):
        t0 = time.time()
        fn()
        print(nm, round(time.time() - t0, 1), flush=True)
    out = HERE / "out"
    t1 = time.time()
    S, F = static_parts(), finger()
    F["pin_pip"] = pin(PIN2 / 2, -22, 4.5, L1)
    prt = {"rig_base": S["base"], "rig_cheek1": S["cheek1"], "rig_cheek2": S["cheek2"], "rig_idler_pulley": S["idler_pulley"],
           "rig_proximal": F["proximal"], "rig_prox_arm": F["prox_arm"], "rig_distal": distal()}
    print("built", round(time.time() - t1), "s", flush=True)
    rep = {"printed": {}, "clash": {}, "stroke": {}, "predict_N": predict()}
    for k, w in prt.items():
        rep["printed"][k] = dict(valid=w.val().isValid(), solids=len(w.solids().vals()), cm3=round(vol(w) / 1000, 1),
                                 size=[round(bb(w).xlen), round(bb(w).ylen), round(bb(w).zlen)])
        cq.exporters.export(w, str(out / "parts" / f"{k}.step"))
    ALL = {**S, **F, **strands()}
    names = list(ALL)
    spool = {k + n for k in ("servo", "horn", "hub", "tensioner", "tip_bearing") for n in "12"}
    grp = lambda k: "spool" + k[-1] if k in spool else k[:5] if k.startswith("unit") else k  # noqa: E731
    t0 = time.time()
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if grp(a) == grp(b):  # checked in unit.py and forearm/parts.py
                continue
            t2 = time.time()
            v = hit(ALL[a], ALL[b])
            if time.time() - t2 > 3:
                print("slow", a, b, round(time.time() - t2, 1), flush=True)
            if v > 0.01:
                rep["clash"][f"{a} x {b}"] = round(v, 3)
    print("clash pass", round(time.time() - t0), "s", rep, flush=True)
    for q1, q2 in ((-10, 0), (20, 20), (45, 45), (70, 0), (45, 70), (0, 90), (70, 60)):
        fr = finger(q1, q2)
        h = {f"{a} x {b}": round(hit(fr[a], S[b]), 2) for a in fr for b in ("base", "unit1_body", "unit2_body", "idler_pulley")}
        h |= {"distal x proximal": round(hit(fr["distal"], fr["proximal"]), 2), "distal x arm": round(hit(fr["distal"], fr["prox_arm"]), 2)}
        rep["stroke"][f"{q1}/{q2}"] = {k: v for k, v in h.items() if v > 0.01}
    asm = cq.Assembly()
    for k, w in ALL.items():
        asm.add(w, name=k)
    asm.export(str(out / "rig.step"))
    (out / "rig_check.json").write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1))
