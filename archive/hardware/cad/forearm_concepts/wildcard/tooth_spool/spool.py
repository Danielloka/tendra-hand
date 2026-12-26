"""Face-tooth spool: the forearm's ratchet spool without its cup. The ratchet is 60 saw teeth, 0.5 mm high, printed on the
two flanges that already face each other. Same horn, pins, screws, hat, tip bearing and key as ../../../forearm/parts.py.
Servo frame (z above the case top). python spool.py -> ../out/parts/*.step + checks (../out/spool_checks.json)."""
import json, math, sys
from pathlib import Path
import cadquery as cq
HERE = Path(__file__).resolve().parent; FOREARM = HERE.parents[2] / "forearm"
sys.path.insert(0, str(FOREARM)); sys.dont_write_bytecode = True
import params as P  # the forearm's numbers
OLD_TOP, OLD_EXT = P.SPOOL_TOP, P.EXT_GROOVE_Z
HORN_R = P.FLANGE_R  # the plate on the horn keeps its radius (4 pins); every flange above it is 7.0
P.FLANGE_R = 7.0

N, H, R0, R1, CLR = 60, 0.5, 5.0, 6.9, 0.06   # teeth, height, inner and outer radius, axial running gap when seated
FL, LIFT = 1.0, H + 0.1                        # flange under the teeth; lift needed to click
z = dict(P.Z)
z["flange1"] = (z["flex_groove"][1], z["flex_groove"][1] + FL)
z["teeth"] = (z["flange1"][1], z["flange1"][1] + H)
z["t_flange0"] = (z["teeth"][1], z["teeth"][1] + FL)
z["ext_groove"] = (z["t_flange0"][1], z["t_flange0"][1] + P.GROOVE_W)
z["t_flange1"] = (z["ext_groove"][1], z["ext_groove"][1] + P.FLANGE_T)
h0 = z["t_flange1"][1]
z["post_top"] = h0 + P.HAT_GRIP; z["roof"] = (z["post_top"], z["post_top"] + P.HAT_ROOF); z["head"] = (z["roof"][1], z["roof"][1] + P.HEAD[1])
z["bearing"] = (h0 + LIFT + .2, h0 + LIFT + .2 + P.TIP_BEARING["B"]); z["hat"] = (h0, z["bearing"][1] + P.HAT_LEAD)
P.Z = z; P.SPOOL_TOP = z["hat"][1]; P.EXT_GROOVE_Z = sum(z["ext_groove"]) / 2
import parts as A  # noqa: E402  (reads P.Z)


def wedge(i, zc, up, dz=0.0):
    """one tooth as a prism between R0 and R1. up: hub tooth (rises with the angle, locking face at its high end);
    else the matching tensioner tooth (hangs down from zc[1])."""
    k = 0 if up else math.radians(.25)  # 0.03 mm of play on the locking faces
    a0, a1 = 2 * math.pi * i / N + k, 2 * math.pi * (i + 1) / N + k; lo, hi = zc[0] + dz, zc[1] + dz; e = 0.02
    tri = [(a0, lo - e), (a1, lo - e), (a1, hi), (a0, lo)] if up else [(a0, lo), (a1, hi), (a1, hi + e), (a0, hi + e)]
    v = lambda r, q: cq.Vector(r * math.cos(q[0]), r * math.sin(q[0]), q[1])
    A_, B_ = [v(R0, q) for q in tri], [v(R1, q) for q in tri]; n = len(tri)
    quad = lambda p: [cq.Face.makeFromWires(cq.Wire.makePolygon([p[0], p[1], p[2]], close=True)), cq.Face.makeFromWires(cq.Wire.makePolygon([p[0], p[2], p[3]], close=True))]
    f = quad(A_) + quad(B_)
    for k in range(n):  # same diagonal on both halves, or the twisted ramps cut into each other
        i0, i1 = k, (k + 1) % n
        if tri[i0][0] > tri[i1][0]: i0, i1 = i1, i0
        f += quad([A_[i0], A_[i1], B_[i1], B_[i0]])
    s = cq.Solid.makeSolid(cq.Shell.makeShell(f)); return s if s.Volume() > 0 else cq.Solid(s.wrapped.Reversed())


def hub():
    b = A.cyl(HORN_R, z["hub0"], z["hub1"]).union(A.cyl(P.GROOVE_R, z["flex_groove"][0] - .01, z["flex_groove"][1] + .01))
    b = b.union(A.cyl(P.FLANGE_R, *z["flange1"])).union(A.cyl(P.POST_R, z["flange1"][1] - .01, z["post_top"]).faces(">Z").edges().chamfer(.3))
    s = b.val().fuse(*[wedge(i, z["teeth"], True) for i in range(N)]).clean(); b = cq.Workplane(obj=s)
    b = b.cut(A.cyl(P.HORN_SCREW[0] / 2 + .3, z["hub0"] - 1, A.horn_head_top() + .3))
    for x, y in A._pin_xy(): b = b.cut(A.cyl(P.PIN["d"] / 2 + .05, z["hub0"] - 1, z["hub0"] + P.PIN["up"] + .1, x, y))
    b = b.cut(A.cyl(P.LOCK_PILOT_D / 2, A.lock_tip() - .5, z["post_top"] + 1))
    return b.cut(A._anchor(sum(z["flex_groove"]) / 2, 180.0, +1))


def tensioner():
    g = z["ext_groove"]
    b = A.cyl(P.FLANGE_R, *z["t_flange0"]).union(A.cyl(P.GROOVE_R, g[0] - .01, g[1] + .01)).union(A.cyl(P.FLANGE_R, *z["t_flange1"]))
    b = b.union(A.cyl(P.HAT_D / 2, z["hat"][0] - .01, z["hat"][1]).faces(">Z").edges().chamfer(.3))
    s = b.val().fuse(*[wedge(i, z["teeth"], False, CLR) for i in range(N)]).clean(); b = cq.Workplane(obj=s)
    b = b.cut(A.cyl(P.POST_R + P.CLEAR_TURN, z["teeth"][0] - 1, z["post_top"])).cut(A.cyl(P.LOCK_CLEAR_D / 2, z["post_top"] - 1, z["hat"][1] + 1))
    b = b.cut(A.cyl(P.HEAD_RECESS_D / 2, z["roof"][1], z["hat"][1] + 1)).cut(A._anchor(sum(g) / 2, 20.0, -1))
    return b.cut(A.key_cross(P.KEY_SLOT_W, P.HAT_D / 2 + 1, z["hat"][1] - P.KEY_SLOT_H, z["hat"][1] + 1))


def vol(a, b):
    c = a.intersect(b); return sum(s.Volume() for s in c.solids().vals())


if __name__ == "__main__":
    out = HERE.parent / "out" / "parts"; h, t, key = hub(), tensioner(), A.tension_key(); servo, horn = A.hls3606m(), A.horn()
    rot = lambda w, a, dz: w.rotate((0, 0, 0), (0, 0, 1), a).translate((0, 0, dz)); p = 360 / N
    T = P.HLS_STALL_NM * 1000; rm = (R0 + R1) / 2; F = T / rm; k = N // 5
    c = {"teeth": N, "click_mm": round(math.radians(p) * P.SPOOL_R, 3), "spool_top_new": round(z["hat"][1], 2), "spool_top_old": round(OLD_TOP, 2),
         "ext_groove_new": round(P.EXT_GROOVE_Z, 2), "ext_groove_old": round(OLD_EXT, 2), "radius_new": P.FLANGE_R, "radius_old": P.CUP_R,
         "overlap_seated_mm3": round(vol(h, t), 5), "overlap_lifted_turning_mm3": [round(vol(h, rot(t, a * p, LIFT)), 5) for a in (.25, .5, .75)],
         "overlap_half_click_forward_seated_mm3": round(vol(h, rot(t, p / 2, 0)), 3), "overlap_pulled_back_0.5deg_mm3": round(vol(h, rot(t, -.5, 0)), 3),
         "tooth_force_total_stall_N": round(F, 1), "teeth_assumed_sharing": k,
         "tooth_face_pressure_MPa": round(F / (k * (H - CLR) * (R1 - R0)), 1), "tooth_root_shear_MPa": round(F / (k * 2 * math.pi * rm / N * (R1 - R0)), 1),
         "one_tooth_only_face_MPa": round(F / ((H - CLR) * (R1 - R0)), 0), "groove_wall_bore_mm": round(P.GROOVE_R - P.POST_R - P.CLEAR_TURN, 2),
         "wall_knot_pocket_to_lock_pilot_radial_mm": round(P.GROOVE_R - P.KNOT_DEPTH - P.LOCK_PILOT_D / 2, 2), "lock_screw_in_post_mm": round(z["post_top"] - A.lock_tip(), 2),
         "solid_horn_head_to_pilot_mm": round(A.lock_tip() - .5 - A.horn_head_top() - .3, 2), "overlap_key_tensioner_mm3": round(vol(key, t), 5),
         "overlap_hub_horn_mm3": round(vol(h, horn), 5), "overlap_hub_servo_mm3": round(vol(h, servo), 5)}
    for n, w in {"tooth_hub": h, "tooth_tensioner": t, "tooth_key": key}.items():
        c[n] = dict(valid=w.val().isValid(), solids=len(w.solids().vals()), volume=round(w.val().Volume(), 1)); cq.exporters.export(w, str(out / f"{n}.step")); cq.exporters.export(w, str(out / f"{n}.stl"), tolerance=.01, angularTolerance=.1)
    a = cq.Assembly()
    for n, w, col in (("servo", servo, (.2, .2, .22)), ("horn", horn, (.75, .75, .78)), ("hub", h, (.93, .93, .94)), ("tensioner", t, (0, .4, .8)), ("bearing", A.tip_bearing(), (.6, .62, .65)), ("screws", A.centre_screw(), (.3, .3, .3)), ("pins", A.pins(), (.3, .3, .3))):
        a.add(w, name=n, color=cq.Color(*col))
    a.save(str(HERE.parent / "out" / "tooth_spool_on_servo.step")); (HERE.parent / "out" / "spool_checks.json").write_text(json.dumps(c, indent=1)); print(json.dumps(c, indent=1))
