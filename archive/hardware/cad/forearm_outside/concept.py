"""Concept numbers for the 'spools outside' forearm (owner's drawing, 2026-12-19). Light: numbers + a sketch.

Pinwheel of 4 HLS3606M per level (case length across the forearm, width 12 along it), shafts out through the 4 faces,
case top recessed RECESS below the skin so the horn and hub sit in a pocket and both grooves are outside. One column
of 4 spools per face (pitch 25). Each strand: drum -> straight bare run, inclined to the side -> tube stop (bore along
the run) -> tube: one arc (R) to vertical -> straight up beside the upper spools.
"""
import math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "forearm_radial"))
import params as RP  # HLS + spool numbers (read from the current forearm)

CASE_TOP_TO_TAB = 7.5          # tab plane below the case top (approx, HLS drawing)
L, Wd, H = RP.CASE_L, RP.CASE_W, 2 * RP.CASE_HALF   # 23, 12, 27.5
TAB = RP.TAB_OUT                # 4.5
Y0 = 10.0                       # inner end of every case: core 20 x 20 free
RECESS = 9.0                    # case top below the skin: horn (5.8) + hub plate in the pocket, grooves outside
B = Y0 + L + TAB + 0.5          # skin half width: the neighbour's tab end stays inside
CASE_TOP = B - RECESS
Y_S = Y0 + RP.SHAFT_TO_END      # shaft (spool column) on the face, near the case's inner (grommet) end
G = {"A": CASE_TOP + RP.FA.FLEX_GROOVE_Z, "B": CASE_TOP + RP.FA.EXT_GROOVE_Z}
TIP = CASE_TOP + RP.SPOOL_TOP
CAP_OUT = TIP + 2.0 + 1.6       # bearing cap plate outside
COVER = (CAP_OUT + 0.5, CAP_OUT + 0.5 + 1.6)  # face cover over everything
PITCH = 25.0
R = 15.5
OBST = RP.FLANGE_R + RP.TUBE_OD / 2 + 0.5   # upper spool in the groove planes (flanges r 8.5) -> tube centre >= 10
COLS = {2: 10.0, 1: 12.7, 0: 15.4}            # |dy| of each level's column from the spool axis (top level: 5, straight)


def path(dy_col, alpha):
    """Strand/tube centre line in (dy, z) (dy >= 0 = away from the spool axis): tangent at the drum (r 5), straight
    at alpha from vertical, arc R to vertical ending at dy_col."""
    a = math.radians(alpha)
    p0 = np.array([RP.SPOOL_R * math.cos(a), -RP.SPOOL_R * math.sin(a)])  # tangent point (outward side)
    d = np.array([math.sin(a), math.cos(a)])
    shift_arc = R * (1 - math.cos(a))
    s = (dy_col - shift_arc - p0[0]) / math.sin(a) if a > 1e-6 else 0.0
    p1 = p0 + s * d
    c = p1 + R * np.array([-math.cos(a), math.sin(a)])  # arc centre (turning back to vertical)
    t = np.linspace(0, a, 30)
    arc = np.c_[c[0] + R * np.cos(t[::-1] * 0 + (a - t)) , c[1] + R * np.sin(a - t) * 0 + R * np.sin(t)]
    # explicit arc: from angle (pi - ... ) simpler numerically:
    pts = [p0, p1]
    for tt in np.linspace(0, a, 30)[1:]:
        dd = np.array([math.sin(a - tt), math.cos(a - tt)])
        nn = np.array([math.cos(a - tt), -math.sin(a - tt)])
        pts.append(c + R * nn)
    pts = np.array(pts)
    top = pts[-1]
    pts = np.vstack([pts, [top[0], top[1] + 60]])
    return pts, s


def clear(pts):
    """Distance of the path to the upper spool (centre (0, PITCH)) minus OBST: >= 0 is clear."""
    q = np.vstack([np.linspace(pts[i], pts[i + 1], 40) for i in range(len(pts) - 1)])
    return float(np.min(np.hypot(q[:, 0], q[:, 1] - PITCH)) - OBST)


res = {}
for k, dyc in COLS.items():
    best = None
    for al in np.arange(5, 60, 0.5):
        pts, s = path(dyc, al)
        if s < 6.0:      # need >= 6 mm of straight run (stop block + tube grip) before the arc
            continue
        if clear(pts) >= 0:
            best = (al, s, pts)
            break
    res[k] = best
    print(f"level {k}: column |dy| {dyc}: tube turns {best[0]:.1f} deg (run {best[1]:.1f} mm)")

print(f"skin half B {B:.1f} -> body {2*B:.0f} square; case top {CASE_TOP:.1f}; grooves A {G['A']:.1f} B {G['B']:.1f}; "
      f"spool tip {TIP:.1f}; face cover outside {COVER[1]:.1f} -> section {2*COVER[1]:.0f} square")
print(f"spool column on each face at y {Y_S:.1f} (face {-B:.0f}..{B:.0f}); tube columns y "
      f"{[round(Y_S - c, 1) for c in COLS.values()]} and {[round(Y_S + c, 1) for c in COLS.values()]}")
mean_in = np.mean([res[k][0] for k in res] + [0])
print(f"in-ring tube turning: {[round(res[k][0],1) for k in sorted(res)]} + top level 0 -> mean {mean_in:.0f} deg")

# sketch
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 7.5))
# plan view at one level
def rot(p, d):
    c, s_ = round(math.cos(d * math.pi / 2)), round(math.sin(d * math.pi / 2))
    return [(c * x - s_ * y, s_ * x + c * y) for x, y in p]
for d in range(4):
    case = [(CASE_TOP - H, Y0), (CASE_TOP, Y0), (CASE_TOP, Y0 + L), (CASE_TOP - H, Y0 + L)]
    a1.add_patch(plt.Polygon(rot(case, d), fc="#334", alpha=.8))
    tabs = [(CASE_TOP - CASE_TOP_TO_TAB - 0.75, Y0 - TAB), (CASE_TOP - CASE_TOP_TO_TAB + 0.75, Y0 - TAB),
            (CASE_TOP - CASE_TOP_TO_TAB + 0.75, Y0 + L + TAB), (CASE_TOP - CASE_TOP_TO_TAB - 0.75, Y0 + L + TAB)]
    a1.add_patch(plt.Polygon(rot(tabs, d), fc="#99a"))
    sp = [(CASE_TOP + 3.3, Y_S - 9), (B, Y_S - 9), (B, Y_S - 10.5), (TIP, Y_S - 10.5), (TIP, Y_S + 10.5), (B, Y_S + 10.5), (B, Y_S + 9), (CASE_TOP + 3.3, Y_S + 9)]
    a1.add_patch(plt.Polygon(rot(sp, d), fc="#e9963b"))
    capp = [(TIP, Y_S - 8), (CAP_OUT, Y_S - 8), (CAP_OUT, Y_S + 8), (TIP, Y_S + 8)]
    a1.add_patch(plt.Polygon(rot(capp, d), fc="#6a6"))
    for gx in G.values():
        for yy in (Y_S - 5, Y_S + 5):
            (px, py), = rot([(gx, yy)], d); a1.plot(px, py, "r.", ms=4)
a1.add_patch(plt.Rectangle((-B, -B), 2 * B, 2 * B, fc="none", ec="k", lw=1.5))
a1.add_patch(plt.Rectangle((-COVER[1], -COVER[1]), 2 * COVER[1], 2 * COVER[1], fc="none", ec="#0066CC", lw=1.5, ls="--"))
a1.add_patch(plt.Rectangle((-Y0, -Y0), 2 * Y0, 2 * Y0, fc="#ffd", ec="#cc8"))
a1.text(0, 0, "cable\ncore", ha="center", va="center", fontsize=8)
a1.set_aspect("equal"); a1.set_xlim(-62, 62); a1.set_ylim(-62, 62)
a1.set_title(f"plan of one level: body {2*B:.0f} square (black), face covers {2*COVER[1]:.0f} (blue)", fontsize=10)
# face view of the +X face (y across, z up)
for lvl in range(4):
    z0 = lvl * PITCH
    a2.add_patch(plt.Circle((Y_S, z0), RP.CUP_R, fc="#e9963b", ec="k"))
    a2.add_patch(plt.Circle((Y_S, z0), RP.SPOOL_R, fc="none", ec="k", ls=":"))
    a2.plot(Y_S, z0, "k+")
    for sg in (-1, 1):
        if lvl < 3:
            pts = res[lvl][2]
            yy, zz = Y_S + sg * pts[:, 0], z0 + pts[:, 1]
            a2.plot(yy[:2], zz[:2], color="#c00", lw=1)
            a2.plot(yy[1:], zz[1:], color="#0066CC", lw=3, alpha=.6)
            p1 = pts[1]; a2.plot(Y_S + sg * (p1[0] - 2.5 * math.sin(math.radians(res[lvl][0]))), z0 + p1[1] - 2.5 * math.cos(math.radians(res[lvl][0])), "ks", ms=6)
        else:
            a2.plot([Y_S + sg * 5] * 2, [z0, z0 + 10], color="#c00", lw=1)
            a2.plot([Y_S + sg * 5] * 2, [z0 + 10, z0 + 60], color="#0066CC", lw=3, alpha=.6)
            a2.plot(Y_S + sg * 5, z0 + 9, "ks", ms=6)
a2.axvline(-B, color="k"); a2.axvline(B, color="k")
a2.set_aspect("equal"); a2.set_xlim(-B - 2, B + 8); a2.set_ylim(-15, 130)
a2.set_title("one face, cover off: 4 spools in a column, strands (red) to the stops (black),\ntubes (blue) curve once and run straight up past the spools above", fontsize=10)
a2.set_xlabel("across the face (mm)"); a2.set_ylabel("along the forearm (mm, wrist up)")
fig.tight_layout(); fig.savefig(Path(__file__).parent / "concept.png", dpi=100)
