"""Identical module per spool (owner 2026-12-19): stop block right above its own spool, every tube starts there.
One face, spool frame (dy across, z up, spool centre (0, 0)); levels at z = 25k. Each strand leaves the drum at
alpha from vertical (outward), runs bare into the stop bore (same line), tube arcs (R) from alpha to beta, then
runs straight at beta (outward) past the modules above; all tubes parallel, at the top they turn beta -> vertical.
Same path for every module = same friction for every tendon."""
import math
import numpy as np

PITCH, R, RD = 25.0, 15.0, 5.0
SPOOL_OBST = 8.5 + 1.0 + 0.6      # flange r 8.5 (groove planes) + tube r 1 + gap
BLOCK_W = 4.6                      # stop block width across the bore
TUBE_GAP = 2.7                     # tube centre spacing (as v2)
STOP_LEN, TUBE_IN = 1.5, 6.0       # stop shoulder -> tube end, tube grip length


def module(alpha, beta, s0, L=150):
    a, b = math.radians(alpha), math.radians(beta)
    p0 = np.array([RD * math.cos(a), -RD * math.sin(a)])
    d = np.array([math.sin(a), math.cos(a)])
    stop0 = p0 + s0 * d                    # strand enters the stop block
    t0 = stop0 + STOP_LEN * d              # tube end
    t1 = t0 + TUBE_IN * d                  # tube leaves the block
    n = np.array([-math.cos(a), math.sin(a)])   # arc centre side (bending back toward vertical)
    c = t1 + R * n
    arc = [c - R * np.array([-math.cos(a - th), math.sin(a - th)]) for th in np.linspace(0, a - b, 25)]
    e = arc[-1]
    db = np.array([math.sin(b), math.cos(b)])
    tube = np.vstack([[t0], arc, [e + L * db]])
    strand = np.array([p0, t0])
    block = (stop0, t1)
    return strand, tube, block


def seg_pts(p, n=60):
    return np.vstack([np.linspace(p[i], p[i + 1], n) for i in range(len(p) - 1)])


def checks(alpha, beta, s0):
    strand, tube, block = module(alpha, beta, s0)
    T = seg_pts(tube)
    T = T[T[:, 1] < 4 * PITCH]
    up = np.array([0, PITCH])
    r = {}
    r["block_to_own_flange"] = float(np.min(np.hypot(*seg_pts(np.array(block)).T)) - 8.5 - BLOCK_W / 2)
    r["tube_to_upper_spool"] = float(np.min(np.hypot(T[:, 0], T[:, 1] - PITCH)) - SPOOL_OBST)
    # lower module's tube vs this module's (shifted up one pitch) strand, block, tube
    S2 = seg_pts(strand + up); B2 = seg_pts(np.array(block) + up); T2 = seg_pts(tube + up)
    def dmin(A, Bp):
        return float(np.min(np.linalg.norm(A[:, None, :] - Bp[None, :, :], axis=2)))
    Ts = T[::3]
    r["tube_to_upper_strand"] = dmin(Ts, S2) - 1.0 - 0.2
    r["tube_to_upper_block"] = dmin(Ts, B2) - 1.0 - BLOCK_W / 2
    r["tube_to_upper_tube"] = dmin(Ts, T2[::3]) - 2.0
    r["turn_deg"] = alpha
    return r, (strand, tube, block)


best = None
for alpha in np.arange(10, 70, 1.0):
    for beta in np.arange(3, 25, 0.5):
        if beta >= alpha:
            continue
        for s0 in np.arange(2, 12, 0.5):
            r, g = checks(alpha, beta, s0)
            if (r["block_to_own_flange"] >= 0.5 and r["tube_to_upper_spool"] >= 0 and r["tube_to_upper_strand"] >= 0.3
                    and r["tube_to_upper_block"] >= 0.5 and r["tube_to_upper_tube"] >= 0.6):
                key = (alpha, beta)
                if best is None or key < best[0]:
                    best = (key, s0, r, g)
                break
    if best:
        break
(alpha, beta), s0, r, (strand, tube, block) = best
print(f"alpha {alpha} beta {beta} s0 {s0}: " + ", ".join(f"{k} {v:.2f}" for k, v in r.items()))
print(f"stop block centre above spool: dy {np.mean(block,0)[0]:.1f} z {np.mean(block,0)[1]:.1f}; "
      f"tube turning per tendon {alpha - beta:.0f} + {beta:.0f} at the top = {alpha:.0f} deg")
lat = [ (tube[-1][0] - tube[-1][1]*0) ]
# lateral position of each level's tube at the top of the stack (z = 3*PITCH + 15)
ztop = 3 * PITCH + 15
for k in range(4):
    T = seg_pts(tube + [0, PITCH * k]); i = np.argmin(abs(T[:, 1] - ztop)); print(f"level {k}: tube at dy {T[i,0]:.1f} at the stack top")

import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
fig, (ax, az) = plt.subplots(1, 2, figsize=(14, 8.5), gridspec_kw={"width_ratios": [1.15, 1]})
YS, B = 15.7, 38.0
for k in range(4):
    z = PITCH * k
    for sg, col in ((1, "#0066CC"), (-1, "#7a3db8")):
        ax.add_patch(Circle((YS, z), 10.5, fc="#f3d2ad", ec="#aaa", ls="--", zorder=0)); ax.add_patch(Circle((YS, z), 8.5, fc="#e9963b", ec="k", zorder=1))
        ax.add_patch(Circle((YS, z), 5, fc="none", ec="k", ls=":", zorder=2))
        st = strand.copy(); st[:, 0] *= sg
        tb = tube.copy(); tb[:, 0] *= sg
        ax.plot(YS + st[:, 0], z + st[:, 1], color="#c00", lw=1.2, zorder=3)
        tbz = seg_pts(tb + [0, z], 40); keep = tbz[:, 1] < 3 * PITCH + 18
        ax.plot(YS + tbz[keep, 0], tbz[keep, 1], color=col, lw=3.2, alpha=.65, zorder=2)
        b0, b1 = np.array(block)
        dvec = (b1 - b0) / np.linalg.norm(b1 - b0); nv = np.array([dvec[1], -dvec[0]]) * BLOCK_W / 2
        poly = np.array([b0 + nv, b1 + nv, b1 - nv, b0 - nv]); poly[:, 0] *= sg
        ax.add_patch(Polygon(poly + [YS, z], fc="#333", zorder=4))
    ax.text(YS + 22 if k else YS + 14, z - 3, f"module {k + 1}", fontsize=8)
ax.axhline(3 * PITCH + 18, color="#999", ls="--", lw=.8); ax.text(-40, 3 * PITCH + 20, "tubes turn to straight here, then go to the wrist", fontsize=8, color="#555")
ax.axvline(-B, color="k"); ax.axvline(B, color="k")
ax.set_aspect("equal"); ax.set_xlim(-42, 62); ax.set_ylim(-15, 110)
ax.set_title("one face, cover off: 4 identical modules\n(spool + stop block right above it + tube start)", fontsize=10)
ax.set_xlabel("across the face (mm)"); ax.set_ylabel("along the forearm (mm, wrist up)")
# zoom of one module
az.add_patch(Circle((0, 0), 10.5, fc="#f3d2ad", ec="#aaa", ls="--")); az.add_patch(Circle((0, 0), 8.5, fc="#e9963b", ec="k")); az.add_patch(Circle((0, 0), 5, fc="#f6c48e", ec="k", ls=":"))
az.plot(0, 0, "k+")
for sg in (1, -1):
    st = strand.copy(); st[:, 0] *= sg; tb = tube.copy(); tb[:, 0] *= sg
    az.plot(st[:, 0], st[:, 1], color="#c00", lw=1.5)
    tb = seg_pts(tb, 40); tb = tb[tb[:, 1] < 42]; az.plot(tb[:, 0], tb[:, 1], color="#0066CC", lw=6, alpha=.5)
    b0, b1 = np.array(block); dvec = (b1 - b0) / np.linalg.norm(b1 - b0); nv = np.array([dvec[1], -dvec[0]]) * BLOCK_W / 2
    poly = np.array([b0 + nv, b1 + nv, b1 - nv, b0 - nv]); poly[:, 0] *= sg; az.add_patch(Polygon(poly, fc="#333", alpha=.85))
bm = np.mean(block, 0)
az.annotate("stop block: tube 2.1 bore,\nstrand 1.1 hole (1.5 shoulder)", (bm[0], bm[1]), (bm[0] + 6, bm[1] - 14), fontsize=8, arrowprops=dict(arrowstyle="->"))
az.annotate("bare strand: knot\nand thread here", tuple(strand.mean(0)), (13, -8), fontsize=8, arrowprops=dict(arrowstyle="->"))
az.annotate(f"tube bends {alpha - beta:.0f}° (R {R:.0f})", (tube[10][0], tube[10][1]), (tube[10][0] + 5, tube[10][1] + 6), fontsize=8, arrowprops=dict(arrowstyle="->"))
az.text(-14, -14, "spool (ratchet hub + tensioner);\nbearing cap + face cover go on top", fontsize=8)
az.set_aspect("equal"); az.set_xlim(-20, 32); az.set_ylim(-16, 42); az.set_title("one module, close up", fontsize=10)
fig.tight_layout(); fig.savefig("module.png", dpi=100)
