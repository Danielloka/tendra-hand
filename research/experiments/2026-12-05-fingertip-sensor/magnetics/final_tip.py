"""Re-run tip-taxel numbers for the final CAD tip position (imports sim.py)."""
import numpy as np, sim
from sim import *
sim.SURF_TIP = np.array([0, -2.54, 27.38])
sim._cache.clear()
cfg = Cfg(2, 1, 3.5)
S = sensors(cfg)
print("tip T", S[4]["T"], "magnet", S[4]["T"] + 4 * S[4]["n"])
c0 = chip_comps(cfg, sens_field(cfg, CHK))
print("rest comps tip", c0[4], "range%", 100 * sat_ratio(c0)[4], "all", 100 * sat_ratio(c0))
for dd in [0.5, 1.0, 1.8]:
    c = chip_comps(cfg, sens_field(cfg, CHK, disp=[0, 0, 0, 0, dd]))
    ca = chip_comps(cfg, sens_field(cfg, CHK, disp=[dd] * 5))
    print("press", dd, "tip alone |Bn|", abs(c[4][2]), "all", 100 * sat_ratio(ca).max(), "tip%", 100 * sat_ratio(ca)[4])
for ax in ("sx", "sz"):
    r = []
    for p in (0, 0.1, 1.0):
        s = np.zeros(5); s[4] = p
        d = np.zeros(5); d[4] = 0.2
        r.append(chip_comps(cfg, sens_field(cfg, CHK, disp=d, **{ax: s}))[4])
    print(ax, "slope@0", (r[1] - r[0]) / 0.1, "avg", (r[2] - r[0]))
M = xtalk_matrix(cfg, CHK)
print("xtalk\n", np.round(M, 2))
print("tip row to pads", M[4], "pads to tip", M[:, 4])
for nm, s in NAMED.items():
    mags = build(mag_specs(cfg, s), cfg)
    ff = np.linalg.norm(field(mags, farfield_pts(cfg, s, 20, 120)), axis=1).max() * 1000
    e_tip = np.linalg.norm(steel_case(cfg, s, SURF_TIP_ := sim.SURF_TIP, sim._nt), axis=1)
    e_pad = np.linalg.norm(steel_case(cfg, s, [0, -9.0, 0], [0, 1, 0]), axis=1)
    sg1 = signal_1N(cfg, s)
    print(nm, "ff20 %.0f" % ff, "tip plate max %.2f tip %.2f frac %.0f%%" % (e_tip.max(), e_tip[4], 100 * (e_tip / sg1).max()),
          "pad plate max %.2f frac %.0f%% tip sensor %.2f" % (e_pad[:4].max(), 100 * (e_pad[:4] / sg1[:4]).max(), e_pad[4]))
print("tip sign test (tip +/-) with checker pads:")
for t in (1, -1):
    s = CHK.copy(); s[4] = t
    mags = build(mag_specs(cfg, s), cfg)
    ff = np.linalg.norm(field(mags, farfield_pts(cfg, s, 20, 120)), axis=1).max() * 1000
    e_tip = np.linalg.norm(steel_case(cfg, s, sim.SURF_TIP, sim._nt), axis=1)
    e_pad = np.linalg.norm(steel_case(cfg, s, [0, -9.0, 0], [0, 1, 0]), axis=1)
    sg1 = signal_1N(cfg, s)
    rest = np.linalg.norm(sens_field(cfg, s), axis=1)
    pw = max(pinch_stats(cfg, s, s2)[1] for s2 in (s, mirror_x(s)))
    print(t, "ff20 %.0f" % ff, "tip plate %.2f (%.0f%%)" % (e_tip.max(), 100 * (e_tip / sg1).max()), "pad plate %.2f (%.0f%%)" % (e_pad[:4].max(), 100 * (e_pad[:4] / sg1[:4]).max()), "pinch spread %.2f" % pw, "rest max %.1f" % rest.max())
