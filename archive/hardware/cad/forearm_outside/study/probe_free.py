"""Free room on a face (numbers only): the web between a spool's two stop blocks, and spots for cover pillars."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np, layout as L, params as P, guides as G
T = G.face_tubes(); sp = G.spool_centres()
print("comb z", G.COMB_Z0, "wall", G.WALL_X, "cover in", P.COVER_IN, "z range", L.BOTTOM, L.TOP_PLATE)
for h in (2.5, 3.0):
    c = []
    for zc in np.arange(L.BOTTOM + h, G.COMB_Z0 - h + .01, 1.0):
        for y in np.arange(-44.6 + h, 44.6 - h + .01, 1.0):
            v = G.free_2d(T, y - h, y + h, zc - h, zc + h)
            if v >= 0.4: c.append((y, zc, round(v, 2)))
    c = np.array(c); print("half", h, len(c))
    for zz in np.unique(c[:, 1]):
        r = c[c[:, 1] == zz]; print(round(zz, 1), " ".join(f"{y:.0f}" for y in r[:, 0]))
# strand and tube tracks near one spool (j=2), relative to its centre
for t in T[4:6]:
    s = t["strand"][:, 1:] - sp[2]; b = t["block"][:, 1:] - sp[2]
    print(t["side"], "strand", s[0].round(2), s[-1].round(2), "block", b.round(2).tolist())
