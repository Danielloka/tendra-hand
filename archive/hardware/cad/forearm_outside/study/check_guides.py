"""Guide checks (2026-12-20): (1) every spool unit's removable parts (hub, tensioner) slid out along its shaft
(+x) with the cover off must not hit the face part; (2) the tubes against the face part (comb holes, clips) and
the transition; (3) face vs transition and top plate."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cadquery as cq  # noqa: E402

import numpy as np  # noqa: E402

import build as B  # noqa: E402
import check as C  # noqa: E402
import layout as L  # noqa: E402

face = B.load_local("face")
tr = B.load_local("transition")
tp = B.load_local("top_plate")
su = dict(B.spool_unit_s0())
res = {}
worst = 99.0
for j in range(L.P.N_SUB):
    for n in ("3_hub", "4_tensioner"):
        s0 = B.place_servo(su[n], j, 0)
        for dx in range(0, 26, 2):
            s = s0.translate(cq.Vector(dx, 0, 0))
            v = C.overlap(s, face)
            if v > 1e-3:
                res[f"S{j} {n} slid +{dx}"] = round(v, 3)
        worst = min(worst, C.gap(s0, face))
print("spool slide-out clashes:", res or "none", "| smallest gap in place", round(worst, 2), flush=True)
strands, tubes = B.tubes_strands_world()
tv = []
def tube_cyls(t):
    """The tube as short cylinders in the local frame (2026-12-20: swept tubes gave bad solids in booleans)."""
    p = np.asarray(t, float)
    p = L.dense(np.c_[p[:, 1], -p[:, 0], p[:, 2]], 1.0)
    return [B.cyl(a, b - a, L.P.TUBE_OD / 2) for a, b in zip(p[:-1], p[1:]) if np.linalg.norm(b - a) > 1e-6]


for i, t in enumerate(tubes):
    cs = tube_cyls(t)
    a = sum(c.intersect(face).Volume() for c in cs)
    b = sum(c.intersect(tr).Volume() for c in cs)
    if a > 0.05 or b > 0.05:
        tv.append((i, round(a, 2), round(b, 2)))
print("tubes into face / transition (>0.05 mm3):", tv or "none", flush=True)
print("face vs transition", round(C.overlap(face, tr), 3), "face vs top plate", round(C.overlap(face, tp), 3),
      "face- vs transition", round(C.overlap(B.rz(face, 180), tr), 3))
