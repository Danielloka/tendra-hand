"""Comb plate (2026-12-20): hole walls to the plate edges, tubes vs the plate, the plate vs its neighbours, and the
transition / comb-plate screw pilots in plastic."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

import build as B  # noqa: E402
import guides as GD  # noqa: E402

P = B.P
g = GD.guides()
hx, hy = P.HALF_X, P.HALF_Y
walls = []
for h in g["comb_holes"]:
    x, y = h["c"][:2]
    walls.append(min(hx - x, hy - abs(y), x - B.S[0]) - (GD.CLIP["bore"] + 0.1) / 2)
print("comb hole: smallest wall to a plate edge", round(min(walls), 2))
cp = B.load_local("comb_plate")
tr = B.rz(B.load_local("transition", turn=False).translate(B.cq.Vector(*(-B.W))), -90) if False else None
others = {"side+": B.load_local("side"), "side-": B.rz(B.load_local("side"), 180), "face+": B.load_local("face"),
          "cover+": B.load_local("cover"), "top_plate": B.load_local("top_plate")}
for n, s in others.items():
    v = cp.intersect(s).Volume()
    print(f"comb_plate x {n}: overlap {v:.3f} mm3")
tubes = GD.face_tubes()
worst = 9.0
for t in tubes:
    tube = B.L.dense(np.asarray(t["tube"]), 2.0)
    for a, b in zip(tube[:-1], tube[1:]):
        if max(a[2], b[2]) < B.ZW - 1 or min(a[2], b[2]) > B.ZC + B.TBLOCK["h"] + 1:
            continue
        seg = B.cyl(a, b - a, 1.0)
        v = seg.intersect(cp).Volume()
        worst = min(worst, -v)
        if v > 0.01:
            print("tube into comb plate", t.get("name"), round(v, 3))
print("tubes vs comb plate: worst overlap", round(-worst, 3))

# the walls grew 10 mm (ZT -> ZW): the tubes against the side walls and covers there
for n in ("side+", "side-", "cover+"):
    s, worst = others[n], 0.0
    for t in tubes:
        tube = B.L.dense(np.asarray(t["tube"]), 2.0)
        for a, b in zip(tube[:-1], tube[1:]):
            if max(a[2], b[2]) < B.ZT - 2 or min(a[2], b[2]) > B.ZW + 1:
                continue
            worst = max(worst, B.cyl(a, b - a, 1.0).intersect(s).Volume())
    print(f"tubes vs {n} (z {B.ZT - 2:.0f}..{B.ZW:.0f}): worst overlap {worst:.3f}")


def fill(part, p, d, depth=5.0):
    d = np.asarray(d, float)
    c = B.cyl(np.asarray(p, float) + 0.3 * d, (depth - 0.3) * d, P.CSK["pilot_d"] / 2 + 0.4)
    return c.intersect(part).Volume() / c.Volume()


side = others["side+"]
for x, y in B.POST_TOP_XY:
    part = side if y > 0 else others["side-"]
    print("comb_plate -> post", round(x, 1), round(y, 1), "in plastic", round(fill(part, (x, y, B.ZW), (0, 0, -1)), 2))
for sx in (-1, 1):
    for sy in (-1, 1):
        p = (sx * sum(B.TBLOCK["x"]) / 2, sy * B.TBLOCK["y"][1], B.TSCREW_Z)
        print("transition -> block", p[:2], "in plastic", round(fill(cp, p, (0, -sy, 0), 6.0), 2))
