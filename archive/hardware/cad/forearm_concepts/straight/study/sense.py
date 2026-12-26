import sys; from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.argv=["x"]
import numpy as np, cad as C
from cad import L, P, B, cyl
sl = L.slots()
for s in sl[:4]: print(s["name"], {k: np.round(s[k]["strand"][0], 1).tolist() for k in "AB"})
su = dict((n[2:], s) for n, s in B.spool_unit_s0())
# which strand line fits the real hub / tensioner (anchor side) : overlap of a strand tangent on either side, sub-level 0
for part, g in (("hub", P.G["A"]), ("tensioner", P.G["B"])):
    p = B.place_servo(su[part], 0, 0); b = p.BoundingBox(); print(part, "x", round(b.xmin,1), round(b.xmax,1))
    for side in (1, -1): print("   dy", side, "overlap", round(p.intersect(cyl((g, P.SHAFT_Y + side*5.2, L.SUB_Z[0]), (0, 0, 14), .25)).Volume(), 3))
for t in C.strands("P")[:4]: print(t["name"], "slot", t["slot"], t["layer"], "leaves at y", round(t["pts"][0][1],1), "drum axis y", round(L.col_y(t["slot"]),1))
