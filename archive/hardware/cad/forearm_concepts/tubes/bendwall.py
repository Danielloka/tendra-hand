"""Does every sideways bend still have a wall to press on? Thickness of plastic (mm) on the inner side of the in-plane turn, along the turn.  python bendwall.py [parts folder]"""
import sys
import numpy as np, cad as C
from cad import B, cq, rz
from paths import arc
from OCP.BRepClass3d import BRepClass3d_SolidClassifier as K
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN
for F in "PN":
    k = {}
    for lay, n in (("A", "tray"), ("B", "lane")):
        s = rz(cq.importers.importStep(f"{sys.argv[1]}/{n}_{F}.step").val().translate(cq.Vector(*-B.W)), -90) if len(sys.argv) > 1 else C.load(f"{n}_{F}"); k[lay] = K(rz(s, 0 if F == "P" else 180).wrapped)
    for t in C.T(F):
        a, m, b = (np.array(q) for q in t["arcs"][0]); th = t["angles"][0]
        if th < 5: continue
        q = np.array(arc(a, m, b, t["R"], 9)); mid = (a + b) / 2; n = mid - m; o = m + n / np.linalg.norm(n) * t["R"]; row = []
        for p in q:
            u = (o - p) / np.linalg.norm(o - p); w = 0
            for d in np.arange(1.35, 4.4, .15):
                c = k[t["layer"]]; c.Perform(gp_Pnt(*map(float, p + u * d)), 1e-4)
                if c.State() != TopAbs_IN: break
                w += .15
            row.append(round(w, 1))
        print(F, t["layer"], t["slot"], f"{th:3.0f} deg", row)
