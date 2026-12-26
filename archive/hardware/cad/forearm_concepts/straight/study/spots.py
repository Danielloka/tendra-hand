import json, sys; from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.argv = ["x"]
import numpy as np, cadquery as cq, cad as C
from cad import L, B, P
for m in ("module_R", "module_L"):
    b = cq.importers.importStep(str(Path(C.FO).parent / "wrist" / "out" / f"{m}.step")).val().BoundingBox(); print(m, [round(v, 1) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)], "W", B.W)
for F in "PN":
    T = C.strands(F); seg = [(np.array(t["pts"][i])[1:], np.array(t["pts"][i + 1])[1:]) for t in T for i in (0, 2)]; dw = np.array([t["idler"][1:] for t in T]); rr = np.array([3.6 if t["bearing"] else 1.6 for t in T]); best = []
    for y in np.arange(-13, 13.1, .5):
        for z in np.arange(-233, -128, .5):
            q = np.array([y, z]); d = min(np.hypot(y - L.col_y(j), z - s) - 10.9 for j, s in enumerate(L.SUB_Z))
            for a, b in seg: t = np.clip((q - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1); d = min(d, np.linalg.norm(a + t * (b - a) - q) - .65)
            d = min(d, (np.linalg.norm(dw - q, axis=1) - rr - .3).min()); best.append((round(float(d), 2), float(y), float(z)))
    best.sort(reverse=True); pick = []
    for b in best:
        if all(abs(b[2] - p[2]) > 9 for p in pick): pick.append(b)
        if len(pick) == 6: break
    print(F, "free radius, y, z:", pick, "| B dowels z", sorted(round(float(t["idler"][2]), 0) for t in T if t["layer"] == "B"))
