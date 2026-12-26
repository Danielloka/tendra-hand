"""Sideways turn at the exit rods: a smooth rod along local y only turns a strand in the x-z plane."""
import json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.argv = ["x"]
import slayout as Y
d = json.load(open("layout.json")); cc = Y.comb()
print("comb columns x:", sorted({round(float(v[0]), 1) for v in cc.values()}), "rows y:", sorted({round(float(v[1]), 1) for v in cc.values()}))
for j in Y.JOINTS: print(f"{j:16s} flex {cc[j+'_flex'].round(1)} ext {cc[j+'_ext'].round(1)}")
fs = [dict(s, pts=[np.array(a) for a in s["pts"]]) for s in d["face"]]
E = Y.ends(None, fs); out = []
for j, (s, f) in d["assign"].items():
    for k in range(2):
        src = [x for x in fs if x["j"] == s % 8 and x["side"] == "AB"[k]][0]
        l = src["pts"][3] - src["pts"][2]; sg = 1 if s < 8 else -1
        a = l / np.linalg.norm(l); a = np.array([-sg * a[1], sg * a[0], a[2]])
        b = np.array([*cc[j + ("_flex", "_ext")[k ^ f]], Y.ZC]) - E[s, k]; b /= np.linalg.norm(b)
        dv = b - a  # force direction on the rod per unit tension; wrist x = along the rod
        out.append((abs(dv[0]) / np.linalg.norm(dv), abs(dv[0]) * 88, j, "AB"[k]))
r = np.array([o[0] for o in out]); print("side / total rod force: mean", r.mean().round(2), "max", r.max().round(2), "| over mu 0.15:", int((r > 0.148).sum()), "of 32 | side force at 88 N mean/max", np.mean([o[1] for o in out]).round(1), np.max([o[1] for o in out]).round(1))
