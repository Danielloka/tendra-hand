"""Thinnest wall round each tapered hole, to the spool cut-outs and to other bare strands' slots."""
import numpy as np, cad as C
from cad import L, P
rows = []
for F in "PN":
    for t in C.T(F):
        s, d = np.array(t["stop"]), C.seat_dir(t); r = lambda k: float(np.interp(k, [0, C.SEAT[2], C.SEAT[2] + C.MOUTH[1]], [C.SEAT[0] / 2, C.SEAT[1] / 2, C.MOUTH[0] / 2])); m = (99, "", 0)
        for k in np.linspace(-1.5, C.SEAT[2] + C.MOUTH[1], 19):
            p = (s + d * k)[1:]; rr = r(k) if k >= 0 else C.HOLE / 2
            for j in range(8): m = min(m, (float(np.hypot(p[0] - L.col_y(j), p[1] - L.SUB_Z[j]) - P.CUP_R - .22 - rr), f"spool {j}", round(float(k), 1)))
            for o in C.T(F):
                if o["layer"] == t["layer"] and o["name"] != t["name"]:
                    a, b = np.array(o["drum"])[1:], np.array(o["stop"])[1:]; q = a + (b - a) * np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1); m = min(m, (float(np.linalg.norm(p - q) - 1.0 - rr), "strand slot " + o["name"], round(float(k), 1)))
        rows.append((round(m[0], 2), F, t["layer"], t["slot"], t["name"], m[1], m[2], [round(float(v), 1) for v in s[1:]]))
for q in sorted(rows)[:14]: print(q)
