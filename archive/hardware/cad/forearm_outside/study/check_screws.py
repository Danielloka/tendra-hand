"""Every countersunk screw's pilot must sit in solid material of its mating part (2026-12-20): the share of each
pilot cylinder that lies inside the part (1.0 = fully in plastic)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402

import build as B  # noqa: E402

parts = {n: B.load_local(n) for n in ("side", "top_plate", "bottom_cap", "face", "transition")}
P = B.P


def fill(part, p, d, depth=5.0):
    d = np.asarray(d, float)
    c = B.cyl(np.asarray(p, float) + 0.3 * d, (depth - 0.3) * d, P.CSK["pilot_d"] / 2 + 0.4)
    return c.intersect(part).Volume() / c.Volume()


res = []
S = P.SKIN
for sx, y, z in B.both_faces(B.face_screws("top_plate")):
    res.append(("face->top_plate", y, z, fill(parts["top_plate"], (sx * S[0], y, z), (-sx, 0, 0))))
for sx, y, z in B.both_faces(B.face_screws("bottom_rim")):
    res.append(("face->rim", y, z, fill(parts["bottom_cap"], (sx * S[0], y, z), (-sx, 0, 0))))
side_m = B.rz(parts["side"], 180)
for sx, y, z in B.both_faces(B.face_screws("side_pads")):
    part = parts["side"] if y > 0 else side_m
    res.append(("face->side pad", y, z, fill(part, (sx * S[0], y, z), (-sx, 0, 0))))
for sy in (-1, 1):
    for z in B.COVER_SCREW_Z:
        part = parts["side"] if sy > 0 else side_m
        res.append(("cover->post", sy, z, fill(part, (P.COVER_IN, sy * B.COVER_SCREW_Y, z), (-1, 0, 0))))
for x, y in B.POST_TOP_XY:
    part = parts["side"] if y > 0 else side_m
    res.append(("transition->post", x, y, fill(part, (x, y, B.ZT), (0, 0, -1))))
for n, a, b, f in res:
    print(f"{n:18s} {a:8.2f} {b:9.2f}  in plastic {f:.2f}")
print("worst", round(min(r[3] for r in res), 2))
