"""Tubes of the +x face (slots d = 0) against the face part, after the sweep fix (2026-12-20)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import build as B  # noqa: E402
import check as C  # noqa: E402
import layout as L  # noqa: E402

face = B.load_local("face")
strands, tubes = B.tubes_strands_world()
names = [f"{s['name']}{k}" for s in L.slots() for k in "AB"]
for i, (n, t) in enumerate(zip(names, tubes)):
    if "P" not in n[:3]:
        continue
    sh = B.rz(B.sweep_tube(t, L.P.TUBE_OD / 2), -90)
    v = C.overlap(sh, face)
    print(n, round(v, 3), "" if v > 0.05 else f"gap {C.gap(sh, face):.2f}", flush=True)
