"""Files for the Fusion copy, v2 (2026-12-20), in out/fusion/:
unit_*.step = one servo + spool unit at S0 in the design frame (sub-level 0's +x servo, z = 0; not turned, no W),
placements.json = its 16 placements (4x4 matrices, mm, design frame -> V1 world: T(W) Rz90 Rz(180 d) Tz(z_j) Rx180^j),
curves.json = tube and strand centre lines (V1 world, mm). The printed parts are out/parts/*.step (V1 world); the
x 2 parts' second copy = 180 deg about the vertical axis through W."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402

import build as B  # noqa: E402
import layout as L  # noqa: E402

out = B.OUT / "fusion"
out.mkdir(exist_ok=True)
for nm, shp in B.spool_unit_s0():
    cq.exporters.export(shp, str(out / f"unit_{nm}.step"))


def rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    return m


def tr(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


RX180 = np.diag([1.0, -1.0, -1.0, 1.0])
place = []
for j in range(L.P.N_SUB):
    for d in range(2):
        m = tr(B.W) @ rz(90) @ rz(180 * d) @ tr([0, 0, L.SUB_Z[j]]) @ (RX180 if j % 2 else np.eye(4))
        place.append({"name": L.slot_name(j, d), "m": m.round(6).tolist()})
json.dump(place, open(out / "placements.json", "w"), indent=0)
strands, tubes = B.tubes_strands_world()
json.dump({"strands": [(s + B.W).tolist() for s in strands], "tubes": [(t + B.W).tolist() for t in tubes]},
          open(out / "curves.json", "w"))  # fmt: skip
# sanity: the S1N tip bearing via the matrix == place_servo
tb = B.spool_unit_s0()[4][1]
c0 = np.array(tb.Center().toTuple() + (1.0,))
for p, (j, d) in zip((place[3],), ((1, 1),)):
    a = (np.array(p["m"]) @ c0)[:3]
    b = np.array(B.to_world(B.place_servo(tb, j, d)).Center().toTuple())
    print(p["name"], a.round(3), b.round(3))
print(len(place), "placements", len(tubes), "tubes")
