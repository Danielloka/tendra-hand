"""Every screw can be driven (owner 2026-12-20): a straight driver (r 2.0, 50 mm, starting on the screw head,
1.6 tall) along each screw's axis must miss everything that is already in place at that assembly step. Servo tab
screws use a PH0 bit (r 1.5) and skip their own servo. Also: screw length M2 x 8 vs the plastic it passes through
(clearance part + pilot depth >= 8).

Assembly order: 1 servos (+ horns) on spine and beams, 2 top plate + bottom cap, 3 side walls, 4 face walls,
5 hubs + tensioners on the horns, 6 comb plate, 7 transition, 8 covers."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

import build as B  # noqa: E402

P, L = B.P, B.L
S, SY = P.SKIN, P.SIDE_Y

# ---- what is in place at each step (local frame)
step_parts = {1: [], 2: [], 3: [], 4: [], 5: [], 6: [], 7: [], 8: []}
def add(step, name, shape):
    step_parts[step].append((name, shape, shape.BoundingBox()))
for n, st in (("spine", 1), ("beam", 1), ("top_plate", 2), ("bottom_cap", 2), ("side", 3), ("face", 4),
              ("comb_plate", 6), ("transition", 7), ("cover", 8)):
    s = B.load_local(n)
    add(st, n + "+", s)
    if n in B.COPIES:
        add(st, n + "-", B.rz(s, 180))
unit = dict(B.spool_unit_s0())
for j in range(len(L.SUB_Z)):
    for d in (0, 1):
        for k, st in (("1_hls3606m", 1), ("2_horn", 1), ("3_hub", 5), ("4_tensioner", 5), ("5_tip_bearing", 8)):
            add(st, f"servo{j}{'+-'[d]}:{k}", B.place_servo(unit[k], j, d))


def present(step):
    return [p for s in range(1, step + 1) for p in step_parts[s]]


# ---- screws: (label, step, head point on the surface, outward axis, driver r, own servo to skip)
screws = []
hx = P.SPINE[0]
for j, z in enumerate(L.SUB_Z):
    for sx in (-1, 1):
        for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
            screws.append((f"tab->spine j{j}", 1, (sx * (hx + 2.0), 0.0, z + zz), (sx, 0, 0), 1.5, f"servo{j}"))
    _, yo = B.tab_holes_y(0)
    sx = 1 if j % 2 == 0 else -1
    for sy in (1, -1):  # the -y beam is the +y beam turned 180
        for zz in (-P.TAB_HOLE_Z, P.TAB_HOLE_Z):
            p = np.array([sx * (P.TAB_X[0] + 2.0), yo, z + zz]) * [sy, sy, 1]
            screws.append((f"tab->beam j{j}", 1, tuple(p), (sx * sy, 0, 0), 1.5, f"servo{j}"))
z1 = L.TOP_PLATE[1]
for x, y in [(x, 0) for x in (-3.5, 3.5)] + [(sy * B.BEAM_END_X[1], sy * sum(P.BEAM_Y) / 2) for sy in (-1, 1)]:
    screws.append(("top_plate->spine/beam", 2, (x, y, z1), (0, 0, 1), 2.0, None))
for x, y in [(x, 0) for x in (-3.5, 3.5)] + [(sy * B.BEAM_END_X[0], sy * sum(P.BEAM_Y) / 2) for sy in (-1, 1)]:
    screws.append(("bottom_cap->spine/beam", 2, (x, y, B.ZB - 4.0 + B.CBORE_DEPTH), (0, 0, -1), 2.0, None))
for sy in (-1, 1):
    for zz in (B.ZB + B.RIM_T / 2, L.TOP_PLATE[0] + P.TOP_PLATE_T / 2):
        for x in (-12.0, 12.0):
            screws.append(("side->plate/rim", 3, (sy * x, sy * SY[1], zz), (0, sy, 0), 2.0, None))
for row in ("top_plate", "bottom_rim", "side_pads"):
    for sx, y, z in B.both_faces(B.face_screws(row)):
        screws.append((f"face->{row}", 4, (sx * S[1], y, z), (sx, 0, 0), 2.0, None))
for x, y in B.POST_TOP_XY:
    screws.append(("comb_plate->post", 6, (x, y, B.ZC), (0, 0, 1), 2.0, None))
for sx in (-1, 1):
    for sy in (-1, 1):
        screws.append(("transition->block", 7, (sx * sum(B.TBLOCK["x"]) / 2, sy * P.HALF_Y, B.TSCREW_Z), (0, sy, 0),
                       2.0, None))
for sx in (-1, 1):
    for sy in (-1, 1):
        for z in B.COVER_SCREW_Z:
            screws.append(("cover->post", 8, (sx * P.HALF_X, sx * sy * B.COVER_SCREW_Y, z), (sx, 0, 0), 2.0, None))
    for y, z in B.pillars():
        screws.append(("cover->pillar", 8, (sx * P.HALF_X, sx * y, z), (sx, 0, 0), 2.0, None))

bad = 0
for label, step, p, d, r, own in screws:
    p, d = np.asarray(p, float), np.asarray(d, float)
    drv = B.cyl(p + 1.7 * d, 50.0 * d, r)
    db = drv.BoundingBox()
    hits = []
    for name, s, bb in present(step):
        if own and name.startswith(own):
            continue
        if bb.xmin > db.xmax or bb.xmax < db.xmin or bb.ymin > db.ymax or bb.ymax < db.ymin or bb.zmin > db.zmax \
                or bb.zmax < db.zmin:
            continue
        v = drv.intersect(s).Volume()
        if v > 0.01:
            hits.append(f"{name} {v:.2f}")
    if hits:
        bad += 1
        print("BLOCKED", label, np.round(p, 1).tolist(), "->", ", ".join(hits))
print(f"{len(screws)} screws, {bad} blocked")
