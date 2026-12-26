"""Tube guides and cover pillars for the face (v2, 2026-12-20): positions only (numbers, no CAD), in the design
frame on the +x face (the -x face is the same part turned 180 deg, and its tubes are the same below the fan start).

Owner: "make some more routing to the tendon tube so it stays in place" and "how is it to put the spools on when
there are the tips out over them". A spool comes off straight along its shaft (+x) once the cover is off, so
nothing may sit inside any spool's outline seen along x (the cup, r 10.5, + 0.5): the **spool path rule**. The stop
blocks pass it (>= 0.66 mm); the old cover pillars did not (1.5 mm into the cup), so they move.

- **Exit comb:** a 3 mm plate (since 2026-12-20 one flat `comb_plate` over the whole section, build.py), just above the top stop blocks: one Ø2.2 hole per tube,
  along the tube, so every tube is held at its top end (the stop block holds the bottom end).
- **Clips:** a snap clip (Ø2.1 bore, 1.7 throat open to +x) on the face wall halfway along every tube whose free
  span between its stop block and the comb is longer than CLIP_SPAN.
- **Pillars:** 5 x 5 posts from the face wall to the cover (an M2 x 8 through the cover), where the spool path rule
  and every tube, strand and block leave room.

Run:  uv run --no-project --python 3.12 --with numpy --with scipy python hardware/cad/forearm_outside/guides.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import layout as L  # noqa: E402
import params as P  # noqa: E402

WALL_X = P.SKIN[1]  # 22.6: face wall outside
SPOOL_PATH_R = P.CUP_R + 0.5
TUBE_R = P.TUBE_OD / 2
CLR = 0.4  # guide surface <-> anything it does not hold
COMB_T = 3.0
COMB_Z0 = L.SUB_Z[-1] + L.TOP_BLOCK_Z + 0.5  # just above the top stop blocks
CLIP = {"half_y": 2.0, "h": 4.0, "past_tube": 2.3, "bore": 2.1, "throat": 1.9}  # 2026-12-20: taller + deeper; 2.0 wide is the most that fits between the tubes
CLIP_WINDOW = 0.3  # a clip must sit within +-30 % of its span's middle, or it does nothing
CLIP_SPAN = 40.0
PILLAR_HALF = 2.75
# the 4 cover screws (y, z targets): two low, two between the top plate and the comb plate; nothing in the middle, so
# the spools and tubes stay open. The cover's in-plane load goes into the comb plate and the bottom cap, not here.
PILLAR_TARGETS = ((-37.0, L.BOTTOM + 6.0), (37.5, L.BOTTOM + 6.0), (-20.0, COMB_Z0 - 3.1), (20.0, COMB_Z0 - 3.1))


def face_tubes() -> list[dict]:
    """The 16 tubes of the +x face up to the comb top (local frame, absolute z) + their strands and blocks."""
    out = []
    for j in range(P.N_SUB):
        yc = L.col_y(j)
        for side in ("A", "B"):
            t = L.tube_rel(j, side, COMB_Z0 + COMB_T + 2.0, yc) + [0, 0, L.SUB_Z[j]]
            st = L.face_to_local(L.MOD["strand"], side, yc) + [0, 0, L.SUB_Z[j]]
            bl = L.face_to_local(L.MOD["block"], side, yc) + [0, 0, L.SUB_Z[j]]
            out.append(
                {
                    "j": j,
                    "side": side,
                    "tube": L.dense(t, 0.5),
                    "strand": L.dense(st, 0.5),
                    "block": bl,
                }
            )
    return out


def spool_centres() -> np.ndarray:
    return np.array([[L.col_y(j), z] for j, z in enumerate(L.SUB_Z)])


def rect_dist(pts: np.ndarray, y0, y1, z0, z1) -> np.ndarray:
    """Distance from (y, z) points to a rectangle (0 inside)."""
    dy = np.maximum(np.maximum(y0 - pts[:, 0], pts[:, 0] - y1), 0)
    dz = np.maximum(np.maximum(z0 - pts[:, 1], pts[:, 1] - z1), 0)
    return np.hypot(dy, dz)


def box_dist3(pts: np.ndarray, lo, hi) -> np.ndarray:
    d = np.maximum(np.maximum(np.asarray(lo) - pts, pts - np.asarray(hi)), 0)
    return np.linalg.norm(d, axis=1)


def seg_dist2(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ab = b - a
    t = np.clip(((p - a) @ ab) / (ab @ ab), 0, 1)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


def free_2d(tubes, y0, y1, z0, z1, skip=None) -> float:
    """Smallest clearance of a (y, z) rectangle that spans every x layer (a pillar): spool paths, tubes, strands,
    blocks (all in the face projection)."""
    sp = spool_centres()
    c = [float(rect_dist(sp, y0, y1, z0, z1).min()) - SPOOL_PATH_R]
    for k, t in enumerate(tubes):
        if k == skip:
            continue
        c.append(float(rect_dist(t["tube"][:, 1:], y0, y1, z0, z1).min()) - TUBE_R)
        c.append(float(rect_dist(t["strand"][:, 1:], y0, y1, z0, z1).min()) - 0.3)
        g = np.array([[y, z] for y in np.linspace(y0, y1, 9) for z in np.linspace(z0, z1, 9)])
        c.append(float(seg_dist2(g, t["block"][0, 1:], t["block"][1, 1:]).min()) - P.BLOCK_HALF)
    return min(c)


def clip_box(t: dict, z: float) -> tuple:
    """Clip around tube t at height z: (lo, hi) in local x, y, z and the tube point / direction there."""
    p = t["tube"]
    i = int(np.argmin(np.abs(p[:, 2] - z)))
    i = min(max(i, 1), len(p) - 2)
    c, d = p[i], p[i + 1] - p[i - 1]
    d = d / np.linalg.norm(d)
    lo = (WALL_X - 0.01, c[1] - CLIP["half_y"], c[2] - CLIP["h"] / 2)
    hi = (c[0] + CLIP["past_tube"], c[1] + CLIP["half_y"], c[2] + CLIP["h"] / 2)
    return lo, hi, c, d


def clip_clear(tubes, k, z, others=()) -> float:
    t = tubes[k]
    lo, hi, c, _ = clip_box(t, z)
    sp = spool_centres()
    out = [float(rect_dist(sp, lo[1], hi[1], lo[2], hi[2]).min()) - SPOOL_PATH_R]
    for m, u in enumerate(tubes):
        if m != k:
            out.append(float(box_dist3(u["tube"], lo, hi).min()) - TUBE_R)
            out.append(float(box_dist3(u["strand"], lo, hi).min()) - 0.3)
        g = np.array(
            [[y, zz] for y in np.linspace(lo[1], hi[1], 7) for zz in np.linspace(lo[2], hi[2], 5)]
        )
        out.append(float(seg_dist2(g, u["block"][0, 1:], u["block"][1, 1:]).min()) - P.BLOCK_HALF)
    for o in others:  # other guides (pillars and clips placed already): (lo, hi) boxes
        a = np.array([[lo[0], lo[1], lo[2]], [hi[0], hi[1], hi[2]]])
        gap = np.maximum(np.maximum(np.asarray(o[0]) - a[1], a[0] - np.asarray(o[1])), 0)
        out.append(float(np.linalg.norm(gap)))
    out.append(P.SIDE_Y[0] - max(abs(lo[1]), abs(hi[1])))
    return min(out)


def find_pillars(tubes):
    """Free spots for the 4 cover pillars, nearest to PILLAR_TARGETS."""
    h, picks = PILLAR_HALF, []
    for yt, zt in PILLAR_TARGETS:
        best = None
        for dz in np.arange(-6.0, 6.01, 0.25):
            for dy in np.arange(-8.0, 8.01, 0.25):
                y, z = yt + dy, zt + dz
                if z - h < L.BOTTOM + 0.2 or z + h > COMB_Z0 - 0.3 or abs(y) + h > P.SIDE_Y[0] - 0.5:
                    continue
                s = math.hypot(dy, dz)
                if (best is None or s < best[0]) and free_2d(tubes, y - h, y + h, z - h, z + h) >= CLR:
                    best = (s, y, z)
        assert best, f"no room for a cover pillar near {yt, zt}"
        y, z = best[1:]
        picks.append((float(y), float(z), free_2d(tubes, y - h, y + h, z - h, z + h)))
    return picks, None


def find_clips(tubes, pillar_boxes):
    clips, boxes = [], list(pillar_boxes)
    for k, t in enumerate(tubes):
        blk_top = float(t["block"][:, 2].max()) + P.BLOCK_HALF
        span = COMB_Z0 - blk_top
        if span < CLIP_SPAN:
            continue
        mid = (blk_top + COMB_Z0) / 2
        best = None
        for dz in sorted(np.arange(-CLIP_WINDOW * span, CLIP_WINDOW * span, 0.5), key=abs):
            z = mid + dz
            if clip_clear(tubes, k, z, boxes) >= CLR:
                best = z
                break
        if best is None:
            clips.append(
                {"k": k, "j": t["j"], "side": t["side"], "z": None, "span": round(span, 1)}
            )
            continue
        lo, hi, c, d = clip_box(t, best)
        boxes.append((lo, hi))
        clips.append({"k": k, "j": t["j"], "side": t["side"], "z": round(best, 2), "span": round(span, 1),
                      "lo": lo, "hi": hi, "c": c.tolist(), "d": d.tolist()})  # fmt: skip
    return clips


def comb_holes(tubes):
    """Each tube's centre and direction at the comb's mid-plane."""
    zc = COMB_Z0 + COMB_T / 2
    out = []
    for t in tubes:
        p = t["tube"]
        i = int(np.argmin(np.abs(p[:, 2] - zc)))
        i = min(max(i, 1), len(p) - 2)
        d = p[i + 1] - p[i - 1]
        out.append({"c": p[i].tolist(), "d": (d / np.linalg.norm(d)).tolist()})
    cs = np.array([h["c"] for h in out])
    gap = min(
        np.linalg.norm(cs[a, :2] - cs[b, :2]) for a in range(len(cs)) for b in range(a + 1, len(cs))
    )
    return out, float(gap)


# -----------------------------------------------------------------------------------------------------
# face wall screws (2026-12-20, owner: "screw every face together", countersunk heads): the head sits flush in the
# face wall's outside (x 22.6) and the tubes run 0.25 mm above it, so a screw spot needs a clear line along x:
# no tube, strand, stop block, clip or pillar over it, and solid wall round it (not in a spool pocket)
# -----------------------------------------------------------------------------------------------------
HEAD_R = P.CSK["head_d"] / 2  # pan head
DRIVER_R = 1.6  # screwdriver tip (PH0 / hex 1.3) needs this round the axis


def screw_clear(tubes, y, z, boxes) -> float:
    pt = np.array([[y, z]])
    r = max(HEAD_R, DRIVER_R)
    c = [float(np.hypot(*(spool_centres() - pt).T).min()) - P.POCKET_R - r - 0.5]
    for t in tubes:
        c.append(float(np.hypot(*(t["tube"][:, 1:] - pt).T).min()) - TUBE_R - r)
        c.append(float(np.hypot(*(t["strand"][:, 1:] - pt).T).min()) - 0.3 - r)
        c.append(float(seg_dist2(pt, t["block"][0, 1:], t["block"][1, 1:]).min()) - P.BLOCK_HALF - r)
    for lo, hi in boxes:
        c.append(float(rect_dist(pt, lo[1], hi[1], lo[2], hi[2])[0]) - r)
    c.append(COMB_Z0 - (z + r))
    return min(c)


def find_screws(tubes, boxes) -> dict:
    """Face wall -> top plate (3), bottom rim (3), side-wall pads (2 per side)."""
    out = {}
    rows = {"top_plate": L.TOP_PLATE[0] + 4.0, "bottom_rim": L.BOTTOM + 2.5}  # build.RIM_T / 2
    for name, z0 in rows.items():
        zs = np.arange(z0 - 0.5, z0 + 2.6, 0.25) if name == "top_plate" else [z0]  # its edge is 10 tall
        ys = [(y, z) for z in zs for y in np.arange(-36.0, 36.01, 0.25) if screw_clear(tubes, y, z, boxes) >= 0.3]
        picks = []
        for target in (-34.0, 0.0, 34.0):
            cand = [q for q in ys if all(abs(q[0] - r[0]) >= 9 for r in picks)]
            if cand:
                picks.append(min(cand, key=lambda q: abs(q[0] - target) + 0.5 * abs(q[1] - z0)))
        out[name] = [(float(y), float(z)) for y, z in sorted(picks)]
    pads = []
    yp = 37.0  # driver (r 2) passes beside the side walls' corner posts (y >= 40) (2026-12-20)
    for sy in (-1, 1):
        zs = [z for z in np.arange(L.BOTTOM + 15.0, L.TOP_PLATE[0] - 10.0, 0.25)
              if screw_clear(tubes, sy * yp, z, boxes) >= CLR]  # fmt: skip
        span = L.TOP_PLATE[0] - L.BOTTOM
        mine = []
        for target in (L.BOTTOM + span / 3, L.BOTTOM + 2 * span / 3, L.TOP_PLATE[0] - 11.0):
            cand = [z for z in zs if all(abs(z - q) >= 10 for q in mine)]  # pads (8 tall) never merge
            if cand:
                mine.append(float(min(cand, key=lambda z: abs(z - target))))
        pads += [(sy * yp, z) for z in mine]
    out["side_pads"] = pads
    return out


_CACHE = L.OUT / "guides.json"


def guides(force: bool = False) -> dict:
    key = json.dumps([L.SUB_Z, COMB_Z0, CLIP, CLIP_SPAN, CLIP_WINDOW, PILLAR_HALF, CLR, P.BLOCK_HALF, P.CSK, PILLAR_TARGETS, "g8"])
    if _CACHE.exists() and not force:
        d = json.loads(_CACHE.read_text())
        if d.get("key") == key:
            return d
    tubes = face_tubes()
    picks, _ = find_pillars(tubes)
    h = PILLAR_HALF
    pboxes = [((WALL_X, y - h, z - h), (P.COVER_IN, y + h, z + h)) for y, z, _ in picks]
    clips = find_clips(tubes, pboxes)
    holes, hgap = comb_holes(tubes)
    cboxes = [(c["lo"], c["hi"]) for c in clips if c["z"] is not None]
    screws = find_screws(tubes, pboxes + cboxes)
    d = {"key": key, "comb_z": [COMB_Z0, COMB_Z0 + COMB_T], "comb_holes": holes, "comb_min_centre_gap": hgap,
         "pillars": picks, "clips": clips, "screws": screws}  # fmt: skip
    _CACHE.write_text(json.dumps(d, indent=1, default=float))
    return d


if __name__ == "__main__":
    d = guides(force="--force" in sys.argv)
    print(
        "comb z",
        [round(v, 2) for v in d["comb_z"]],
        "min hole centre gap",
        round(d["comb_min_centre_gap"], 2),
    )
    print("pillars (y, z, clearance):", [[round(v, 2) for v in p] for p in d["pillars"]])
    for c in d["clips"]:
        print("clip", c["j"], c["side"], "span", c["span"], "z", c["z"])
    for k, v in d["screws"].items():
        print("screws", k, [[round(a, 2) for a in p] for p in v])
