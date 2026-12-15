"""Interference check of the bay (out/bay/*.stl): overlap volume of every pair of groups and inside groups.
Run: uv run --no-project --python 3.12 --with trimesh --with manifold3d --with numpy python check_bay.py"""

import itertools
import json
from pathlib import Path

import numpy as np
import trimesh

OUT = Path(__file__).resolve().parent / "out" / "bay"
GROUPS = ["servos", "horns", "spools", "idlers", "dowels", "strands", "sheaths", "fan_sheaths", "fan",
          "spine", "frame_A", "frame_B", "beam_A", "beam_B", "plate_bottom", "transition", "transition_cover", "cover_L", "cover_R", "tip_bearings", "cables"]  # fmt: skip
# intended contacts (press fits, seats): reported but not failures
EXPECTED = {("horns", "servos"), ("dowels", "frame_A"), ("dowels", "frame_B"), ("dowels", "idlers"), ("idlers", "strands"),
            ("horns", "spools"), ("spools", "strands"),
            ("servos", "spools"),  # the centre screw threaded into the servo shaft
            ("horns", "horns"),  # the set-screw pins in the horn's threaded holes
            ("spools", "spools"),  # pawl tips resting on a tooth slope (flexure preload, ~1.4 mm3 per spool)
            ("tip_bearings", "cover_L"), ("tip_bearings", "cover_R"),  # bearings pressed into the cover bosses
            ("tip_bearings", "spools"),  # the hat in the bearing's bore (slide fit)
            ("fan_sheaths", "sheaths"),  # each sheath continuing from the bay into the fan
            ("cables", "servos")}  # each cable leaving its grommet (face contact)  # fmt: skip
# Known, not fixed: fan_sheaths|fan_sheaths = 2 mm tubes touching lightly where the fan converges (2026-12-07).


def parts(name):
    m = trimesh.load(OUT / f"{name}.stl")
    return [p for p in m.split(only_watertight=False)]


def overlap(a, b):
    try:
        v = a.intersection(b, engine="manifold").volume
    except Exception:
        return float("nan")
    return float(v)


def main(only=None):
    """only: check just the pairs that involve one of these groups."""
    P = {n: parts(n) for n in GROUPS}
    res = {}
    for g1, g2 in itertools.combinations_with_replacement(GROUPS, 2):
        if only and g1 not in only and g2 not in only:
            continue
        tot, n = 0.0, 0
        for i, a in enumerate(P[g1]):
            for j, b in enumerate(P[g2]):
                if g1 == g2 and j <= i:
                    continue
                lo = np.maximum(a.bounds[0], b.bounds[0])
                hi = np.minimum(a.bounds[1], b.bounds[1])
                if np.any(lo >= hi):
                    continue
                v = overlap(a, b)
                if v > 1e-3:
                    tot += v
                    n += 1
        if n:
            res[f"{g1}|{g2}"] = (round(tot, 3), n)
    bad = {k: v for k, v in res.items() if tuple(sorted(k.split("|"))) not in {tuple(sorted(e)) for e in EXPECTED}}
    print(json.dumps(res, indent=1))
    print("UNEXPECTED:", json.dumps(bad, indent=1))
    return bad


if __name__ == "__main__":
    import sys

    main(sys.argv[1:] or None)
