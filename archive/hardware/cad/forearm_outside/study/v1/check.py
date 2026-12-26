"""Clash check (2026-12-19): servo + spool unit of one slot against the printed parts round it (all slots are
rotations of S0, all levels the same, so level 0 and the top level cover every case). Reads out/parts/*.step.

Run:  uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python \
          hardware/cad/forearm_outside/check.py      -> out/check.json
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build as B  # noqa: E402
import layout as L  # noqa: E402

OUT = HERE / "out"


def imp(n):
    return (
        cq.importers.importStep(str(OUT / "parts" / f"{n}.step")).val().translate(cq.Vector(*-B.W))
    )


def overlap(a, b) -> float:
    ba, bb = a.BoundingBox(), b.BoundingBox()
    if (
        ba.xmax < bb.xmin
        or bb.xmax < ba.xmin
        or ba.ymax < bb.ymin
        or bb.ymax < ba.ymin
        or ba.zmax < bb.zmin
        or bb.zmax < ba.zmin
    ):
        return 0.0
    return float(a.intersect(b).Volume())


def gap(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return float(d.Value())


def main():
    lv, cv, tp = imp("level"), imp("cover"), imp("top_plate")
    levels = {k: lv.translate(cq.Vector(0, 0, z - L.LEVEL_Z[0])) for k, z in enumerate(L.LEVEL_Z)}
    others = {"cover_+X": cv, "cover_+Y": B.rz(cv, 1), "cover_-Y": B.rz(cv, 3), "top_plate": tp}
    su = B.spool_unit_s0()
    res = {}
    for k in (0, L.P.N_LEVELS - 1):
        z = L.LEVEL_Z[k]
        for name, shp in su:
            s = B.tz(shp, z)
            for lk in (k - 1, k, k + 1):
                if lk in levels:
                    v = overlap(s, levels[lk])
                    g = gap(s, levels[lk]) if v < 1e-6 else 0.0
                    res[f"L{k}:{name} vs level{lk}"] = {
                        "overlap_mm3": round(v, 3),
                        "gap": round(g, 2),
                    }
            for on, o in others.items():
                v = overlap(s, o)
                if v > 1e-6 or on == "cover_+X":
                    res[f"L{k}:{name} vs {on}"] = {
                        "overlap_mm3": round(v, 3),
                        "gap": round(gap(s, o), 2) if v < 1e-6 else 0,
                    }
        print(k, "done", flush=True)
    # neighbouring servos (pinwheel) inside one level
    s0 = B.tz(su[0][1], L.LEVEL_Z[0])
    for d in (1, 3):
        res[f"servo vs servo D{d}"] = {"overlap_mm3": round(overlap(s0, B.rz(s0, d)), 3)}
    # parts against each other
    res["level0 vs level1"] = {"overlap_mm3": round(overlap(levels[0], levels[1]), 3)}
    res["level3 vs top_plate"] = {"overlap_mm3": round(overlap(levels[3], tp), 3)}
    for on in ("cover_+X", "cover_+Y"):
        for k in (0, 3):
            res[f"level{k} vs {on}"] = {"overlap_mm3": round(overlap(levels[k], others[on]), 3)}
    res["cover +X vs +Y"] = {"overlap_mm3": round(overlap(cv, B.rz(cv, 1)), 3)}
    bad = {k: v for k, v in res.items() if v["overlap_mm3"] > 1e-3}
    out = {"clashes": bad, "all": res}
    (OUT / "check.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(bad, indent=1))
    gaps = sorted((v["gap"], k) for k, v in res.items() if "gap" in v and v["overlap_mm3"] <= 1e-3)
    print("smallest gaps:", gaps[:8])


if __name__ == "__main__":
    main()
