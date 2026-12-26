"""Clash check, version 2 "slim" (2026-12-19): every servo + spool unit of the +x face against every printed part,
then the -x face's servos against the +x face's (the case pairs of each sub-level), and the parts against each
other. Reads out/parts/*.step (design frame after un-turning).

Run:  uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python \
          hardware/cad/forearm_outside/check.py      -> out/check.json
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build as B  # noqa: E402
import layout as L  # noqa: E402

OUT = HERE / "out"
INTENDED = {  # contacts by design: (unit part, printed part)
    ("1_hls3606m", "spine"),  # inner tabs screwed on
    ("1_hls3606m", "beam+"),
    ("1_hls3606m", "beam-"),
    ("5_tip_bearing", "cover+"),  # bearing pressed into its boss
}


def overlap(a, b) -> float:
    ba, bb = a.BoundingBox(), b.BoundingBox()
    if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin
            or ba.zmax < bb.zmin or bb.zmax < ba.zmin):  # fmt: skip
        return 0.0
    return float(a.intersect(b).Volume())


def gap(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return float(d.Value())


def main():
    parts = {}
    for n, _, _ in B.PARTS:
        if n == "transition":
            continue
        s = B.load_local(n)
        if n in B.COPIES:
            parts[n + "+"] = s
            parts[n + "-"] = B.rz(s, 180)
        else:
            parts[n] = s
    su = B.spool_unit_s0()
    res = {}
    for j in range(L.P.N_SUB):
        for name, shp in su:
            s = B.place_servo(shp, j, 0)
            for pn, p in parts.items():
                v = overlap(s, p)
                if (name, pn) in INTENDED and v < 0.5:
                    continue
                g = gap(s, p) if v < 1e-6 else 0.0
                if v > 1e-6 or g < 2.0:
                    res[f"S{j}:{name} vs {pn}"] = {"overlap_mm3": round(v, 3), "gap": round(g, 2)}
        print(j, "done", flush=True)
    for j in range(L.P.N_SUB):  # the two cases of one sub-level, and the next sub-level's
        a = B.place_servo(su[0][1], j, 0)
        for jj, d in ((j, 1), (j + 1, 0), (j + 1, 1)):
            if jj < L.P.N_SUB:
                b = B.place_servo(su[0][1], jj, d)
                res[f"servo S{j}P vs S{jj}{'PN'[d]}"] = {"overlap_mm3": round(overlap(a, b), 3)}
    names = list(parts)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            v = overlap(parts[a], parts[b])
            if v > 1e-3:
                res[f"{a} vs {b}"] = {"overlap_mm3": round(v, 3)}
    bad = {k: v for k, v in res.items() if v["overlap_mm3"] > 1e-3}
    out = {"clashes": bad, "all": res}
    (OUT / "check.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(bad, indent=1))
    gaps = sorted((v["gap"], k) for k, v in res.items() if "gap" in v and v["overlap_mm3"] <= 1e-3)
    print("smallest gaps:", gaps[:10])


if __name__ == "__main__":
    main()
