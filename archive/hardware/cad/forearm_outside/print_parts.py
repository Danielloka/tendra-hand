"""Export every printed part in its print pose (flat side on the bed, z = 0, centred) for Bambu Studio, and how many
to print (2026-12-20). Run after build.py --parts.

    uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python \\
        hardware/cad/forearm_outside/print_parts.py
"""

import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build as B  # noqa: E402

OUT = B.OUT / "print"
O = cq.Vector(0, 0, 0)
X, Y = cq.Vector(1, 0, 0), cq.Vector(0, 1, 0)

# part: (count, rotations [(axis, deg)] from the local frame, why)
POSES = {
    "spine": (1, [(Y, 90)], "on its side: the tab pilots stand vertical"),
    "beam": (2, [(X, 90)], "on its flat outer face (pads on both sides)"),
    "face": (2, [(Y, -90)], "inner face down: stop blocks, clips and pillars point up"),
    "comb_plate": (1, [], "flat, the 4 transition blocks up"),
    "side": (2, [(X, -90)], "outer face down: posts and pads up"),
    "cover": (2, [(Y, 90)], "outer face down: the bearing bosses point up"),
    "top_plate": (1, [], "plate down, the stands up"),
    "bottom_cap": (1, [], "plate down (the counterbores open on the bed)"),
    "transition": (1, [(X, 180)], "upside down, wrist flange on the bed: the walls lean out < 45 deg, no roof"),
}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    lines = ["| Part | Print | Pose | Size on the bed (mm) |", "|---|---|---|---|"]
    for n, (count, rots, why) in POSES.items():
        s = B.load_local(n)
        for ax, deg in rots:
            s = s.rotate(O, ax, deg)
        bb = s.BoundingBox()
        s = s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(s, str(OUT / f"{n}.step"))
        cq.exporters.export(s, str(OUT / f"{n}.stl"), tolerance=0.02, angularTolerance=0.1)
        bb = s.BoundingBox()
        lines.append(f"| {n} | × {count} | {why} | {bb.xlen:.1f} × {bb.ylen:.1f} × {bb.zlen:.1f} |")
        print(lines[-1], flush=True)
    (OUT / "PRINT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
