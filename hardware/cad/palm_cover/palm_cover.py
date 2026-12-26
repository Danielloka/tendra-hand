"""Back cover for the palm of the real hand (Fusion "Tendra Hand - full hand"): closes the open back of the palm.

    uv run --with cadquery --with trimesh --with manifold3d python hardware/cad/palm_cover/palm_cover.py

Same coordinates as the hand (mm; z = toward the fingers, -y = palm side, +x = thumb side), so the STEP can be inserted
in the full-hand design without moving it. Writes out/palm_cover.step + .stl (print it standing on its
wrist edge, so the outside needs no support) and checks it against the parts around it, fingers swung sideways too.
"""

from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
MESHES = HERE.parents[1] / "robot_description/v1_export/meshes"
GAP = 0.2  # clearance to the palm
WALL = 2.0

# Outline seen from the back, (x, z). The palm's own outline, stopping at the thumb's housing and before the finger bases.
OUTLINE = [(-72.8, 0.6), (-56.2, -16.6), (1.2, -16.6), (3.4, -8.6), (-4.8, -8.0), (-4.8, 26.6), (2.0, 26.8), (0.6, 36.0),
           (-1.0, 48.6), (-16.0, 48.6), (-19.6, 52.4), (-35.4, 52.4), (-39.0, 49.4), (-54.0, 49.4), (-58.4, 41.8), (-72.8, 41.8)]  # fmt: skip
# The palm's rim from the side, (z, y): what the cover rests on.
RIM = [(-17, 38.5), (1.9, 38.5), (15.6, 28.8), (35.9, 28.8), (35.9, 25.6), (54, 25.6)]
# The outside, a calm line from wrist to knuckles.
OUTSIDE = [(-17, 40.4), (-6, 40.6), (3, 39.9), (12, 35.0), (20, 31.9), (34, 30.6), (54, 27.4)]


def build() -> cq.Workplane:
    outline = cq.Workplane("XZ").polyline(OUTLINE).close().extrude(-80).edges("|Y").fillet(0.9)
    side = cq.Workplane("YZ").workplane(offset=-80).moveTo(40.4, -17).spline([(y, z) for z, y in OUTSIDE[1:]], includeCurrent=True)
    for z, y in reversed(RIM):
        side = side.lineTo(y + GAP, z)
    plate = side.close().extrude(90)
    cover = outline.intersect(plate)
    # Skirts: where the palm's edge is lower than the rim line, the cover reaches down to it.
    skirt = cq.Workplane("XZ").polyline([(-2.0, 26.8), (2.0, 26.8), (0.6, 36.0), (-2.0, 36.0)]).close().extrude(-29.2)
    cover = cover.union(skirt.intersect(cq.Workplane("XY").box(200, 60, 200).translate((0, 26.1 + 30, 0))))
    wall = cq.Workplane("XY").box(WALL, 10.2, 23, centered=False).translate((-4.8 - WALL, 29.6, -8.0))
    under = cq.Workplane("YZ").workplane(offset=-80).moveTo(20, -17)
    for z, y in OUTSIDE:
        under = under.lineTo(y - 0.8, z)
    cover = cover.union(wall.intersect(under.lineTo(20, 54).close().extrude(90)))
    # The little finger's wall runs out in a slope there.
    slope = cq.Workplane("YZ").workplane(offset=-75).polyline([(25, 35), (29.1, 35), (29.1, 36.1), (25.8, 40.1), (25, 40.1)]).close().extrude(4.7)
    cover = cover.cut(slope)
    # Tongue inside the wrist and little-finger walls: locates the cover.
    tongue = cq.Workplane("XY").box(44, 3.6, 1.4, centered=False).translate((-52, 38.7 - 3.4, -11.2))
    tongue = tongue.union(cq.Workplane("XY").box(1.4, 3.2, 16, centered=False).translate((-70.2, 28.9 - 3.0, 18)))
    cover = cover.union(tongue)
    # Name on the flat part, 0.6 deep.
    plane = cq.Plane(origin=(-26, 41.0, -6.6), xDir=(-1, 0, 0), normal=(0, 1, 0))
    return cover.cut(cq.Workplane(plane).text("TENDRA", 9, -1.15, kind="bold"))


def check(stl: Path) -> None:
    import manifold3d as m3
    import numpy as np
    import trimesh

    def solid(path: Path) -> m3.Manifold:
        t = trimesh.load(path)
        return m3.Manifold(m3.Mesh(np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))

    def parts(path: Path) -> list[m3.Manifold]:
        t = trimesh.load(path)
        return [m3.Manifold(m3.Mesh(np.asarray(b.vertices, np.float32), np.asarray(b.faces, np.uint32))) for b in t.split(only_watertight=False)]

    cover = solid(stl)
    print(f"cover: {len(cover.decompose())} piece, {cover.volume() / 1000:.1f} cm3, about {cover.volume() * 1.24e-3:.0f} g in PLA")
    worst = 0.0
    pivots = {"index": -8.508, "middle": -27.508, "ring": -46.508, "little": -65.508}
    zs = {"index": 57.976, "middle": 61.976, "ring": 58.976, "little": 50.976}
    for name in ("palm", "wrist_link", "thumb_base"):
        for body in parts(MESHES / f"{name}.stl"):
            hit = (cover ^ body).volume()
            worst = max(worst, hit)
            if hit > 0.01:
                print(f"  hits {name}: {hit:.2f} mm3 at {(cover ^ body).bounding_box()}")
    for finger, x in pivots.items():
        for link in ("base", "proximal"):
            for body in parts(MESHES / f"{finger}_{link}.stl"):
                for angle in (-20, 0, 20):
                    moved = body.translate((-x, 0, -zs[finger])).rotate((0, angle, 0)).translate((x, 0, zs[finger]))
                    hit = (cover ^ moved).volume()
                    worst = max(worst, hit)
                    if hit > 0.01:
                        print(f"  hits {finger}_{link} at {angle} deg: {hit:.2f} mm3 {(cover ^ moved).bounding_box()}")
    print("fits" if worst <= 0.01 else "DOES NOT FIT")
    if worst > 0.01:
        raise SystemExit(1)


if __name__ == "__main__":
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    part = build()
    cq.exporters.export(part, str(out / "palm_cover.step"))
    cq.exporters.export(part, str(out / "palm_cover.stl"), tolerance=0.05, angularTolerance=0.15)
    check(out / "palm_cover.stl")
