"""Bending stress at the root of the tendon stops (2026-12-23), measured on face.step: the face is cut just above the
wall round one spool, the section's real modulus gives the stress when one strand pulls. Linear beam estimate; the
face prints flat, so this is the pull across the layers (PLA ~20-30 MPa, rule of thumb, not measured).

    python study/stop_strength.py FACE.step ..."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cadquery as cq, numpy as np
import build as B
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
P, L = B.P, B.L
for f in sys.argv[1:]:
    w = cq.importers.importStep(f).val().translate(cq.Vector(*-B.W))
    face = B.rz(w, -90)
    dz = face.BoundingBox().zmin - B.ZB  # an older face may sit at another height
    for j in (2, 7):
        yc, z0 = L.col_y(j), L.SUB_Z[j] + dz
        x = P.SKIN[1] + 0.05
        sec = face.intersect(B.box(x, x + 0.02, yc - 16, yc + 16, z0 + 8.2, z0 + 20.5))
        fs = [q for s in sec.Solids() for q in s.Faces() if abs(q.Center().x - x) < 1e-4 and abs(q.normalAt().x) > 0.99]
        for side in "AB":
            yb = yc + P.SIDE[side] * 9.9
            q = min(fs, key=lambda q: 0 if q.BoundingBox().ymin <= yb <= q.BoundingBox().ymax else 9)
            g = GProp_GProps(); BRepGProp.SurfaceProperties_s(q.wrapped, g)
            c = q.Center(); I = g.MatrixOfInertia().Value(2, 2)  # about y through the centroid (thin in x)
            b = q.BoundingBox(); mod = I / max(b.zmax - c.z, c.z - b.zmin)
            arm = P.G[side] - P.SKIN[1]
            print(Path(f).parent.name, f"S{j} {side}: root {q.Area():.0f} mm2, modulus {mod:.0f} mm3, "
                  f"stress {118 * arm / mod:.1f} MPa at stall (118 N), {88 * arm / mod:.1f} at the 75 % cap")
