"""Test bar for the tube grip: 5 funnel holes like the trays', narrow end 1.60 / 1.70 / 1.75 (design) / 1.80 / 1.90 mm (1 to 5 notches). Print lying.
Also tube_fit_test_cut.step: the design hole cut in half with its tube, to look at."""
import cadquery as cq
import cad as C
from cad import HOLE, MOUTH, OUT, SEAT, box, cyl, vec
import numpy as np
def hole(x, z, n, y=1.5):
    C.SEAT = (n, n + SEAT[1] - SEAT[0], SEAT[2]); f = C.funnel(np.array([x, y, z]), np.array([0, 1.0, 0])); C.SEAT = SEAT; return [f, cyl((x, -1, z), (0, y + 1.5, 0), HOLE / 2)]
o = box(0, 32.5, 0, 9, 0, 4.0)
for i, n in enumerate((1.60, 1.70, 1.75, 1.80, 1.90)):
    x = 3.25 + 6.5 * i; o = o.cut(*hole(x, 2.0, n))
    for k in range(i + 1): o = o.cut(box(x - 2.2 + .9 * k, x - 1.8 + .9 * k, 3, 5.5, 3.7, 5))
assert o.isValid() and len(o.Solids()) == 1; cq.exporters.export(cq.Workplane(obj=o), str(OUT / "parts" / "tube_fit_test.stl"), tolerance=.01, angularTolerance=.1)
b = box(-3, 3, 0, 9, 0, 4).cut(*hole(0, 2, SEAT[0])).intersect(box(-3, 3, 0, 9, 0, 2)); t = cyl((0, 3.6, 2), (0, 14, 0), 1.0).cut(cyl((0, 3, 2), (0, 16, 0), .5)); s = cyl((0, -8, 2), (0, 30, 0), .2)
for n, q in (("block", b), ("tube", t), ("tendon", s)): assert q.isValid(); cq.exporters.export(cq.Workplane(obj=q), str(OUT / f"cutaway_{n}.step"))
print("fit test ok", round(o.Volume() / 1000, 2), "cm3")
import vtk; exec(open("pic.py").read().split("W, G, BL")[0].split("import cad as C")[1].split("from cad import B, rz")[1])
r = vtk.vtkRenderer(); r.SetBackground(1, 1, 1); [r.AddActor(act(q, c, .02)) for q, c in ((b, (.62, .52, .92)), (t.translate(cq.Vector(0, 5.5, 0)), (.1, .7, .3)), (s, (.9, .15, .15)))]
b2 = b.translate(cq.Vector(9, 0, 0)); [r.AddActor(act(q.translate(cq.Vector(9, 0, 0)), c, .02)) for q, c in ((b, (.62, .52, .92)), (t, (.1, .7, .3)), (s, (.9, .15, .15)))]
c = r.GetActiveCamera(); c.ParallelProjectionOn(); c.SetFocalPoint(4.5, 7, 2); c.SetPosition(4.5, 1, 60); c.SetViewUp(0, 1, 0); c.SetParallelScale(11); r.ResetCameraClippingRange(); w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(900, 900); w.SetMultiSamples(8); w.AddRenderer(r); w.Render()
g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); k = vtk.vtkPNGWriter(); k.SetFileName(str(OUT / "tapered_hole.png")); k.SetInputConnection(g.GetOutputPort()); k.Write()
