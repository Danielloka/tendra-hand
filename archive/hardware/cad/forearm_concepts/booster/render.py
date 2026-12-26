"""Shaded pictures with VTK (comes with CadQuery). python render.py unit | rig  -> out/*.png"""

import sys
from pathlib import Path

import cadquery as cq
import vtk

OUT = Path(__file__).parent / "out"
WHITE, GREY, DARK, BLUE = (0.93, 0.94, 0.95), (0.62, 0.65, 0.69), (0.22, 0.24, 0.27), (0.0, 0.4, 0.8)
STEEL, BRASS, RED = (0.75, 0.77, 0.8), (0.82, 0.68, 0.36), (0.9, 0.25, 0.15)


def actor(w, color, op=1.0):
    pts, tri = vtk.vtkPoints(), vtk.vtkCellArray()
    v, t = w.val().tessellate(0.05, 0.2)
    for p in v:
        pts.InsertNextPoint(*p.toTuple())
    for a in t:
        tri.InsertNextCell(3, a)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts), pd.SetPolys(tri)
    n = vtk.vtkPolyDataNormals()
    n.SetInputData(pd), n.SetFeatureAngle(30)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(n.GetOutputPort()), m.ScalarVisibilityOff()
    a = vtk.vtkActor()
    a.SetMapper(m)
    p = a.GetProperty()
    p.SetColor(*color), p.SetOpacity(op), p.SetSpecular(0.25), p.SetSpecularPower(25), p.SetAmbient(0.18)
    return a


def shot(items, name, direction, up=(0, 0, 1), size=(1500, 1000), zoom=1.3):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for it in items:
        ren.AddActor(actor(*it))
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1), win.SetSize(*size), win.SetMultiSamples(8), win.AddRenderer(ren)
    kit = vtk.vtkLightKit()
    kit.AddLightsToRenderer(ren)
    c = ren.GetActiveCamera()
    c.SetFocalPoint(0, 0, 0), c.SetPosition(*direction), c.SetViewUp(*up), c.ParallelProjectionOn()
    ren.ResetCamera(), c.Zoom(zoom)
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win), f.ReadFrontBufferOff()
    w = vtk.vtkPNGWriter()
    w.SetFileName(str(OUT / name)), w.SetInputConnection(f.GetOutputPort()), w.Write()


def fat(pts, plane_pt):
    """Thick strand for the picture only."""
    w = cq.Workplane("XY").polyline(pts).wire().val()
    return cq.Workplane("YZ", origin=(*pts[0], 0)).circle(0.45).sweep(cq.Workplane(obj=w), transition="round")


if __name__ == "__main__":
    if sys.argv[1] == "unit":
        from unit import Unit

        u = Unit("bench")
        P = u.parts()
        s = fat(u.path(36, -24), None)
        col = {"body": WHITE, "sheave": BLUE, "idler": STEEL, "shaft": DARK, "clutch": BRASS, "bearing_a": STEEL,
               "bearing_b": STEEL, "idler_pin": DARK}  # fmt: skip
        items = [(P[k], c) for k, c in col.items()] + [(s, RED)]
        shot(items, "unit_open.png", (0.35, -0.8, 1.6), up=(0, 1, 0), size=(1300, 950))
        lift = P["lid"].translate((0, 0, 24))
        shot(items + [(lift, GREY)], "unit_exploded.png", (1.0, -1.3, 0.9), size=(1100, 1100), zoom=1.2)
    else:
        a = cq.importers.importStep(str(OUT / "rig.step")) if False else None
        import rig

        S, F = rig.static_parts(), rig.finger(12, 14)
        items = []
        for k, w in {**S, **F}.items():
            c = WHITE if k == "base" else GREY if k.startswith("cheek") or k.endswith("_body") else DARK if k.startswith("servo") else \
                STEEL if "pin" in k or "horn" in k or "bearing" in k else BLUE if "sheave" in k or k in ("hub1", "hub2", "tensioner1", "tensioner2") else \
                GREY if "lid" in k else WHITE  # fmt: skip
            items.append((w, c))
        items.append((rig.box(28, 110, -40, 40, rig.FLOOR - 14, rig.FLOOR + 0), (0.8, 0.82, 0.84)))
        items += [(w, RED) for k, w in rig.strands().items() if "finger" not in k]
        shot(items, "rig.png", (1.0, -1.5, 0.9), zoom=1.35)
        shot(items, "rig_side.png", (0, -1, 0.0), size=(1600, 900), zoom=1.5)
