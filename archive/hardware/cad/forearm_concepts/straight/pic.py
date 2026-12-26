"""Pictures with VTK (correct depth). -> out/views.png: face open, open 3/4, closed 3/4."""
import numpy as np, vtk
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
import cad as C
from cad import B, rz
def act(s, c, tol=.15):
    v, f = s.tessellate(tol, .3); v = np.array([p.toTuple() for p in v]); f = np.array(f)
    pd = vtk.vtkPolyData(); p = vtk.vtkPoints(); p.SetData(numpy_to_vtk(v, deep=1)); ca = vtk.vtkCellArray()
    [ca.InsertNextCell(3, [int(q) for q in t]) for t in f]; pd.SetPoints(p); pd.SetPolys(ca)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SplittingOn(); n.SetFeatureAngle(30)
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort()); a = vtk.vtkActor(); a.SetMapper(m); q = a.GetProperty(); q.SetColor(*c); q.SetAmbient(.25); q.SetDiffuse(.75); q.SetSpecular(.15); return a
W, G, BL, K, ST = (.93, .93, .94), (.27, .28, .31), (.0, .4, .8), (.1, .1, .11), (.8, .82, .85)
inner, outer, br = [], [], []
for n in C.PARTS:
    if n == "tab_block": continue
    s = C.load(n); c = W if n.startswith(("cover", "side", "trans")) else G; o = br if n == "bridge_P" else outer if n in ("cover_P", "transition", "bridge_P") else inner
    o.append(act(s, c))
    if n in ("beam", "side"): o.append(act(rz(s, 180), c))
for nm, s in B.spool_unit_s0():
    if "tip_bearing" in nm: continue
    for j in range(8): inner.append(act(B.place_servo(s, j, 0), BL if "hub" in nm or "tensioner" in nm else K, .3))
inner += [act(s, ST) for s in C.metal("P")]
lay = [t["layer"] for t in C.strands("P") for _ in range(4)]
for t in C.strands("P"):
    p = np.array(t["pts"])
    for a, b in zip(p[:-1], p[1:]):
        if np.linalg.norm(b - a) > .05: inner.append(act(C.cyl(a, b - a, .4), (.95, .4, .05) if t["layer"] == "A" else (.1, .65, .3)))
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(1650, 1000); w.SetMultiSamples(8)
for i, (acts, d) in enumerate(((inner, (1, 0, .02)), (inner + br, (1, -.75, .45)), (inner + br + outer, (1, -.75, .45)))):
    r = vtk.vtkRenderer(); r.SetViewport(i / 3, 0, (i + 1) / 3, 1); r.SetBackground(1, 1, 1); [r.AddActor(a) for a in acts]
    c = r.GetActiveCamera(); c.ParallelProjectionOn(); f = np.array([0, 0, -165.]); c.SetFocalPoint(*f); c.SetPosition(*(f + 500 * np.array(d))); c.SetViewUp(0, 0, 1); c.SetParallelScale(108); r.ResetCameraClippingRange(); w.AddRenderer(r)
w.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(str(C.OUT / "views.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()
