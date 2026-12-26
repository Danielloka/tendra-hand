"""Pictures with VTK (correct depth). -> out/views.png: face open, open 3/4, closed 3/4."""
import numpy as np, vtk
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
import cad as C
from cad import B, rz
def act(s, c, tol=.2):
    n = vtk.vtkPolyDataNormals(); n.SetInputData(s.toVtkPolyData(tol, .4, False)); n.SplittingOn(); n.SetFeatureAngle(30)
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort()); m.ScalarVisibilityOff(); a = vtk.vtkActor(); a.SetMapper(m); q = a.GetProperty(); q.SetColor(*c); q.SetAmbient(.25); q.SetDiffuse(.75); q.SetSpecular(.15); return a
W, G, BL, K, ST = (.93, .93, .94), (.27, .28, .31), (.0, .4, .8), (.1, .1, .11), (.8, .82, .85)
OR, YE = (.55, .62, .72), (1., .77, .0)
inner, lidd, outer = [], [], []
def add(n, o, c): s = C.load(n); o.append(act(s, c)); [o.append(act(rz(s, 180), c)) for _ in range(n in ("beam", "side"))]
for n in C.PARTS:
    if n == "tab_block" or not (C.OUT / "parts" / f"{n}.step").exists() and n not in C.SHARED: continue
    add(n, lidd if n == "lid_P" else outer if n in ("cover_P", "transition") else inner, W if n.startswith(("cover", "side", "trans")) else (.35, .6, .85) if n.startswith(("guide", "lid")) else (.75, .8, .87) if n.startswith("lane") else OR)
for nm, s in B.spool_unit_s0():
    if "tip_bearing" in nm: continue
    for j in range(8): inner.append(act(B.place_servo(s, j, 0), BL if "hub" in nm or "tensioner" in nm else YE, .3))
for t in C.T("P"):
    c = (.95, .25, .1) if t["layer"] == "A" else (.1, .65, .3); inner += [act(C.pipe(t, 1.0), c), act(C.cyl(np.array(t["drum"]), np.array(t["stop"]) - np.array(t["drum"]), .35), c)]
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(1800, 1000); w.SetMultiSamples(8)
for i, (acts, d) in enumerate(((inner, (1, 0, .02)), (inner, (1, -.75, .45)), (inner + lidd + outer, (1, -.75, .45)))):
    r = vtk.vtkRenderer(); r.SetViewport(i / 3, 0, (i + 1) / 3, 1); r.SetBackground(1, 1, 1); [r.AddActor(a) for a in acts]
    c = r.GetActiveCamera(); c.ParallelProjectionOn(); f = np.array([0, 0, -165.]); c.SetFocalPoint(*f); c.SetPosition(*(f + 500 * np.array(d))); c.SetViewUp(0, 0, 1); c.SetParallelScale(108); r.ResetCameraClippingRange(); w.AddRenderer(r)
w.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(str(C.OUT / "views.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()
