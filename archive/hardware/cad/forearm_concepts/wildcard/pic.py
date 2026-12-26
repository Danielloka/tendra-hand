"""VTK pictures -> out/views.png"""
import numpy as np, vtk, cadquery as cq
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
import cad as C, params as P
def act(w, c, tol=.12):
    s = w.val() if len(w.vals()) == 1 else cq.Compound.makeCompound(w.vals()); v, f = s.tessellate(tol, .3); v = np.array([p.toTuple() for p in v]); pd = vtk.vtkPolyData(); p = vtk.vtkPoints(); p.SetData(numpy_to_vtk(v, deep=1)); ca = vtk.vtkCellArray()
    for t in f: ca.InsertNextCell(3, [int(q) for q in t])
    pd.SetPoints(p); pd.SetPolys(ca); n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SplittingOn(); n.SetFeatureAngle(30); m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort()); a = vtk.vtkActor(); a.SetMapper(m)
    q = a.GetProperty(); q.SetColor(*c); q.SetAmbient(.25); q.SetDiffuse(.75); q.SetSpecular(.15); return a
W, G, B, K, ST = (.93, .93, .94), (.3, .31, .34), (0, .4, .8), (.1, .1, .11), (.8, .82, .85)
L = lambda n: cq.importers.importStep(str(C.OUT / "parts" / f"{n if n.startswith('tooth') else 'study_' + n}.step"))
inner = [act(L("deck"), G)]; neck = [act(L("neck"), W)]; cov = [act(L("cover_R"), W), act(L("cover_L"), W)]
for q in C.SV:
    for k, w in C.unit(q).items(): inner.append(act(w, {"hub": B, "tensioner": (.35, .65, .95), "servo": K}.get(k, ST)))
inner += [act(s, ST) for s in C.pin_solids()]; eyes = [act(C.eye(p), (1, .8, .3)) for _, _, p in C.guides()[1]]
for n, w in C.lines():
    for u in w.val().Solids(): inner.append(act(cq.Workplane(obj=u), (.95, .4, .05) if n.endswith("flex") else (.1, .65, .3)))
mods = [act(cq.importers.importStep(str(P.HERE.parents[1] / "wrist" / "out" / f"{m}.step")).translate(tuple(-np.array(P.W))), (.7, .7, .73)) for m in ("module_R", "module_L")]
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(2000, 1000); w.SetMultiSamples(8)
for i, (acts, d) in enumerate(((inner + eyes, (1, 0, .02)), (inner + eyes + mods, (1, -.7, .4)), (inner + neck + mods + cov[1:], (1, -.7, .4)), (inner + neck + mods + cov, (1, -.7, .4)))):
    r = vtk.vtkRenderer(); r.SetViewport(i / 4, 0, (i + 1) / 4, 1); r.SetBackground(1, 1, 1); [r.AddActor(a) for a in acts]; c = r.GetActiveCamera(); c.ParallelProjectionOn(); f = np.array([0, 0, -162.]); c.SetFocalPoint(*f); c.SetPosition(*(f + 500 * np.array(d))); c.SetViewUp(0, 0, 1); c.SetParallelScale(112); r.ResetCameraClippingRange(); w.AddRenderer(r)
w.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(str(C.OUT / "views.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()
