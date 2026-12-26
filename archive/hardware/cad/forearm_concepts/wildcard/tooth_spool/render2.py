"""VTK close-up of the tooth spool -> out/tooth_spool.png"""
import sys, numpy as np, vtk, cadquery as cq
from pathlib import Path
from vtkmodules.util.numpy_support import numpy_to_vtk
O = Path(__file__).resolve().parents[1] / "out"
def act(w, c, dz=0., flip=False):
    if flip: w = w.rotate((0, 0, 0), (1, 0, 0), 180)
    v, f = w.translate((0, 0, dz)).val().tessellate(.01, .1); v = np.array([p.toTuple() for p in v]); pd = vtk.vtkPolyData(); p = vtk.vtkPoints(); p.SetData(numpy_to_vtk(v, deep=1)); ca = vtk.vtkCellArray()
    for t in f: ca.InsertNextCell(3, [int(q) for q in t])
    pd.SetPoints(p); pd.SetPolys(ca); n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SplittingOn(); n.SetFeatureAngle(20); m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort()); a = vtk.vtkActor(); a.SetMapper(m); q = a.GetProperty(); q.SetColor(*c); q.SetAmbient(.2); q.SetDiffuse(.8); return a
L = lambda p: cq.importers.importStep(str(p)); T = O / "parts"; F = O.parents[2] / "forearm" / "out" / "parts"
h, t, W, B = L(T / "tooth_hub.step"), L(T / "tooth_tensioner.step"), (.93, .93, .94), (.05, .42, .85)
old = [act(L(F / f"{n}.step"), c) for n, c in (("hub", W), ("tensioner", B)) if (F / f"{n}.step").exists()]
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(1800, 520); w.SetMultiSamples(8)
for i, (a, z) in enumerate((([act(h, W)], 12), ([act(t, B, 0, True)], -15), ([act(h, W), act(t, B)], 13), (old, 13))):
    r = vtk.vtkRenderer(); r.SetViewport(i / 4, 0, (i + 1) / 4, 1); r.SetBackground(1, 1, 1); [r.AddActor(q) for q in a]; c = r.GetActiveCamera(); c.ParallelProjectionOn(); f = np.array([0, 0, z]); c.SetFocalPoint(*f); c.SetPosition(*(f + 100 * np.array([.5, -.8, .7 if i < 2 else .3]))); c.SetViewUp(0, 0, 1); c.SetParallelScale(12); r.ResetCameraClippingRange(); w.AddRenderer(r)
w.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(str(O / "tooth_spool.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()
