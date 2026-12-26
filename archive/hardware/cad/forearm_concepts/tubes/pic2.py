"""The trays, the wall's edge and the guide -> out/turns.png"""
import numpy as np, vtk
import cad as C
exec(open("pic.py").read().split("W, G, BL")[0].split("import cad as C")[1])
COL = {"lane": (.6, .5, .9), "tray": (.3, .75, .8), "face": (.62, .68, .76), "guide": (1., .6, .1)}
def scene(names, lays, d, f, sc, vp):
    r = vtk.vtkRenderer(); r.SetViewport(*vp); r.SetBackground(1, 1, 1)
    for n in names: r.AddActor(act(C.load(n), COL[n.split("_")[0]], .1))
    T = C.tubes("P") if lays else {}
    for t in C.T("P"):
        if t["layer"] in lays: r.AddActor(act(T[t["name"]], (.95, .25, .1) if t["layer"] == "A" else (.1, .65, .3), .1))
    c = r.GetActiveCamera(); c.ParallelProjectionOn(); c.SetFocalPoint(*f); c.SetPosition(*(np.array(f) + 400 * np.array(d))); c.SetViewUp(0, 0, 1); c.SetParallelScale(sc); r.ResetCameraClippingRange(); w.AddRenderer(r)
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(1800, 1000); w.SetMultiSamples(8)
scene(["lane_P", "tray_P", "face_P", "guide"], "AB", (1, -.8, .35), (18, 0, -140), 78, (0, 0, .34, 1))
scene(["lane_P"], "B", (1, -.3, .3), (26, 0, -155), 56, (.34, 0, .56, 1)); scene(["tray_P"], "A", (-1, -.3, .3), (26, 0, -155), 56, (.56, 0, .78, 1))
scene(["face_P"], "", (1, -.5, .6), (20, 0, -122), 25, (.78, .5, 1, 1)); scene(["lane_P", "tray_P"], "", (.1, -1, .1), (27, 0, -158), 52, (.78, 0, 1, .5))
w.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(str(C.OUT / "turns.png")); o.SetInputConnection(g.GetOutputPort()); o.Write()
