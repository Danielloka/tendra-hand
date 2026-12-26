"""Re-meshes a part's STL from its (valid) STEP until the mesh is closed; the shape is the CAD's own, nothing is patched.
uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy --with trimesh --with networkx python mesh_fix.py NAME ..."""
import sys
import cadquery as cq, trimesh
for n in sys.argv[1:]:
    p = f"out/parts/{n}.stl"; ok = trimesh.load(p).is_watertight
    for tol, ang in () if ok else ((.05, .2), (.03, .2), (.02, .15), (.04, .3), (.015, .1), (.01, .2), (.06, .4), (.008, .1)):
        s = cq.importers.importStep(p[:-3] + "step").val(); s = max(s.Solids(), key=lambda q: q.Volume())
        for k, q in (("plain", s), ("clean", s.clean()), ("fix", s.fix())):
            q = q.copy(); cq.exporters.export(cq.Workplane(obj=q), "study/try_"+n+".stl", tolerance=tol, angularTolerance=ang); m = trimesh.load("study/try_"+n+".stl")
            for dg in (None, 4, 3):
                w = m.copy()
                if dg: w.merge_vertices(digits_vertex=dg); w.update_faces(w.nondegenerate_faces()); w.update_faces(w.unique_faces())
                ok = w.is_watertight and abs(w.volume - s.Volume()) < 15
                if ok: w.export(p); print(n, "re-meshed", tol, ang, k, dg); break
            if ok: break
        if ok: break
    m = trimesh.load(p); print(n, "watertight", m.is_watertight, "pieces", len(m.split(only_watertight=False)), "cm3", round(m.volume / 1000, 2), flush=True)
