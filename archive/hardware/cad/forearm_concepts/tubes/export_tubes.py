"""Tubes and bare strands for Fusion, world frame -> out/{tubes,strands}_{inner,outer}.step"""
import cadquery as cq
import cad as C
for lay, nm in (("A", "inner"), ("B", "outer")):
    keep = {t["name"] for F in "PN" for t in C.T(F, lay)}
    for k, fn in (("tubes", C.tubes), ("strands", C.bares)):
        s = [C.B.to_world(q) for F in "PN" for n, q in fn(F).items() if n in keep]; assert len(s) == 16 and all(q.isValid() for q in s)
        cq.exporters.export(cq.Workplane(obj=cq.Compound.makeCompound(s)), str(C.OUT / f"{k}_{nm}.step"))
