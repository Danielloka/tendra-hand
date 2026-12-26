"""out/assembly.step: the Interlock STUDY (known clashes, see README), V1 world frame."""
import warnings; warnings.filterwarnings("ignore")
import cadquery as cq
import cad as C, params as P
a = cq.Assembly(name="interlock_study_has_clashes"); loc = cq.Location(cq.Vector(*[float(v) for v in P.W])); col = {"hub": (0, .4, .8), "tensioner": (.35, .65, .95), "servo": (.1, .1, .11)}
for n in C.PARTS: a.add(cq.importers.importStep(str(C.OUT / "parts" / f"{n if n.startswith('tooth') else 'study_' + n}.step")), name=n, loc=loc, color=cq.Color(*((.3, .31, .34) if n == "deck" else (.93, .93, .94))))
for q in C.SV:
    for k, w in C.unit(q).items(): a.add(w, name=f"{q['name']}_{k}", loc=loc, color=cq.Color(*col.get(k, (.8, .82, .85))))
a.add(cq.Workplane(obj=cq.Compound.makeCompound([w.val() for w in C.pin_solids()])), name="pins", loc=loc)
a.add(cq.Workplane(obj=cq.Compound.makeCompound([C.eye(p).val() for _, _, p in C.guides()[1]])), name="eyelets", loc=loc)
for n, w in C.lines(): a.add(w, name=n, loc=loc, color=cq.Color(*((.95, .4, .05) if n.endswith("flex") else (.1, .65, .3))))
a.export(str(C.OUT / "assembly.step")); print("ok")
