"""STEP for the 'covers off' picture: levels, top plate, bottom cap, servos + spools, tubes, strands."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cadquery as cq
import build as B, layout as L
imp = lambda n: cq.importers.importStep(str(B.OUT / "parts" / f"{n}.step")).val().translate(cq.Vector(*-B.W))
lv = imp("level")
sh = [lv.translate(cq.Vector(0, 0, z - L.LEVEL_Z[0])) for z in L.LEVEL_Z] + [imp("top_plate"), imp("bottom_cap")]
su = B.spool_unit_s0()
sh += [B.rz(B.tz(s, z), d) for z in L.LEVEL_Z for d in range(4) for _, s in su]
strands, tubes = B.tubes_strands_world()
sh += [B.sweep_tube(t, 1.0) for t in tubes] + [B.cyl(s[0], s[-1] - s[0], 0.25) for s in strands]
cq.exporters.export(B.to_world(cq.Compound.makeCompound(sh)), str(B.OUT / "view_open.step"))
