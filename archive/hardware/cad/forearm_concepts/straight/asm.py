"""out/assembly.step: printed parts, servos + spools, pins/bearings/rods, strands (named, world frame)."""
import cadquery as cq
import cad as C
from cad import B, P, rz
a = cq.Assembly(name="straight_forearm"); col = lambda *c: cq.Color(*c)
W = cq.Location(cq.Vector(*B.W)) * cq.Location(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90)
a.add(cq.Compound.makeCompound(list(C.blocks().values())), name="tab_blocks_x16", loc=W, color=col(.45, .47, .5))
for n in C.PARTS:
    if n == "tab_block": continue
    s = C.load(n); c = col(.92, .92, .93) if n.startswith(("cover", "side", "trans")) else col(.2, .21, .23)
    a.add(s, name=n, loc=W, color=c)
    if n in ("beam", "side"): a.add(rz(s, 180), name=n + "_2", loc=W, color=c)
for nm, s in B.spool_unit_s0():
    c = col(0, .4, .8) if "hub" in nm or "tensioner" in nm else col(.1, .1, .11)
    a.add(cq.Compound.makeCompound([B.place_servo(s, j, d) for j in range(8) for d in range(2)]), name="x16_" + nm[2:], loc=W, color=c)
for F in "PN":
    a.add(cq.Compound.makeCompound(C.metal(F)), name="pins_bearings_" + F, loc=W, color=col(.75, .76, .78))
    a.add(cq.Compound.makeCompound(C.lines(F)), name="strands_" + F, loc=W, color=col(.9, .35, .05))
a.export(str(C.OUT / "assembly.step")); print("ok")
