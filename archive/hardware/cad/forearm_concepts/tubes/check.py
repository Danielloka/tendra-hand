"""python check.py clash|service [P|N]  -> overlaps in mm3."""
import itertools, sys, time
import numpy as np
import cadquery as cq
import cad as C
from cad import B, L, P, S, V, ZB, ZTP, cyl, rz
t0 = time.time(); mode = sys.argv[1]; faces = sys.argv[2] if len(sys.argv) > 2 else "PN"
pr = {}
for n in C.PARTS:
    s = C.load(n); pr[n] = s
    if n in ("beam", "side"): pr[n + "2"] = rz(s, 180)
del pr["tab_block"]; pr.update({"blk" + k: s for k, s in V.blocks().items()})
unit = {f"{'PN'[d]}{j}_{nm[2:]}": B.place_servo(s, j, d) for j in range(8) for d in range(2) for nm, s in B.spool_unit_s0()}
W = lambda m: rz(cq.importers.importStep(str(V.FO.parent / "wrist" / "out" / f"{m}.step")).val().translate(cq.Vector(*-B.W)), -90)
mod = {m: W(m) for m in ("module_R", "module_L", "forearm_top")}
tb = {f"tube_{F}_{n}": s for F in "PN" for n, s in C.tubes(F).items()}; ba = {f"bare_{F}_{n}": s for F in "PN" for n, s in C.bares(F).items()}
bb = {}
def BB(n, s):
    if n not in bb: b = s.BoundingBox(); bb[n] = (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)
    return bb[n]
bad = []; n = 0
def hit(a, sa, b, sb, tol=.05):
    global n; n += 1; p, q = BB(a, sa), BB(b, sb)
    if any(p[i] > q[i + 3] - 1e-3 or q[i] > p[i + 3] - 1e-3 for i in range(3)): return
    v = sa.intersect(sb).Volume()
    if v > tol: bad.append((round(v, 2), a, b))
def run(A, Bs, tol=.05):
    for a, sa in A.items():
        for b, sb in Bs.items():
            if a != b: hit(a, sa, b, sb, tol)
new = {k: s for k, s in pr.items() if k.startswith(("face", "lane", "tray", "guide", "transition", "cover"))}
if mode == "clash":
    if faces == "P":
        for (a, sa), (b, sb) in itertools.combinations(pr.items(), 2): hit(a, sa, b, sb)
        run(new, unit); run(mod, pr); run(ba, {**pr, **mod})
    else:
        hub = {k: s for k, s in unit.items()}
        run(tb, {k: s for k, s in {**pr, **mod}.items() if k != "forearm_top"}); run(tb, hub)
        for a, sa in ba.items():
            for b, sb in unit.items(): hit(a, sa, b, sb)
            for b, sb in tb.items():
                if b.replace("tube", "bare") != a: hit(a, sa, b, sb)
        for F in "PN":
            for t in C.T(F):
                if np.sign(t["drum"][1] - L.col_y(t["slot"])) != P.SIDE[t["layer"]]: bad.append((999, "WRONG RATCHET SIDE", t["name"]))
else:
    sp = {k: s for k, s in unit.items() if any(q in k for q in ("hub", "tensioner", "tip_bearing"))}; servo = {k: s for k, s in unit.items() if k not in sp}
    inside = {k: s for k, s in {**pr, **tb}.items() if not k.startswith("cover")}
    mv = lambda s, d, x: s.translate(cq.Vector(x * (1 - 2 * d), 0, 0)); grom = B.box(-10.8, -4.75, 25.5, 29.5, -3.0, 3.0)
    for F in faces:
        d = "PN".index(F); tf = {k: s for k, s in tb.items() if k.startswith(f"tube_{F}")}; drv = lambda y, z, x=S[1] + .05, r=2.2: rz(cyl((x, y, z), (60, 0, 0), r), 180 * d)
        run({f"pull{F}{j}": rz(cyl((S[1] + .05, L.col_y(j), L.SUB_Z[j]), (30, 0, 0), 10.7), 180 * d) for j in range(8)}, inside)
        for x, dz in ((.6, 0), (2, 0), (4.65, 0), (4.65, -2), (4.65, -4), (4.65, -6.6), (8, -6.6), (14, -6.6), (30, -6.6)):  # tube plate: this face's spools off, out 4.65, down 6.6 (under the wrist shell's rim), out
            run({f"{h}+{x}{dz}": mv(pr[f"{h}_{F}"], d, x).translate(cq.Vector(0, 0, dz)) for h in ("lane", "tray")}, {k: s for k, s in {**pr, **servo}.items() if k not in (f"lane_{F}", f"tray_{F}", f"cover_{F}")})
        cass = {k: s for k, s in {**pr, **sp}.items() if k in (f"face_{F}", f"cover_{F}", f"lane_{F}", f"tray_{F}") or (k in sp and k[0] == F)}
        rest = {k: s for k, s in {**pr, **servo, **mod}.items() if k not in cass and k not in ("transition", "forearm_top", "guide")}
        for x in (.5, 3, 7, 14, 25, 35): run({f"cassette {k}+{x}": mv(s, d, x) for k, s in cass.items()}, rest)
        for row, q in V.SCREWS.items(): run({f"drv{F}_{row}_{y:.0f}_{z:.0f}": drv(y, z) for y, z in q}, {**inside, **sp})  # wall screws: cover off, all else in place
        run({f"drvlane{F}{y:.0f}": drv(y, z, C.HEAD_X + .05) for y, z in C.LANE_SCREWS + C.EARS}, {**inside, **sp, **ba})
        rs0 = {k: s for k, s in {**pr, **servo, **mod}.items() if k not in cass}
        for j in range(8):
            own = {f"servo{F}{j}": servo[f"{F}{j}_hls3606m"], f"horn{F}{j}": servo[f"{F}{j}_horn"], f"block{F}{j}": pr[f"blk{F}{j}"], f"grommet{F}{j}": B.place_servo(grom, j, d)}; rs = {k: s for k, s in rs0.items() if not k.startswith(f"{F}{j}_") and k != f"blk{F}{j}"}
            for x in (.5, 3, 6, 9, 13, 18, 25, 32): run({f"{k}+{x}": mv(s, d, x) for k, s in own.items()}, rs)
        sc = {f"{r}{y:.0f}_{z:.0f}": cyl((S[1], y, z), (-8, 0, 0), 1.0) for r, q in {**V.SCREWS, "lane": C.LANE_SCREWS, "ear": C.EARS}.items() for y, z in q}; sc.update({f"cover{y:.0f}_{z:.0f}": cyl((P.HALF_X, y, z), (-8, 0, 0), 1.0) for y, z in V.PILLARS}); sc = {k: rz(s, 180 * d) for k, s in sc.items()}
        for (a, sa), (b, sb) in itertools.combinations(sc.items(), 2): hit(a, sa, b, sb, .005)
        run({k: s for k, s in sc.items() if k.startswith(("lane", "ear"))}, servo)
        run({f"traybore{F}{y:.0f}": rz(cyl((C.HEAD_X, y, z), (3, 0, 0), 2.6), 180 * d) for y, z in C.LANE_SCREWS + C.EARS}, {**tb, **ba})  # screw heads' holes keep off the tubes
print(mode, faces, "pairs", n, "bad", len(bad), round(time.time() - t0), "s")
for b in sorted(bad, reverse=True)[:30]: print("  ", b)
