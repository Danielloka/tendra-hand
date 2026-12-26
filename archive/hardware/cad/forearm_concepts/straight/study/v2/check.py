"""python check.py clash|service  -> volumes (mm3) of everything that overlaps."""
import itertools, sys, time
import numpy as np
import cadquery as cq
import cad as C
from cad import B, L, P, S, ZB, ZJ, ZTP, cyl, rz
t0 = time.time(); mode = sys.argv[1]
pr = {}
for n in C.PARTS:
    s = C.load(n); pr[n] = s
    if n in ("beam", "side"): pr[n + "2"] = rz(s, 180)
su = B.spool_unit_s0(); unit = {}
for j in range(P.N_SUB):
    for d in range(2):
        for nm, s in su: unit[f"{'PN'[d]}{j}_{nm[2:]}"] = B.place_servo(s, j, d)
mod = {m: rz(cq.importers.importStep(str(C.FO.parent / "wrist" / "out" / f"{m}.step")).val().translate(cq.Vector(*-B.W)), -90) for m in ("module_R", "module_L")}
metal = {f"{F}m{i}": s for F in "PN" for i, s in enumerate(C.metal(F))}
bb = {}
def BB(n, s):
    if n not in bb: b = s.BoundingBox(); bb[n] = (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)
    return bb[n]
def hit(a, sa, b, sb, tol=.05):
    p, q = BB(a, sa), BB(b, sb)
    if any(p[i] > q[i + 3] - 1e-3 or q[i] > p[i + 3] - 1e-3 for i in range(3)): return 0.0
    v = sa.intersect(sb).Volume(); return v if v > tol else 0.0
bad = []; n = 0
def run(A, Bs, own=False):
    global n
    for a, sa in A.items():
        for b, sb in Bs.items():
            n += 1; v = hit(a, sa, b, sb)
            if v and not (own and v < .9 and a[0] == b[0]): bad.append((round(v, 2), a, b))  # own: a straight strand line dips 0.05 into its pin
if mode == "clash":
    for (a, sa), (b, sb) in itertools.combinations(pr.items(), 2):
        n += 1; v = hit(a, sa, b, sb)
        if v: bad.append((round(v, 2), a, b))
    run(pr, unit); run(pr, metal)
    un = {k: s for k, s in unit.items() if "tip_bearing" not in k}
    run(metal, un)
    ln = {f"{F}s{i}": s for F in "PN" for i, s in enumerate(C.lines(F))}
    run(ln, pr)
    run({k: s for k, s in ln.items()}, {k: s for k, s in un.items() if "hub" not in k and "tensioner" not in k})
    sp = {k: s for k, s in unit.items() if "hub" in k or "tensioner" in k}
    run(ln, sp); run(ln, metal, own=True); run(mod, {**pr, **metal, **ln, **sp})
    for F in "PN":  # ratchet sense: strand A leaves on +y of its spool, B on -y (the turned copies of the tested spool)
        for t in C.strands(F):
            side = np.sign(t["pts"][0][1] - L.col_y(t["slot"]))
            if side != P.SIDE[t["layer"]]: bad.append((999.0, "WRONG RATCHET SIDE", t["name"]))
else:
    sp = {k: s for k, s in unit.items() if "hub" in k or "tensioner" in k or "tip_bearing" in k}
    servo = {k: s for k, s in unit.items() if k not in sp}
    inside = {k: s for k, s in {**pr, **metal}.items() if not k.startswith("cover")}
    mv = lambda s, d, x: s.translate(cq.Vector(x * (1 - 2 * d), 0, 0))
    for d in range(2):
        F = "PN"[d]; mine = lambda k: k.startswith((F + "m", f"bridge_{F}", f"rod_comb_{F}"))
        for j in range(8):  # a spool comes straight off, bridge on, cover off
            run({f"pull{F}{j}": rz(cyl((S[1] + .05, L.col_y(j), L.SUB_Z[j]), (30, 0, 0), 10.7), 180 * d)}, inside)
        for x in (.6, 3, 8, 16, 30):  # bridge straight off; then rod B, comb, rod A
            run({f"bridge_{F}+{x}": mv(pr[f"bridge_{F}"], d, x)}, {k: s for k, s in {**inside, **sp}.items() if k != f"bridge_{F}"})
            rodm = [k for k in metal if k[0] == F][-2:]
            for k in rodm + [f"rod_comb_{F}"]:
                run({f"{k}+{x}": mv({**metal, **pr}[k], d, x)}, {q: s for q, s in inside.items() if q not in rodm + [f"rod_comb_{F}", f"bridge_{F}"]})
        cass = {k: s for k, s in {**pr, **metal, **sp}.items() if k in (f"face_{F}", f"cover_{F}") or mine(k) or (k in sp and k[0] == F)}
        rest = {k: s for k, s in {**pr, **metal, **servo, **mod}.items() if k not in cass and not k.startswith("transition") and not (k in servo and "horn" in k and False)}
        for x in (.5, 3, 7, 14, 25): run({f"cassette {k}+{x}": mv(s, d, x) for k, s in cass.items()}, rest)
        for row, L_ in C.SCREWS.items():  # wall screws through the closed cover, everything in place
            for y, z in L_: run({f"drv{F}_{row}_{y:.0f}_{z:.0f}": rz(cyl((S[1] + .05, y, z), (60, 0, 0), 2.2), 180 * d)}, {**pr, **metal, **sp})
        for y, z in C.BR_SCREWS: run({f"drvbridge{F}_{y:.0f}": rz(cyl((C.BR_X[1] + .05, y, z), (60, 0, 0), 2.2), 180 * d)}, {**inside, **sp})
    for sx in (-1, 1):
        for x, z in [(sx * sum(B.TBLOCK["x"]) / 2, B.TSCREW_Z)] + [(sx * xs, zz) for zz, xs in B.SIDE_SCREWS]:
            run({f"drvside{x:.0f}_{z:.0f}": cyl((x, 39.5, z), (0, 60, 0), 2.2)}, pr)
print(mode, "pairs", n, "bad", len(bad), round(time.time() - t0), "s")
for b in sorted(bad, reverse=True)[:40]: print("  ", b)
