"""Can Interlock be BUILT? Above the crown only two eyelet plates (z -133 and -98) and the comb may bend a strand; below it
pins in the deck may. Starts from out/route.json, re-anneals with that rule. -> out/plates.json. python plates.py ITER"""
import json, sys, time
import numpy as np
import route as R
import params as P
OFF = 25.0
_s = R.solve
def nodes(p): z = p[1:-1, 2]; return (z > P.Z_CROWN + 1) & (np.abs(z + 98) > 3.)
def solve(ln, cells, sl, wt, bw=None):
    if bw is None:
        bw = []
        for L in ln:
            m1 = max(1, round((P.Z_CROWN - L["z0"]) / R.DZ)); z = np.r_[np.linspace(L["z0"], P.Z_CROWN, m1 + 1), np.linspace(P.Z_CROWN, P.Z_COMB, 14)[1:]][1:-1]
            bw.append(np.where((z > P.Z_CROWN + 1) & (np.abs(z + 98) > 3.), OFF, 1.))
    return _s(ln, cells, sl, wt, bw)
if __name__ == "__main__":
    R.solve = solve; d = json.load(open(P.HERE / "out" / "route.json")); out = {}; t0 = time.time()
    for s in "RL":
        a, m = [tuple(q) for q in d[s]["assign"]], d[s]["mir"]
        v, r = R.evalu(a, m, s); b = min((R.search(s, int(sys.argv[1]), q, (a, m), 25.0) for q in (1, 2, 3)), key=lambda q: q[0]); r = b[1]
        off = [float(t["ang"][nodes(p)].sum()) for p, t in zip(r["paths"], r["turn"])]
        g = sum(len(x) for x in R.guides(r)); n_off = sum(int((t["ang"][nodes(p)] > 1).sum()) for p, t in zip(r["paths"], r["turn"]))
        out[s] = dict(rep=R.report(r, b[2]), strands_with_unbuildable_bend=sum(o > 1 for o in off), unbuildable_bends=n_off, unbuildable_deg=round(sum(off)), guides=g, assign=b[2], mir=b[3], paths=[p.tolist() for p in r["paths"]], kinks=[t["ang"].tolist() for t in r["turn"]])
        print(s, round(time.time() - t0), {k: out[s][k] for k in list(out[s])[:5]}, [round(o) for o in off], flush=True)
    json.dump(out, open(P.HERE / "out" / "plates.json", "w"), default=float)
