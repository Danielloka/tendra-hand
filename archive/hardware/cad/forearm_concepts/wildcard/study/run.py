"""Long assignment search. python run.py <elbow|44> E p halfy iters seeds -> out/sol_<kind>_<E>_<p>.json"""
import sys, json, time
import params as P, layout as L
kind = sys.argv[1]; E, p, hy, n, ns = map(float, sys.argv[2:7]); P.E, P.HALF_Y = E, hy
if kind == "elbow": P.COLS = P.cols_elbow(p); L.SPLIT = {"R": P.JR10, "L": P.JL6}
else: P.COLS = P.cols44(p, 3 * p + .2, -138., -138.)
t0 = time.time(); out = dict(kind=kind, E=E, p=p, half_y=hy)
for side in "RL":
    best = None
    for seed in range(int(ns)):
        c, r, m = L.search(side, int(n), seed, False); q = L.report(r, c); J = q["flex"] + .5 * q["ext"] + q["max"] / 4 + 100 * q["slack"] + r["nopin"] / 4
        print(side, seed, round(J, 1), q, round(time.time() - t0), flush=True)
        if best is None or J < best[0]: best = (J, c, m)
    out[side] = dict(assign=[(j, int(f)) for j, f in best[1]], mir={k: int(v) for k, v in best[2].items()})
    json.dump(out, open(f"out/sol_{kind}_{E:g}_{p:g}.json", "w"))
