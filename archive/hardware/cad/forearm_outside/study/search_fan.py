"""Fan assignment search (2026-12-23), fast: coarse router (2 mm levels, warm starts), annealed swaps and flips.
Which joint sits on which spool (+ which of its strands is on the hub).

Run:  python study/search_fan.py SEED SECONDS [DROP]   -> study/fan_<DROP>_<SEED>.json
"""
import json, math, os, sys, time
from pathlib import Path

for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ[v] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
import params as P

seed, secs = int(sys.argv[1]), float(sys.argv[2])
drop = float(sys.argv[3]) if len(sys.argv) > 3 else P.STACK_DROP
P.STACK_DROP = drop
import layout as L

sl = L.slots()
SLOT = {s["name"]: s for s in sl}
z = np.linspace(L.FAN_START, L.FAN_TOP, int(round((L.FAN_TOP - L.FAN_START) / 2.0)) + 1)
rng = np.random.default_rng(seed)
BOX = L.module_boxes()


def quick(assign, c0, iters):
    names, A, B, S, pre = L.ends(sl, assign)
    X, c = L.relax(A, B, S, z, iters, c0, True)
    D = np.linalg.norm(X[:, None] - X[None], axis=-1) + 1e3 * np.eye(len(X))[:, :, None]
    gap = float(D.min())
    d1 = np.diff(X, axis=1) / (z[1] - z[0])
    v = np.concatenate([d1, np.ones((*d1.shape[:2], 1))], -1)
    v /= np.linalg.norm(v, axis=-1, keepdims=True)
    ang = np.degrees(np.arccos(np.clip((v[:, :-1] * v[:, 1:]).sum(-1), -1, 1)))
    turn = ang.sum(1)
    r = float((np.linalg.norm(np.diff(X, axis=1), axis=-1).min() + (z[1] - z[0])) / math.radians(max(ang.max(), 1e-6)))
    p = np.concatenate([X, np.broadcast_to(z[None, :, None], (*X.shape[:2], 1))], -1)
    clr = min(float(L.box_dist(q, b).min()) for q in p for b in BOX) - 1.0
    cost = float(turn.mean()) + 0.15 * float(turn.max())
    cost += 60 * max(0, 2.35 - gap) + 40 * max(0, 0.3 - clr) + 3 * max(0, 20 - r)
    return cost, c, dict(gap=gap, r=r, clr=clr, mean=float(turn.mean()), max=float(turn.max()))


f = Path(__file__).with_name(f"fan_{int(drop)}_{seed}.json")
cur = {k: (v[0], int(v[1])) for k, v in (L.load_assignment(sl) if seed % 2 == 0 else L.heuristic_assignment(sl)).items()}
t0 = time.time()
E, C, M = quick(cur, None, 200)
best = (E, dict(cur), M)
keys, n = list(cur), 0
print("start", round(E, 1), {k: round(v, 2) for k, v in M.items()}, flush=True)
while time.time() - t0 < secs:
    f_t = (time.time() - t0) / secs
    T = 3.0 * (1 - f_t) ** 2 + 0.02
    new = dict(cur)
    c0 = C.copy()
    if rng.random() < 0.3:
        k = keys[rng.integers(16)]
        new[k] = (new[k][0], 1 - new[k][1])
        idx = [keys.index(k)]
    else:
        a, b = (keys[i] for i in rng.choice(16, 2, replace=False))
        new[a], new[b] = new[b], new[a]
        idx = [keys.index(a), keys.index(b)]
    for i in idx:
        c0[2 * i : 2 * i + 2] = 0
    e, c, m = quick(new, c0, 60)
    n += 1
    if e < E or rng.random() < math.exp(-(e - E) / T):
        cur, E, C = new, e, c
        if e < best[0]:
            best = (e, dict(new), m)
            f.write_text(json.dumps({"cost": e, "m": m, "a": {k: list(v) for k, v in new.items()}}, indent=1))
e, c, m = quick(best[1], None, 400)
print(drop, seed, n, "moves; best", round(best[0], 1), "re-solved", round(e, 1), {k: round(v, 2) for k, v in m.items()})
f.write_text(json.dumps({"cost": e, "m": m, "a": {k: list(v) for k, v in best[1].items()}}, indent=1))
