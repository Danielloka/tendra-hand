"""python check.py -> out/checks.json: strand distances (exact, numbers), strength, clashes and pull-out paths (solids)."""
import itertools, json, math, sys, time
import cadquery as cq
import numpy as np
import cad as C
import params as P
F = C.F; t0 = time.time(); R = {}


def segd(a, b, c, d):
    u, v, w = b - a, d - c, a - c; best = 9e9; A, B, C_, D, E = u @ u, u @ v, v @ v, u @ w, v @ w; den = A * C_ - B * B
    s = np.clip((B * E - C_ * D) / den, 0, 1) if den > 1e-12 else 0.
    for _ in range(4): t = np.clip((B * s + E) / C_, 0, 1); s = np.clip((B * t - D) / A, 0, 1)
    return float(np.linalg.norm(w + s * u - t * v))


def pd(p, q): return min(segd(p[i], p[i + 1], q[j], q[j + 1]) for i in range(len(p) - 1) for j in range(len(q) - 1))


ST = C.strands(); pins, eyes = C.guides()
dd = sorted((round(pd(a[2], b[2]) - P.LINE_D, 2), a[0], b[0]) for a, b in itertools.combinations(ST, 2)); R["strand_strand_free_mm"] = dd[:6]
ps = [(n, np.array([[0, c[1], c[2]], [c[0] + np.sign(c[0]) * 1.2, c[1], c[2]]])) for n, _, c, _ in pins]
R["pin_other_strand_free_mm"] = sorted((round(pd(q, s[2]) - P.PIN_R - P.LINE_D / 2, 2), n, s[0]) for n, q in ps for s in ST if s[0] != n)[:12]
R["pin_pin_free_mm"] = sorted((round(pd(a, b) - 3, 2), na, nb) for (na, a), (nb, b) in itertools.combinations(ps, 2))[:12]
R["eye_eye_free_mm"] = sorted((round(float(np.hypot(*(a[2] - b[2])[:2])) - 3, 2), a[0], b[0]) for a, b in itertools.combinations(eyes, 2) if abs(a[2][2] - b[2][2]) < 4)[:12]
R["eye_strand_free_mm"] = sorted((round(min(np.hypot(*(np.array([np.interp(e[2][2], s[2][:, 2], s[2][:, k]) for k in (0, 1)]) - e[2][:2])) for _ in (0,)) - 1.5 - .225, 2), e[0], s[0]) for e in eyes for s in ST if s[0] != e[0] and s[2][0, 2] < e[2][2])[:12]
R["pins"], R["eyelets"] = len(pins), len(eyes)
flex = lambda n: n.endswith("flex"); tot = {n: float(sum(a)) for n, _, p, a in ST}
for n, _, p, a in ST: d = p[-1] - p[-2]; tot[n] += math.degrees(math.acos(d[2] / np.linalg.norm(d)))
f, e = [v for k, v in tot.items() if flex(k)], [v for k, v in tot.items() if not flex(k)]
eff = lambda v, m: [round(float(np.exp(-m * np.radians(v)).mean()), 3), round(float(np.exp(-m * np.radians(max(v)))), 3)]
R["turn_deg"] = {k: dict(mean=round(np.mean(v), 1), max=round(max(v)), eff075_mean_worst=eff(v, .075), eff15_mean_worst=eff(v, .15)) for k, v in dict(flexor=f, extensor=e, all=f + e).items()}
ln = [float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) for _, _, p, _ in ST]; EA = 90e3 * math.pi * .225 ** 2 * .6  # 90 GPa fibre, 60 % fill: guessed
R["strand_length_mm"], R["stretch_at_88N_mm"] = [round(min(ln)), round(max(ln))], round(88 * max(ln) / EA, 2)
w = []
for n, _, c, a in pins:
    N = 2 * 118 * math.sin(math.radians(a / 2)); arm = abs(c[0]) - P.E; L = P.E + 3.2; w.append((round(N * arm / (math.pi * 27 / 32)), round(N / (3 * L) * (1 + 6 * (arm + L / 2) / L), 1), round(N), n))
R["pin_worst_steel_MPa__socket_MPa__load_N"] = sorted(w, key=lambda q: -q[1])[:6]
json.dump(R, open(C.OUT / "checks.json", "w"), indent=1); print(json.dumps(R, indent=1), flush=True)
if "num" in sys.argv: sys.exit()
bb = {}
def hit(a, A, b, B, tol=.05):
    for n, s in ((a, A), (b, B)):
        if n not in bb: q = s.val().BoundingBox(); bb[n] = (q.xmin, q.ymin, q.zmin, q.xmax, q.ymax, q.zmax)
    p, q = bb[a], bb[b]
    if any(p[i] > q[i + 3] - 1e-3 or q[i] > p[i + 3] - 1e-3 for i in range(3)): return 0
    return sum(s.Volume() for s in A.intersect(B).solids().vals())
load = lambda f: cq.importers.importStep(str(f))
pr = {n: load(C.OUT / "parts" / f"{n if n.startswith('tooth') else 'study_' + n}.step") for n in C.PARTS}
mod = {m: load(P.HERE.parents[1] / "wrist" / "out" / f"{m}.step").translate(tuple(-np.array(P.W))) for m in ("module_R", "module_L")}
un = {f"{q['name']}_{k}": w for q in C.SV for k, w in C.unit(q).items()}; ms = {f"pin{i}_{pins[i][0]}": s for i, s in enumerate(C.pin_solids())}
li = {f"line_{n}": s for n, s in C.lines()}
bad, n = [], 0
def run(A, B, skip=lambda a, b: False):
    global n
    for a, x in A.items():
        for b, y in B.items():
            if a == b or skip(a, b): continue
            n += 1; v = hit(a, x, b, y)
            if v > .05: bad.append((round(v, 2), a, b))
prl = list(pr.items())
for i, (a, x) in enumerate(prl): run({a: x}, dict(prl[i + 1:]))
run(pr, un, lambda a, b: "bearing" in b); run(pr, {**mod, **li}, lambda a, b: False); run(ms, un, lambda a, b: "bearing" in b); run(ms, li, lambda a, b: a.split("_", 1)[1] == b[5:]); run(ms, pr, lambda a, b: b == "deck"); run(li, {k: v for k, v in un.items() if "hub" not in k and "tens" not in k and "bearing" not in k}); run(mod, {**un, **li})
sp = {k: v for k, v in un.items() if "hub" in k or "tens" in k}
run(li, sp, lambda a, b: False)
ul = list(un.items())
for i, (a, x) in enumerate(ul): run({a: x}, {k: v for k, v in ul[i + 1:] if k[:3] != a[:3]})
R["pairs"], R["clash_mm3"] = n, sorted(bad, reverse=True); bad = []
fix = {k: v for k, v in {**pr, **ms}.items() if not k.startswith("cover")}
for q in C.SV:  # spool straight off with its cover off; servo straight out the other way
    s = q["s"]; x0 = C.S.z["hub0"] - P.E + .05
    run({f"pull_spool_{q['name']}": C.rod((s * x0, q["y"], q["z"]), (s, 0, 0), 8.55, 40)}, {**fix, **{k: v for k, v in un.items() if k[:3] != q["name"]}})
    run({f"pull_servo_{q['name']}": un[q["name"] + "_servo"].translate((-s * 20, 0, 0))}, {**fix, **{k: v for k, v in un.items() if k[:3] != q["name"]}})
R["service_mm3"] = sorted(bad, reverse=True); R["seconds"] = round(time.time() - t0)
json.dump(R, open(C.OUT / "checks.json", "w"), indent=1); print(json.dumps({k: R[k] for k in ("pairs", "clash_mm3", "service_mm3", "seconds")}, indent=0))
