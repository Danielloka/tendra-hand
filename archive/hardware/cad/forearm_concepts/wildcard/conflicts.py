"""How many of Interlock's guides have no room? (numbers only) -> added to out/checks.json"""
import json, itertools, sys
import numpy as np
import cad as C, params as P
sys.argv = ["check.py", "num"]
def seg(a, b, c, d):
    t = np.linspace(0, 1, 41); p = a + (b - a) * t[:, None]; q = c + (d - c) * t[:, None]; return float(np.linalg.norm(p[:, None] - q[None], axis=2).min())
def pd(p, q): return min(seg(p[i], p[i + 1], q[j], q[j + 1]) for i in range(len(p) - 1) for j in range(len(q) - 1))
S_ = C.strands(); pins, eyes = C.guides()
pr = [(n, s, np.array([[0, c[1], c[2]], [c[0] + np.sign(c[0]) * 1.2, c[1], c[2]]]), a) for n, s, c, a in pins]
bp = [i for i, (n, s, q, a) in enumerate(pr) if any(o[0] != n and o[1] == s and pd(q, o[2]) < P.PIN_R + .225 for o in S_)]
be = [i for i, (n, s, e) in enumerate(eyes) if any(o[0] != n and o[2][0, 2] < e[2] and np.hypot(*[np.interp(e[2], o[2][:, 2], o[2][:, k]) - e[k] for k in (0, 1)]) < 1.5 + .225 for o in S_)]
ee = set()
for i, j in itertools.combinations(range(len(eyes)), 2):
    if abs(eyes[i][2][2] - eyes[j][2][2]) < 3 and np.hypot(*(eyes[i][2] - eyes[j][2])[:2]) < 3: ee |= {i, j}
r = dict(pins=len(pins), pins_through_another_strand=len(bp), of_these_on_the_outer_plane=sum(bool(abs(pr[i][2][1][0]) > 10) for i in bp), eyelets=len(eyes), eyelets_on_another_strand=len(be), eyelets_overlapping_an_eyelet=len(ee), strands_with_a_conflict=len({pr[i][0] for i in bp} | {eyes[i][0] for i in be} | {eyes[i][0] for i in ee}))
print(r); json.dump(r, open(C.OUT / "conflicts.json", "w"), indent=1)
