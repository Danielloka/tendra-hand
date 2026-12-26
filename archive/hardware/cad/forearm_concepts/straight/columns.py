"""Which joint goes on which face and spool when every strand runs straight (seen from the face) to its own comb column.

No-crossing rule inside a layer: strands enter the lane from their own spool column, so lower spools take the middle and
upper spools the outside. Sorting a face's 8 joints by comb column therefore fixes every spool. -> columns.json"""
import json, sys, time
import numpy as np
import slayout as Y
from slayout import P
ZR = -121.0
rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 0); secs = float(sys.argv[2]) if len(sys.argv) > 2 else 15
cc = Y.comb(); J = Y.JOINTS; n = 16
SEG = np.zeros((n, 2, 2, 2, 2, 3)); COL = np.zeros((n, 2, 2, 2))
for i, j in enumerate(J):
    for face in range(2):
        for flip in range(2):
            for k in range(2):  # layer A, B
                c = cc[j + ("_flex", "_ext")[k ^ flip]]; y = (1 if face == 0 else -1) * P.G["AB"[k]]
                COL[i, face, flip, k] = c[0]
                SEG[i, face, flip, k] = [[0.78 * c[0], y, ZR], [c[0], c[1], Y.ZC]]
S = SEG.reshape(n * 4, 2, 2, 3); C = COL.reshape(n * 4, 2); m = n * 4
a = S.reshape(-1, 2, 3)
D = np.array([Y.seg_seg(p[0][None], p[1][None], a[:, 0], a[:, 1]) for p in a]).reshape(m, 2, m, 2)
gap = np.maximum(0, 1.3 - D); PEN = 60 * gap.sum((1, 3))
same = np.arange(m) // 2 % 2; SF = same[:, None] == same[None]
s = C[:, None] - C[None]
PEN += SF * (6 * np.maximum(0, 2.6 - np.abs(s)).sum(-1) + 40 * np.maximum(0, -s[..., 0] * s[..., 1]))
own = np.array([60 * max(0, 1.3 - D[q, 0, q, 1]) for q in range(m)])
v = S[:, :, 1] - S[:, :, 0]; turn = np.degrees(np.arctan2(np.abs(v[..., 1]), v[..., 2])).sum(1)
q0 = lambda f, fl: np.arange(n) * 4 + f * 2 + fl
def cost(f, fl):
    q = q0(f, fl); M = PEN[np.ix_(q, q)]; return turn[q].sum() + own[q].sum() + (M.sum() - np.trace(M)) / 2
best = None; t0 = time.time()
while time.time() - t0 < secs:
    f = rng.permutation([0] * 8 + [1] * 8); fl = rng.integers(0, 2, n); e = cost(f, fl); N = 6000
    for it in range(N):
        g, gl = f.copy(), fl.copy()
        if rng.random() < .4: gl[rng.integers(n)] ^= 1
        else:
            x, y = rng.choice(np.where(f == 0)[0]), rng.choice(np.where(f == 1)[0]); g[x], g[y] = 1, 0
        e2 = cost(g, gl); T = 40 * (1 - it / N) ** 2 + .05
        if e2 < e or rng.random() < np.exp((e - e2) / T): f, fl, e = g, gl, e2
        if best is None or e < best[0] - 1e-9: best = (e, f.copy(), fl.copy())
e, f, fl = best; q = q0(f, fl); out = {}
for face in range(2):
    ids = [i for i in range(n) if f[i] == face]
    sg = -1 if face == 0 else 1  # local y of the face's own frame = sg * wrist x
    ids.sort(key=lambda i: (sg * COL[i, face, fl[i]]).sum())
    slots = [7, 5, 3, 1, 0, 2, 4, 6]  # local y from - to +: left column top -> bottom, right column bottom -> top
    print("face", "PN"[face])
    for i, sl in zip(ids, slots):
        t = (sg * COL[i, face, fl[i]]).round(1).tolist(); print("  slot", sl, J[i], "flip", fl[i], "targets y A/B", t)
        out[J[i]] = dict(face=int(face), slot=sl, flip=int(fl[i]), target=t)
dd = D[q][:, :, q].reshape(32, 32) + np.eye(32) * 99
print("cost", round(e, 1), "turn at rod mean", (turn[q].sum() / 32).round(1), "min gap above the rods", dd.min().round(2))
json.dump(dict(cost=e, joints=out), open("columns.json", "w"), indent=1)
