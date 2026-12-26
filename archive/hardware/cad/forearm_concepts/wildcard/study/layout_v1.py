"""Numbers-only strand layout: a linear program routes all 16 strands of a side at once (min total bend), an assignment
search picks joint -> servo. Side L is side R turned 180 deg about Z with its own comb cells."""
import json, math, sys, itertools
import numpy as np
from scipy.optimize import linprog, linear_sum_assignment
from scipy.sparse import coo_matrix
import params as P

FA = P.FA
JR = ["index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "middle_mcp_flex", "middle_mcp_abd"]
JL = ["little_pip", "little_mcp_flex", "little_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd", "thumb_cmc_rot", "middle_pip"]
CELLS = json.loads((P.HERE / "cells.json").read_text())
DZ = 4.0
T_HUB, T_TEN = FA.FLEX_GROOVE_Z, FA.EXT_GROOVE_Z
# spool silhouette: (t0, t1, radius)
Z = P.Z
SPOOL = [(FA.HORN_DISC_Z0, FA.HORN_DISC_TOP, 9.0), (Z["hub0"], Z["hub1"] - 1.0, FA.FLANGE_R), (Z["hub1"] - 1.0, Z["flange1"][1], P.FLANGE_R),
         (Z["flange1"][1] + .3, Z["cup_top"], FA.CUP_R), (Z["t_flange0"][0], Z["t_flange1"][1], P.FLANGE_R)]


def r_block(t, gap):
    """radius to keep from a spool axis for a strand at height t."""
    r = 0
    for a, b, rr in SPOOL:
        d = max(a - t, t - b, 0)
        if d < gap:
            r = max(r, rr + gap)
    return r


def lanes(slots):
    """2 strands per servo of side R (s=+1): hub strand on the +y side, tensioner on the -y side (one ratchet hand)."""
    out = []
    for sv in slots:
        for kind, sg, t in (("hub", sv["m"], T_HUB), ("ten", -sv["m"], T_TEN)):
            out.append(dict(sv=sv, kind=kind, sg=sg, x0=P.x_plane(t), y0=sv["y"] + sg * FA.SPOOL_R, z0=sv["z"]))
    return out


WEXT = 0.5
NOPIN = 8.0  # cost factor of a bend where a dowel has no room
DZ = 4.0


def ylim(L, zz, xx, slots, gap):
    """free y interval of a strand (height zz, |x| xx) that keeps to its side of every column, and pin-room flags."""
    lo, hi = -P.HALF_Y + P.WALL + 0.8, P.HALF_Y - P.WALL - 0.8
    sg, yc = L["sg"], L["sv"]["y"]; no = [False, False]  # no pin room on the -y / +y side
    for o in slots:
        if o["name"] == L["sv"]["name"]:
            if zz - o["z"] < 13.0: no[0 if sg > 0 else 1] = True
            continue
        same = o["s"] > 0 and o["col"] == L["sv"]["col"]; right = o["y"] > yc if not same else sg < 0  # obstacle on the +y side
        if o["s"] > 0:
            r = r_block(xx + P.E, gap); d = abs(zz - o["z"]); w = math.sqrt(r * r - d * d) if d < r else None
            if d < 8.0: no[1 if right else 0] = True
        else:
            inside = o["z"] - P.TAB_DN - gap < zz < o["z"] + P.TAB_UP + gap; w = 6 + gap if inside else None
            if inside: no[1 if right else 0] = True
        if w is not None:
            if right: hi = min(hi, o["y"] - w)
            else: lo = max(lo, o["y"] + w)
    up = L["y0"] > 0
    if (zz > P.WSERVO[4] - gap - 1 and zz < P.WSERVO[5] + gap and xx > P.WSERVO[0] - gap): m = P.WSERVO[3] + gap
    elif zz > P.MOD[4] - gap and xx > P.MOD[0] - 0.35: m = P.MOD[3] + gap
    else: m = None
    if m is not None:
        if up: lo = max(lo, m)
        else: hi = min(hi, -m)
    return lo, hi, no


def up_w(u, ua, yc):
    """y above the crown at height fraction u = ce * y_crown + cs * y_saddle + c0"""
    if u <= ua: return 1 - u / ua, u / ua, 0.0
    v = (u - ua) / (1 - ua); return 0.0, 1 - v, v * yc


def solve(ln, cells, slots, wt=None, bw=None, lim=(), flags=None):
    """ln: strands; cells: (n,2) comb cells. y at the nodes of the bay part (spool -> crown) are the unknowns; above
    the crown a strand is one straight line to its cell. x stays in the groove plane up to the crown."""
    gap = P.GAP_SPOOL + P.LINE_D / 2; zc, zk, za = P.Z_COMB, P.Z_CROWN, P.Z_SAD; H = zc - zk; H1 = za - zk; H2 = zc - za; ua = H1 / H; n = len(ln)
    wt = np.ones(n) if wt is None else wt
    nodes, idx, N = [], [], 0
    for L in ln:
        m = max(2, int(round((zk - L["z0"]) / DZ)) + 1); nodes.append(np.linspace(L["z0"], zk, m)); idx.append(N); N += m
    lo, hi = np.zeros(N), np.zeros(N); noP = np.zeros((2, N), bool); rowsUp = []
    for i, L in enumerate(ln):
        for q, zz in enumerate(nodes[i]):
            j = idx[i] + q; lo[j], hi[j], no = ylim(L, zz, L["x0"], slots, gap); noP[:, j] = no
        lo[idx[i]] = hi[idx[i]] = L["y0"]
        for zz in np.arange(zk + 2, zc - 1, 4.0):
            u = (zz - zk) / H; l, h, _ = ylim(L, zz, L["x0"] + (cells[i][0] - L["x0"]) * u, slots, gap); rowsUp.append((i, u, l, h))
    if flags is not None: noP = flags
    bad = 0.0
    for i, z0, z1, l, h in lim:
        for q in range(1, len(nodes[i])):
            if z0 < nodes[i][q] < z1:
                j = idx[i] + q
                if max(lo[j], l) <= min(hi[j], h): lo[j], hi[j] = max(lo[j], l), min(hi[j], h)
                else: bad += 0.5
    k = np.nonzero(lo > hi + 1e-9)[0]
    if len(k): bad += float((lo - hi)[k].sum()); mid = (lo + hi)[k] / 2; lo[k] = mid; hi[k] = mid
    nb = sum(len(a) - 2 for a in nodes); F = N + 2 * nb; K = F + n; S = K + n; Q = S + n; nv = Q + n + 1; sl = nv - 1  # y, b+-, comb slope, crown bend, slack
    R, C, V, B = [], [], [], []; row = 0; Re, Ce, Ve = [], [], []; re_ = 0
    def add(cols, vals, b):
        nonlocal row
        R.extend([row] * len(cols)); C.extend(cols); V.extend(vals); B.append(b); row += 1
    kb = N; own = []; bm = np.ones(2 * nb)
    for i in range(n):
        h = nodes[i][1] - nodes[i][0]; m = len(nodes[i]); ks = []
        for q in range(1, m - 1):
            c = [idx[i] + q - 1, idx[i] + q, idx[i] + q + 1]
            Re += [re_] * 5; Ce += c + [kb, kb + nb]; Ve += [1 / h, -2 / h, 1 / h, -1, 1]; re_ += 1
            if noP[1, c[1]]: bm[kb - N] = NOPIN
            if noP[0, c[1]]: bm[kb - N + nb] = NOPIN
            ks.append(kb - N); kb += 1
        own.append(np.array(ks, int)); e = idx[i] + m - 1; yc = cells[i][1]
        for s in (1, -1):
            add([S + i, F + i], [-s / H2, -1], -s * yc / H2)
            add([e - 1, e, S + i, K + i], [s / h, -s / h - s / H1, s / H1, -1], 0)
            add([e, S + i, Q + i], [s / H1, -s / H1 - s / H2, -1], -s * yc / H2)
    for i, u, l, h in rowsUp:
        e = idx[i] + len(nodes[i]) - 1; yc = cells[i][1]
        ce, cs_, c0 = up_w(u, ua, yc)
        if l > -90: add([e, S + i, sl], [-ce, -cs_, -1], -(l - c0))
        if h < 90: add([e, S + i, sl], [ce, cs_, -1], h - c0)
    x0 = np.array([L["x0"] for L in ln])
    for i, j in itertools.combinations(range(n), 2):
        a, b = ln[i], ln[j]; same = a["sv"]["col"] == b["sv"]["col"] and a["sg"] == b["sg"]
        if same: low = i if a["z0"] < b["z0"] else j; sgn = a["sg"] if low == i else -a["sg"]
        else: sgn = 1 if a["y0"] > b["y0"] else -1
        if abs(x0[i] - x0[j]) < P.EYE_PITCH:
            for zz in np.arange(max(a["z0"], b["z0"]), zk + 1e-6, DZ):
                need = P.EYE_PITCH if zz > zk - DZ else P.STRAND_PITCH
                cs, vs = [], []
                for k, w in ((i, -sgn), (j, sgn)):
                    h = nodes[k][1] - nodes[k][0]; u = (zz - nodes[k][0]) / h; m = min(int(u), len(nodes[k]) - 2); u -= m
                    cs += [idx[k] + m, idx[k] + m + 1]; vs += [w * (1 - u), w * u]
                add(cs + [sl], vs + [-1], -need)
        for u in (0.25, .5, .75, .92):  # above the crown: keep apart, in the order the comb gives them
            dx = abs((x0[i] - x0[j]) * (1 - u) + (cells[i][0] - cells[j][0]) * u); need = min(P.STRAND_PITCH, 2.6)
            if dx >= need: continue
            dc = cells[i][1] - cells[j][1]; s2 = np.sign(dc) if abs(dc) > .1 else sgn
            e, g = idx[i] + len(nodes[i]) - 1, idx[j] + len(nodes[j]) - 1
            ce, cs_, c0 = up_w(u, ua, 1.0)
            add([e, S + i, g, S + j, sl], [-s2 * ce, -s2 * cs_, s2 * ce, s2 * cs_, -1], s2 * dc * c0 - math.sqrt(need**2 - dx**2))
    c = np.zeros(nv)
    for i, k in enumerate(own):
        w = wt[i] * (bw[i] if bw is not None else 1.0); c[N + k] = w * bm[k]; c[N + nb + k] = w * bm[k + nb]
    c[F:F + n] = wt; c[K:K + n] = wt; mid = np.array([abs(L["y0"]) < 12 for L in ln]); c[Q:Q + n] = wt * np.where(mid, 1.0, NOPIN)
    c[sl] = 100
    r = linprog(c, A_ub=coo_matrix((V, (R, C)), shape=(row, nv)), b_ub=B, A_eq=coo_matrix((Ve, (Re, Ce)), shape=(re_, nv)) if re_ else None,
                b_eq=np.zeros(re_) if re_ else None, bounds=[(l, h) for l, h in zip(lo, hi)] + [(0, None)] * (S - N) + [(-P.SAD_Y, P.SAD_Y) if m else (-40, 40) for m in mid] + [(0, None)] * (nv - Q), method="highs")
    if r.status != 0: return None
    paths, turn, kk = [], [], N
    for i in range(n):
        m = len(nodes[i]); y = r.x[idx[i]:idx[i] + m]
        p = np.vstack([np.c_[np.full(m, x0[i]), y, nodes[i]], [x0[i] + (cells[i][0] - x0[i]) * ua, r.x[S + i], za], [cells[i][0], cells[i][1], zc]]); paths.append(p)
        d = np.diff(p, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]
        ang = np.degrees(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1))); end = math.degrees(math.acos(min(1, d[-1][2])))
        sgb = np.sign(r.x[kk:kk + m - 2] - r.x[kk + nb:kk + nb + m - 2]); kk += m - 2
        turn.append(dict(bends=[(float(nodes[i][q + 1]), float(y[q + 1]), float(a), int(sgb[q]), float(x0[i]), q + 1) for q, a in enumerate(ang[:-2]) if a > 0.3],
                         crown=float(ang[-2]), sad=float(ang[-1]), sady=float(r.x[S + i]), eye=(float(x0[i]), float(y[-1])), comb=end, total=float(ang.sum() + end)))
    v = r.x[N:N + 2 * nb]
    return dict(nodes=nodes, idx=idx, N=N, noP=noP, nopin=float(np.degrees(v[bm > 1].sum() + r.x[Q:Q + n][~mid].sum())), paths=paths, turn=turn, slack=float(r.x[sl]), bad=bad, cost=float(r.fun))


JOINTS = JR + JL
SPLIT = {"R": JR, "L": JL}


def order_slots(allsv):
    return [s for s in allsv if s["s"] > 0]


def weights(assign):
    w = []
    for j, fl in assign:
        e = 0.8 if j.endswith("abd") or j.endswith("rot") else WEXT
        w += [e, 1.0] if fl else [1.0, e]
    return np.array(w)


def quick(assign, f):
    c = []
    for j, fl in assign:
        a, b = np.array(CELLS[j + "_flex"]) * f, np.array(CELLS[j + "_ext"]) * f
        c += [b, a] if fl else [a, b]
    return np.array(c)


def evalu(assign, mir, base, f):
    sv = [dict(q, m=mir.get(q["name"], 1)) for q in base]
    r = solve(lanes(order_slots(sv)), quick(assign, f), sv, weights(assign))
    if not r: return 1e9, None
    mx = max(t["total"] * w for t, w in zip(r["turn"], weights(assign)))
    return r["cost"] + 200 * max(0, r["slack"] - .15) + 20 * r["bad"] + mx / 8, r


def search(side, iters=60, seed=0, verbose=True, mirrors=True, start=None):
    rng = np.random.default_rng(seed)
    base = P.servos(); f = 1
    if side == "L": base, f = P.turned(base), -1
    names = [q["name"] for q in order_slots(base)]; n = len(names); js = SPLIT[side]
    if start: cur, mir = start
    else:
        C = np.zeros((n, n, 4))
        for a in range(n):
            for b, j in enumerate(js):
                for o in range(4 if mirrors else 2):
                    fl, m = o & 1, 1 - (o & 2)
                    sv = [dict(q, m=m) for q in base]; ln = lanes(order_slots(sv))[2 * a:2 * a + 2]; w = weights([(j, fl)])
                    r = solve(ln, quick([(j, fl)], f), sv, w)
                    C[a, b, o] = sum(t["total"] * q for t, q in zip(r["turn"], w)) + 100 * r["bad"]
        if not mirrors: C = C[:, :, :2]
        ri, ci = linear_sum_assignment(C.min(2)); o = [int(C[r, c].argmin()) for r, c in zip(ri, ci)]
        cur = [(js[c], q & 1) for c, q in zip(ci, o)]; mir = {names[a]: 1 - (q & 2) for a, q in enumerate(o)}
        if verbose: print(side, "independent weighted turn", round(C.min(2)[ri, ci].sum() / 2 / n, 1), flush=True)
    best, br = evalu(cur, mir, base, f); top = (best, br, list(cur), dict(mir))
    for it in range(iters):
        nw, nm = list(cur), dict(mir)
        for _ in range(1 + (rng.random() < .3)):
            u = rng.random(); i = rng.integers(n)
            if u < 0.3: nw[i] = (nw[i][0], 1 - nw[i][1])
            elif u < 0.5 and mirrors: nm[names[i]] *= -1
            elif u < 0.65 and mirrors: nm[names[i]] *= -1; nw[i] = (nw[i][0], 1 - nw[i][1])
            else:
                k = rng.integers(n); nw[i], nw[k] = nw[k], nw[i]
        v, r = evalu(nw, nm, base, f)
        T = 25.0 * (1 - it / iters) ** 2 + .01  # simulated annealing
        if v < best or rng.random() < math.exp(-(v - best) / T): best, br, cur, mir = v, r, nw, nm
        if v < top[0]: top = (v, r, list(nw), dict(nm))
    _, br, cur, mir = top
    return cur, br, mir


def report(r, assign):
    t = np.array([q["total"] for q in r["turn"]])
    f = np.array([(k == 1) == bool(fl) for _, fl in assign for k in (0, 1)])
    o = dict(flex=t[f].mean(), flexmax=t[f].max(), ext=t[~f].mean(), max=t.max(), slack=r["slack"], bad=r["bad"], nb=sum(len(q["bends"]) for q in r["turn"]))
    o["bad"] += r["nopin"]
    return {k: round(float(v), 2 if k in ("slack", "bad") else 0) for k, v in o.items()}


def show(cur, r):
    for q, t in zip([c for c in cur for _ in (0, 1)], r["turn"]):
        print(f"  {q[0]:16s} tot {t['total']:.0f} eye y {t['eye'][1]:.1f} crown {t['crown']:.0f} sad {t['sad']:.0f}@{t['sady']:.1f} comb {t['comb']:.0f}", [(round(b[0]), round(b[1], 1), round(b[2]) * b[3]) for b in t["bends"]])


if __name__ == "__main__":
    for side in "RL":
        cur, r, mir = search(side, int(sys.argv[1]) if len(sys.argv) > 1 else 100)
        print(cur, mir, report(r, cur)); show(cur, r)
