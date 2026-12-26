"""Parts on the electronics tab and its auto-router (called by layout.py)."""

import heapq
import json
import math
import time

import numpy as np
from numba import njit

QFN = {}
for k in range(28):
    side, m = divmod(k, 7)
    o = -1.5 + 0.5 * m
    QFN[str(k + 1)] = [(-1.9375, o, 0.875, 0.25), (o, 1.9375, 0.25, 0.875), (1.9375, -o, 0.875, 0.25), (-o, -1.9375, 0.25, 0.875)][side]  # fmt: skip
LGA = {str(k + 1): (-1.1625, -0.75 + 0.5 * k, 0.625, 0.35) for k in range(4)}
LGA |= {str(k + 5): (-0.5 + 0.5 * k, 0.9125, 0.35, 0.625) for k in range(3)}
LGA |= {str(k + 8): (1.1625, 0.75 - 0.5 * k, 0.625, 0.35) for k in range(4)}
LGA |= {str(k + 12): (0.5 - 0.5 * k, -0.9125, 0.35, 0.625) for k in range(3)}
RA = {str(k + 1): (-0.5, (-0.75, -0.25, 0.25, 0.75)[k], 0.5, 0.4 if k in (0, 3) else 0.3) for k in range(4)}
RA |= {str(k + 5): (0.5, (0.75, 0.25, -0.25, -0.75)[k], 0.5, 0.4 if k in (0, 3) else 0.3) for k in range(4)}
P0402 = {"1": (-0.48, 0, 0.56, 0.62), "2": (0.48, 0, 0.56, 0.62)}
BARE_OK = 0.30  # a net may run bare this far from its own pad
TP = {"1": (0, 0, 0.7, 0.6)}
TSOP6 = {str(k + 1): (-0.95 + 0.95 * k, 1.325, 0.5, 0.75) for k in range(3)} | {str(k + 4): (0.95 - 0.95 * k, -1.325, 0.5, 0.75) for k in range(3)}  # datasheet figure 10
WIRES = {str(k + 1): (-1.5 + k, 0, 0.6, 1.0) for k in range(4)}  # left to right
FPS = {"QFN28": QFN, "LGA14": LGA, "RA4": RA, "C0402": P0402, "R0402": P0402, "TP": TP, "TSOP6": TSOP6, "WIRES": WIRES}


def pad_rects(p):
    """(num, u0, u1, s0, s1) of a part; KiCad local y is down, rotation counter-clockwise."""
    for num, (x, y, w, h) in FPS[p["fp"]].items():
        r = p["rot"] % 360
        c, s = round(math.cos(math.radians(r))), round(math.sin(math.radians(r)))
        X, Y = x * c + y * s, -x * s + y * c
        if r in (90, 270):
            w, h = h, w
        u, v = p["at"][0] + X, p["at"][1] - Y
        yield num, u - w / 2, u + w / 2, v - h / 2, v + h / 2


@njit(cache=True)
def dijkstra(cost, vcost, src, goal, NU, NS):
    """cost[L,i,j] per step (inf = blocked), vcost[i,j] for a via. Returns the path as flat ids (goal first)."""


    n = 2 * NU * NS
    dist = np.full(n, np.inf)
    prev = np.full(n, -1, np.int64)
    q = [(0.0, np.int64(src[0]))]
    for s in src:
        dist[s] = 0.0
        heapq.heappush(q, (0.0, np.int64(s)))
    end = np.int64(-1)
    while len(q):
        d, a = heapq.heappop(q)
        if d > dist[a]:
            continue
        if goal[a]:
            end = a
            break
        L = a // (NU * NS)
        r = a - L * NU * NS
        i = r // NS
        j = r - i * NS
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                x, y = i + di, j + dj
                if x < 0 or y < 0 or x >= NU or y >= NS:
                    continue
                c = cost[L, x, y]
                if not np.isfinite(c):
                    continue
                nd = d + c * (1.4142 if di and dj else 1.0)
                b = L * NU * NS + x * NS + y
                if nd < dist[b] - 1e-9:
                    dist[b] = nd
                    prev[b] = a
                    heapq.heappush(q, (nd, np.int64(b)))
        if np.isfinite(vcost[i, j]) and np.isfinite(cost[1 - L, i, j]):
            nd = d + vcost[i, j]
            b = (1 - L) * NU * NS + r
            if nd < dist[b] - 1e-9:
                dist[b] = nd
                prev[b] = a
                heapq.heappush(q, (nd, np.int64(b)))
    out = [np.int64(end)]
    while end >= 0 and prev[end] >= 0:
        end = prev[end]
        out.append(np.int64(end))
    return out


@njit(cache=True)
def disk(mask, r):
    """Cells whose distance to a True cell is < r (in cells)."""
    n0, n1 = mask.shape
    out = np.zeros((n0, n1), np.bool_)
    k = int(np.ceil(r))
    for i in range(n0):
        for j in range(n1):
            if mask[i, j]:
                for x in range(max(0, i - k), min(n0, i + k + 1)):
                    for y in range(max(0, j - k), min(n1, j + k + 1)):
                        if (x - i) ** 2 + (y - j) ** 2 < r * r - 1e-6:
                            out[x, y] = True
    return out


def make_parts(M):
    part, TC, UP = M.part, M.TC, M.UP
    q = {str(k): v for k, v in M.pin.items() if v}
    q |= {str(p): f"C{j}" for j, p in enumerate(M.COLP)}
    q |= {str(p): f"R{r}" for p, r in zip(M.ROWP, M.ROW_ORDER)}
    # turned 90 degrees clockwise: ADC side to the arm, UART side to the tail, supply side to the capacitors
    part("U5", "QFN28", M.MCU_U, M.MCU_S, 270, "STM32G031G8U6", q)
    for k, (ref, u) in enumerate((("RN1", -2.1), ("RN2", 0.1))):  # column pull-downs
        c = [f"C{7 - 4 * k - i}" for i in range(4)]
        part(ref, "RA4", u, 17.65 + UP, 90, "2.2k x4 0402 array", {str(i + 1): c[i] for i in range(4)} | {str(i + 5): "GND" for i in range(4)})
    part("C6", "C0402", 2.35, 17.65 + UP, 90, "100nF 0402 X7R", {"1": "+3V3", "2": "GND"})
    part("U6", "LGA14", 0, M.IMU_S, 0, "LSM6DSOTR", {"1": "GND", "2": "GND", "3": "GND", "4": "INT_IMU", "5": "+3V3", "6": "GND", "7": "GND",
         "8": "+3V3", "12": "+3V3", "13": "SCL", "14": "SDA"})  # fmt: skip
    part("C5", "C0402", -2.55, 19.7 + UP, 90, "4.7uF 0402 X5R 10V", {"1": "+3V3", "2": "GND"})
    part("C8", "C0402", -2.55, 21.45 + UP, 90, "100nF 0402 X7R", {"1": "NRST", "2": "GND"})
    part("C7", "C0402", 2.55, 19.45 + UP, 90, "100nF 0402 X7R", {"1": "+3V3", "2": "GND"})
    part("R3", "R0402", M.R3_AT[0], M.R3_AT[1], 90, "220R 0402 1%", {"1": "TX_OUT", "2": "TX"})
    part("J2", "WIRES", M.WIRE_U, M.WIRE_S, 0, "wire pads", {"1": "+3V3", "2": "GND", "3": "TX_OUT", "4": "RX"})
    part("TP1", "TP", -1.5, 22.0 + UP, 0, "NRST", {"1": "NRST"})


def keepouts(M):
    """Where no ground pour may go on the front: the coverlay openings as the fab makes them (0.1 wider than the pads, webs
    under 0.5 mm fall out), plus OPEN all round. Ground pads get drawn tracks instead."""
    from shapely.geometry import box
    from shapely.ops import unary_union

    o = unary_union([box(u0 - 0.1, s0 - 0.1, u1 + 0.1, s1 + 0.1) for q in M.parts if q["fp"] in FPS for _, u0, u1, s0, s1 in pad_rects(q)])
    o = o.buffer(0.25, join_style="mitre").buffer(-0.25 + M.OPEN, join_style="mitre").simplify(0.005)
    from shapely.geometry import Polygon

    return [[[round(a, 4), round(b, 4)] for a, b in Polygon(g.exterior).exterior.coords[:-1]] for g in getattr(o, "geoms", [o])]


def run(M, iters=9000, seed=3, via_cost=8.0, growth=1.03, limit=400, out="layout.json", hard=0.06, hardv=0.08, soft=4.0, full=150):
    """hard = the least room a foreign track keeps to a coverlay opening, hardv = the same for vias (OPEN beside the wire pads: they are soldered by hand); between that and M.OPEN it costs `soft` extra.
    full = so many passes route every net again, later ones only the nets in conflict."""
    make_parts(M)
    RES, NU, NS, W, CLR, VIA = M.RES, M.NU, M.NS, M.W, M.CLR, M.VIA
    gu = M.RU[0] + RES * np.arange(NU)
    gs = M.RS[0] + RES * np.arange(NS)
    GU, GS = np.meshgrid(gu, gs, indexing="ij")
    cell = lambda u, s: (round((u - M.RU[0]) / RES), round((s - M.RS[0]) / RES))  # noqa: E731
    # outline distance: right and top edges, left edge above the arm, bottom edge beside the tail
    inside = np.minimum(M.RU[1] - GU, M.RS[1] - GS)
    a1 = M.P.ARM_Z[1]
    left = np.where(GS >= a1, GU - M.TAB_U, np.hypot(GU - M.TAB_U, GS - a1))
    a, b, tz = M.TONGUE
    x = np.maximum(a - (GU - M.TC), GU - M.TC - b)
    low = np.where(x > 0, GS - M.TAB_S[0], np.where(GS > M.TAB_S[0], np.hypot(np.minimum(-x, 9), GS - M.TAB_S[0]), np.minimum(-x, GS - tz)))
    edge = np.minimum(np.minimum(inside, left), low)
    EDGE = M.EDGE
    P = [p for p in M.parts if p["fp"] in FPS and p["at"][0] > M.TAB_U]
    rects = [(q["nets"].get(num, f"NC_{q['ref']}_{num}"), *r) for q in P for num, *r in pad_rects(q)]
    terms = {}
    for net, *r in rects:
        if not net.startswith("NC"):
            i0, j0 = cell(r[0] + 0.05, r[2] + 0.05)
            i1, j1 = cell(r[1] - 0.05, r[3] - 0.05)
            terms.setdefault(net, []).append([(0, i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1)])
    for net, (L, s) in M.LANES.items():
        terms.setdefault(net, []).insert(0, [("FB".index(L), *cell(M.TAB_U, s))])
    TAIL = {"+3V3": -1.125, "GND": -0.375, "TX_OUT": 0.375, "RX": 1.125}  # lines in the tail, drawn by gen_board.py from the wire pads
    rd = lambda r: np.hypot(np.maximum(np.maximum(r[0] - GU, GU - r[1]), 0), np.maximum(np.maximum(r[2] - GS, GS - r[3]), 0))  # noqa: E731
    D = [(n, rd(r)) for n, *r in rects]
    any_pad = np.min([d for _, d in D], 0)
    lane_pts = {n: (L, s) for n, (L, s) in M.LANES.items()}
    # coverlay as the fab makes it: 0.1 wider than the pads, webs under 0.5 fall out. No foreign copper, no vias inside
    from scipy.ndimage import distance_transform_edt as edt

    grown = edt(np.pad(any_pad > 0.35, 20, constant_values=True)) * RES
    opening = (edt(grown <= 1e-9) * RES > 0.25)[20:-20, 20:-20]
    bare = edt(~opening) * RES
    M.opening = opening
    wires = np.min([rd(r) for q in P if q["fp"] == "WIRES" for _, *r in pad_rects(q)], 0) - 0.1  # to their openings
    static = {}
    for net in terms:
        o = [d for n, d in D if n != net]
        d = np.min(o, 0)
        own = np.min([d for n, d in D if n == net], 0)
        ok = np.stack([(edge >= EDGE + W / 2 - 1e-6) & (d >= CLR + W / 2 + 0.01) & ((bare >= W / 2 + hard) | (own < BARE_OK) & (d >= W / 2 + 0.1 + hard)), edge >= EDGE + W / 2 - 1e-6])
        v = (edge >= EDGE + VIA / 2 - 1e-6) & (d >= CLR + VIA / 2 + 0.01) & (bare >= VIA / 2 + hardv) & (wires >= VIA / 2 + M.OPEN) & (GS >= M.TAB_S[0])
        for n, (L, s) in lane_pts.items():
            if n != net:
                dl = np.hypot(GU - M.TAB_U, GS - s)
                ok["FB".index(L)] &= dl >= CLR + W - 1e-6
                v &= dl >= CLR + W / 2 + VIA / 2 - 1e-6
        ok[0] &= GS >= M.WIRE_S - 0.5  # below: the tail's own drawn tracks
        # nearer than OPEN to an opening is allowed only where nothing else works: it costs extra
        near = np.stack([(bare < W / 2 + M.OPEN - 1e-6) & (own >= BARE_OK), np.zeros_like(v)])
        static[net] = (ok, v, soft * near, 4 * soft * (bare < VIA / 2 + M.OPEN - 1e-6))
    order = sorted(terms, key=lambda n: (n in ("GND", "+3V3"), len(terms[n]), n))
    occT, occV, hist = np.zeros((2, NU, NS), np.int32), np.zeros((NU, NS), np.int32), np.zeros((2, NU, NS))
    histV = np.zeros((NU, NS))
    mine, paths = {}, {}
    rT, rV, rVV = (W + CLR) / RES, (W / 2 + CLR + VIA / 2) / RES, (VIA + CLR) / RES
    t0, bad, late, rng = time.time(), [], True, np.random.default_rng(seed)
    for it in range(iters):
        pf = min(0.6 * growth**it, 12.0)
        todo = [n for n in order if n != "GND"] if it == 0 else [n for n in order if n in bad or it < full]
        if it and seed:
            rng.shuffle(todo)
        if late and it and not bad:  # signals are done: now fit the ground tree in, moving them where needed
            todo, late = ["GND"], False
        for net in todo:
            if net in mine:
                occT -= mine[net][0]
                occV -= mine[net][1]
            ok, v, sT, sV = static[net]
            base = np.array([1.0, 1.05])[:, None, None]
            cost = np.where(ok, base + sT + hist + pf * occT, np.inf)
            vc = np.where(v, via_cost + sV + histV + 3 * pf * occV, np.inf)
            for L, i, j in [c for t in terms[net] for c in t]:
                cost[L, i, j] = min(cost[L, i, j], 1.0 + pf * occT[L, i, j])
            f = lambda c: c[0] * NU * NS + c[1] * NS + c[2]  # noqa: E731
            tree, segs, rest = {f(c) for c in terms[net][0]}, [], [[f(c) for c in t] for t in terms[net][1:]]
            fail = 0
            while rest:
                goal = np.zeros(2 * NU * NS, np.bool_)
                for t in rest:
                    goal[t] = True
                p = list(dijkstra(cost, vc, np.array(sorted(tree)), goal, NU, NS))
                if p[0] < 0:
                    fail = len(rest)
                    break
                segs.append(p[::-1])
                tree |= set(p)
                for t in [t for t in rest if p[0] in t]:
                    tree |= set(t)
                    rest.remove(t)
            T, VV = np.zeros((2, NU, NS), bool), np.zeros((NU, NS), bool)
            for p in segs:
                for k, a in enumerate(p):
                    L, r = divmod(a, NU * NS)
                    T[L, r // NS, r % NS] = True
                    if k and p[k - 1] // (NU * NS) != L:
                        VV[r // NS, r % NS] = True
            fT = np.stack([disk(T[L], rT) | disk(VV, rV) for L in (0, 1)])
            fV = disk(T[0] | T[1], rV) | disk(VV, rVV)
            mine[net] = (fT.astype(np.int32), fV.astype(np.int32), T, VV, fail)
            occT += mine[net][0]
            occV += mine[net][1]
            paths[net] = segs
        bad, tot = [], 0
        for net, (fT, fV, T, VV, fail) in mine.items():
            cT, cV = T & (occT - fT > 0), VV & (occV - fV > 0)
            c = cT.sum() + cV.sum()
            hist += 0.7 * cT
            histV += 2.0 * cV
            tot += c
            if c and it % 100 == 80:
                w = np.argwhere(cT)[:: max(1, len(np.argwhere(cT)) // 2)] if cT.any() else []
                print("   ", net, [("FB"[L], round(float(gu[i] - M.TC), 2), round(float(gs[j]), 2)) for L, i, j in w], int(cV.sum()))
            if c or fail:
                bad.append(net)
        if it % 20 == 0 or not bad:
            print(f"  seed {seed} {time.time() - t0:4.0f} s  pass {it}: {len(bad)} nets in conflict, {tot} cells", {n: m[4] for n, m in mine.items() if m[4]}, flush=True)
        if (not bad and not late) or time.time() - t0 > limit:
            break
    pos = lambda a: (M.RU[0] + RES * ((a % (NU * NS)) // NS), M.RS[0] + RES * ((a % (NU * NS)) % NS))  # noqa: E731
    for net, segs in paths.items():
        for p in segs:
            run_, L0 = [pos(p[0])], p[0] // (NU * NS)
            for k in range(1, len(p) + 1):
                L = p[k] // (NU * NS) if k < len(p) else -1
                if L != L0:
                    s = [run_[0]]
                    for a, b, c in zip(run_, run_[1:], run_[2:]):
                        if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-9:
                            s.append(b)
                    s.append(run_[-1])
                    if len(run_) > 1:
                        M.tr(net, "FB"[L0], s)
                    if k < len(p):
                        M.via(net, *run_[-1])
                        run_, L0 = [pos(p[k])], L
                else:
                    run_.append(pos(p[k]))
    data = dict(outline=M.outline(), tracks=M.tracks, vias=M.vias, pads=M.pads, parts=M.parts, tail=TAIL, bad=bad, lanes=M.LANES, tab=[M.TAB_U, M.TAB_W, *M.TAB_S], tc=M.TC,
                conn=M.CONN, tongue=M.TONGUE, cut=M.CUT, hall=[M.P.BOARD[0] / 2, M.hs(M.P.BOARD[2]), M.hs(M.P.HALL_STIFF_Z)], keepout=keepouts(M), tail_half=M.TAIL_HALF, hall_s=M.HALL_S, sh=M.SH, u0=M.U0)  # fmt: skip
    if M.SLIM:
        data |= dict(window=M.slimgrid.window(), cells=M.slimgrid.cells())
        assert not M.slimgrid.strays(data), M.slimgrid.strays(data)
    (M.HERE / out).write_text(json.dumps(data), newline="\n")
    if out == "layout.json":
        import plot

        plot.draw(data, M)
    return dict(tracks=len(M.tracks), vias=len(M.vias), conflicts=bad)
