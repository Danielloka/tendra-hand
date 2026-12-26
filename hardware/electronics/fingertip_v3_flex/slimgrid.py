"""Touch grid of the slim board (TENDRA_BOARD=slim), which bends both ways. Used by layout.py.

Above row 3 one slit splits the sheet into two petals, so it can follow the finger sideways and along at once. Each of the 7 upper
rows is then two halves. Each half has its own return on the back; the halves meet below the grid, on their way to the arm, UNDER THE
COVERLAY. Never join them between the rows: bare lines under the film gave ghost touches of tens of percent (V3.4S, 2026-12-26). Drawn as on the finger (straight), then bent as the petals lie flat (slim.py: petal()).
Lines and gaps here are 0.09 (JLC flex, 12 um copper: 3 mil = 0.076 is their usual limit).
"""

import json
import math
from pathlib import Path

import numpy as np

W, C, V = 0.09, 0.09, 0.175  # line, gap, via radius
MID, SLIT = 0.45, 0.10  # half of the bare stripe between the petals; half slit
HIGH, TOP4 = 1.4286, 14.738  # height of rows 4-10; where row 4 starts (just below the slit's end)
BASE, STEP = 6.90, 0.31  # level of row 10's line below the grid, then one level per row (a via beside a line fits)
LOW = (TOP4 - (BASE + 6 * STEP + 0.30)) / 4  # rows 0-3 share what is left
SLOTS = {1: (9, 5), 2: (7, 4), 3: (10, 8, 6), 5: (10, 8, 6), 6: (9, 5), 7: (7, 4)}  # returns between the columns, from the tip down
SIDE, WIDE = 0.19, 0.32  # a line's place beside the middle of its slot: usual, beside a via
M = None
T = json.loads((Path(__file__).resolve().parents[2] / "cad/fingertip_slim/out/board.json").read_text())
PET = T["petal"]
PX = (4.6 - MID) / 4


def slot(k):
    return 0.0 if k == 4 else math.copysign(MID + abs(k - 4) * PX, k - 4)


def col(j):
    return -MID - (3.5 - j) * PX if j < 4 else MID + (j - 3.5) * PX


def height(i):
    return LOW if i < 4 else HIGH


def row(i):
    return TOP4 + (i - 4) * height(i)


def cen(i):
    return row(i) + height(i) / 2


def exit_(i):
    """Where a lower row leaves to the side: row 3 at its lower bar, so that the strip stays narrow."""
    return row(3) + M.GAP_R / 2 + 0.06 if i == 3 else cen(i)


def level(i):
    """Where row i's two halves meet and go on to the arm (rows 4-10)."""
    return BASE + (10 - i) * STEP


def place(a, s):
    """Place on the finger (straight stripes) -> flat board."""
    t = s + T["shift"]
    if t <= PET["start"]:
        return a, s
    f = lambda k: float(np.interp(t, PET["t"], PET[k]))  # noqa: E731
    d, q = abs(a) - PET["xc"], f("turn")
    return math.copysign(f("u") + d * math.cos(q), a), f("s") - d * math.sin(q) - T["shift"]


def tr(net, layer, pts, w=W):
    out = [place(*pts[0])]
    for p, q in zip(pts, pts[1:]):
        up = max(p[1], q[1]) + T["shift"] > PET["start"]
        n = max(1, math.ceil(math.dist(p, q) / 0.4)) if up else 1
        out += [place(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n) for k in range(1, n + 1)]
    M.tr(net, layer, out, w)


def via(net, a, s):
    M.via(net, *place(a, s))


def draw(m):
    global M
    M = m
    nr, nc, ring, half = m.NR, m.NC, m.RING, m.GAP_R / 2 + m.RING / 2
    for i in range(nr):
        lo, hi = row(i) + half, row(i) + height(i) - half
        inner = MID + 0.015
        sides = [(-4.585, 4.585)] if i < 4 else [(-4.585, -inner), (inner, 4.585)]
        for a, b in sides:
            tr(f"R{i}", "F", [(a, lo), (b, lo), (b, hi), (a, hi), (a, lo)], ring)
        for k in range(1, nc):
            if k != 4:
                tr(f"R{i}", "F", [(slot(k), lo + 0.015), (slot(k), hi - 0.015)], 0.15)
            elif i < 4:
                for g in (-inner, inner):
                    tr(f"R{i}", "F", [(g, lo), (g, hi)], ring)
        size = [round(PX - 0.15 - 2 * m.GAP_D, 3), round(height(i) - m.GAP_R - 2 * ring - 2 * m.GAP_D, 3)]
        for j in range(nc):
            u, s = place(col(j), cen(i))
            t = float(np.interp(cen(i) + T["shift"], PET["t"], PET["turn"])) if i > 3 else 0.0
            m.pads.append(dict(ref="GRID", num=f"{i}_{j}", net=f"C{j}", at=[round(u, 4), round(s, 4)], size=size, r=0.25, turn=round(-math.copysign(math.degrees(t), u), 3)))
            via(f"C{j}", col(j), cen(i))
    for j in range(nc):
        tr(f"C{j}", "B", [(col(j), cen(nr - 1)), (col(j), cen(0))])
    # returns: each line's place across its slot, level by level; it moves over in 45 degree steps
    for k, rows in SLOTS.items():
        A, B, D = rows[0], rows[1], (rows[2] if len(rows) > 2 else None)
        lv = {n: [] for n in rows}  # (s, offset)
        start = {n: row(n) + 0.30 for n in rows}
        lv[A] += [(start[A], 0.0), (start[B], -WIDE)]
        lv[B].append((start[B], 0.0))
        if D:
            lv[A].append((start[D], -WIDE))
            lv[B].append((start[D], WIDE))
            lv[D].append((start[D], 0.0))
        for n in rows:  # beside the column vias
            lv[n] += [(cen(i), -SIDE if n == A else (SIDE if D else 0.1) if n == B else 0.0) for i in range(nr) if cen(i) < start[n]]
        for n in rows:  # below the grid: each one's via in the middle, the others beside it
            lv[n].append((level(n), 0.0))
            for q in rows:
                if level(q) < level(n):
                    lv[q].append((level(n), -WIDE if q == A else WIDE))
        for n in rows:
            q = sorted(lv[n], reverse=True)
            pts = [(slot(k) + q[0][1], q[0][0])]
            for (s0, a), (s1, b) in zip(q, q[1:]):
                # two neighbours moving the same way: the front one first, or they come too close on the slope
                keep = 0.27 if (n == A and abs(b) < abs(a)) or (n == D and abs(b) > abs(a)) else 0.13
                keep = min(keep, max(0.0, s0 - s1 - abs(a - b) - 0.1))
                if abs(a - b) > 1e-9:
                    pts += [(slot(k) + a, s0 - keep), (slot(k) + b, s0 - keep - abs(a - b))]
                pts.append((slot(k) + b, s1))
            tr(f"R{n}", "B", pts)
            via(f"R{n}", slot(k), start[n])
            via(f"R{n}", slot(k), level(n))
    for n in range(4, nr):
        ks = [k for k, rows in SLOTS.items() if n in rows]
        M.to_arm(f"R{n}", "F", [(slot(min(ks)), level(n)), (4.9, level(n))], W)


def ends():
    return T["s1"] - T["shift"], row(4) + 0.205  # top of the sheet, bottom of the slit


def ribbon(a0, a1, s0, s1, n=60):
    """Flat outline of a stripe between a0 < a1 (same sign) from s0 to s1."""
    from shapely.geometry import Polygon

    s = np.linspace(s0, s1, n)
    return Polygon([place(a0, q) for q in s] + [place(a1, q) for q in s[::-1]])


def shape(low, h, st):
    """The outline: below the slit as drawn, above it two petals."""
    from shapely.geometry import Point, box
    from shapely.ops import unary_union

    top, root = ends()
    cut = T["petal"]["start"] - T["shift"]
    q = unary_union([box(-h, cut - 1, h, cut), ribbon(0.0, h, cut - 0.01, top), ribbon(-h, -1e-9, cut - 0.01, top)])
    # the V between the petals, closed or open, then the slit itself
    s = np.linspace(root + SLIT, top + 1, 60)
    from shapely.geometry import Polygon

    v = Polygon([place(SLIT, k) for k in s] + [place(-SLIT, k) for k in s[::-1]])
    q = q.difference(v).difference(Point(0, root + SLIT).buffer(SLIT, 16))
    q = q.buffer(-0.12).buffer(0.12, 16)
    q = max(getattr(q, "geoms", [q]), key=lambda g: g.area).simplify(0.002).difference(box(-9, 0, 9, cut - 0.5))
    # everything else exactly as drawn: copper there keeps 0.300 to the edge
    q = unary_union([low.difference(box(-9, cut - 0.5, 9, 99)), *getattr(q, "geoms", [q])]).buffer(0.0005, join_style="mitre")
    p = [c for c in max(getattr(q, "geoms", [q]), key=lambda g: g.area).exterior.coords][:-1]
    keep = [p[0]]
    for c in p[1:]:  # no crumbs: KiCad reads two points closer than this as an open outline
        if math.dist(c, keep[-1]) > 0.02 and math.dist(c, p[0]) > 0.02:
            keep.append(c)
    return Polygon(keep)


def window():
    """The one coverlay opening over the grid, flat."""
    from shapely.geometry import box
    from shapely.ops import unary_union

    lo, hi, cut = row(0) + 0.03, row(10) + HIGH - 0.03, T["petal"]["start"] - T["shift"]
    q = unary_union([box(-4.65, lo, 4.65, cut), ribbon(0.0, 4.65, cut - 0.01, hi), ribbon(-4.65, -1e-9, cut - 0.01, hi)])
    q = max(getattr(q, "geoms", [q]), key=lambda g: g.area)
    from shapely.geometry import Polygon

    return [[round(a, 4), round(b, 4)] for a, b in Polygon(q.exterior).simplify(0.004).exterior.coords[:-1]]


def cells():
    """For the 3D view: place on the finger (across, along), size of every cell."""
    return [[round(col(j), 4), round(cen(i) + T["shift"], 4), round(PX, 4), height(i)] for i in range(M.NR) for j in range(M.NC)]


def strays(data):
    """Row copper that lies bare under the film away from its own cells: each one is a ghost touch. Must be empty."""
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union

    win, out = Polygon(data["window"]), []
    at = {p["num"]: p["at"] for p in data["pads"]}
    # each row's own band: its two halves and the stripe between them, half a cell high
    own = {i: unary_union([LineString([at[f"{i}_{a}"], at[f"{i}_{b}"]]).buffer(0.64, cap_style="square") for a, b in ((0, 3), (3, 4), (4, 7))]) for i in range(11)}
    for net, g in [(t["net"], LineString(t["pts"]).buffer(t["w"] / 2)) for t in data["tracks"] if t["layer"] == "F"] + [(v["net"], Point(v["at"]).buffer(V)) for v in data["vias"]]:
        bare = g.intersection(win)
        if bare.area > 1e-4 and not net.startswith("C") and not (net[0] == "R" and net[1:].isdigit() and own[int(net[1:])].contains(bare)):
            out.append([net, [round(c, 2) for c in bare.bounds]])
    return out
