"""Sheath and guide-tube paths through the palm (Tendra Hand palm, 2026-12-03).

Every path is what a tube bender makes: straight - arc - straight - arc - straight, so it is easy to read,
check and build. Finger strands: a PTFE sheath from the socket under the knuckle plate (pointing down) to
its cell in the wrist sheath clamp (pointing down), using the largest bend radius that fits. Thumb strands:
the 6 that come down the cmc_rot axis run in bent steel guide tubes (R 5) from under the base to their
cells; the two cmc_rot strands leave the base's drum on the back side, roll over an idler each inside the
thenar block and go on as PTFE sheaths, like the fingers.

Run: uv run python hardware/cad/palm/routing.py   (--choose searches the finger blocks, --thumb the thumb cells)
Writes out/routes.json and prints the checks.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import params as P  # noqa: E402

OUT = Path(__file__).resolve().parent / "out"
DOWN = np.array((0.0, 0.0, -1.0))


def unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def angle(a, b) -> float:
    return math.acos(max(-1.0, min(1.0, float(np.dot(a, b)))))


# --- one bent tube -----------------------------------------------------------------------------------


@dataclass
class Bend:
    """A tube path: lead along d0, arc (r1) to direction m, straight L, arc (r2) to d1, tail along d1."""

    name: str
    kind: str  # "ptfe" or "steel"
    p0: np.ndarray  # start (tube end at the socket / thumb exit)
    d0: np.ndarray
    p1: np.ndarray  # end (top of the clamp cell)
    d1: np.ndarray
    r1: float
    r2: float
    lead: float = 0.0
    tail: float = 0.0  # straight continuation below p1 (through the clamp)
    m: np.ndarray = field(default_factory=lambda: DOWN.copy())
    L: float = 0.0
    a1: float = 0.0
    a2: float = 0.0
    ok: bool = True
    max_arc: float = math.radians(150)

    @property
    def od(self) -> float:
        return P.TUBE_OD if self.kind == "ptfe" else P.GUIDE_OD

    def solve(self) -> "Bend":
        q0 = self.p0 + self.d0 * self.lead
        m = unit(self.p1 - q0) if np.linalg.norm(self.p1 - q0) > 1e-9 else self.d0
        for _ in range(500):
            a1, a2 = angle(self.d0, m), angle(m, self.d1)
            t1, t2 = self.r1 * math.tan(a1 / 2), self.r2 * math.tan(a2 / 2)
            v = self.p1 - q0 - self.d0 * t1 - self.d1 * t2
            m_new = unit(v)
            if np.linalg.norm(m_new - m) < 1e-12:
                break
            m = unit(0.5 * m + 0.5 * m_new)
        self.m, self.a1, self.a2 = m, a1, a2
        self.L = float(np.linalg.norm(v) - t1 - t2)
        # a valid path: no negative straight, no arc turning back up past horizontal-ish (> 120 deg)
        self.ok = self.L >= -1e-6 and a1 <= self.max_arc and a2 <= self.max_arc
        return self

    def segments(self):
        """[(kind, data)] with kind 'line' (a, b) or 'arc' (start, mid, end, centre, r, angle)."""
        segs = []
        q = self.p0.copy()
        if self.lead > 1e-9:
            segs.append(("line", (q, q + self.d0 * self.lead)))
            q = q + self.d0 * self.lead
        q = self._arc(segs, q, self.d0, self.m, self.r1, self.a1)
        if self.L > 1e-6:
            segs.append(("line", (q, q + self.m * self.L)))
            q = q + self.m * self.L
        q = self._arc(segs, q, self.m, self.d1, self.r2, self.a2)
        if self.tail > 1e-9:
            segs.append(("line", (q, q + self.d1 * self.tail)))
        return segs

    @staticmethod
    def _arc(segs, q, d_in, d_out, r, a):
        if a < 1e-6:
            return q
        n = unit(d_out - np.dot(d_out, d_in) * d_in)
        c = q + r * n

        def at(phi):
            return c + r * (-n * math.cos(phi) + d_in * math.sin(phi))

        end = at(a)
        segs.append(("arc", (q, at(a / 2), end, c, r, a)))
        return end

    def points(self, step: float = 0.5) -> np.ndarray:
        pts = []
        for kind, d in self.segments():
            if kind == "line":
                a, b = d
                n = max(2, int(np.linalg.norm(b - a) / step) + 1)
                pts += [a + (b - a) * t for t in np.linspace(0, 1, n)]
            else:
                q, _, e, c, r, a = d
                n0 = unit(q - c)
                w = e - c
                dirn = unit(w - np.dot(w, n0) * n0)
                for t in np.linspace(0, 1, int(r * a / step) + 2):
                    pts.append(c + r * (n0 * math.cos(a * t) + dirn * math.sin(a * t)))
        return np.array(pts)

    def length(self) -> float:
        lt = self.lead + self.L + self.r1 * self.a1 + self.r2 * self.a2
        return float(lt)

    def turn_deg(self) -> float:
        return math.degrees(self.a1 + self.a2)


# --- inputs -----------------------------------------------------------------------------------------


def finger_starts() -> dict[str, np.ndarray]:
    """Socket bottom (where the sheath leaves the post, pointing down) for every finger strand."""
    out = {}
    for f in P.FINGERS:
        x_abd, _ = P.FINGER_ABD[f]
        zb = P.socket_bottom_z(f)
        for (j, side), (dx, y) in P.SOCKETS.items():
            out[f"{f}_{j}_{side}"] = np.array((x_abd + dx, y, zb))
    return out


def thumb_a1() -> np.ndarray:
    return unit(P.THUMB_A1)


def base_frame() -> dict[str, np.ndarray]:
    """Thumb base frame in the V1 world: P (CMC centre), a1 (cmc_rot axis), x = a2, y = a1 x a2; b0 = the
    back direction (world +Y) in the drum plane, lat0 = a1 x b0; t = the rot strands' departure direction
    (b0 turned ROT_DIR_BETA toward lat0), lat = a1 x t."""
    a1 = thumb_a1()
    x = unit(np.array(P.THUMB_A2) - np.dot(P.THUMB_A2, a1) * a1)
    b0 = unit(np.array((0.0, 1.0, 0.0)) - a1[1] * a1)
    lat0 = np.cross(a1, b0)
    be = math.radians(P.ROT_DIR_BETA)
    t = unit(math.cos(be) * b0 + math.sin(be) * lat0)
    return {"P": np.array(P.THUMB_P), "a1": a1, "x": x, "y": np.cross(a1, x), "b0": b0, "t": t,
            "lat": np.cross(a1, t)}


def rot_geometry() -> dict[str, dict[str, np.ndarray]]:
    """Per cmc_rot strand: drum tangent point T, idler centre c and axis, where the strand leaves the idler
    (E) and its direction there (dout), and where its PTFE sheath starts (p0, in a socket in the block)."""
    F = base_frame()
    a1, t, lat = F["a1"], F["t"], F["lat"]
    ri = P.ROT_IDLER
    phi = math.radians(P.ROT_WRAP_DEG)
    out = {}
    for side, sg in (("flex", -1.0), ("ext", 1.0)):
        h = P.ROT_LEVELS[side]
        T = F["P"] + h * a1 + sg * P.ROT_DRUM_R * lat
        c = T + ri["d"] * t - ri["r"] * a1
        dout = unit(math.cos(phi) * t - math.sin(phi) * a1)
        E = c + ri["r"] * (math.cos(phi) * a1 + math.sin(phi) * t)
        out[f"thumb_cmc_rot_{side}"] = {"T": T, "c": c, "axis": lat, "E": E, "dout": dout, "p0": E + 1.5 * dout}
    return out


def thumb_starts() -> dict[str, tuple[np.ndarray, np.ndarray]]:
    out = {}
    for name, (p, d) in P.THUMB_EXITS_V2.items():
        out[name] = (np.array(P.v1(p)), unit(d) if d is not None else -thumb_a1())
    for name, g in rot_geometry().items():
        out[name] = (g["p0"], g["dout"])
    return out


def rot_hardware_points(step: float = 0.4) -> list[tuple[np.ndarray, float]]:
    """(points, radius) of the cmc_rot hardware the other tubes must clear: the free strand from the drum to
    its idler (inside a slot of width ROT_SLOT) and the idler pocket (a disc)."""
    out = []
    ri = P.ROT_IDLER
    for g in rot_geometry().values():
        top = g["c"] + ri["r"] * thumb_a1()
        n = int(np.linalg.norm(top - g["T"]) / step) + 2
        out.append((np.linspace(g["T"], top, n), P.ROT_SLOT / 2))
        u = unit(top - g["c"])
        v = np.cross(g["axis"], u)
        disc = [g["c"] + r * (math.cos(q) * u + math.sin(q) * v) + w * g["axis"]
                for r in np.arange(0.0, ri["pocket_r"] + 1e-6, 1.0) for q in np.linspace(0, 2 * math.pi, 24)
                for w in (-ri["pocket_w"] / 2, 0.0, ri["pocket_w"] / 2)]
        out.append((np.array(disc), 0.0))
    return out


def hardware_gap(routes: dict[str, "Bend"]) -> dict[str, float]:
    """Smallest gap from every tube (except the two cmc_rot sheaths) to the cmc_rot hardware."""
    hw = rot_hardware_points()
    gaps = {}
    for n, b in routes.items():
        if "cmc_rot" in n:
            continue
        pts = tube_points(b)
        g = 99.0
        for hp, hr in hw:
            d = np.linalg.norm(pts[:, None, :] - hp[None, :, :], axis=-1).min()
            g = min(g, float(d) - hr - b.od / 2)
        gaps[n] = g
    return gaps


def bolt_access_dir(dx, dy) -> np.ndarray:
    """Direction of the hex key for the wrist screw at (dx, dy): params.BOLT_ACCESS (tilt, azimuth from +Y)."""
    tilt, az = (math.radians(a) for a in P.BOLT_ACCESS.get((dx, dy), (0.0, 0.0)))
    return np.array((math.sin(tilt) * math.sin(az), math.sin(tilt) * math.cos(az), math.cos(tilt)))


def back_y(z: float) -> float:
    """Outer back surface of the palm at height z (the cover's outer face)."""
    z0, z1 = P.BACK_SLOPE_Z
    if z <= z0:
        return P.BACK_Y
    if z >= z1:
        return P.KNUCKLE_BACK_Y
    return P.BACK_Y + (P.KNUCKLE_BACK_Y - P.BACK_Y) * (z - z0) / (z1 - z0)


def key_length(dx, dy) -> float:
    """Key channel length: from 2 mm above the base to where the key leaves through the open back, + 2 mm.
    The channel must stop there, or it drills into the knuckle posts above (it did, 2026-12-04)."""
    d = bolt_access_dir(dx, dy)
    p0 = np.array((P.WRIST_X + dx, P.WRIST_Y + dy, P.Z_BASE + P.BASE_T + 2.0))
    for s in np.arange(0.0, 60.0, 0.25):
        q = p0 + s * d
        if q[1] > back_y(q[2]) - P.COVER_T + P.BOLT_KEY_D / 2:
            return float(s) + 2.0
    raise ValueError(f"key path of the screw at {(dx, dy)} never leaves through the open back")


def cell_xy(col: int, row: int) -> np.ndarray:
    """Clamp cell centre: a GRID_NX x GRID_NY grid under the wrist centre (col along X, row along Y from the palm)."""
    z = P.WRIST_Z + P.CLAMP_TOP_DZ
    nx, ny = P.GRID_NX, P.GRID_NY
    return np.array((P.WRIST_X + (col - (nx - 1) / 2) * P.CELL_PITCH, P.WRIST_Y + (row - (ny - 1) / 2) * P.CELL_PITCH, z))


def cells() -> np.ndarray:
    return np.array([cell_xy(c, r) for c in range(P.GRID_NX) for r in range(P.GRID_NY)])


# Finger blocks: name -> (col0, row0, shape). Shape "v" = 2 cols x 3 rows (the socket grid as it is, a flat
# ribbon); shape "h" = 3 cols x 2 rows (the ribbon turns a quarter turn on its way down; `turn` picks how).
BLOCKS = P.FINGER_BLOCKS


def block_cells(block) -> list[tuple[int, int]]:
    c0, r0, shape = block[:3]
    if shape == "v":
        return [(c0 + i, r0 + j) for i in range(2) for j in range(3)]
    if shape == "l":
        return [(c0 + i, r0) for i in range(6)]
    return [(c0 + i, r0 + j) for i in range(3) for j in range(2)]


def finger_cells(finger: str, block, turn: int | None = None) -> dict[str, np.ndarray]:
    """A finger's 2 x 3 socket grid onto its block of cells. "v": same orientation (a flat ribbon). "h": the
    socket's row index (along Y) becomes the column (along X), and dx (the socket column) becomes the row;
    `turn` (0..3) flips either of them, so the twist can go the gentle way."""
    if isinstance(block, str):
        block = BLOCKS[block]
    c0, r0, shape = block[:3]
    if turn is None:
        turn = block[3] if len(block) > 3 else 0
    ys = sorted({y for _, y in P.SOCKETS.values()})
    out = {}
    for (j, side), (dx, y) in P.SOCKETS.items():
        i_x, i_y = (0 if dx < 0 else 1), ys.index(y)
        if shape == "v":
            col, row = c0 + i_x, r0 + i_y
        elif shape == "l":  # one row of six: the socket pairs side by side, `turn` 1 reverses their order
            k = (2 - i_y if turn & 1 else i_y) * 2 + (1 - i_x if turn & 2 else i_x)
            col, row = c0 + k, r0
        else:
            col = c0 + (2 - i_y if turn & 1 else i_y)
            row = r0 + (1 - i_x if turn & 2 else i_x)
        out[f"{finger}_{j}_{side}"] = cell_xy(col, row)
    return out


# --- routing ---------------------------------------------------------------------------------------


TAIL = P.CLAMP_TOP_DZ - 5.0  # sheath drawn on down to 5 mm above the wrist centre (through the clamp)


def s_curve(name, p0, p1, r1, r2) -> Bend:
    """Exact planar S from p0 (pointing down) to p1 (pointing down): arc r1, straight, arc r2.
    Both arcs turn by the same angle; solved in closed form."""
    b = Bend(name, "ptfe", p0, DOWN, p1, DOWN, r1, r2, tail=TAIL, max_arc=math.radians(90.0))
    dv = p1[:2] - p0[:2]
    d, h = float(np.linalg.norm(dv)), float(p0[2] - p1[2])
    rs = r1 + r2
    if d < 1e-9:
        b.m, b.a1, b.a2, b.L, b.ok = DOWN.copy(), 0.0, 0.0, h, True
        return b
    hv = np.array((dv[0] / d, dv[1] / d, 0.0))
    # (d - rs) cos t - h sin t = -rs  ->  A cos t + B sin t = C
    A, B, C = d - rs, -h, -rs
    rho, phi = math.hypot(A, B), math.atan2(B, A)
    if abs(C) > rho * (1 + 1e-6):
        b.ok = False
        return b
    cands = [phi + s * math.acos(max(-1.0, min(1.0, C / rho))) for s in (1, -1)]
    best = None
    for t in cands:
        t = (t + math.pi) % (2 * math.pi) - math.pi
        if -1e-9 <= t <= math.pi / 2 + 1e-9:
            L = (h - rs * math.sin(t)) / math.cos(t) if math.cos(t) > 1e-6 else d - rs
            if best is None or L > best[1]:
                best = (t, L)
    if best is None:
        b.ok = False
        return b
    t, L = best
    b.m = DOWN * math.cos(t) + hv * math.sin(t)
    b.a1 = b.a2 = t
    b.L = L
    b.ok = L >= -1e-6
    return b


def ribbon_radius(d: float, h: float) -> float:
    """Largest centreline radius of an S with offset d and drop h (arcs <= 90 deg, straight >= 0)."""
    if d < 1e-9:
        return P.R_MAX_PTFE
    if d >= h:
        return 0.999 * h / 2
    t = 2 * math.atan2(d, h)
    return min(P.R_MAX_PTFE, 0.999 * h / (2 * math.sin(t)))


def route_guide(name, p0, d0, cell) -> Bend:
    if "cmc_rot" in name:  # PTFE sheath from its socket in the thenar block: the largest radius that fits
        for r in (60.0, 45.0, 35.0, 28.0, 22.0, 18.0, P.R_MIN_PTFE):
            b = Bend(name, "ptfe", p0, d0, cell, DOWN, r, r, lead=P.SOCKET_DEPTH, tail=TAIL).solve()
            if b.ok:
                return b
        return b
    return Bend(name, "steel", p0, d0, cell, DOWN, P.R_GUIDE, P.R_GUIDE, lead=P.GUIDE_LEAD).solve()


def route_finger(f: str, block, drop: float | None = None, turn: int | None = None) -> dict[str, Bend]:
    """A finger's six sheaths as a ribbon: parallel offset curves of one centreline S. A tube offset by
    delta along the bend direction gets radius R - delta on the first arc and R + delta on the second."""
    fs = finger_starts()
    drop = P.RIBBON_DROP.get(f, 0.0) if drop is None else drop
    cell = {n: c + (0, 0, drop) for n, c in finger_cells(f, block, turn).items()}
    names = [n for n in fs if n.startswith(f + "_")]
    c0 = np.mean([fs[n] for n in names], axis=0)
    c1 = np.mean([cell[n] for n in names], axis=0)
    dv = c1[:2] - c0[:2]
    d, h = float(np.linalg.norm(dv)), float(c0[2] - c1[2])
    hv = dv / d if d > 1e-9 else np.array((1.0, 0.0))
    deltas = {n: float(np.dot(fs[n][:2] - c0[:2], hv)) for n in names}
    r = ribbon_radius(d, h)
    shape = (BLOCKS[block] if isinstance(block, str) else block)[2]
    out = {}
    for n in names:
        b = s_curve(n, fs[n], cell[n], r - deltas[n], r + deltas[n])
        if shape in ("h", "l") or min(b.r1, b.r2) < P.R_MIN_PTFE - 1e-6 or not b.ok:
            # the socket grid (SOCKET_PITCH) is wider than the clamp grid (CELL_PITCH), so a tight ribbon can't
            # keep R -+ delta above the minimum: this tube takes its own S with equal arcs, as large as fits
            # (its neighbours stay nearly parallel; clearances are checked afterwards)
            dv_n = cell[n][:2] - fs[n][:2]
            rr = ribbon_radius(float(np.linalg.norm(dv_n)), float(fs[n][2] - cell[n][2]))
            b = s_curve(n, fs[n], cell[n], rr, rr)
        b.tail = TAIL + drop
        b.ok = b.ok and min(b.r1, b.r2) >= P.R_MIN_PTFE - 1e-6
        out[n] = b
    return out


def route_thumb(used: list[np.ndarray] | None = None, others: dict[str, Bend] | None = None) -> dict[str, Bend]:
    """Thumb guides onto their cells (params.THUMB_ASSIGN, found by choose_thumb)."""
    ts = thumb_starts()
    return {n: route_guide(n, ts[n][0], ts[n][1], cell_xy(*P.THUMB_ASSIGN[n])) for n in ts}


def choose_thumb(fingers: dict[str, Bend]) -> tuple[float, dict]:
    """Exhaustive search (branch and bound) over the thumb strands' cells among params.THUMB_CELLS: maximise the
    worst wall gap to each other and to the finger sheaths. A PTFE run that turns back upward (a bend > 90 deg)
    is not allowed."""
    ts = thumb_starts()
    names = sorted(ts, key=lambda n: "cmc_rot" in n)
    cand = list(P.THUMB_CELLS)
    G = {(n, c): route_guide(n, ts[n][0], ts[n][1], cell_xy(*c)) for n in names for c in cand}
    fg = {}
    for k, g in G.items():
        bad = not g.ok or (g.kind == "ptfe" and max(g.a1, g.a2) > np.pi / 2 + 1e-6)
        rows = [(-99.0,)] if bad else [r for r in clearances({**fingers, k[0]: g}) if k[0] in (r[1], r[2])]
        fg[k] = rows[0][0] if rows else 9.0
    pc: dict = {}
    best: list = [-99.0, None]

    def dfs(i, used, assign, worst):
        if worst <= best[0]:
            return
        if i == len(names):
            best[0], best[1] = worst, dict(assign)
            return
        n = names[i]
        opts = []
        for c in cand:
            if c in used:
                continue
            w = min(worst, fg[(n, c)])
            for m, cm in assign.items():
                key = (n, c, m, cm)
                if key not in pc:
                    rows = clearances({n: G[(n, c)], m: G[(m, cm)]})
                    pc[key] = rows[0][0] if rows else 9.0
                w = min(w, pc[key])
                if w <= best[0]:
                    break
            opts.append((w, c))
        for w, c in sorted(opts, reverse=True):
            assign[n] = c
            dfs(i + 1, used | {c}, assign, w)
            del assign[n]

    dfs(0, frozenset(), {}, 9.0)
    return best[0], best[1]


def route_all(block_map: dict[str, str] | None = None) -> dict[str, Bend]:
    block_map = block_map or P.BLOCK_MAP
    out = {}
    for f in P.FINGERS:
        out.update(route_finger(f, block_map[f]))
    out.update(route_thumb())
    return out


def choose_layout():
    """Try every way of giving the finger blocks to the fingers; print the best by tube clearance."""
    import itertools

    cache = {(f, b): route_finger(f, b) for f in P.FINGERS for b in BLOCKS}
    results = []
    for perm in itertools.permutations(BLOCKS, 4):
        bm = dict(zip(P.FINGERS, perm))
        routes = {}
        for f in P.FINGERS:
            routes.update(cache[(f, bm[f])])
        if not all(b.ok for b in routes.values()):
            continue
        rows = clearances(routes)  # finger ribbons only; the thumb guides are optimised afterwards
        worst = rows[0][0] if rows else 9.0
        nbad = sum(1 for r in rows if r[0] < 0.3)
        results.append((nbad, -worst, bm))
    results.sort(key=lambda r: (r[0], r[1]))
    for nbad, w, bm in results[:8]:
        print(f"bad {nbad:2d}  worst {-w:5.2f}  {bm}")
    return results[0][2]


# --- checks ----------------------------------------------------------------------------------------


_PTS: dict = {}


def tube_points(b: Bend) -> np.ndarray:
    key = (b.name, tuple(np.round(b.p1, 4)), round(b.r1, 4), round(b.r2, 4))
    if key not in _PTS:
        _PTS[key] = b.points(0.4)
    return _PTS[key]


def clearances(routes: dict[str, Bend], z_ignore_below: float | None = None):
    """Smallest wall-to-wall gap between every pair of tubes (above the clamp), worst first."""
    if z_ignore_below is None:
        z_ignore_below = P.WRIST_Z + P.CLAMP_TOP_DZ + 0.5
    names = list(routes)
    pts = []
    for n in names:
        p = tube_points(routes[n])
        pts.append(p[p[:, 2] > z_ignore_below])
    lo = [p.min(0) for p in pts]
    hi = [p.max(0) for p in pts]
    rows = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            if np.any(lo[i] > hi[j] + 3) or np.any(lo[j] > hi[i] + 3):
                continue
            dm = np.linalg.norm(pts[i][:, None, :] - pts[j][None, :, :], axis=-1)
            k = np.unravel_index(np.argmin(dm), dm.shape)
            if dm[k] > 4.0:
                continue
            m = k[0]
            gap = dm[k] - (routes[names[i]].od + routes[names[j]].od) / 2
            rows.append((gap, names[i], names[j], pts[i][m]))
    return sorted(rows, key=lambda r: r[0])


def mount_axis():
    p = np.array(P.THUMB_P)
    return p, thumb_a1()


def dist_to_mount(pts: np.ndarray) -> np.ndarray:
    """Distance from points to the thumb mount housing surface (negative = inside)."""
    p, a = mount_axis()
    v = pts - p
    s = v @ a
    radial = np.linalg.norm(v - np.outer(s, a), axis=1)
    z0, z1 = P.SLEEVE_END - 6.0, P.BLOCK_TOP + 30.0  # bearing bore + strand fan, and the base above it
    r = P.BEARING["od"] / 2 + 1.2  # bearing bore + 1.2 mm wall
    inside_s = (s > z0) & (s < z1)
    d = np.where(inside_s, radial - r, 99.0)
    return d


def report(routes: dict[str, Bend]) -> dict:
    rows = []
    for n, b in routes.items():
        pts = b.points(0.5)
        dm = float(dist_to_mount(pts).min()) if b.kind == "ptfe" else None
        rows.append(
            {
                "name": n,
                "kind": b.kind,
                "ok": bool(b.ok),
                "r1": round(b.r1, 2),
                "r2": round(b.r2, 2),
                "straight": round(b.L, 2),
                "turn_deg": round(b.turn_deg(), 1),
                "length": round(b.length(), 1),
                "mount_gap": None if dm is None else round(dm, 2),
                "x_range": [round(float(pts[:, 0].min()), 1), round(float(pts[:, 0].max()), 1)],
                "y_range": [round(float(pts[:, 1].min()), 1), round(float(pts[:, 1].max()), 1)],
            }
        )
    return rows


def to_json(routes: dict[str, Bend]) -> dict:
    def f(v):
        return [round(float(x), 4) for x in v]

    data = {
        "source": "hardware/cad/palm/routing.py",
        "units": "mm, V1 world frame",
        "clamp_top_z": P.WRIST_Z + P.CLAMP_TOP_DZ,
        "strands": [],
    }
    for n, b in routes.items():
        segs = []
        for kind, d in b.segments():
            if kind == "line":
                segs.append({"line": [f(d[0]), f(d[1])]})
            else:
                segs.append({"arc": [f(d[0]), f(d[1]), f(d[2])], "r": round(d[4], 3)})
        data["strands"].append(
            {
                "name": n,
                "kind": b.kind,
                "od": b.od,
                "start": f(b.p0),
                "cell": f(b.p1),
                "r_min": round(min(b.r1, b.r2), 2),
                "turn_deg": round(b.turn_deg(), 1),
                "length": round(b.length(), 2),
                "segments": segs,
            }
        )
    return data


def main():
    if "--choose" in sys.argv:
        choose_layout()
        return
    if "--thumb" in sys.argv:
        fingers = {}
        for f in P.FINGERS:
            fingers.update(route_finger(f, P.BLOCK_MAP[f]))
        w, a = choose_thumb(fingers)
        print(f"best worst gap {w:.2f}:", a)
        return
    routes = route_all()
    OUT.mkdir(exist_ok=True)
    (OUT / "routes.json").write_text(json.dumps(to_json(routes), indent=1))
    print(f"{'strand':26s} {'kind':5s} ok   r1    r2   straight turn  len   mount  x-range")
    for r in report(routes):
        print(
            f"{r['name']:26s} {r['kind']:5s} {'Y' if r['ok'] else 'NO':3s} {r['r1']:5.1f} {r['r2']:5.1f} "
            f"{r['straight']:7.1f} {r['turn_deg']:5.0f} {r['length']:5.0f} {str(r['mount_gap']):6s} {r['x_range']}"
        )
    rows = clearances(routes)
    print("\nclosest tube pairs (wall gap mm):")
    for g, a, b, p in rows[:12]:
        print(f"  {g:6.2f}  {a} / {b}  at {np.round(p, 1)}")
    touch = [r for r in rows if P.TOUCH_OK <= r[0] < 0.0]
    clash = [r for r in rows if r[0] < P.TOUCH_OK]
    print(f"touching (accepted, >= {P.TOUCH_OK} mm): {len(touch)}   clashes: {len(clash)}")
    hg = sorted(hardware_gap(routes).items(), key=lambda kv: kv[1])
    print("closest tubes to the cmc_rot strands / idlers (mm):", [(n, round(g, 2)) for n, g in hg[:4]])


if __name__ == "__main__":
    main()
