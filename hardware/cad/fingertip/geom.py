"""Pure geometry of the sensing fingertip (numpy only, no CadQuery), shared by fingertip.py and the tests.

2D work happens in the YZ plane (the finger's side view): points are (y, z). 3D points are (x, y, z).
Everything is derived from params.py, so changing a magnet, chip or board size moves the whole stack.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import importlib.util
import os
import sys
from pathlib import Path

import numpy as np


def _load_params():
    """Load the sibling params.py under a unique name (the palm and wrist also have a params module); one module
    per version, so a test can load the TT5 and the v2 geometry side by side (TENDRA_TIP picks the version)."""
    name = "fingertip_params_" + os.environ.get("TENDRA_TIP", "tt5").strip().lower()
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name("params.py"))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return sys.modules[name]


P = _load_params()

# --------------------------------------------------------------------------------------------------
# small 2D helpers
# --------------------------------------------------------------------------------------------------


def unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def line_x_line(p1, d1, p2, d2) -> np.ndarray:
    """Intersection of two 2D lines p + s d."""
    p1, d1, p2, d2 = (np.asarray(a, float) for a in (p1, d1, p2, d2))
    a = np.array([d1, -d2]).T
    s = np.linalg.solve(a, p2 - p1)
    return p1 + s[0] * d1


@dataclass
class Seg:
    """A profile segment: a line (p0 -> p1) or an arc (p0 -> mid -> p1, centre c, radius r)."""

    kind: str
    p0: np.ndarray
    p1: np.ndarray
    mid: np.ndarray | None = None
    c: np.ndarray | None = None
    r: float = 0.0


def fillet_polygon(verts, radii) -> list[Seg]:
    """Closed polygon (list of 2D points) with a tangent round of radii[i] at vertex i (0 = sharp)."""
    n = len(verts)
    v = [np.asarray(p, float) for p in verts]
    corners = []  # per vertex: (t_in, t_out, mid, centre, r) or a sharp point
    for i in range(n):
        a, b, c = v[i - 1], v[i], v[(i + 1) % n]
        r = radii[i]
        if r <= 0:
            corners.append((b, b, None, None, 0.0))
            continue
        u1, u2 = unit(a - b), unit(c - b)
        phi = 0.5 * math.acos(float(np.clip(np.dot(u1, u2), -1.0, 1.0)))
        d = r / math.tan(phi)
        if d > min(np.linalg.norm(a - b), np.linalg.norm(c - b)) + 1e-9:
            raise ValueError(f"round r={r} does not fit at vertex {i} {b}")
        bis = unit(u1 + u2)
        centre = b + bis * (r / math.sin(phi))
        mid = centre - bis * r
        corners.append((b + d * u1, b + d * u2, mid, centre, r))
    segs: list[Seg] = []
    for i in range(n):
        t_in, t_out, mid, centre, r = corners[i]
        if r > 0:
            segs.append(Seg("arc", t_in, t_out, mid, centre, r))
        nxt = corners[(i + 1) % n][0]
        edge = v[(i + 1) % n] - v[i]
        if np.dot(nxt - t_out, edge) < -1e-9:
            raise ValueError(f"rounds at vertices {i} and {(i + 1) % n} overlap (edge too short)")
        if np.linalg.norm(nxt - t_out) > 1e-9:
            segs.append(Seg("line", t_out, nxt))
    return segs


def dist_to_segs(p, segs) -> float:
    """Distance from a 2D point to a profile."""
    p = np.asarray(p, float)
    best = 1e9
    for s in segs:
        if s.kind == "line":
            d = s.p1 - s.p0
            t = float(np.clip(np.dot(p - s.p0, d) / np.dot(d, d), 0.0, 1.0))
            best = min(best, float(np.linalg.norm(p - (s.p0 + t * d))))
        else:
            # arc: closest point is the radial projection if it lies within the arc, else an end point
            a0 = math.atan2(*(s.p0 - s.c)[::-1])
            a1 = math.atan2(*(s.p1 - s.c)[::-1])
            am = math.atan2(*(s.mid - s.c)[::-1])
            ap = math.atan2(*(p - s.c)[::-1])

            def between(x, lo, hi, m):
                # is angle x on the arc lo -> hi that passes through m
                def norm(t):
                    return (t - lo) % (2 * math.pi)

                return norm(x) <= norm(hi) if norm(m) <= norm(hi) else norm(x) >= norm(hi)

            if between(ap, a0, a1, am):
                best = min(best, abs(float(np.linalg.norm(p - s.c)) - s.r))
            else:
                best = min(best, float(np.linalg.norm(p - s.p0)), float(np.linalg.norm(p - s.p1)))
    return best


def point_in_polygon(p, poly) -> bool:
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def sample_segs(segs, step=0.2) -> np.ndarray:
    """Points along a profile (for inside tests and plots)."""
    pts = []
    for s in segs:
        if s.kind == "line":
            n = max(2, int(np.linalg.norm(s.p1 - s.p0) / step) + 1)
            pts += [s.p0 + (s.p1 - s.p0) * t for t in np.linspace(0, 1, n)[:-1]]
        else:
            a0 = math.atan2(*(s.p0 - s.c)[::-1])
            am = math.atan2(*(s.mid - s.c)[::-1])
            a1 = math.atan2(*(s.p1 - s.c)[::-1])
            da1 = (am - a0 + math.pi) % (2 * math.pi) - math.pi
            da2 = (a1 - am + math.pi) % (2 * math.pi) - math.pi
            sweep = da1 + da2
            n = max(3, int(abs(sweep) * s.r / step) + 1)
            pts += [
                s.c + s.r * np.array([math.cos(a0 + sweep * t), math.sin(a0 + sweep * t)])
                for t in np.linspace(0, 1, n)[:-1]
            ]
    return np.array(pts)


# --------------------------------------------------------------------------------------------------
# the sensor stack
# --------------------------------------------------------------------------------------------------

TAU = math.radians(P.TIP_TILT_DEG)
N_TIP = np.array([-math.sin(TAU), math.cos(TAU)])  # tip taxel normal (y, z), outward
T_TIP = np.array(
    [math.cos(TAU), math.sin(TAU)]
)  # along the tip board, away from the fold (toward the back)

# Pad stack along -Y (outer surface -> board bottom = pocket floor)
Y_MAG_OUT = P.Y_PAD_OUT + P.MAG_COVER  # magnet outer face
Y_MAG_IN = Y_MAG_OUT + P.MAG_T
Y_CHIP_TOP = Y_MAG_IN + P.SOFT_GAP
Y_BOARD_TOP = Y_CHIP_TOP + P.PAD_CHIP[2]
Y_FLOOR = Y_BOARD_TOP + P.PAD_BOARD[2]  # pad pocket floor (board bottom)
PAD_BOARD_Z1 = P.PAD_BOARD_Z0 + P.PAD_BOARD[1]
STACK_DEPTH_PAD = Y_FLOOR - P.Y_PAD_OUT
STACK_DEPTH_TIP = P.MAG_COVER + P.MAG_T + P.SOFT_GAP + P.TIP_CHIP[2] + P.TIP_BOARD[2]

# Fold: the flex wraps the core's rounded corner between the pad floor and the tip floor (turn = 90 - tilt)
TURN = math.pi / 2 - TAU
R_CORNER = P.FLEX_BEND_R - P.NECK_BAND[1]  # core floor corner (the raised band on it has FLEX_BEND_R)
FOLD_TAN = R_CORNER * math.tan(TURN / 2)  # tangent length of the corner round
QB = np.array(
    [Y_FLOOR, PAD_BOARD_Z1 + P.FLEX_STRAIGHT + FOLD_TAN]
)  # floor planes meet here (sharp corner)
S_TIP_BOARD0 = FOLD_TAN + P.FLEX_STRAIGHT  # tip board fold-side edge, along T_TIP from QB
S_TIP_CHIP = S_TIP_BOARD0 + P.TIP_CHIP_FROM_EDGE
S_TIP_BOARD1 = S_TIP_BOARD0 + P.TIP_BOARD[1]
S_TIP_CUT = S_TIP_BOARD1 + P.TIP_CUT_CLR  # core step wall past the tip board
TIP_AXIS0 = QB + S_TIP_CHIP * T_TIP  # tip chip axis at the tip floor (board bottom)
TIP_SURF = TIP_AXIS0 + STACK_DEPTH_TIP * N_TIP  # outer skin point over the tip taxel (S)


def tip_point(depth_from_floor: float, s: float = S_TIP_CHIP) -> np.ndarray:
    """(y, z) at height `depth_from_floor` above the tip floor plane, `s` along the board from QB."""
    return QB + s * T_TIP + depth_from_floor * N_TIP


# --------------------------------------------------------------------------------------------------
# outer profile (side view): pad line, tip face through S, top, back bevel, back
# --------------------------------------------------------------------------------------------------

R_MAG = P.MAG_D / 2
# Tip face must stay flat for R_MAG + margin on both sides of S before a round starts.
A_V3 = R_MAG + P.TIP_FACE_MARGIN + P.R_TIP_TOP * math.tan(TAU / 2)
Z_TOP_OUT = float(TIP_SURF[1] + A_V3 * math.sin(TAU))
_BEV_A, _BEV_B = (np.array(p, float) for p in P.ORIG_BEVEL)
_BEV_D = unit(_BEV_B - _BEV_A)  # up and toward the palm
_BEV_N = np.array([_BEV_D[1], -_BEV_D[0]])  # outward (back/top)
BEV_P = _BEV_A + P.GROW_BACK * _BEV_N


def outer_vertices() -> tuple[list[np.ndarray], list[float]]:
    pad_p, pad_d = np.array([P.Y_PAD_OUT, 0.0]), np.array([0.0, 1.0])
    tip_p, tip_d = TIP_SURF, T_TIP
    top_p, top_d = np.array([0.0, Z_TOP_OUT]), np.array([1.0, 0.0])
    back_p, back_d = np.array([P.Y_BACK_OUT, 0.0]), np.array([0.0, 1.0])
    q = line_x_line(pad_p, pad_d, tip_p, tip_d)
    v3 = line_x_line(tip_p, tip_d, top_p, top_d)
    v4 = line_x_line(top_p, top_d, BEV_P, _BEV_D)
    v5 = line_x_line(BEV_P, _BEV_D, back_p, back_d)
    verts = [
        np.array([P.Y_PAD_OUT, P.Z_LOW]),
        q,
        v3,
        v4,
        v5,
        np.array([P.Y_BACK_OUT, P.Z_LOW]),
    ]
    radii = [0.0, P.R_PAD_TIP, P.R_TIP_TOP, P.R_TOP_BACK, P.R_BEVEL_BACK, 0.0]
    return verts, radii


def outer_profile() -> list[Seg]:
    if P.SHAPE == "round":
        return round_profile()
    v, r = outer_vertices()
    return fillet_polygon(v, r)


# --------------------------------------------------------------------------------------------------
# round shape (SHAPE = "round"): side profile, front profile, cross-sections, surface grid
# --------------------------------------------------------------------------------------------------

HALF_W = P.HALF_W_OUT
_XP = P.PAD_PITCH / 2  # pad chips' x
# pad half: superellipse through the pad surface over the chips (x = +-3, y = Y_PAD_OUT)
B_PAD = (P.Y_EQUATOR - P.Y_PAD_OUT) / (1 - (_XP / HALF_W) ** P.N_PAD) ** (1 / P.N_PAD)
Y_PAD0 = P.Y_EQUATOR - B_PAD  # pad surface on the centre line (lowest point)
# side view: pad line, then an arc of radius R_PAD_ARC that passes through TIP_SURF with normal N_TIP
R_PAD_ARC = float((TIP_SURF[0] - Y_PAD0) / (1 - math.sin(TAU)))
Z_ARC0 = float(TIP_SURF[1] - R_PAD_ARC * math.cos(TAU))  # pad line ends, arc starts
Y_APEX = Y_PAD0 + R_PAD_ARC
Z_APEX = Z_ARC0 + R_PAD_ARC
R_BACK_ARC = P.Y_BACK_ROUND - Y_APEX
Z_BACK_ARC0 = Z_APEX - R_BACK_ARC
Z_FRONT0 = Z_APEX - P.R_FRONT
F_EQ = (P.Y_EQUATOR - Y_PAD0) / (P.Y_BACK_ROUND - Y_PAD0)  # equator as a fraction pad -> back


def round_profile() -> list[Seg]:
    """Side view (centre line x = 0) of the round shape: pad line, pad arc, back arc, back line, bottom."""
    c1 = np.array([Y_APEX, Z_ARC0])
    c2 = np.array([Y_APEX, Z_BACK_ARC0])

    def arc(c, r, a0, a1):
        am = 0.5 * (a0 + a1)
        pt = lambda a: c + r * np.array([math.cos(a), math.sin(a)])  # noqa: E731
        return Seg("arc", pt(a0), pt(a1), pt(am), c, r)

    p0 = np.array([Y_PAD0, P.Z_LOW])
    p1 = np.array([Y_PAD0, Z_ARC0])
    segs = [Seg("line", p0, p1), arc(c1, R_PAD_ARC, math.pi, math.pi / 2)]
    segs.append(arc(c2, R_BACK_ARC, math.pi / 2, 0.0))
    p4 = np.array([P.Y_BACK_ROUND, Z_BACK_ARC0])
    p5 = np.array([P.Y_BACK_ROUND, P.Z_LOW])
    segs += [Seg("line", p4, p5), Seg("line", p5, p0)]
    return segs


def round_bounds(z: float) -> tuple[float, float, float, float]:
    """(y_pad, y_equator, y_back, half_width) of the round shape's cross-section at height z."""
    if z <= Z_ARC0:
        yp = Y_PAD0
    else:
        yp = Y_APEX - math.sqrt(max(R_PAD_ARC**2 - (z - Z_ARC0) ** 2, 0.0))
    if z <= Z_BACK_ARC0:
        yk = P.Y_BACK_ROUND
    else:
        yk = Y_APEX + math.sqrt(max(R_BACK_ARC**2 - (z - Z_BACK_ARC0) ** 2, 0.0))
    if z <= Z_FRONT0:
        a = HALF_W
    else:
        a = math.sqrt(max(P.R_FRONT**2 - (z - Z_FRONT0) ** 2, 0.0))
    return yp, yp + F_EQ * (yk - yp), yk, a


def round_section(z: float, n: int = 64) -> np.ndarray:
    """Closed cross-section (n points, (x, y)) at height z, starting at -x on the equator, going round the pad."""
    yp, ye, yk, a = round_bounds(z)
    t = np.linspace(0.0, 2 * math.pi, n, endpoint=False) + math.pi  # pi .. 3pi: -x, pad, +x, back
    c, s = np.cos(t), np.sin(t)
    pad = s < 0
    e = np.where(pad, P.N_PAD, P.N_BACK)
    b = np.where(pad, ye - yp, yk - ye)
    x = a * np.sign(c) * np.abs(c) ** (2 / e)
    y = ye + b * np.sign(s) * np.abs(s) ** (2 / e)
    return np.c_[x, y]


def round_y_at(x: float, z: float, side: str = "pad") -> float:
    """Outer surface y at (x, z) on the pad (or back) half."""
    yp, ye, yk, a = round_bounds(z)
    if abs(x) >= a:
        return ye
    if side == "pad":
        return ye - (ye - yp) * (1 - (abs(x) / a) ** P.N_PAD) ** (1 / P.N_PAD)
    return ye + (yk - ye) * (1 - (abs(x) / a) ** P.N_BACK) ** (1 / P.N_BACK)


GRID_ROWS = [7, 30]  # rows on the straight part, steps of the pad arc (even-ish spacing: uneven rows make
# the lofted surface overshoot)
GRID_N = 32  # points per row: within 0.007 mm of 64 points, and booleans on the loft run twice as fast


def round_grid(d: float = 0.0, n: int = GRID_N) -> tuple[list[np.ndarray], np.ndarray]:
    """Rows of 3D points of the round outer surface offset inward by d (along the surface normals),
    from z = Z_LOW up to the apex, and the (offset) apex point. Rows are dense where the surface turns."""
    zs = list(np.linspace(P.Z_LOW, Z_ARC0, GRID_ROWS[0]))
    # above the pad line: even steps of the pad arc's angle, ending just below the apex
    for k in range(1, GRID_ROWS[1]):
        ang = (math.pi / 2) * k / GRID_ROWS[1]
        zs.append(Z_ARC0 + R_PAD_ARC * math.sin(ang))
    zs = sorted(set(round(z, 6) for z in zs if z < Z_APEX - 1e-3))
    rows = [np.c_[round_section(z, n), np.full(n, z)][:, [0, 1, 2]] for z in zs]
    apex = np.array([0.0, Y_APEX, Z_APEX])
    if d == 0:
        return rows, apex
    out = []
    for i, r in enumerate(rows):
        lo = rows[max(i - 1, 0)]
        hi = rows[i + 1] if i + 1 < len(rows) else np.repeat(apex[None], n, 0)
        tz = hi - lo  # up the surface
        tt = np.roll(r, -1, 0) - np.roll(r, 1, 0)  # round the section (pad first: -x -> pad -> +x)
        nrm = np.cross(tt, tz)
        nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        # outward check: away from the section's centre
        ctr = np.array([0.0, r[:, 1].mean(), r[0, 2]])
        flip = np.einsum("ij,ij->i", nrm, r - ctr) < 0
        nrm[flip] *= -1
        if i == 0:
            nrm[:, 2] = 0.0  # the bottom row stays in its plane
            nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        out.append(r - d * nrm)
    return out, apex - np.array([0.0, 0.0, d])


def tip_face_flat() -> tuple[float, float]:
    """Flat length of the tip face below and above S (must each be >= R_MAG + TIP_FACE_MARGIN).
    Round shape: the length along the side view over which the surface stays within 0.1 mm of the tip
    taxel's tangent plane (on both sides of S)."""
    if P.SHAPE == "round":
        h = math.sqrt(2 * R_PAD_ARC * 0.1)
        return h, h
    v, _ = outer_vertices()
    q, v3 = v[1], v[2]
    below = float(np.dot(TIP_SURF - q, T_TIP)) - P.R_PAD_TIP * math.tan(TURN / 2)
    above = float(np.dot(v3 - TIP_SURF, T_TIP)) - P.R_TIP_TOP * math.tan(TAU / 2)
    return below, above


# --------------------------------------------------------------------------------------------------
# nail edge: where the core's step wall (past the tip board) meets the flange floor
# --------------------------------------------------------------------------------------------------

STEP_P = QB + S_TIP_CUT * T_TIP  # step wall foot on the tip floor
FLANGE_DEPTH = P.NAIL_T + P.FLANGE_T  # flange floor depth below the outer surface


def nail_edge() -> np.ndarray:
    """(y, z) on the step wall where the distance to the outer surface = NAIL_T + FLANGE_T."""
    segs = outer_profile()
    m = 0.0
    while dist_to_segs(STEP_P + m * N_TIP, segs) > FLANGE_DEPTH:  # march outward from inside the core
        m += 0.005
        if m > 20:
            raise ValueError("step wall never reaches the flange floor")
    return STEP_P + m * N_TIP


NAIL_EDGE = nail_edge()
NAIL_EDGE_Y = float(NAIL_EDGE[0])


def outer_normal_at(p) -> np.ndarray:
    """Outward normal of the outer profile at its point closest to p (the profile runs clockwise)."""
    p = np.asarray(p, float)
    best = (1e9, None)
    for s in outer_profile():
        d = dist_to_segs(p, [s])
        if d < best[0]:
            best = (d, s)
    s = best[1]
    if s.kind == "line":
        t = unit(s.p1 - s.p0)
        return np.array([-t[1], t[0]])
    return unit(p - s.c)


def _step_top() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Blunt top of the core's step wall: stop STEP_BLUNT short of the nail edge, then go straight to the
    flange floor (square to it), so the core never ends in a knife edge there."""
    n_out = outer_normal_at(NAIL_EDGE)
    w = NAIL_EDGE - P.STEP_BLUNT * N_TIP
    segs = outer_profile()
    u = 0.0
    while dist_to_segs(w + u * n_out, segs) > FLANGE_DEPTH:
        u += 0.005
    return w, w + u * n_out, n_out


STEP_TOP, STEP_TOP2, STEP_TOP_N = _step_top()

# --------------------------------------------------------------------------------------------------
# 3D: taxels (chips, magnets) with their axes
# --------------------------------------------------------------------------------------------------


@dataclass
class Taxel:
    name: str
    centre_floor: np.ndarray  # chip axis at the board bottom (3D)
    normal: np.ndarray  # outward (3D)
    along: np.ndarray  # board direction in the side view (3D): pad = +Z, tip = T_TIP
    chip: tuple  # (x, along, h)
    polarity: int

    def at(self, depth: float) -> np.ndarray:
        return self.centre_floor + depth * self.normal

    @property
    def board_t(self) -> float:
        return P.PAD_BOARD[2] if self.name.startswith("pad") else P.TIP_BOARD[2]

    @property
    def chip_top(self) -> np.ndarray:
        return self.at(self.board_t + self.chip[2])

    @property
    def mag_in(self) -> np.ndarray:  # magnet inner face centre
        return self.at(self.board_t + self.chip[2] + P.SOFT_GAP)

    @property
    def mag_centre(self) -> np.ndarray:
        return self.at(self.board_t + self.chip[2] + P.SOFT_GAP + P.MAG_T / 2)

    @property
    def surface(self) -> np.ndarray:
        return self.at(self.board_t + self.chip[2] + P.SOFT_GAP + P.MAG_T + P.MAG_COVER)


def taxels() -> list[Taxel]:
    out = []
    nz = np.array([0.0, -1.0, 0.0])
    for row, z in (
        ("prox", P.PAD_GRID_Z - P.PAD_PITCH / 2),
        ("dist", P.PAD_GRID_Z + P.PAD_PITCH / 2),
    ):
        for side, x in (("l", -P.PAD_PITCH / 2), ("r", P.PAD_PITCH / 2)):
            name = f"pad_{row}_{side}"
            out.append(
                Taxel(
                    name,
                    np.array([x, Y_FLOOR, z]),
                    nz,
                    np.array([0, 0, 1.0]),
                    P.PAD_CHIP,
                    P.POLARITY[name],
                )
            )
    n3 = np.array([0.0, *N_TIP])
    t3 = np.array([0.0, *T_TIP])
    out.append(Taxel("tip", np.array([0.0, *TIP_AXIS0]), n3, t3, P.TIP_CHIP, P.POLARITY["tip"]))
    return out


def caps() -> list[tuple[str, np.ndarray, np.ndarray, np.ndarray]]:
    """0402 caps as on the KiCad board: (ref, centre on the board top (3D), long-axis dir, along-board dir)."""
    by = {t.name: t for t in taxels()}
    out = []
    for ref, (taxel, dx, du, axis) in P.CAPS.items():
        if taxel is None:  # absolute (x, z) on the pad
            c, along = np.array([dx, Y_BOARD_TOP, du]), np.array([0.0, 0.0, 1.0])
        else:
            t = by[taxel]
            top = t.at(t.board_t)  # chip centre on the board top
            c, along = top + dx * np.array([1.0, 0, 0]) + du * t.along, t.along
        long_dir = np.array([1.0, 0, 0]) if axis == "x" else along
        out.append((ref, c, long_dir, along))
    return out


# flex tail and service pocket (in the floor plane, below the pad section)
TAIL_Y = (Y_FLOOR - P.TAIL_T, Y_FLOOR)
SLOT_Y = (Y_FLOOR - P.TAIL_SLOT[1], Y_FLOOR)
# the pocket reaches 0.3 behind the floor plane and 0.4 above the skin's lower edge, so none of its faces
# coincide with the floor or the ledge (coplanar booleans gave invalid solids); the slot lies inside it
POCKET_Y = (SLOT_Y[0] - P.SERVICE_POCKET["y_front"], Y_FLOOR + 0.3)
POCKET_Z = (P.SERVICE_POCKET["z0"], P.Z_SKIN_START + 0.4)


# --------------------------------------------------------------------------------------------------
# wire path and its length over the DIP sweep
# --------------------------------------------------------------------------------------------------

WIRE_ENTRY = np.array(
    [P.WIRE_CH_X_FLOOR, (POCKET_Y[0] + POCKET_Y[1]) / 2, POCKET_Z[0]]
)  # channel mouth in the service pocket's floor
WIRE_AXIS_PT = np.array([P.WIRE_CH_X_AXIS, 0.0, 0.0])  # channel meets the joint axis
WIRE_EXIT = np.array([P.TUBE_SIDE * P.TUBE_OUTER_X, 0.0, 0.0])  # leaves the tube, on the axis
WIRE_ON_MIDDLE = np.array(
    [P.TUBE_SIDE * (P.TUBE_OUTER_X + 1.0), 0.0, -10.0]
)  # first point fixed to the middle


def rot_x(p, deg) -> np.ndarray:
    """Rotate a 3D point about the DIP axis (+deg = flexion, the tip goes toward -Y)."""
    a = math.radians(deg)
    x, y, z = p
    return np.array([x, y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a)])


def wire_length(deg: float) -> float:
    """Wire length from the pad board to a point on the middle phalanx at DIP angle `deg` (chosen route)."""
    d_pts = [
        WIRE_ENTRY + np.array([0, -0.3, -0.5]),
        WIRE_ENTRY,
        WIRE_AXIS_PT,
        WIRE_EXIT,
    ]  # in the distal
    pts = [rot_x(p, deg) for p in d_pts] + [WIRE_ON_MIDDLE]
    return float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))


def wire_length_back_exit(deg: float, r_exit: float = 7.5) -> float:
    """Comparison (option b): the wires leave the hub's back at radius r_exit and run straight to a point
    on the middle phalanx's back."""
    exit_d = np.array([P.TUBE_SIDE * 6.0, r_exit, 0.0])
    on_middle = np.array([P.TUBE_SIDE * 6.0, r_exit + 0.5, -10.0])
    pts = [rot_x(WIRE_ENTRY, deg), rot_x(exit_d, deg), on_middle]
    return float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))


def sweep_wire(fn=wire_length) -> dict[float, float]:
    return {a: fn(a) for a in P.SWEEP_DEG}


# --------------------------------------------------------------------------------------------------
# screws and pins on the back (3D positions + inward direction)
# --------------------------------------------------------------------------------------------------


def back_point(z: float) -> tuple[np.ndarray, np.ndarray]:
    """Outer back surface point at height z (centre line) and its outward normal (y, z)."""
    segs = outer_profile()
    pts = sample_segs(segs, 0.02)
    back = pts[(pts[:, 0] > 2.0)]
    i = int(np.argmin(np.abs(back[:, 1] - z)))
    p = back[i]
    # normal: perpendicular to the local tangent, pointing to +y
    j = min(i + 1, len(back) - 1)
    k = max(i - 1, 0)
    tng = unit(back[j] - back[k])
    nrm = np.array([tng[1], -tng[0]])
    if nrm[0] < 0:
        nrm = -nrm
    return p, nrm


def nail_screws() -> list[tuple[np.ndarray, np.ndarray]]:
    """(head point on the outer surface, inward unit direction) in 3D for both nail screws.
    v2: on the centre line, straight down (-y); the head sits so the tip stops FLOOR_KEEP above the pad pocket
    floor (the nail gets a counterbore above it)."""
    if P.V2:
        y = Y_FLOOR + P.FLOOR_KEEP + P.NAIL_SCREW["length"]
        return [(np.array([0.0, y, z]), np.array([0.0, -1.0, 0.0])) for z in P.NAIL_SCREW_Z]
    out = []
    for z in P.NAIL_SCREW_Z:
        p, nrm = back_point(z)
        out.append((np.array([0.0, *p]), -np.array([0.0, *nrm])))
    return out


def reg_pins() -> list[tuple[np.ndarray, np.ndarray]]:
    """(base point on the flange floor, outward direction) of the two flange registration pins."""
    if not P.REG_PINS:
        return []
    if P.SHAPE == "round":
        # on the round back the surface at x = REG_PIN_X lies lower and tilts sideways: use the cross-section
        # there (the shape is a prism below Z_ARC0, so the normal lies in the section's plane)
        z, x, h = P.REG_PIN_Z, P.REG_PIN_X, 1e-3
        y = round_y_at(x, z, "back")
        dy = (round_y_at(x + h, z, "back") - round_y_at(x - h, z, "back")) / (2 * h)
        n = unit(np.array([-dy, 1.0, 0.0]))  # outward (+y side), x component away from the middle
        out = []
        for sx in (-1, 1):
            ns = n * np.array([sx, 1.0, 1.0])
            out.append((np.array([sx * x, y, z]) - ns * FLANGE_DEPTH, ns))
        return out
    p, nrm = back_point(P.REG_PIN_Z)
    base = p - nrm * FLANGE_DEPTH
    return [(np.array([sx * P.REG_PIN_X, *base]), np.array([0.0, *nrm])) for sx in (-1, 1)]


def board_screw() -> tuple[np.ndarray, np.ndarray]:
    """(head underside point = board top, inward direction) of the pad board screw (grid centre)."""
    return np.array([0.0, Y_BOARD_TOP, P.PAD_GRID_Z]), np.array([0.0, 1.0, 0.0])


# --------------------------------------------------------------------------------------------------
# fingertip v2: sensing sheet, magnets glued under it, flex arms, MCU tab (P.V2)
# --------------------------------------------------------------------------------------------------


def pad_normal(x: float, z: float, h: float = 1e-4) -> np.ndarray:
    """Outward unit normal of the round outer surface's pad half at (x, z) (surface y = round_y_at(x, z))."""
    fx = (round_y_at(x + h, z) - round_y_at(x - h, z)) / (2 * h)
    fz = (round_y_at(x, z + h) - round_y_at(x, z - h)) / (2 * h)
    return unit(np.array([fx, -1.0, fz]))


def pad_offset(x: float, z: float, d: float) -> np.ndarray:
    """The pad surface point over (x, z), moved d inward along the normal (3D)."""
    return np.array([x, round_y_at(x, z), z]) - d * pad_normal(x, z)


def pad_offset_on_line(x: float, z: float, d: float) -> tuple[np.ndarray, np.ndarray]:
    """The point at depth d under the pad surface that lies on the line (x, *, z) (a chip axis), and the normal
    there: the surface point is found by a few fixed-point steps."""
    xs, zs = x, z
    for _ in range(30):
        q = pad_offset(xs, zs, d)
        xs, zs = xs - (q[0] - x), zs - (q[2] - z)
    return pad_offset(xs, zs, d), pad_normal(xs, zs)


def magnets() -> list[tuple[str, np.ndarray, np.ndarray]]:
    """(taxel, inner face centre, outward axis) of each magnet. TT5: on the chip axis in the shell boss. v2: glued
    under the sheet, so the outer face sits MAG_COVER under the surface and the magnet follows the sheet's slope
    (5.4 deg on the pad, fit check B); its outer face centre stays on the chip axis."""
    out = []
    for t in taxels():
        if not P.V2 or t.name == "tip":  # the tip surface is the taxel's own tangent plane: no tilt
            out.append((t.name, t.mag_in, t.normal))
            continue
        c = t.centre_floor
        q, n = pad_offset_on_line(float(c[0]), float(c[2]), P.MAG_COVER)
        out.append((t.name, q - P.MAG_T * n, n))
    return out


def section_offset(d: float, z: float | None = None, n: int = 1440) -> np.ndarray:
    """Closed cross-section of the round shape offset inward by d (2D normals: exact in the prism zone below
    Z_ARC0, where the 3D normal lies in the section's plane). Starts at -x on the equator, round the pad."""
    sec = round_section(Z_ARC0 - 0.01 if z is None else z, n)
    tng = np.roll(sec, -1, 0) - np.roll(sec, 1, 0)
    nrm = np.c_[tng[:, 1], -tng[:, 0]]
    nrm /= np.linalg.norm(nrm, axis=1)[:, None]
    ctr = sec.mean(0)
    nrm[np.einsum("ij,ij->i", nrm, sec - ctr) < 0] *= -1
    return sec - d * nrm


def sheet_x(arc: float, d: float | None = None) -> float:
    """x of the point `arc` mm along the sheet's mid surface from the pad's centre line (signed, + = +x)."""
    d = P.SHEET_DEPTH + P.SHEET_T / 2 if d is None else d
    sec = section_offset(d)
    pad = sec[sec[:, 1] < P.Y_EQUATOR]  # the pad half, ordered -x -> +x
    pad = pad[np.argsort(pad[:, 0])]
    seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pad, axis=0), axis=1))]
    s0 = float(np.interp(0.0, pad[:, 0], seg))  # arc at x = 0
    return float(np.interp(s0 + arc, seg, pad[:, 0]))


def side_x(y: float, d: float) -> float:
    """|x| of the round shape's side, offset inward by d, at height y (prism zone)."""
    sec = section_offset(d)
    right = sec[sec[:, 0] > 0]
    right = right[np.argsort(right[:, 1])]
    return float(np.interp(y, right[:, 1], right[:, 0]))


def comb_fingers() -> list[tuple[float, float]]:
    """x ranges of the 8 comb fingers (arc 1.3 wide at 1.5 pitch, mapped to x on the sheet)."""
    out = []
    for k in range(P.SHEET_N):
        c = (k - (P.SHEET_N - 1) / 2) * P.SHEET_PITCH
        out.append((sheet_x(c - P.COMB_FINGER_W / 2), sheet_x(c + P.COMB_FINGER_W / 2)))
    return out


S_TONGUE_END = S_TIP_CHIP + R_MAG + P.TONGUE_PAST_MAG  # along T_TIP from QB
# MCU tab: bottom on the pocket floor, chips on top
MCU_TAB_Z1 = P.MCU_TAB_Z0 + P.MCU_TAB[1]
MCU_TAB_TOP = P.MCU_TAB_Y + P.MCU_TAB[2]
MCU_FLEX_Y = (MCU_TAB_TOP - P.SHEET_T, MCU_TAB_TOP)  # the flex is the tab's top layer (stiffener below)
MCU_POCKET_HALF_X = P.MCU_TAB[0] / 2 + P.MCU_POCKET_CLR
MCU_POCKET_Z = (P.MCU_TAB_Z0 - P.MCU_POCKET_CLR, MCU_TAB_Z1 + P.MCU_POCKET_CLR)
ARM_DEPTH = (P.SHEET_DEPTH, P.SHEET_DEPTH + P.SHEET_T)  # arms = the sheet's layer
# the +x arm joins the MLX pad section's flex (stiffener on the floor, flex above it) at the pad board's +x edge
PAD_FLEX_Y = (Y_FLOOR - P.STIFFENER_T - P.STIFF_ADH_T - P.SHEET_T, Y_FLOOR - P.STIFFENER_T - P.STIFF_ADH_T)


def summary() -> dict:
    tb = tip_face_flat()
    if P.V2:
        v2 = dict(
            version="v2",
            pad_surface_y=round(P.Y_PAD_OUT, 3),
            sheet_depth_mm=P.SHEET_DEPTH,
            sheet_x_edge=round(sheet_x(P.SHEET_HALF_ARC), 3),
            magnet_tilt_deg={
                n: round(math.degrees(math.acos(min(1.0, abs(float(a[1]))))), 2)
                for n, _, a in magnets()
                if n != "tip"
            },
            mcu_tab_y_z=[P.MCU_TAB_Y, P.MCU_TAB_Z0, MCU_TAB_Z1],
            core_under_mcu_mm=round(P.MCU_TAB_Y - Y_FLOOR, 3),
        )
    else:
        v2 = dict(version="tt5")
    return dict(
        **v2,
        stack_pad_mm=round(STACK_DEPTH_PAD, 3),
        stack_tip_mm=round(STACK_DEPTH_TIP, 3),
        pocket_floor_y=round(Y_FLOOR, 3),
        fold_corner=[round(float(c), 3) for c in QB],
        tip_surface=[round(float(c), 3) for c in TIP_SURF],
        outer_top_z=round(Z_APEX if P.SHAPE == "round" else Z_TOP_OUT, 3),
        tip_face_flat_below_above=[round(t, 3) for t in tb],
        nail_edge=[round(float(c), 3) for c in NAIL_EDGE],
    )
