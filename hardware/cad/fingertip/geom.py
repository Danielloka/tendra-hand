"""Pure geometry of the sensing fingertip (numpy only, no CadQuery), shared by fingertip.py and the tests.

2D work happens in the YZ plane (the finger's side view): points are (y, z). 3D points are (x, y, z).
Everything is derived from params.py, so changing a magnet, chip or board size moves the whole stack.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import importlib.util
import sys
from pathlib import Path

import numpy as np


def _load_params():
    """Load the sibling params.py under a unique name (the palm and wrist also have a params module)."""
    name = "fingertip_params"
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
    v, r = outer_vertices()
    return fillet_polygon(v, r)


def tip_face_flat() -> tuple[float, float]:
    """Flat length of the tip face below and above S (must each be >= R_MAG + TIP_FACE_MARGIN)."""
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
    """(head point on the outer surface, inward unit direction) in 3D for both nail screws."""
    out = []
    for z in P.NAIL_SCREW_Z:
        p, nrm = back_point(z)
        out.append((np.array([0.0, *p]), -np.array([0.0, *nrm])))
    return out


def reg_pins() -> list[tuple[np.ndarray, np.ndarray]]:
    """(base point on the flange floor, outward direction) of the two flange registration pins."""
    p, nrm = back_point(P.REG_PIN_Z)
    base = p - nrm * FLANGE_DEPTH
    return [(np.array([sx * P.REG_PIN_X, *base]), np.array([0.0, *nrm])) for sx in (-1, 1)]


def board_screw() -> tuple[np.ndarray, np.ndarray]:
    """(head underside point = board top, inward direction) of the pad board screw (grid centre)."""
    return np.array([0.0, Y_BOARD_TOP, P.PAD_GRID_Z]), np.array([0.0, 1.0, 0.0])


def summary() -> dict:
    tb = tip_face_flat()
    return dict(
        stack_pad_mm=round(STACK_DEPTH_PAD, 3),
        stack_tip_mm=round(STACK_DEPTH_TIP, 3),
        pocket_floor_y=round(Y_FLOOR, 3),
        fold_corner=[round(float(c), 3) for c in QB],
        tip_surface=[round(float(c), 3) for c in TIP_SURF],
        outer_top_z=round(Z_TOP_OUT, 3),
        tip_face_flat_below_above=[round(t, 3) for t in tb],
        nail_edge=[round(float(c), 3) for c in NAIL_EDGE],
    )
