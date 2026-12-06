"""TT5 fingertip flex: board geometry derived from the fingertip CAD numbers (pure Python, no numpy).

Reads hardware/cad/fingertip/params.py (the single source of the mechanical numbers) and computes the flat
(developed) flex outline, the part positions and the fold lines, in two frames:

- Fingertip frame (CAD): origin = DIP axis centre, X = DIP axis, -Y = palm (pad), +Z = toward the tip.
- Developed frame (x, u): the flex laid flat, component side up, seen from the component side.
  x = fingertip x (unchanged by the fold: the fold axis is parallel to X).
  u = distance along the flex mid-surface. On the pad section and the tail u = z (they lie flat in the
  pad floor plane). Past the pad section u keeps counting along the folded neck, so the tip tab's
  positions are u = 18 + (path length from the pad board's distal edge).
- KiCad frame: X_k = X0 + x, Y_k = Y0 - u (KiCad Y points down). The board's drill/place origin is put at
  (X0, Y0), so pick-and-place coordinates read directly as (x, u).

The neck path model (side view, y-z plane): the flex mid-surface lies on the stiffener (height
STIFF_STACK + FLEX_T/2 above the pocket floor) on the pad section and the tip tab, and in the neck it lies on
the core's raised neck band (params.NECK_BAND, at stiffener height; outer radius FLEX_BEND_R). Between them it runs on straight
tangent lines (taut). This is the state the CAD's env_flex.step and the dummy core assume.

Run directly to print the numbers:  python hardware/electronics/fingertip_tt5/tt5_geometry.py
"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
PARAMS_PY = HERE.parents[1] / "cad" / "fingertip" / "params.py"


def _load_params():
    spec = importlib.util.spec_from_file_location("fingertip_params_tt5", PARAMS_PY)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


P = _load_params()

# ------------------------------------------------------------------------------------------------
# Flex build-up (PCB_SPEC section 4) -- the board's own numbers
# ------------------------------------------------------------------------------------------------
FLEX_T = P.FLEX_T  # 0.11 2-layer polyimide flex incl. coverlay
STIFF_T = 0.20  # FR4 stiffener
STIFF_ADH = 0.05  # stiffener adhesive (assumed, check the quote)
STIFF_STACK = STIFF_T + STIFF_ADH
H_MID_STIFF = STIFF_STACK + FLEX_T / 2  # flex mid-surface above the pocket floor where stiffened
H_MID_GROOVE = (
    P.NECK_BAND[1] + FLEX_T / 2
)  # flex mid-surface on the core's raised neck band (at stiffener height since 2026-12-06)

# ------------------------------------------------------------------------------------------------
# CAD numbers re-derived (same formulas as hardware/cad/fingertip/geom.py, checked against out/summary.json)
# ------------------------------------------------------------------------------------------------
TAU = math.radians(P.TIP_TILT_DEG)
TURN = math.pi / 2 - TAU  # fold angle between the pad floor and the tip floor
Y_FLOOR = P.Y_PAD_OUT + P.MAG_COVER + P.MAG_T + P.SOFT_GAP + P.PAD_CHIP[2] + P.PAD_BOARD[2]
PAD_Z0 = P.PAD_BOARD_Z0
PAD_Z1 = P.PAD_BOARD_Z0 + P.PAD_BOARD[1]
R_CORNER = P.FLEX_BEND_R - P.NECK_BAND[1]  # core floor corner; the raised band on it has FLEX_BEND_R
FOLD_TAN = R_CORNER * math.tan(TURN / 2)
QB = (Y_FLOOR, PAD_Z1 + P.FLEX_STRAIGHT + FOLD_TAN)  # (y, z) where the two floor planes meet
T_TIP = (math.cos(TAU), math.sin(TAU))  # along the tip floor (y, z), away from the fold
N_TIP = (-math.sin(TAU), math.cos(TAU))  # tip floor outward normal
S_TIP_BOARD0 = FOLD_TAN + P.FLEX_STRAIGHT  # tip tab fold-side edge, along T_TIP from QB
S_TIP_CHIP = S_TIP_BOARD0 + P.TIP_CHIP_FROM_EDGE
S_TIP_BOARD1 = S_TIP_BOARD0 + P.TIP_BOARD[1]
CORNER_C = (Y_FLOOR + R_CORNER, PAD_Z1 + P.FLEX_STRAIGHT)  # centre of the corner round (y, z)

# ------------------------------------------------------------------------------------------------
# Board layout choices (developed frame, mm)
# ------------------------------------------------------------------------------------------------
PAD_HALF_W = P.PAD_BOARD[0] / 2  # 6.0
NECK_HALF_W = P.FLEX_W / 2  # 2.0
TIP_HALF_W = P.TIP_BOARD[0] / 2  # 3.0
TAIL_HALF_W = P.TAIL_W / 2  # 1.0
TAIL_U0 = P.TAIL_PADS_Z[0]  # tail end (5.4)
FILLET_NECK = (
    0.5  # inside corner rounds (flex tear resistance); the tail's must stay inside the core slot
)
FILLET_TAIL = 0.4
CORNER_R = 0.3  # outside corner rounds
# stiffeners: kept >= STIFF_MIN_TO_BEND from where the flex leaves its seat toward the bend
STIFF_MIN_TO_BEND = 0.5
COPPER_EDGE = 0.3  # copper to board edge (JLCPCB flex)

# chips (pad): params CHIP_ADDR maps names to addresses; positions from the CAD taxel grid
PAD_CHIPS = {  # name: (x, z)
    "pad_dist_r": (P.PAD_PITCH / 2, P.PAD_GRID_Z + P.PAD_PITCH / 2),
    "pad_dist_l": (-P.PAD_PITCH / 2, P.PAD_GRID_Z + P.PAD_PITCH / 2),
    "pad_prox_r": (P.PAD_PITCH / 2, P.PAD_GRID_Z - P.PAD_PITCH / 2),
    "pad_prox_l": (-P.PAD_PITCH / 2, P.PAD_GRID_Z - P.PAD_PITCH / 2),
}
SCREW = (
    0.0,
    P.PAD_GRID_Z,
    P.BOARD_SCREW["board_hole"],
    P.BOARD_SCREW["head_d"] + 0.4,
)  # x, z, hole, keep-out


# ------------------------------------------------------------------------------------------------
# 2D helpers (y, z) tuples
# ------------------------------------------------------------------------------------------------
def _add(a, b, k=1.0):
    return (a[0] + k * b[0], a[1] + k * b[1])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _norm(a):
    return math.hypot(a[0], a[1])


def _tangent_point(p, c, r, pick):
    """Tangent points from external point p to circle (c, r); `pick` chooses one (key function, min)."""
    d = _sub(p, c)
    dist = _norm(d)
    if dist <= r:
        raise ValueError("point inside the circle")
    a = math.atan2(d[1], d[0])
    b = math.acos(r / dist)
    cands = [(c[0] + r * math.cos(a + s * b), c[1] + r * math.sin(a + s * b)) for s in (1, -1)]
    return min(cands, key=pick)


def neck_path(stiff_pad_z: float, stiff_tip_s: float, h_groove: float = H_MID_GROOVE) -> dict:
    """Mid-surface path from the pad stiffener's distal edge to the tip stiffener's fold-side edge.

    Returns the lengths of: the tangent line off the pad stiffener, the arc, the tangent line onto the tip
    stiffener, and the total; plus the tangent points (y, z) and the angle of the kinks at the stiffener edges.
    """
    r = R_CORNER + h_groove
    a = (Y_FLOOR - H_MID_STIFF, stiff_pad_z)  # flex mid on the pad stiffener's edge (outside = -y)
    b = _add(_add(QB, T_TIP, stiff_tip_s), N_TIP, H_MID_STIFF)
    c = CORNER_C
    # the outside tangent points are the ones farthest from the core (smallest y for the pad side; for the
    # tip side, farthest along the outward normal)
    t1 = _tangent_point(a, c, r, pick=lambda q: q[0])
    t2 = _tangent_point(b, c, r, pick=lambda q: -(q[0] * N_TIP[0] + q[1] * N_TIP[1]))
    a1 = math.atan2(t1[1] - c[1], t1[0] - c[0])
    a2 = math.atan2(t2[1] - c[1], t2[0] - c[0])
    sweep = abs(a2 - a1)
    l1, l3 = _norm(_sub(t1, a)), _norm(_sub(b, t2))
    larc = r * sweep
    # kink at the pad stiffener edge: angle between +z and the line a->t1
    k1 = math.degrees(math.atan2(t1[0] - a[0], t1[1] - a[1]))
    k2 = math.degrees(math.atan2(_cross(T_TIP, _sub(b, t2)), _dot(T_TIP, _sub(b, t2))))
    return dict(
        l_pad_line=l1,
        l_arc=larc,
        l_tip_line=l3,
        total=l1 + larc + l3,
        t1=t1,
        t2=t2,
        sweep_deg=math.degrees(sweep),
        r_mid=r,
        kink_pad_deg=k1,
        kink_tip_deg=k2,
    )


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


# ------------------------------------------------------------------------------------------------
# The layout numbers
# ------------------------------------------------------------------------------------------------
# Stiffeners: the pad stiffener ends at the CAD pad board edge minus a small inset, the tip one starts at the
# tip tab's fold-side edge plus an inset, so both stay >= STIFF_MIN_TO_BEND from the corner's tangent lines
# (the CAD keeps FLEX_STRAIGHT = 0.4 of flat flex between a board edge and the bend).
STIFF_INSET = max(0.0, STIFF_MIN_TO_BEND - P.FLEX_STRAIGHT)
STIFF_PAD_Z1 = PAD_Z1 - STIFF_INSET  # pad stiffener distal edge (z = u)
STIFF_TIP_S0 = S_TIP_BOARD0 + STIFF_INSET  # tip stiffener fold-side edge (s along the tip floor)

# Neck model used for the board ("level"): the flex mid-surface stays at stiffener height and bends round the
# corner centre with radius R_CORNER + H_MID_STIFF, starting at the CAD's tangent lines (pad z = PAD_Z1 +
# FLEX_STRAIGHT, tip s = FOLD_TAN). No kinks; it is the longest of the models, so the tip tab can always reach
# its seat and any excess only lifts the neck off the band (see the README).
R_MID_LEVEL = R_CORNER + H_MID_STIFF
L_PAD_FLAT = PAD_Z1 + P.FLEX_STRAIGHT - STIFF_PAD_Z1  # pad stiffener edge -> bend start
L_ARC = R_MID_LEVEL * TURN
L_TIP_FLAT = STIFF_TIP_S0 - FOLD_TAN  # bend end -> tip stiffener edge
NECK = dict(total=L_PAD_FLAT + L_ARC + L_TIP_FLAT, l_pad_line=L_PAD_FLAT, l_arc=L_ARC, l_tip_line=L_TIP_FLAT,
            r_mid=R_MID_LEVEL, sweep_deg=math.degrees(TURN), kink_pad_deg=0.0, kink_tip_deg=0.0)
# Alternative models (for the sensitivity note): taut over the neck band (= level since the band is at stiffener height), and
# taut with no groove
NECK_TAUT_GROOVE = neck_path(STIFF_PAD_Z1, STIFF_TIP_S0)
NECK_NO_GROOVE = neck_path(STIFF_PAD_Z1, STIFF_TIP_S0, h_groove=FLEX_T / 2)

# developed coordinate of a point at distance s along the tip floor (s >= STIFF_TIP_S0)
U_TIP_STIFF0 = STIFF_PAD_Z1 + NECK["total"]


def u_of_tip_s(s: float) -> float:
    return U_TIP_STIFF0 + (s - STIFF_TIP_S0)


U_TIP_BOARD0 = u_of_tip_s(S_TIP_BOARD0)  # tip tab fold-side edge
U_TIP_BOARD1 = u_of_tip_s(S_TIP_BOARD1)
U_TIP_CHIP = u_of_tip_s(S_TIP_CHIP)
# bend zone on the board: between the stiffener edges; the flex actually curves between U_ARC0 and U_ARC1
U_BEND0 = STIFF_PAD_Z1
U_ARC0 = STIFF_PAD_Z1 + L_PAD_FLAT
U_ARC1 = U_ARC0 + L_ARC
U_BEND1 = U_TIP_STIFF0
U_FOLD = (U_ARC0 + U_ARC1) / 2  # fold centre line

# Tip chip and cap in the tip tab
TIP_CHIP_XU = (0.0, U_TIP_CHIP)
TIP_CAP_XU = (
    2.2,
    U_TIP_CHIP,
)  # CAD env_caps: x 1.95..2.45, centred on the chip's s, long axis along s


def to_fingertip(x: float, u: float) -> tuple[float, float, float]:
    """Developed (x, u) -> fingertip frame (x, y, z) of the flex mid-surface (valid on the flat sections)."""
    if u <= STIFF_PAD_Z1:
        return (x, Y_FLOOR - H_MID_STIFF, u)
    if u >= U_TIP_STIFF0:
        s = STIFF_TIP_S0 + (u - U_TIP_STIFF0)
        p = _add(_add(QB, T_TIP, s), N_TIP, H_MID_STIFF)
        return (x, p[0], p[1])
    raise ValueError("u is in the bend zone")


def tip_point_fingertip(s: float, h: float) -> tuple[float, float]:
    """(y, z) at s along the tip floor and h above it (same as geom.tip_point)."""
    return _add(_add(QB, T_TIP, s), N_TIP, h)


def report() -> str:
    n = NECK
    lines = [
        f"params.py: {PARAMS_PY}",
        f"pocket floor y = {Y_FLOOR:.3f}  fold corner QB = ({QB[0]:.3f}, {QB[1]:.3f})  turn = {math.degrees(TURN):.1f} deg",
        f"corner centre = ({CORNER_C[0]:.3f}, {CORNER_C[1]:.3f}), flex mid radius (level model) = {n['r_mid']:.3f}",
        f"pad stiffener edge z = {STIFF_PAD_Z1:.3f}, tip stiffener starts s = {STIFF_TIP_S0:.3f}",
        f"neck path (level model): flat {n['l_pad_line']:.3f} + arc {n['l_arc']:.3f} ({n['sweep_deg']:.1f} deg) + flat {n['l_tip_line']:.3f} = {n['total']:.3f}",
        f"developed u: tab edge {U_TIP_BOARD0:.3f}, tip chip {U_TIP_CHIP:.3f}, tab end {U_TIP_BOARD1:.3f}",
        f"bend zone u {U_BEND0:.3f} .. {U_BEND1:.3f} (arc {U_ARC0:.3f} .. {U_ARC1:.3f}), fold centre {U_FOLD:.3f}",
        f"alt. neck: taut into the groove {NECK_TAUT_GROOVE['total']:.3f} (kinks {NECK_TAUT_GROOVE['kink_pad_deg']:.1f} deg at the stiffener edges), taut no groove {NECK_NO_GROOVE['total']:.3f}",
        f"tip chip centre (fingertip, board bottom): y {tip_point_fingertip(S_TIP_CHIP, 0)[0]:.3f} z {tip_point_fingertip(S_TIP_CHIP, 0)[1]:.3f}",
        f"flat board length (u {TAIL_U0} .. {U_TIP_BOARD1:.3f}) = {U_TIP_BOARD1 - TAIL_U0:.3f}",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
