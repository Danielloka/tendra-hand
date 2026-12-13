"""Tendra Hand wrist: kinematics, drive capacity and sheath-bundle model (numpy only, no CAD).

Everything is in the wrist frame (mm, origin = wrist centre W, V1 world axes), see `wrist_params.py`.

Rod drive (2026-12-13)
----------------------
Each side has a lead-screw nut moving along z under a ball (x, y fixed), and a rod of fixed length from that ball up
to a U-joint on the palm (point A, palm frame). So the ball height for a pose is
    z_ball = A_z - sqrt(L^2 - (A_x - B_x)^2 - (A_y - B_y)^2),  A = R_palm(q) A0
J = d z_ball / d q (2 x 2). By virtual work the joint torques are tau_q = J^T F (F = the nut forces), and a pure
flexion move is as fast as the nut that must move fastest allows.

Run `python kinematics.py` for the report.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wrist_params as P

D = math.pi / 180.0
EX, EY, EZ = np.eye(3)


# -----------------------------------------------------------------------------------------------------
# Rotations
# -----------------------------------------------------------------------------------------------------
def rx(a_deg: float) -> np.ndarray:
    c, s = math.cos(a_deg * D), math.sin(a_deg * D)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a_deg: float) -> np.ndarray:
    c, s = math.cos(a_deg * D), math.sin(a_deg * D)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def r_ring(dev: float) -> np.ndarray:
    return ry(dev)


def r_palm(flex: float, dev: float) -> np.ndarray:
    """Palm orientation in the forearm frame: R = Ry(dev) Rx(flex)."""
    return ry(dev) @ rx(flex)


# -----------------------------------------------------------------------------------------------------
# Drive geometry
# -----------------------------------------------------------------------------------------------------
def grid(nf: int = 21, nd: int = 11, flex=None, dev=None):
    flex = flex or P.FLEX_STOP
    dev = dev or P.DEV_STOP
    return [(f, d) for f in np.linspace(*flex, nf) for d in np.linspace(*dev, nd)]


CORNERS = ((1, -1), (-1, 1), (-1, -1), (1, 1))


def in_envelope(flex: float, dev: float) -> bool:
    """Inside the working envelope (P.ENVELOPE_P superellipse in the hard-stop rectangle)?"""
    a = abs(flex) / abs(P.FLEX_STOP[0] if flex < 0 else P.FLEX_STOP[1])
    b = abs(dev) / abs(P.DEV_STOP[0] if dev < 0 else P.DEV_STOP[1])
    return a**P.ENVELOPE_P + b**P.ENVELOPE_P <= 1.0 + 1e-9


def envelope_grid(nf: int = 21, nd: int = 11) -> list:
    """The rectangle grid inside the envelope, plus the envelope's four corner poses."""
    k = 2.0 ** (-1.0 / P.ENVELOPE_P)
    corners = [(k * f, k * d) for f in P.FLEX_STOP for d in P.DEV_STOP]
    return [q for q in grid(nf, nd) if in_envelope(*q)] + corners


# -----------------------------------------------------------------------------------------------------
# Rod drive (2026-12-13): two lead-screw nuts push rods to U-joints on the palm
# -----------------------------------------------------------------------------------------------------
SIDES = (1, -1)  # +1 = right module (servo 17), -1 = left (servo 18)


def rod_top(s: int) -> np.ndarray:
    """U-joint centre (pin 1) on the palm, palm frame."""
    return np.array([s * P.ROD_P[0], P.ROD_P[1], P.ROD_P[2]])


def ball_xy(s: int) -> np.ndarray:
    return np.array([s * P.SCREW_XY[0], P.ROD_B_DY])


def _ball_z(s: int, flex: float, dev: float, L: float) -> float:
    """Ball height for rod length L (pin 2 -> ball). The cross block turns about pin 1 (palm X through A) so that
    pin 2 lies U_PIN2_DZ from A toward the ball (in the plane normal to pin 1): with v = B - A split into its part
    along pin 1 (vx) and normal to it (vp), the rod constraint is (|vp| - d)^2 + vx^2 = L^2. Solved for z."""
    rp = r_palm(flex, dev)
    a = rp @ rod_top(s)
    ax = rp[:, 0]
    b = ball_xy(s)
    d = P.U_PIN2_DZ

    def g(z):
        v = np.array([b[0], b[1], z]) - a
        vx = v @ ax
        vp = np.linalg.norm(v - vx * ax)
        return (vp - d) ** 2 + vx**2 - L**2

    lo, hi = float(a[2] - L - d - 5), float(a[2] - 1.0)
    for _ in range(60):  # g falls as z rises toward A (below A only one root on this branch)
        m = (lo + hi) / 2
        if g(m) > 0:
            lo = m
        else:
            hi = m
    return (lo + hi) / 2


def _rect(n: int = 15):
    return grid(n, n // 2 + 1)


def rod_length() -> float:
    """Rod length (pin 2 to ball centre) that centres the balls' travel over the hard-stop rectangle in the
    carriage's range P.ROD_BALL_Z."""
    L = 46.0
    for _ in range(4):
        z = [_ball_z(1, f, d, L) for f, d in _rect()] + [_ball_z(-1, f, d, L) for f, d in _rect()]
        L += (min(z) + max(z)) / 2 - sum(P.ROD_BALL_Z) / 2
    return round(L, 2)


ROD_L = rod_length()


def ball_z(s: int, flex: float, dev: float) -> float:
    """Ball centre height (forearm frame) for a pose: the nut position."""
    return _ball_z(s, flex, dev, ROD_L)


def u_frames(s: int, flex: float, dev: float) -> dict:
    """The U-joint posed (forearm frame): A = pin 1 centre, x1 = pin 1 axis (palm X), e3 = the block's down axis
    (pin 1 -> pin 2), c2 = pin 2 centre, e2 = pin 2 axis, rod = unit vector from c2 down to the ball B."""
    rp = r_palm(flex, dev)
    a = rp @ rod_top(s)
    x1 = rp[:, 0]
    b = np.r_[ball_xy(s), ball_z(s, flex, dev)]
    v = b - a
    vp = v - (v @ x1) * x1
    e3 = vp / np.linalg.norm(vp)
    c2 = a + P.U_PIN2_DZ * e3
    e2 = np.cross(e3, x1)
    rod = (b - c2) / np.linalg.norm(b - c2)
    return {"A": a, "x1": x1, "e3": e3, "e2": e2, "c2": c2, "B": b, "rod": rod}


def rod_ends(s: int, flex: float, dev: float) -> tuple[np.ndarray, np.ndarray]:
    """(pin 2 centre, ball centre) in the forearm frame."""
    u = u_frames(s, flex, dev)
    return u["c2"], u["B"]


def jacobian(flex: float, dev: float, e: float = 0.2) -> np.ndarray:
    """d ball_z / d q (mm per rad), rows: right, left; columns: flex, dev."""

    def zz(f, d):
        return np.array([ball_z(s, f, d) for s in SIDES])

    jf = (zz(flex + e, dev) - zz(flex - e, dev)) / (2 * e * D)
    jd = (zz(flex, dev + e) - zz(flex, dev - e)) / (2 * e * D)
    return np.column_stack([jf, jd])


def nut_force(tau_servo: float) -> float:
    """Axial force (N) of a lead-screw nut for a servo torque (N m), screw efficiency included."""
    return 2 * math.pi * tau_servo * P.SCREW_ETA / (P.SCREW["lead"] / 1000)


def nut_speed() -> float:
    """mm/s at the servo's no-load speed."""
    return P.FA.HLS_NO_LOAD_RPM / 60 * P.SCREW["lead"]


def capacity(flex: float, dev: float, tau_servo: float) -> dict:
    """Largest pure flex / pure dev joint torque (N m) with both nut forces within nut_force(tau_servo); by virtual
    work tau_q = J^T F (J in m/rad)."""
    j = jacobian(flex, dev) / 1000
    fi = np.linalg.solve(j.T, np.eye(2))  # columns: nut forces per unit flex torque, per unit dev torque
    f = nut_force(tau_servo)
    return {"flex": float(f / np.abs(fi[:, 0]).max()), "dev": float(f / np.abs(fi[:, 1]).max())}


def speeds(flex: float, dev: float) -> dict:
    """Largest pure flex / dev speed (deg/s) with both nuts at most at the no-load speed."""
    j = jacobian(flex, dev)
    v = nut_speed()
    return {"flex": float(v / np.abs(j[:, 0]).max() / D), "dev": float(v / np.abs(j[:, 1]).max() / D)}


def joint_angles(flex: float, dev: float) -> dict:
    """Per side (deg): pin 1 = the block about palm X (0 = pointing along palm -Z), pin 2 = the rod about pin 2 away
    from the block's down axis (+ = toward +x), ball = the rod's angle from vertical (the ball stud lies along y)."""
    rp = r_palm(flex, dev)
    out = {}
    for s in SIDES:
        u = u_frames(s, flex, dev)
        e3p = rp.T @ u["e3"]
        out[s] = {
            "pin1": math.degrees(math.atan2(e3p[1], -e3p[2])),
            "pin2": math.degrees(math.asin(np.clip(u["rod"] @ u["x1"], -1, 1))),
            "ball": math.degrees(math.acos(np.clip(abs(u["rod"][2]), 0, 1))),
        }
    return out


def drive_summary(poses=None) -> dict:
    poses = poses or _rect()
    z = np.array([[ball_z(s, f, d) for s in SIDES] for f, d in poses])
    ang = [joint_angles(f, d) for f, d in poses]
    pin = {k: [min(a[s][k] for a in ang for s in SIDES), max(a[s][k] for a in ang for s in SIDES)] for k in ("pin1", "pin2", "ball")}
    stroke = float(np.ptp(z, axis=0).max())
    return {
        "rod_length": ROD_L,
        "ball_z_range": [float(z.min()), float(z.max())],
        "stroke_mm": stroke,
        "screw_turns": stroke / P.SCREW["lead"],
        "nut_force_cont_N": nut_force(P.TAU_RATED),
        "nut_force_peak_N": nut_force(P.TAU_STALL * P.SERVO_TORQUE_LIMIT),
        "nut_speed_mm_s": nut_speed(),
        "u_joint_deg": pin,
    }


def work_capacity(n: int = 9) -> dict:
    """Smallest joint torque (N m) and speed (deg/s) over the everyday range P.WORK_RANGE."""
    (f0, f1), (d0, d1) = P.WORK_RANGE
    poses = [(f, d) for f in np.linspace(f0, f1, n) for d in np.linspace(d0, d1, n)]
    cont = [capacity(f, d, P.TAU_RATED) for f, d in poses]
    peak = [capacity(f, d, P.TAU_STALL * P.SERVO_TORQUE_LIMIT) for f, d in poses]
    sp = [speeds(f, d) for f, d in poses]
    return {
        "range": P.WORK_RANGE,
        "flex_cont_Nm": min(c["flex"] for c in cont),
        "flex_peak_Nm": min(c["flex"] for c in peak),
        "dev_cont_Nm": min(c["dev"] for c in cont),
        "dev_peak_Nm": min(c["dev"] for c in peak),
        "flex_deg_s": min(s["flex"] for s in sp),
        "dev_deg_s": min(s["dev"] for s in sp),
    }


def full_range_capacity() -> dict:
    """Smallest continuous torque anywhere up to the hard stops, and the largest peak (for the part strength)."""
    poses = _rect()
    cont = [capacity(f, d, P.TAU_RATED) for f, d in poses]
    peak = [capacity(f, d, P.TAU_STALL * P.SERVO_TORQUE_LIMIT) for f, d in poses]
    return {
        "flex_cont_min_Nm": min(c["flex"] for c in cont),
        "dev_cont_min_Nm": min(c["dev"] for c in cont),
        "flex_peak_max_Nm": max(c["flex"] for c in peak),
        "dev_peak_max_Nm": max(c["dev"] for c in peak),
    }


def rod_bundle_gap(poses=None) -> float:
    """Smallest gap (mm) between a rod (as a ROD_D cylinder, ball link cup ignored) and any free sheath."""
    poses = poses or [(f, d) for f in P.POSE_GRID_FLEX for d in P.POSE_GRID_DEV]
    worst = 99.0
    t = np.linspace(0, 1, 40)[:, None]
    for f, d in poses:
        pts = bundle_tubes(f, d).reshape(-1, 3)
        for s in SIDES:
            a, b = rod_ends(s, f, d)
            seg = b + t * (a - b)
            dmin = np.min(np.linalg.norm(pts[:, None, :] - seg[None], axis=2))
            worst = min(worst, float(dmin - P.TUBE_OD / 2 - P.ROD_D / 2))
    return worst


def pocket_reach() -> float:
    """Largest distance from the flex axis (X) of the clamp pocket's outer edge (palm frame): it must stay inside
    the ring opening (RING_IN y), since the pocket swings about X past the ring's dev bosses."""
    y0, y1 = clamp_y()
    yy = max(-y0, y1) + P.POCKET_WALL
    return math.hypot(yy, P.CLAMP_Z[1])


def clamp_y() -> tuple[float, float]:
    """y extent of the clamp stack (from the tube rows)."""
    cells = bundle_cells()
    ys = sorted({round(float(c[1]), 3) for c in cells})
    y0 = ys[0] - P.CLAMP_GROOVE_W / 2 - P.CLAMP_BACK - P.CLAMP_END_T[0] + P.CLAMP_SQUEEZE
    y1 = ys[-1] + P.TUBE_OD / 2 - P.CLAMP_SQUEEZE + P.CLAMP_END_T[1]
    return y0, y1


def clamp_half_x() -> float:
    cells = bundle_cells()
    return float(np.abs(cells[:, 0]).max() + P.CLAMP_GROOVE_W / 2 + P.CLAMP_END_X)


def funnel_half(z: float) -> float:
    """Half width of the free sheath funnel below the comb at height z (forearm frame)."""
    pts = P.FUNNEL
    if z >= pts[0][0]:
        return pts[0][1]
    for (z0, h0), (z1, h1) in zip(pts, pts[1:]):
        if z1 <= z <= z0:
            return h0 + (h1 - h0) * (z0 - z) / (z0 - z1)
    return pts[-1][1]


def bundle_cells() -> np.ndarray:
    """(x, y) of the 32 used cells, from the palm's routes.json when it exists (else the 6 x 6 grid minus 4)."""
    f = P._PALM_PARAMS.parent / "out" / "routes.json"
    if f.exists():
        d = json.loads(f.read_text())
        cells = np.array([[s["cell"][0] - P.W[0], s["cell"][1] - P.W[1]] for s in d["strands"]])
        return np.round(cells, 3)  # exact cell centres (the grid may have an odd count)
    g = [((i - 2.5) * P.CELL_PITCH, (j - 2.5) * P.CELL_PITCH) for i in range(6) for j in range(6)]
    empty = {(3.9, -6.5), (3.9, -3.9), (3.9, -1.3), (3.9, 1.3)}
    return np.array([c for c in g if (round(c[0], 1), round(c[1], 1)) not in empty])


def _herm(p0, t0, p1, t1, n):
    s = np.linspace(0, 1, n)[:, None]
    return (
        (2 * s**3 - 3 * s**2 + 1) * p0
        + (s**3 - 2 * s**2 + s) * t0
        + (-2 * s**3 + 3 * s**2) * p1
        + (s**3 - s**2) * t1
    )


def bend_radii(p: np.ndarray) -> np.ndarray:
    """Radius of the circle through each 3 consecutive points of a polyline."""
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = (
        np.linalg.norm(b - a, axis=1),
        np.linalg.norm(c - b, axis=1),
        np.linalg.norm(a - c, axis=1),
    )
    cr = np.linalg.norm(np.cross(b - a, c - b), axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        r = ab * bc * ca / (2 * cr)
    return np.where(cr < 1e-12, np.inf, r)


def bundle_centre(flex: float, dev: float, n: int = 81):
    """Centre line from the clamp exit (palm z CLAMP_Z[0], along palm -Z) to the comb (forearm z Z_COMB, along -Z).
    A cubic Hermite curve; the two tangent lengths are picked to give the largest smallest bend radius (a free
    sheath bundle takes roughly the shape of least bending)."""
    rp = r_palm(flex, dev)
    p0, d0 = rp @ np.array([0, 0, P.CLAMP_Z[0]]), rp @ np.array([0, 0, -1.0])
    p1, d1 = np.array([0, 0, P.Z_COMB]), np.array([0, 0, -1.0])
    span = np.linalg.norm(p1 - p0)
    best = None
    for k0 in np.linspace(0.3, 2.0, 18):
        for k1 in np.linspace(0.3, 2.0, 18):
            pts = _herm(p0, k0 * span * d0, p1, k1 * span * d1, n)
            r = bend_radii(pts).min()
            if best is None or r > best[0]:
                best = (r, pts)
    return best[1]


def bundle_tubes(flex: float, dev: float, n: int = 81) -> np.ndarray:
    """(32, n, 3) tube centre lines. Each tube keeps its cell: offsets ride on rotation-minimising frames
    (double reflection), with the remaining twist between the palm and the comb spread evenly (worst case)."""
    pts = bundle_centre(flex, dev, n)
    rp = r_palm(flex, dev)
    tan = np.gradient(pts, axis=0)
    tan /= np.linalg.norm(tan, axis=1)[:, None]
    t = -tan  # frame normal points back up the tube, like +Z
    rr = [rp[:, 0]]
    for i in range(n - 1):
        v1 = pts[i + 1] - pts[i]
        c1 = v1 @ v1
        rl = rr[-1] - (2 / c1) * (v1 @ rr[-1]) * v1
        tl = t[i] - (2 / c1) * (v1 @ t[i]) * v1
        v2 = t[i + 1] - tl
        c2 = v2 @ v2
        rn = rl - (2 / c2) * (v2 @ rl) * v2 if c2 > 1e-12 else rl
        rr.append(rn / np.linalg.norm(rn))
    rr = np.array(rr)
    xe = rr[-1]
    ang = math.atan2(np.cross(xe, EX) @ t[-1], xe @ EX)
    fr = []
    for i, s in enumerate(np.linspace(0, 1, n)):
        a = ang * s
        x = rr[i] * math.cos(a) + np.cross(t[i], rr[i]) * math.sin(a)
        fr.append((x, np.cross(t[i], x)))
    fr = np.array(fr)
    cells = bundle_cells()
    return (
        pts[None]
        + cells[:, 0, None, None] * fr[None, :, 0]
        + cells[:, 1, None, None] * fr[None, :, 1]
    )


def bundle_summary(poses=None) -> dict:
    poses = poses or [(f, d) for f in P.POSE_GRID_FLEX for d in P.POSE_GRID_DEV]
    worst, wpose = 1e9, None
    ring_env = np.zeros(2)
    for f, d in poses:
        tubes = bundle_tubes(f, d)
        r = min(bend_radii(p).min() for p in tubes)
        if r < worst:
            worst, wpose = r, (f, d)
        loc = np.einsum("ij,nkj->nki", r_ring(d).T, tubes)  # tube points in the ring frame
        band = (loc[..., 2] >= P.RING_Z[0] - P.TUBE_OD) & (loc[..., 2] <= P.RING_Z[1] + P.TUBE_OD)
        if band.any():
            ring_env = np.maximum(ring_env, np.abs(loc[band][:, :2]).max(axis=0) + P.TUBE_OD / 2)
    t0 = bundle_tubes(0.0, 0.0)
    lengths = np.linalg.norm(np.diff(t0, axis=1), axis=2).sum(axis=1)
    return {
        "min_bend_R": float(worst),
        "worst_pose": wpose,
        "ring_envelope_half": [float(v) for v in ring_env],
        "ring_opening_half": list(P.RING_IN),
        "free_length_q0": [float(lengths.min()), float(lengths.max())],
        "cut_length_add": P.TUBE_SLACK,
    }


def bundle_clearance_to_boxes(boxes: dict, poses=None) -> dict:
    """Smallest gap (mm) between any tube surface and each axis-aligned box {name: (lo xyz, hi xyz)} (forearm)."""
    poses = poses or [(f, d) for f in P.POSE_GRID_FLEX for d in P.POSE_GRID_DEV]
    out = {k: 1e9 for k in boxes}
    for f, d in poses:
        pts = bundle_tubes(f, d).reshape(-1, 3)
        for k, (lo, hi) in boxes.items():
            q = np.maximum(np.maximum(np.asarray(lo) - pts, pts - np.asarray(hi)), 0.0)
            out[k] = min(out[k], float(np.linalg.norm(q, axis=1).min() - P.TUBE_OD / 2))
    return out



def report() -> dict:
    return {"drive": drive_summary(), "work_range": work_capacity(), "full_range": full_range_capacity(),
            "bundle": bundle_summary(), "rod_bundle_gap": rod_bundle_gap(), "pocket_reach": pocket_reach(),
            "clamp_half_x": clamp_half_x(), "torque_limit": P.SERVO_TORQUE_LIMIT}  # fmt: skip


if __name__ == "__main__":
    print(json.dumps(report(), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)))
