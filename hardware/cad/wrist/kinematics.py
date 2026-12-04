"""Tendra Hand wrist: kinematics, drive capacity and sheath-bundle model (numpy only, no CAD).

Everything is in the wrist frame (mm, origin = wrist centre W, V1 world axes), see `wrist_params.py`.

Drive (2-RSS)
-------------
Each side: servo -> spur pinion (20 T) -> gear (50 T) on a crank that turns about an axis parallel to X
(point A, radius r, angle phi measured from +Y toward +Z) -> push rod (rod end at both ends) -> point B on the
palm (a small gimbal, see `rod_frames`). Right side = +X, left = mirror. The two servos are stacked behind the
sheath bundle (right one low, left one high), so the two crank axles sit at slightly different heights.

For small motions dL_i = u_i . dB_i - u_i . dC_i (u_i = unit rod vector crank pin -> B). With J[i, j] = u_i . dB_i/dq_j
and b_i = r * (u_i . t_i) (t_i = crank pin tangent), the rod forces that hold an output torque tau are
f = J^-T tau and the crank torques are b_i f_i; each servo gives at most tau_servo * G at its crank.
    capacity(e) = G * tau_servo / max_i |b_i (J^-T e)_i|
The transmission angle at the crank is asin|u . t| (90 deg = best, 0 = toggle). det J must keep one sign over
the whole range, or the mechanism could pass a singular pose (lock up or flip).

Run `python kinematics.py` for the report, `python kinematics.py --optimise` to search the drive geometry.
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
def crank_plane_x() -> float:
    """x of the crank-end rod-end centre: gear, screw head, washer, rod end, washer, arm (params section 6)."""
    return P.CRANK_ROD_X


def drive_points(drive: dict, side: int) -> tuple[np.ndarray, np.ndarray]:
    """(B in the palm frame, A = crank axle point in the rod plane) for side +1 (right) / -1 (left)."""
    xb, yb, zb = drive["B"]
    i = 0 if side > 0 else 1
    b = np.array([side * xb, yb, zb])
    a = np.array([side * drive["xA"], drive["yA"][i], drive["zA"][i]])
    return b, a


def crank_pin(drive: dict, side: int, phi_deg: float) -> np.ndarray:
    _, a = drive_points(drive, side)
    return a + drive["r"] * (math.cos(phi_deg * D) * EY + math.sin(phi_deg * D) * EZ)


def rod_length(drive: dict, side: int) -> float:
    b, _ = drive_points(drive, side)
    bw = r_palm(*P.Q_MID) @ b
    return float(np.linalg.norm(bw - crank_pin(drive, side, drive["phi0"])))


def solve_phi(drive: dict, side: int, flex: float, dev: float) -> float | None:
    """Crank angle (deg) that puts the rod end on B at (flex, dev); the branch nearest phi0. None if unreachable."""
    b, a = drive_points(drive, side)
    d = r_palm(flex, dev) @ b - a
    r, length = drive["r"], rod_length(drive, side)
    u, v = d @ EY, d @ EZ
    k = (d @ d + r * r - length * length) / (2 * r)
    rho = math.hypot(u, v)
    if abs(k / rho) > 1:
        return None
    psi, al, ref = math.atan2(v, u), math.acos(k / rho), drive["phi0"] * D
    phi = min((psi + al, psi - al), key=lambda q: abs(math.remainder(q - ref, 2 * math.pi)))
    return (ref + math.remainder(phi - ref, 2 * math.pi)) / D


def state(drive: dict, flex: float, dev: float) -> dict | None:
    """Everything about the drive at one pose (per side lists are [right, left])."""
    jac, b_arm = np.zeros((2, 2)), np.zeros(2)
    out = {
        "phi": [],
        "trans": [],
        "mis_crank": [],
        "C": [],
        "B": [],
        "u": [],
        "gimbal_k": [],
        "swivel": [],
    }
    rp = r_palm(flex, dev)
    xp = rp @ EX
    for i, side in enumerate((1, -1)):
        phi = solve_phi(drive, side, flex, dev)
        if phi is None:
            return None
        b, _ = drive_points(drive, side)
        bw, c = rp @ b, crank_pin(drive, side, phi)
        u = (bw - c) / np.linalg.norm(bw - c)
        e = 1e-3
        dbf = (r_palm(flex + e, dev) @ b - r_palm(flex - e, dev) @ b) / (2 * e * D)
        dbd = (r_palm(flex, dev + e) @ b - r_palm(flex, dev - e) @ b) / (2 * e * D)
        jac[i] = (u @ dbf, u @ dbd)
        t = -math.sin(phi * D) * EY + math.cos(phi * D) * EZ
        b_arm[i] = drive["r"] * (u @ t)
        k = np.cross(xp, u)
        k /= np.linalg.norm(k)
        # swivel angle of the palm gimbal fork about palm X (0 = fork pin along palm +Y... measured in the palm)
        kp = rp.T @ k
        out["phi"].append(phi)
        out["trans"].append(math.degrees(math.asin(min(1.0, abs(u @ t)))))
        out["mis_crank"].append(math.degrees(math.asin(min(1.0, abs(u @ EX)))))
        out["C"].append(c)
        out["B"].append(bw)
        out["u"].append(u)
        out["gimbal_k"].append(k)
        out["swivel"].append(math.degrees(math.atan2(kp[2], kp[1])))
        out.setdefault("rod_tilt_in_fork", []).append(
            math.degrees(math.asin(min(1.0, abs(u @ xp))))
        )
    det = float(np.linalg.det(jac))
    if abs(det) < 1e-9:
        return None
    jit = np.linalg.inv(jac.T)
    for name, tw in (("flex", np.array([1.0, 0.0])), ("dev", np.array([0.0, 1.0]))):
        need = (
            np.abs(b_arm * (jit @ tw)) / P.GEAR_RATIO
        )  # servo N.m per output N.m (b in mm, J in mm/rad)
        out[name] = 1.0 / need.max()  # output N.m per servo N.m
        out["F_" + name] = float(np.abs(jit @ tw).max() * 1000.0)  # rod force (N) per output N.m
    out["det"] = det
    return out


def grid(nf: int = 21, nd: int = 11, flex=None, dev=None):
    flex = flex or P.FLEX_STOP
    dev = dev or P.DEV_STOP
    return [(f, d) for f in np.linspace(*flex, nf) for d in np.linspace(*dev, nd)]


def drive_summary(drive: dict, poses=None) -> dict | None:
    rows = [state(drive, f, d) for f, d in (poses or grid())]
    if any(r is None for r in rows):
        return None
    ph = np.array([r["phi"] for r in rows])
    sw = np.array([r["swivel"] for r in rows])
    s = {
        "ratio_flex": min(r["flex"] for r in rows),
        "ratio_dev": min(r["dev"] for r in rows),
        "transmission_min_deg": min(min(r["trans"]) for r in rows),
        "det_sign_changes": len({math.copysign(1, r["det"]) for r in rows}) - 1,
        "mis_crank_max_deg": max(max(r["mis_crank"]) for r in rows),
        "rod_tilt_in_fork_max_deg": max(max(r["rod_tilt_in_fork"]) for r in rows),
        "rod_force_per_Nm": max(max(r["F_flex"], r["F_dev"]) for r in rows),
        "phi_range_deg": [float(ph.min()), float(ph.max())],
        "phi_range_right_deg": [float(ph[:, 0].min()), float(ph[:, 0].max())],
        "phi_range_left_deg": [float(ph[:, 1].min()), float(ph[:, 1].max())],
        "swivel_range_deg": [float(sw.min()), float(sw.max())],
        "rod_length": [rod_length(drive, 1), rod_length(drive, -1)],
    }
    s["servo_travel_deg"] = float(max(np.ptp(ph[:, 0]), np.ptp(ph[:, 1])) * P.GEAR_RATIO)
    s["flex_cont_Nm"] = s["ratio_flex"] * P.TAU_RATED
    s["flex_peak_Nm"] = s["ratio_flex"] * P.TAU_STALL
    s["dev_cont_Nm"] = s["ratio_dev"] * P.TAU_RATED
    s["dev_peak_Nm"] = s["ratio_dev"] * P.TAU_STALL
    pins = [crank_pin(drive, sd, phi) for r in rows for sd, phi in zip((1, -1), r["phi"])]
    s["crank_pin_y_max"] = float(max(p[1] for p in pins))
    s["crank_pin_z_min"] = float(min(p[2] for p in pins))
    return s


def servo_layout(drive: dict) -> dict:
    """Servo shaft positions from the crank axles. The right servo sits behind the bundle (y > 0), the left one in
    front of it (y < 0), both at about the same height; each pinion meshes PINION_BETA below its gear, toward
    the servo, and each servo hangs gear end up (so only the low part of its output face is under the gear)."""
    c = P.GEAR_CENTRE
    b = P.PINION_BETA * D
    out = {}
    L, g = P.STS3215["L"], P.STS3215["shaft_from_gear_end"]
    for side, ya, za in ((1, drive["yA"][0], drive["zA"][0]), (-1, drive["yA"][1], drive["zA"][1])):
        ys = ya + side * c * math.cos(b)
        zs = za - c * math.sin(b)
        out["R" if side > 0 else "L"] = {
            "shaft": (ys, zs),
            "z": (zs - (L - g), zs + g),
            "y": (ys - P.STS3215["W"] / 2, ys + P.STS3215["W"] / 2),
        }
    return out


def packaging_penalty(drive: dict, s: dict) -> float:
    lay = servo_layout(drive)
    pen = 0.0
    for n in "RL":
        pen += max(0.0, lay[n]["z"][1] - P.UPPER_SERVO_TOP)  # servos under the top deck
    pen += max(0.0, P.SERVO_Y_MIN - lay["R"]["y"][0])  # back servo behind the bundle
    pen += max(0.0, lay["L"]["y"][1] + P.SERVO_Y_MIN)  # front servo in front of it
    pen += max(0.0, P.FRONT_INNER_Y + 1.0 - lay["L"]["y"][0])  # front servo inside the front wall
    pen += max(0.0, s["crank_pin_y_max"] + P.ROD_END["head_d"] / 2 + 1.0 - P.BACK_INNER_Y)
    return pen


# -----------------------------------------------------------------------------------------------------
# Clearance of the rods and palm gimbals to the fixed parts (numpy, approximate: boxes and cylinders)
# -----------------------------------------------------------------------------------------------------
def fixed_boxes(drive: dict) -> dict:
    """Axis-aligned boxes (forearm frame) the rods, gimbals and sheaths must stay out of."""
    lay = servo_layout(drive)
    out = {}
    for i, (n, s) in enumerate((("R", 1), ("L", -1))):
        ys, zs = lay[n]["shaft"]
        x0, x1 = sorted((s * (P.SERVO_FACE_X + P.STS3215["spline_h"]), s * (P.SERVO_FACE_X - P.STS3215["H"])))
        out["servo_" + n] = ((x0, lay[n]["y"][0], lay[n]["z"][0]), (x1, lay[n]["y"][1], lay[n]["z"][1]))
        px0, px1 = sorted((s * P.PINION_X[0], s * P.PINION_X[1]))
        rp = P.GEAR_MODULE * (P.PINION_T + 2) / 2
        out["pinion_" + n] = ((px0, ys - rp, zs - rp), (px1, ys + rp, zs + rp))
        ya, za = drive["yA"][i], drive["zA"][i]
        bx0, bx1 = sorted((s * P.BULKHEAD_X[0], s * P.BULKHEAD_X[1]))
        out["bulkhead_" + n] = ((bx0, ya - 8, P.FRAME_Z_BOTTOM), (bx1, ya + 8, za + 9))
        ly0, ly1 = sorted((s * P.FORE_LUG_Y[0], s * P.FORE_LUG_Y[1]))
        out["lug_" + ("B" if s > 0 else "F")] = ((-P.FORE_LUG_HALF_X, ly0, P.TOP_DECK_Z[0]), (P.FORE_LUG_HALF_X, ly1, 8.0))
    return out


def ring_boxes():
    hx, hy, bo, h = P.X_BEARING[1], P.Y_BEARING[1], P.BOSS_R + 2.0, P.RING_H / 2
    out = []
    for s in (-1, 1):
        x0, x1 = sorted((s * P.X_BEARING[0], s * hx))
        y0, y1 = sorted((s * P.Y_BEARING[0], s * hy))
        out += [((x0, -hy, -h), (x1, hy, h)), ((x0, -bo, -bo), (x1, bo, bo))]
        out += [((-hx, y0, -h), (hx, y1, h)), ((-bo, y0, -bo), (bo, y1, bo))]
    return out


def _box_gap(pts: np.ndarray, lo, hi) -> np.ndarray:
    q = np.maximum(np.maximum(np.asarray(lo) - pts, pts - np.asarray(hi)), 0.0)
    return np.linalg.norm(q, axis=1)


def rod_clearances(drive: dict, poses=None) -> dict:
    """Smallest gap (mm, negative = overlap) between each rod / palm gimbal and the fixed parts and the ring."""
    poses = poses or grid(9, 5)
    boxes = fixed_boxes(drive)
    out = {}

    def put(k, v):
        out[k] = min(out.get(k, 1e9), float(v))

    for f, d in poses:
        st = state(drive, f, d)
        if st is None:
            return {"unreachable": -1e3}
        for i, side in enumerate((1, -1)):
            c, b = st["C"][i], st["B"][i]
            t = np.linspace(0.2, 0.85, 12)[:, None]
            rod = c + t * (b - c)
            sph = b[None]
            for k, (lo, hi) in boxes.items():
                if True:
                    put("rod_" + k, (_box_gap(rod, lo, hi) - 3.2).min())
                    put("gimbal_" + k, (_box_gap(sph, lo, hi) - P.SWIVEL_ENVELOPE_R).min())
            # gimbal above the side top plates (|x| > deck)
            put("gimbal_top_deck", b[2] - P.SWIVEL_ENVELOPE_R - P.TOP_DECK_Z[1])
            # gears (cylinders about X)
            za = drive["zA"][i]
            gx0, gx1 = sorted((side * P.GEAR_X[0], side * P.GEAR_X[1]))
            inx = (rod[:, 0] >= gx0 - 3.2) & (rod[:, 0] <= gx1 + 3.2)
            rr = np.hypot(rod[:, 1] - drive["yA"][i], rod[:, 2] - za)
            ro = P.GEAR_MODULE * (P.GEAR_T + 2) / 2
            put("rod_gear", np.where(inx, rr - ro - 3.2, 1e9).min())
            # ring (ring frame): walls and bosses as boxes
            rl = (r_ring(d).T @ np.vstack([rod, sph]).T).T
            g = np.full(len(rl), 1e9)
            for lo, hi in ring_boxes():
                g = np.minimum(g, _box_gap(rl, lo, hi))
            put("rod_ring", (g[:-1] - 3.2).min())
            put("gimbal_ring", g[-1] - P.SWIVEL_ENVELOPE_R)
    return out


_TUBES = None


def bundle_points() -> np.ndarray:
    global _TUBES
    if _TUBES is None:
        _TUBES = np.vstack([bundle_tubes(f, d).reshape(-1, 3) for f in P.POSE_GRID_FLEX for d in P.POSE_GRID_DEV])
    return _TUBES


def bundle_gaps(drive: dict) -> dict:
    pts = bundle_points()
    out = {}
    for k, (lo, hi) in fixed_boxes(drive).items():
        if k.startswith(("servo", "pinion", "bulkhead")):
            out[k] = float((_box_gap(pts, lo, hi) - P.TUBE_OD / 2).min())
    return out


# -----------------------------------------------------------------------------------------------------
# Gear check (Lewis bending, tooth root) for the brass pinion
# -----------------------------------------------------------------------------------------------------
def lewis_stress(torque_nm: float, teeth: int = P.PINION_T) -> float:
    y = {12: 0.245, 15: 0.290, 20: 0.320, 24: 0.337, 30: 0.358, 40: 0.389}.get(
        teeth, 0.32
    )  # Lewis Y, 20 deg
    ft = torque_nm * 1000.0 / (P.GEAR_MODULE * teeth / 2)  # N
    return ft / (P.GEAR_FACE * P.GEAR_MODULE * y)  # MPa


# -----------------------------------------------------------------------------------------------------
# Sheath bundle (32 PTFE tubes from the palm clamp to the forearm comb)
# -----------------------------------------------------------------------------------------------------
def bundle_cells() -> np.ndarray:
    """(x, y) of the 32 used cells, from the palm's routes.json when it exists (else the 6 x 6 grid minus 4)."""
    f = P._PALM_PARAMS.parent / "out" / "routes.json"
    if f.exists():
        d = json.loads(f.read_text())
        cells = np.array([[s["cell"][0] - P.W[0], s["cell"][1] - P.W[1]] for s in d["strands"]])
        return np.round(cells / P.CELL_PITCH - 0.5) * P.CELL_PITCH + P.CELL_PITCH / 2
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
        band = np.abs(loc[..., 2]) <= P.RING_H / 2 + P.TUBE_OD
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


# -----------------------------------------------------------------------------------------------------
# Optimiser (simple evolution strategy, numpy only)
# -----------------------------------------------------------------------------------------------------
BOUNDS = {
    "xB": (24.0, 31.0),
    "yB": (4.0, 20.0),
    "zB": (-2.0, 6.0),
    "yAR": (1.6, 8.0),
    "yAL": (-10.0, -1.6),
    "zAL": (-80.0, -40.0),
    "dzA": (-8.0, 8.0),  # zA_right - zA_left
    "r": (20.0, 31.0),
    "phi0": (-40.0, 40.0),
}


def _drive_from(x: np.ndarray) -> dict:
    v = dict(zip(BOUNDS, x))
    return {
        "B": (v["xB"], v["yB"], v["zB"]),
        "xA": crank_plane_x(),
        "yA": (v["yAR"], v["yAL"]),
        "zA": (v["zAL"] + v["dzA"], v["zAL"]),
        "r": v["r"],
        "phi0": v["phi0"],
    }


def score(x: np.ndarray, poses) -> tuple[float, dict | None]:
    drive = _drive_from(x)
    s = drive_summary(drive, poses)
    if s is None:
        return -1e3, None
    pen = (
        5 * max(0, P.MIN_TRANSMISSION_DEG + 4 - s["transmission_min_deg"])
        + 50 * s["det_sign_changes"]
    )
    pen += 2 * max(0, s["mis_crank_max_deg"] - 12) + 0.05 * max(0, s["servo_travel_deg"] - 280)
    pen += 3 * packaging_penalty(drive, s)
    gaps = list(rod_clearances(drive, poses).values()) + list(bundle_gaps(drive).values())
    pen += 10 * sum(max(0.0, 1.0 - g) for g in gaps)
    val = (
        min(s["ratio_flex"] / P.TARGET_FLEX_CONT, s["ratio_dev"] / P.TARGET_DEV_CONT) * P.TAU_RATED
    )
    return val - 0.1 * pen + 0.002 * drive["zA"][1], s


def optimise(seed: int = 1, pop: int = 400, gens: int = 40):
    rng = np.random.default_rng(seed)
    lo = np.array([b[0] for b in BOUNDS.values()])
    hi = np.array([b[1] for b in BOUNDS.values()])
    poses = grid(7, 4)
    xs = [lo + (hi - lo) * rng.random(len(lo)) for _ in range(pop)]
    sc = [score(x, poses) for x in xs]
    order = np.argsort([-s[0] for s in sc])
    elite = [xs[i] for i in order[:20]]
    for g in range(gens):
        new = [
            np.clip(e + (hi - lo) * 0.05 * 0.95**g * rng.standard_normal(len(lo)), lo, hi)
            for e in elite
            for _ in range(8)
        ]
        allx = elite + new
        sc = [score(x, poses) for x in allx]
        order = np.argsort([-s[0] for s in sc])
        elite = [allx[i] for i in order[:20]]
    return _drive_from(elite[0])


def report() -> dict:
    s = drive_summary(P.DRIVE)
    b = bundle_summary()
    return {"drive": s, "servos": servo_layout(P.DRIVE), "bundle": b,
            "pinion_stress_MPa_at_stall": lewis_stress(P.TAU_STALL),
            "pinion_stress_MPa_at_rated": lewis_stress(P.TAU_RATED)}  # fmt: skip


if __name__ == "__main__":
    if "--optimise" in sys.argv:
        seed = (
            int(sys.argv[sys.argv.index("--optimise") + 1])
            if len(sys.argv) > sys.argv.index("--optimise") + 1
            else 1
        )
        d = optimise(seed)
        print(
            {
                k: (
                    tuple(round(float(x), 2) for x in v)
                    if isinstance(v, tuple)
                    else round(float(v), 2)
                )
                for k, v in d.items()
            }
        )
        s = drive_summary(d)
        print(json.dumps(s, indent=1, default=float))
        print("packaging penalty", packaging_penalty(d, s), servo_layout(d))
    else:
        print(
            json.dumps(
                report(),
                indent=1,
                default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o),
            )
        )
