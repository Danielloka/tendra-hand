"""Tendra Hand wrist: kinematics, cable-drive capacity and sheath-bundle model (numpy only, no CAD).

Everything is in the wrist frame (mm, origin = wrist centre W, V1 world axes), see `wrist_params.py`.

Cable drive (2026-12-11)
------------------------
Four strands run from stops in the forearm (point S, forearm frame) up to a dowel on the palm (point A, palm frame)
and back down to a dead end next to the stop (a 2:1 tackle: the strand length counts both legs).
Each wrist servo drives one diagonal pair as an antagonistic loop on its spool (radius r): pulling the first
strand of the pair shortens it and lets the second one out by about the same length. The servo angle is
    theta_i = -(L_pull,i(q) - L_pull,i(0)) / r          (q = (flex, dev) in rad)
and J = d theta / d q (2 x 2). By virtual work the joint torques are tau_q = J^T tau_servo (times the sheath
friction efficiency eta = exp(-mu * wrap)), and a pure flexion move at most turns the servo that must turn
fastest at its no-load speed. The loop length L_pull + L_other must stay (nearly) constant, or the loop slackens
or over-tightens over the range: `cable_summary` reports how much.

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


# -----------------------------------------------------------------------------------------------------
# Cable drive
# -----------------------------------------------------------------------------------------------------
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


def anchor(c) -> np.ndarray:
    """Centre of the anchor dowel on the palm, palm frame."""
    return np.array([c[0] * P.ANCHOR_X, c[1] * P.ANCHOR_Y, P.ANCHOR_Z])


def legs(c) -> tuple[tuple[np.ndarray, np.ndarray], tuple[np.ndarray, np.ndarray]]:
    """((palm point, forearm point) of the live leg, the same of the dead leg). The palm points are where the legs
    leave the dowel (its centre -+ LEG_DY in palm y: inner, outer); the forearm points are below them, moved in by
    STOP_IN (inner leg) / DEAD_IN (outer leg). The inner leg is live unless the corner is in P.LIVE_OUTER."""
    a = anchor(c)
    out = []
    for k, (ix, iy) in ((-1, P.STOP_IN), (1, P.DEAD_IN)):  # inner, outer
        p = a + np.array([0.0, c[1] * k * P.LEG_DY, 0.0])
        s = np.array([c[0] * (P.ANCHOR_X - ix), c[1] * (P.ANCHOR_Y + k * P.LEG_DY - iy), P.STOP_TOP_Z])
        out.append((p, s))
    if tuple(c) in P.LIVE_OUTER:
        out.reverse()
    return out[0], out[1]


def stop(c) -> np.ndarray:
    """The live leg's stop (top of the bell mouth), forearm frame."""
    return legs(c)[0][1]


def strand_length(c, flex: float, dev: float) -> float:
    """Free strand of one corner: live leg + dead leg (the wrap round the dowel is constant)."""
    rp = r_palm(flex, dev)
    return float(sum(np.linalg.norm(rp @ p - s) for p, s in legs(c)))


def servo_angles(flex: float, dev: float) -> np.ndarray:
    """Spool angles (rad) of servos R, L from q = 0: + = the servo has pulled its flexing strand in."""
    r = P.WRIST_SPOOL_R
    return np.array(
        [-(strand_length(P.LOOPS[s][0], flex, dev) - strand_length(P.LOOPS[s][0], 0.0, 0.0)) / r for s in ("R", "L")]
    )


def loop_change(flex: float, dev: float) -> np.ndarray:
    """Change of each loop's total strand length (mm) from q = 0 (+ = the loop is stretched tighter)."""
    out = []
    for s in ("R", "L"):
        a, b = P.LOOPS[s]
        out.append(
            strand_length(a, flex, dev) + strand_length(b, flex, dev) - strand_length(a, 0, 0) - strand_length(b, 0, 0)
        )
    return np.array(out)


def jacobian(flex: float, dev: float, e: float = 0.25) -> np.ndarray:
    """d theta / d q (rad of spool per rad of joint), columns flex, dev."""
    jf = (servo_angles(flex + e, dev) - servo_angles(flex - e, dev)) / (2 * e * D)
    jd = (servo_angles(flex, dev + e) - servo_angles(flex, dev - e)) / (2 * e * D)
    return np.column_stack([jf, jd])


def sheath_eff() -> float:
    """Sheath bends (capstan) x the tackle pulley's friction x the crossing idlers (the ideal 2:1 is already in J)."""
    tackle = (1 + P.TACKLE_EFF) / 2
    return math.exp(-P.SHEATH_MU * P.SHEATH_WRAP_DEG * D) * tackle * P.IDLER_EFF**2


def crossing(c) -> dict:
    """The crossing below corner c's live stop (forearm frame, xy): stop s, exit e, unit track direction u, idler
    centres i1, i2 (z: P.Z_IDLER1 / P.Z_IDLER2), track length."""
    s = stop(c)[:2]
    e = np.array(P.CROSS_EXIT[tuple(c)], float)
    L = float(np.linalg.norm(e - s))
    u = (e - s) / L
    r = P.IDLER_WRAP_R
    return {"s": s, "e": e, "u": u, "i1": s + u * r, "i2": e - u * r, "length": L}


def dead_layout(c) -> dict:
    """Corner c's dead-end anchor (forearm frame): dead hole d (xy), rod centre y / z, strand run-off z, knot x (the
    bridge hole and the pit), slot end / bridge start y0, bridge end / pit start yb, pit end yp, inner wall face
    yw, the block's inner x edge x_in."""
    _, (_, d) = legs(c)
    sx, sy = c
    xw = P.SHELL_HALF_X - P.SHELL_T
    yw = (P.SHELL_Y[1] if sy > 0 else P.SHELL_Y[0]) - sy * P.SHELL_T
    rd, rz = P.DEAD_ROD
    ry = d[1] + sy * (rd / 2 + P.WRIST_STRAND_D / 2)
    pw, pl, _ = P.DEAD_PIT
    xk = sx * min(abs(d[0]), xw - pw / 2 - 0.8)
    y0 = ry + sy * (rd / 2 + 0.3)
    yb = y0 + sy * P.DEAD_BRIDGE
    x_in = min(d[0] - sx * 2.8, xk - sx * (pw / 2 + 0.95), key=lambda v: sx * v)
    return {
        "d": d[:2],
        "ry": ry,
        "rz": rz,
        "zc": rz - rd / 2 - P.WRIST_STRAND_D / 2,
        "xk": xk,
        "xw": xw,
        "x_in": x_in,
        "y0": y0,
        "yb": yb,
        "yp": yb + sy * pl,
        "yw": yw,
    }


def idler_access(c, key: str) -> tuple[np.ndarray, np.ndarray, float]:
    """Idler `key` ('i1'/'i2') of corner c: centre (x, y, z), the access direction (xy unit, along the axle) and the
    distance from the centre to the outside of the frame's outer box along it."""
    x = crossing(c)
    n = np.array([-x["u"][1], x["u"][0]]) * P.IDLER_ACCESS[tuple(c)]
    p = x[key]
    lim = []
    for i, (lo, hi) in enumerate(((-P.SHELL_HALF_X, P.SHELL_HALF_X), P.SHELL_Y)):
        if abs(n[i]) > 1e-9:
            lim.append(((hi if n[i] > 0 else lo) - p[i]) / n[i])
    z = P.Z_IDLER1 if key == "i1" else P.Z_IDLER2
    return np.array([p[0], p[1], z]), n, float(min(lim))


def capacity(flex: float, dev: float, tau_servo: float) -> dict:
    """Largest pure flexion / deviation torque (N m) at this pose with |servo torque| <= tau_servo."""
    j = jacobian(flex, dev)
    jt_inv = np.linalg.inv(j.T)
    out = {}
    for name, e in (("flex", np.array([1.0, 0.0])), ("dev", np.array([0.0, 1.0]))):
        u = jt_inv @ e  # servo torques (N m) per N m of joint torque
        out[name] = tau_servo * sheath_eff() / np.abs(u).max()
    return out


def cable_summary(poses=None) -> dict:
    """Capacity, speed, loop-length change, strand forces and angles, and spool travel over the working envelope."""
    poses = poses or envelope_grid(21, 11)
    tau_r, tau_p = P.TAU_RATED, P.TAU_STALL * P.SERVO_TORQUE_LIMIT
    w = P.SERVO_SPEED * D  # rad/s at the spool
    cont, peak, spf, spd, lc, th, dets = [], [], [], [], [], [], []
    tilt_stop = tilt_anchor = 0.0
    for f, d in poses:
        cont.append(capacity(f, d, tau_r))
        peak.append(capacity(f, d, tau_p))
        j = jacobian(f, d)
        dets.append(np.linalg.det(j))
        spf.append(w / np.abs(j @ np.array([1.0, 0.0])).max() / D)
        spd.append(w / np.abs(j @ np.array([0.0, 1.0])).max() / D)
        lc.append(loop_change(f, d))
        th.append(servo_angles(f, d))
        rp = r_palm(f, d)
        for c in CORNERS:
            u = rp @ legs(c)[0][0] - stop(c)
            u /= np.linalg.norm(u)
            tilt_stop = max(tilt_stop, math.degrees(math.acos(min(1.0, abs(u[2])))))
            zp = rp @ np.array([0.0, 0.0, 1.0])  # the strand leaves the anchor downward: angle to palm -Z
            tilt_anchor = max(tilt_anchor, math.degrees(math.acos(max(-1.0, min(1.0, float(-u @ -zp))))))
    lc, th = np.array(lc), np.array(th)
    return {
        "flex_cont_Nm": float(min(c["flex"] for c in cont)),
        "flex_peak_Nm": float(min(c["flex"] for c in peak)),
        "dev_cont_Nm": float(min(c["dev"] for c in cont)),
        "dev_peak_Nm": float(min(c["dev"] for c in peak)),
        "flex_cont_Nm_q0": float(capacity(0, 0, tau_r)["flex"]),
        "sheath_eff": sheath_eff(),
        "strand_force_rated_N": tau_r / (P.WRIST_SPOOL_R / 1000),
        "dowel_force_limit_N": 2 * tau_p / (P.WRIST_SPOOL_R / 1000),
        "strand_force_limit_N": tau_p / (P.WRIST_SPOOL_R / 1000),
        "flex_speed_min_deg_s": float(min(spf)),
        "dev_speed_min_deg_s": float(min(spd)),
        "loop_change_mm": [float(lc.min()), float(lc.max())],
        "spool_travel_deg": [float(np.degrees(th.min())), float(np.degrees(th.max()))],
        "jacobian_det_sign_changes": int(np.sum(np.diff(np.sign(dets)) != 0)),
        "strand_tilt_at_stop_deg": tilt_stop,
        "strand_swing_at_anchor_deg": tilt_anchor,
    }


def ring_clearance(poses=None, n: int = 80) -> tuple[float, tuple]:
    """Smallest clearance (mm, + = clear) between any strand leg's surface and the ring, over the poses (default:
    the envelope), and where. Ring frame; the ring = its outer box minus the opening, z RING_Z, plus the four
    round pin bosses (r RING_BOSS_R; the dev bosses cut at DEV_BOSS_TOP)."""
    poses = poses or envelope_grid(13, 7)
    ix, iy = P.RING_IN
    ox, oy = P.RING_OUT
    z0, z1 = P.RING_Z
    worst = (99.0, None)
    t = np.linspace(0.0, 1.0, n)[:, None]
    for f, d in poses:
        rr, rp = r_ring(d), r_palm(f, d)
        for c in CORNERS:
            for leg, (p, s) in enumerate(legs(c)):
                q = (s + t * (rp @ p - s)) @ rr  # ring frame
                ax, ay, z = np.abs(q[:, 0]), np.abs(q[:, 1]), q[:, 2]
                dz = np.maximum(z0 - z, z - z1)
                d_box = np.maximum.reduce([ax - ox, ay - oy, dz])  # > 0 outside the outer box (signed, approx.)
                d_hole = np.minimum(ix - ax, iy - ay)  # > 0 inside the opening
                d_wall = np.maximum(d_box, np.where(dz < 0, d_hole, -99.0))
                d_wall = np.where(d_hole > 0, np.maximum(d_hole, d_box), d_box)
                bx = np.where((ax > ix - 0.5) & (ax < ox), np.hypot(q[:, 1], z) - P.RING_BOSS_R, 99.0)
                by = np.where((ay > iy - 0.5) & (ay < oy) & (z < P.DEV_BOSS_TOP), np.hypot(q[:, 0], z) - P.RING_BOSS_R, 99.0)
                g = np.minimum.reduce([d_wall, bx, by]) - P.WRIST_STRAND_D / 2
                k = int(np.argmin(g))
                if g[k] < worst[0]:
                    worst = (float(g[k]), (f, d, c, leg, np.round(q[k], 1).tolist()))
    return worst


def work_capacity(n: int = 9) -> dict:
    """Smallest joint torque (N m) over the everyday range P.WORK_RANGE: continuous (rated) and peak (limit)."""
    (f0, f1), (d0, d1) = P.WORK_RANGE
    poses = [(f, d) for f in np.linspace(f0, f1, n) for d in np.linspace(d0, d1, n)]
    cont = [capacity(f, d, P.TAU_RATED) for f, d in poses]
    peak = [capacity(f, d, P.TAU_STALL * P.SERVO_TORQUE_LIMIT) for f, d in poses]
    return {
        "range": P.WORK_RANGE,
        "flex_cont_Nm": min(c["flex"] for c in cont),
        "flex_peak_Nm": min(c["flex"] for c in peak),
        "dev_cont_Nm": min(c["dev"] for c in cont),
        "dev_peak_Nm": min(c["dev"] for c in peak),
    }


def strand_xy_at(c, flex: float, dev: float, z: float, leg: int = 0) -> np.ndarray:
    """Where a leg (0 live, 1 dead) of a corner's strand crosses the plane z (forearm frame)."""
    p, s = legs(c)[leg]
    a = r_palm(flex, dev) @ p
    t = (z - s[2]) / (a[2] - s[2])
    return (s + t * (a - s))[:2]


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
    return {"cable": cable_summary(), "work_range": work_capacity(), "bundle": bundle_summary(), "pocket_reach": pocket_reach(),
            "clamp_half_x": clamp_half_x(), "spool_r": P.WRIST_SPOOL_R,
            "torque_limit": P.SERVO_TORQUE_LIMIT}  # fmt: skip


if __name__ == "__main__":
    print(json.dumps(report(), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)))
