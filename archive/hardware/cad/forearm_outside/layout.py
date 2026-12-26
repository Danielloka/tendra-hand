"""Spools-outside forearm layout, version 2 "slim" (2026-12-19): the module path, the 16 slots, the fan, checks.

Run:  uv run --no-project --python 3.12 --with numpy --with scipy python hardware/cad/forearm_outside/layout.py
      [--search]   (assignment search for the fan, ~10 min; result in assignment.json)

Numbers and polylines only (no CAD): build.py and the checks read the same geometry.

The module (face coordinates: dy across the face from the spool axis, z along the forearm, spool centre (0, 0)):
the strand leaves the drum (r 5) at ALPHA from the forearm axis, outward, runs bare into its stop block (strand
hole, 1.5 shoulder, then the tube's 6 mm grip bore, all on the strand's line), the tube bends once (R 15) from ALPHA
to BETA and runs straight at BETA past the modules above. Every module is the same; tube k of a face lies one
"lane" outside tube k+1, so the tubes never cross. A on the +dy side (hub groove plane), B on -dy (tensioner).
Version 2: two columns per face (y = +-SHAFT_Y, 12.5 apart in z); their inner tubes cross in different layers, so
the module is also checked against the other column (cross_checks). The forearm is built in the design frame
(spool faces +-x) and turned 90 deg about z into the wrist frame (TURN).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as P  # noqa: E402

ROUTES = Path(P.PALM.__file__).parent / "out" / "routes.json"
OUT = HERE / "out"

# -----------------------------------------------------------------------------------------------------
# heights (wrist frame)
# -----------------------------------------------------------------------------------------------------
MODULE_FLOOR = P.WP.MODULE_CUT[4] + 1.0  # -130: the wrist's actuator modules stand on the top plate
TOP_GAP = 6.5  # top servo's shaft plane -> top plate underside (case half width 6 + 0.5)
SUB_Z = [MODULE_FLOOR - P.STACK_DROP - P.TOP_PLATE_T - TOP_GAP - (P.N_SUB - 1 - j) * P.SUB_PITCH
         for j in range(P.N_SUB)]  # shaft planes of the 8 sub-levels
TOP_PLATE = (SUB_Z[-1] + TOP_GAP, SUB_Z[-1] + TOP_GAP + P.TOP_PLATE_T)
BOTTOM = SUB_Z[0] - 12.0  # bottom cap top: under the lowest spools' cups (r 10.5)
N_COL = P.N_SUB // 2  # spools per column
Z_COMB_BOTTOM = P.WP.FRAME_Z_BOTTOM  # -68
FAN_TOP = Z_COMB_BOTTOM - 4.0


# -----------------------------------------------------------------------------------------------------
# the module (2D, face coordinates)
# -----------------------------------------------------------------------------------------------------
SPOOL_OBST = (
    P.FLANGE_R + P.TUBE_OD / 2 + 0.6
)  # tube centre <-> a spool it passes (flanges r 8.5 in the tube planes)


def module(alpha: float, beta: float, s0: float, L: float = 200.0) -> dict:
    a, b = math.radians(alpha), math.radians(beta)
    p0 = np.array([P.SPOOL_R * math.cos(a), -P.SPOOL_R * math.sin(a)])  # tangent point on the drum
    d = np.array([math.sin(a), math.cos(a)])
    stop0 = p0 + s0 * d  # block bottom: strand enters
    t0 = stop0 + P.STOP_SHOULDER * d  # tube end (shoulder)
    t1 = t0 + P.SHEATH_GRIP * d  # tube leaves the block
    c = t1 + P.R_TUBE * np.array([-math.cos(a), math.sin(a)])
    arc = [
        c + P.R_TUBE * np.array([math.cos(a - th), -math.sin(a - th)])
        for th in np.linspace(0, a - b, 16)
    ]
    e = arc[-1]
    db = np.array([math.sin(b), math.cos(b)])
    tube = np.vstack([[t0, t1], arc[1:], [e + L * db]])
    return {
        "alpha": alpha,
        "beta": beta,
        "s0": s0,
        "strand": np.array([p0, t0]),
        "tube": tube,
        "block": np.array([stop0, t1]),
        "dir": d,
        "end": e,
        "dir_b": db,
    }


def dense(p: np.ndarray, step: float = 0.25) -> np.ndarray:
    out = [p[0]]
    for a, b in zip(p[:-1], p[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * t for t in np.linspace(0, 1, n + 1)[1:]]
    return np.array(out)


def _dmin(A, B):
    return float(np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2)))


def module_checks(m: dict) -> dict:
    up = np.array([0.0, P.PITCH])
    T = dense(m["tube"], 0.5)
    T = T[T[:, 1] < N_COL * P.PITCH]
    blk = dense(m["block"], 0.25)
    r = {
        # block surface <-> own ratchet cup (the blocks and their webs reach the cup's depth)
        "block_to_cup": float(np.min(np.hypot(*blk.T))) - P.BLOCK_W / 2 - P.CUP_R,
        "block_to_upper_cup": float(np.min(np.hypot(blk[:, 0], blk[:, 1] - P.PITCH)))
        - P.BLOCK_W / 2
        - P.CUP_R,
        "tube_to_upper_spool": float(np.min(np.hypot(T[:, 0], T[:, 1] - P.PITCH))) - SPOOL_OBST,
        "tube_to_upper_strand": _dmin(T, dense(m["strand"] + up)) - P.TUBE_OD / 2 - 0.2,
        "tube_to_upper_block": _dmin(T, dense(m["block"] + up)) - P.TUBE_OD / 2 - P.BLOCK_W / 2,
        "tube_to_upper_tube": _dmin(T[::2], dense(m["tube"] + up, 0.5)[::2]) - P.TUBE_OD,
        "turn_deg": m["alpha"],
    }
    return r


def cross_checks(m: dict) -> dict:
    """The other column of the same face: 2 SHAFT_Y away in dy (its A side toward this column's B side), 12.5 off
    in z. Its hub-strand tubes (layer 23.85) pass under this column's tensioner-side stop blocks and their webs
    (which reach from the wall to 32.85), its spools and pillars; this column's tensioner tubes (layer 30.55) pass
    its spools and pillars. Blocks of the other layer are below / above them."""
    off = -2 * P.SHAFT_Y
    T = dense(m["tube"], 0.5)
    T = T[T[:, 1] < N_COL * P.PITCH]
    blk = dense(m["block"], 0.25)
    zoffs = [P.SUB_PITCH + P.PITCH * n for n in range(-N_COL, N_COL)]
    other_a = np.vstack([T + [off, zo] for zo in zoffs])  # other column's A tubes (this column's face coords)
    mine_b = T * [-1, 1]  # this column's B tubes
    blk_b = blk * [-1, 1]
    sp = np.array([[0.0, P.PITCH * n] for n in range(-N_COL, N_COL + 1)])
    pil = np.array([[0.0, P.PITCH * n + P.SUB_PITCH] for n in range(-N_COL, N_COL)])
    return {
        "other_A_tube_to_my_B_block": _dmin(other_a[::2], blk_b) - P.TUBE_OD / 2 - P.BLOCK_W / 2,
        "other_A_tube_to_my_spool": _dmin(other_a[::2], sp) - SPOOL_OBST,
        "other_A_tube_to_my_pillar": _dmin(other_a[::2], pil) - P.PILLAR["dy"] - P.TUBE_OD / 2,
        "my_B_tube_to_other_spool": _dmin(mine_b[::2], sp + [off, P.SUB_PITCH]) - SPOOL_OBST,
        "my_B_tube_to_other_pillar": _dmin(mine_b[::2], pil + [off, P.SUB_PITCH]) - P.PILLAR["dy"] - P.TUBE_OD / 2,
    }


def module_ok(r: dict) -> bool:
    return (
        r["block_to_cup"] >= P.STOP_GAP_TO_CUP
        and r["block_to_upper_cup"] >= P.STOP_GAP_TO_CUP
        and r["tube_to_upper_spool"] >= 0
        and r["tube_to_upper_strand"] >= 0.3
        and r["tube_to_upper_block"] >= 0.5
        and r["tube_to_upper_tube"] >= P.TUBE_GAP
    )


def module_search() -> dict:
    """Smallest strand angle (least friction, narrowest fan) that clears everything; then the smallest slant."""
    for alpha in np.arange(6.0, 60.0, 0.5):
        for beta in np.arange(2.0, alpha, 0.5):
            for s0 in np.arange(2.0, 16.0, 0.5):
                m = module(alpha, beta, s0)
                if module_ok(module_checks(m)) and min(cross_checks(m).values()) >= 0.5:
                    return m
    raise RuntimeError("no module fits")


_MOD_CACHE = OUT / "module.json"


def get_module() -> dict:
    key = json.dumps(
        [P.R_TUBE, P.BLOCK_W, P.STOP_GAP_TO_CUP, P.TUBE_GAP, P.PITCH, P.CUP_R, P.FLANGE_R, P.SHAFT_Y, "v2"]
    )
    if _MOD_CACHE.exists():
        d = json.loads(_MOD_CACHE.read_text())
        if d["key"] == key:
            return module(d["alpha"], d["beta"], d["s0"])
    m = module_search()
    OUT.mkdir(exist_ok=True)
    _MOD_CACHE.write_text(
        json.dumps({"key": key, "alpha": m["alpha"], "beta": m["beta"], "s0": m["s0"]})
    )
    return m


MOD = get_module()


# -----------------------------------------------------------------------------------------------------
# slots in 3D (level-local and wrist frame)
# -----------------------------------------------------------------------------------------------------
def rot(d: int) -> np.ndarray:
    a = d * math.pi / 2
    c, s = round(math.cos(a)), round(math.sin(a))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


TURN = rot(1)  # design frame -> wrist frame (local +x -> wrist +y)


def col_y(j: int) -> float:
    """Spool column (local y) of sub-level j's +x servo."""
    return P.SHAFT_Y if j % 2 == 0 else -P.SHAFT_Y


def face_to_local(p2: np.ndarray, side: str, yc: float) -> np.ndarray:
    """(dy, z-offset) of the module (A side) -> local 3D points (+x face, column yc) in the strand's groove plane."""
    p2 = np.atleast_2d(p2)
    sg = P.SIDE[side]
    return np.c_[np.full(len(p2), P.G[side]), yc + sg * p2[:, 0], p2[:, 1]]


def slot_local(j: int, d: int, pts: np.ndarray) -> np.ndarray:
    """Module points of sub-level j's servo on face d (0: +x, 1: -x = turned 180 deg) in the local frame."""
    return pts @ rot(2 * d).T + [0, 0, SUB_Z[j]]


def to_wrist(pts: np.ndarray) -> np.ndarray:
    return np.asarray(pts) @ TURN.T


def slot_name(j: int, d: int) -> str:
    return f"S{j}{'PN'[d]}"


TOP_BLOCK_Z = float(MOD["block"][:, 1].max() + P.BLOCK_W / 2)
# fan start: above the top spool's blocks and above the R 15 turn to vertical that follows them (+ 1)
FAN_START = SUB_Z[-1] + float(max(MOD["end"][1], TOP_BLOCK_Z)) + 1.0 + P.R_TUBE * math.sin(math.radians(MOD["beta"])) + 1.0


def column_top_block(j: int) -> float:
    """Wrist z of the top of the highest stop block in sub-level j's column."""
    jt = max(i for i in range(P.N_SUB) if i % 2 == j % 2)
    return SUB_Z[jt] + TOP_BLOCK_Z


def z_vertical(j: int) -> float:
    """Where sub-level j's tubes turn straight up: at the body's top, or above their column's top block."""
    return max(TOP_PLATE[1], column_top_block(j) + 1.0)


def tube_rel(j: int, side: str, z_end: float, yc: float) -> np.ndarray:
    """Module tube (local, +x face) of sub-level j up to wrist z = z_end: the module's path, straight at BETA up to
    z_vertical(j), then (if that is under z_end) an R 15 arc to vertical and straight up."""
    t = MOD["tube"].copy()
    e, db = MOD["end"], MOD["dir_b"]
    zv = min(z_vertical(j), z_end) - SUB_Z[j]
    sp = (zv - e[1]) / db[1]
    pts = list(t[:-1]) + [e + sp * db]
    if z_vertical(j) < z_end:
        b = math.radians(MOD["beta"])
        p = pts[-1]
        c = p + P.R_TUBE * np.array([-math.cos(b), math.sin(b)])
        for th in np.linspace(0, b, 8)[1:]:
            pts.append(c + P.R_TUBE * np.array([math.cos(b - th), -math.sin(b - th)]))
        q = pts[-1]
        pts.append(np.array([q[0], z_end - SUB_Z[j]]))
    return face_to_local(np.array(pts), side, yc)


def slots() -> list[dict]:
    """16 slots, wrist frame."""
    out = []
    for j in range(P.N_SUB):
        for d in range(2):
            yc = col_y(j)
            s = {"name": slot_name(j, d), "j": j, "d": d, "col_y": yc}
            for side in ("A", "B"):
                st = to_wrist(slot_local(j, d, face_to_local(MOD["strand"], side, yc)))
                tb = to_wrist(slot_local(j, d, tube_rel(j, side, FAN_START, yc)))
                slope = MOD["dir_b"][0] / MOD["dir_b"][1] if z_vertical(j) >= FAN_START else 0.0
                sl = rot(2 * d) @ np.array([0, P.SIDE[side] * slope, 0])
                s[side] = {"strand": st, "tube": tb, "start": tb[-1, :2], "slope": (TURN @ sl)[:2]}
            out.append(s)
    return out


# -----------------------------------------------------------------------------------------------------
# the fan to the wrist comb (elastic-band router, like ../forearm_radial/fan.py, with slanted starts)
# -----------------------------------------------------------------------------------------------------
JOINTS = [
    "index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "thumb_cmc_rot",
    "middle_pip", "middle_mcp_flex", "middle_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd",
    "little_pip", "little_mcp_flex", "little_mcp_abd",
]  # fmt: skip
GAP, R_MIN, DZ = 2.8, 22.0, 1.0
W_BEND, W_SEP, W_MOD, W_CURV, W_SHELL = 1.0, 300.0, 1500.0, 20000.0, 1500.0
K_BASIS = 10
CURV_STAGES = (1.0, 4.0, 16.0)
BOX_CLR = 0.5  # tube surface <-> wrist modules, servo cases, tab post
SHELL_CLR = 1.3  # tube centre <-> transition shell inside (tube r 1 + 0.3)


def comb_cells() -> dict:
    d = json.loads(ROUTES.read_text())
    return {
        s["name"]: np.round(np.array(s["cell"][:2]) - np.array(P.W[:2]), 3) for s in d["strands"]
    }


TAB_POST = {"hx": 8.0, "hy": 5.5}  # post under the wrist servos' inner tabs (top_plate), half sizes


def module_boxes() -> list[tuple]:
    """Keep-outs of the fan (wrist frame, relative to W): the wrist's two actuator modules on their stands, and the
    parts of the wrist servos that stick out of the modules toward the middle: cases, tabs and the post under the
    inner tabs (2026-12-23: two tubes used to run through the cases)."""
    x0, x1, y0, y1, z0, z1 = P.WP.MODULE_CUT
    z0 = TOP_PLATE[1]  # the modules' stands reach down to the top plate
    sx, hw, zt = P.WP.SCREW_XY[0], P.CASE_W / 2, P.WP.SERVO_TOP_Z
    case = (sx - P.WP.HLS_X1, sx, -hw, hw, zt - P.CASE_H, zt)
    tab_top = zt + P.WP.HLS_TAB_Z[1]
    post = (-TAB_POST["hx"], TAB_POST["hx"], -max(TAB_POST["hy"], hw), max(TAB_POST["hy"], hw), z0, tab_top + 1.6)
    out = [post]
    for b in ((x0, x1, y0, y1, z0, z1), case):
        out += [b, (-b[1], -b[0], *b[2:])]
    return out


TRANS_STRAIGHT = 12.0  # the transition rises straight this far above the fan start before it narrows
TRANS_BASE_T = 2.0  # its walls at the base (the outermost tubes pass 0.7 inside them)


def shell_inside(z: np.ndarray) -> tuple:
    """Transition shell inside (half x, y0, y1) at wrist z: straight from the top plate to FAN_START +
    TRANS_STRAIGHT, then linear to the wrist's section."""
    z1 = FAN_START + TRANS_STRAIGHT
    t = np.clip((z - z1) / (Z_COMB_BOTTOM - z1), 0, 1)
    hx0, hy0 = P.HALF_Y, P.HALF_X  # wrist frame: x = local y (thumb-little), y = local x (palm-back)
    hx = hx0 + t * (P.WP.SHELL_HALF_X - hx0) - (TRANS_BASE_T + t * (P.WP.SHELL_T - TRANS_BASE_T))
    y0 = -hy0 + t * (P.WP.SHELL_Y[0] + hy0) + P.WP.SHELL_T
    y1 = hy0 + t * (P.WP.SHELL_Y[1] - hy0) - P.WP.SHELL_T
    return hx, y0, y1


def levels() -> np.ndarray:
    return np.arange(FAN_START, FAN_TOP + 1e-6, DZ)


def basis(z):
    t = (z - z[0]) / (z[-1] - z[0])
    w = t**2 * (1 - t) ** 2
    return np.stack(
        [w * np.polynomial.legendre.Legendre.basis(k)(2 * t - 1) for k in range(K_BASIS)], 1
    )


def initial(a, b, s, z):
    """Hermite: starts at a with slope s (dxy/dz), ends at b vertical."""
    H = z[-1] - z[0]
    t = ((z - z[0]) / H)[:, None]
    h00, h10, h01 = 2 * t**3 - 3 * t**2 + 1, t**3 - 2 * t**2 + t, -2 * t**3 + 3 * t**2
    return h00 * a + h10 * (s * H) + h01 * b


def _second(X, DZ=DZ):
    out = np.zeros_like(X)
    out[..., 1:-1, :] = (X[..., :-2, :] + X[..., 2:, :] - 2 * X[..., 1:-1, :]) / DZ**2
    return out


def relax(A, B, S, z, iters=600, c0=None, full=False):
    from scipy.optimize import minimize

    n, DZ = len(A), float(z[1] - z[0])
    X0 = np.array([initial(A[i], B[i], S[i], z) for i in range(n)])
    Phi = basis(z)
    K = K_BASIS
    boxes = module_boxes()
    rm = P.TUBE_OD / 2 + BOX_CLR
    box_in = [(z > b[4] - rm) & (z < b[5] + rm) for b in boxes]
    idx = np.arange(n)
    hx, y0s, y1s = shell_inside(z)
    wc = [W_CURV]

    def energy(c):
        C = c.reshape(n, K, 2)
        X = X0 + np.einsum("mk,nkd->nmd", Phi, C)
        G = np.zeros_like(X)
        S2 = _second(X, DZ)
        E = W_BEND * (S2**2).sum() * DZ
        g2 = 2 * W_BEND * S2 * DZ / DZ**2
        G[:, :-2] += g2[:, 1:-1]
        G[:, 2:] += g2[:, 1:-1]
        G[:, 1:-1] -= 2 * g2[:, 1:-1]
        k = np.linalg.norm(S2, axis=-1)
        ex = np.clip(k - 1 / R_MIN, 0, None)
        E += wc[0] * (ex**2).sum()
        gk = 2 * wc[0] * ex[..., None] * S2 / (k[..., None] + 1e-12) / DZ**2
        G[:, :-2] += gk[:, 1:-1]
        G[:, 2:] += gk[:, 1:-1]
        G[:, 1:-1] -= 2 * gk[:, 1:-1]
        D = X[:, None] - X[None]
        d = np.linalg.norm(D, axis=-1) + 1e-9
        d[idx, idx] = 1e9
        ov = np.clip(GAP + 0.05 - d, 0, None)
        E += W_SEP * 0.5 * (ov**2).sum()
        G += -2 * W_SEP * np.einsum("ijm,ijmk->imk", ov / d, D)
        for (x0, x1, y0, y1, *_), zin in zip(boxes, box_in):
            lo, hi = np.array([x0 - rm, y0 - rm]), np.array([x1 + rm, y1 + rm])
            dl, dh = X - lo, hi - X
            inside = np.all((dl > 0) & (dh > 0), axis=-1) & zin
            if inside.any():
                cand = np.stack([dl[..., 0], dh[..., 0], dl[..., 1], dh[..., 1]], -1)
                kk = np.argmin(cand, axis=-1)
                depth = np.take_along_axis(cand, kk[..., None], -1)[..., 0]
                E += W_MOD * (np.where(inside, depth, 0) ** 2).sum()
                sign = np.array([1.0, -1.0, 1.0, -1.0])[kk]
                ax = np.array([0, 0, 1, 1])[kk]
                gval = np.where(inside, 2 * W_MOD * depth * sign, 0)
                G[..., 0] += np.where(ax == 0, gval, 0)
                G[..., 1] += np.where(ax == 1, gval, 0)
        # transition shell (stay inside)
        for ax, lo, hi in ((0, -hx, hx), (1, y0s, y1s)):
            o_hi = np.clip(X[..., ax] - (hi - SHELL_CLR), 0, None)
            o_lo = np.clip((lo + SHELL_CLR) - X[..., ax], 0, None)
            E += W_SHELL * ((o_hi**2).sum() + (o_lo**2).sum())
            G[..., ax] += 2 * W_SHELL * (o_hi - o_lo)
        gc = np.einsum("mk,nmd->nkd", Phi, G)
        return E, gc.ravel()

    c = np.zeros(n * K * 2) if c0 is None else c0.ravel().copy()
    for mult in CURV_STAGES if iters >= 1000 else (1.0,):
        wc[0] = W_CURV * mult
        c = minimize(energy, c, jac=True, method="L-BFGS-B", options={"maxiter": max(iters, 50)}).x
    X = X0 + np.einsum("mk,nkd->nmd", Phi, c.reshape(n, K, 2))
    return (X, c.reshape(n, K, 2)) if full else X


def bend_radii(p):
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = (np.linalg.norm(u, axis=1) for u in (b - a, c - b, a - c))
    cr = np.linalg.norm(np.cross(b - a, c - b), axis=1)
    with np.errstate(divide="ignore"):
        return np.where(cr > 1e-9, ab * bc * ca / (2 * cr + 1e-30), np.inf)


def box_dist(p, b):
    lo, hi = np.array(b[0::2]), np.array(b[1::2])
    q = np.maximum(lo - p, 0) + np.maximum(p - hi, 0)
    out = np.linalg.norm(q, axis=1)
    inside = np.all((p > lo) & (p < hi), axis=1)
    return np.where(inside, -np.min(np.minimum(p - lo, hi - p), axis=1), out)


def turn_deg(p):
    v = np.diff(p, axis=0)
    v = v[np.linalg.norm(v, axis=1) > 1e-6]
    v /= np.linalg.norm(v, axis=1)[:, None]
    return float(np.degrees(np.arccos(np.clip((v[:-1] * v[1:]).sum(1), -1, 1))).sum())


def measure(polys, prefix=None):
    gap = 1e9
    for i in range(len(polys)):
        for j in range(i + 1, len(polys)):
            gap = min(gap, float(np.linalg.norm(polys[i][:, None] - polys[j][None], axis=2).min()))
    rmin = min(float(bend_radii(p).min()) for p in polys)
    mod = min(float(box_dist(p, b).min()) for p in polys for b in module_boxes()) - P.TUBE_OD / 2
    shell = 1e9
    for p in polys:
        hx, y0, y1 = shell_inside(p[:, 2])
        shell = min(
            shell,
            float(np.min(np.r_[hx - np.abs(p[:, 0]), p[:, 1] - y0, y1 - p[:, 1]])) - P.TUBE_OD / 2,
        )
    turns = [
        turn_deg(np.vstack([q[-2:], p]) if q is not None else p)
        for p, q in zip(polys, prefix or [None] * len(polys))
    ]
    return {
        "gap": gap,
        "r_min": rmin,
        "module_clear": mod,
        "shell_clear": shell,
        "max_turn_deg": max(turns),
        "mean_turn_deg": float(np.mean(turns)),
    }


def ends(sl, assign):
    cells = comb_cells()
    by = {s["name"]: s for s in sl}
    names, A, B, S, pre = [], [], [], [], []
    for slot, (joint, flip) in assign.items():
        nm = (joint + "_flex", joint + "_ext")[:: -1 if flip else 1]
        for side, n_ in zip(("A", "B"), nm):
            names.append(n_)
            A.append(by[slot][side]["start"])
            S.append(by[slot][side]["slope"])
            B.append(cells[n_])
            pre.append(by[slot][side]["tube"])
    return names, np.array(A), np.array(B), np.array(S), pre


def route(sl, assign, iters=600):
    z = levels()
    names, A, B, S, pre = ends(sl, assign)
    X = relax(A, B, S, z, iters)
    polys = [np.c_[x, z] for x in X]
    polys = [np.vstack([p, [[*p[-1, :2], Z_COMB_BOTTOM + 4.0]]]) for p in polys]
    return dict(zip(names, polys)), measure(polys, pre)


def score(m):
    return (
        min(m["gap"], 2.75)
        + 2.0 * min(0, m["module_clear"])
        + 2.0 * min(0, m["shell_clear"])
        + 0.5 * min(0, m["r_min"] - 15.5)
        - m["mean_turn_deg"] / 200
    )


def heuristic_assignment(sl) -> dict:
    """Joints and slots matched by angle about the forearm axis (the joint's two comb cells vs the slot's tubes)."""
    cells = comb_cells()
    jang = {j: math.atan2(*(((cells[j + "_flex"] + cells[j + "_ext"]) / 2)[::-1])) for j in JOINTS}
    sang = {s["name"]: math.atan2(*(((s["A"]["start"] + s["B"]["start"]) / 2)[::-1])) for s in sl}
    from scipy.optimize import linear_sum_assignment

    js, ss = list(jang), list(sang)
    C = np.array([[abs(math.remainder(jang[j] - sang[s], 2 * math.pi)) for s in ss] for j in js])
    r, c = linear_sum_assignment(C)
    return {ss[ci]: (js[ri], 0) for ri, ci in zip(r, c)}


def local_search(sl, assign, rounds=2, iters=400):
    import itertools

    cur = dict(assign)
    _, m = route(sl, cur, iters)
    cs = score(m)
    print("start", round(cs, 3), {k: round(v, 2) for k, v in m.items()}, flush=True)
    keys = list(cur)
    for rnd in range(rounds):
        improved = False
        moves = [("flip", s) for s in keys] + [
            ("swap", a, b) for a, b in itertools.combinations(keys, 2)
        ]
        np.random.default_rng(rnd).shuffle(moves)
        for mv in moves:
            new = dict(cur)
            if mv[0] == "flip":
                j, f = new[mv[1]]
                new[mv[1]] = (j, 1 - f)
            else:
                new[mv[1]], new[mv[2]] = new[mv[2]], new[mv[1]]
            _, m2 = route(sl, new, iters)
            s2 = score(m2)
            if s2 > cs + 1e-3:
                cur, cs, m = new, s2, m2
                improved = True
                print(rnd, mv, round(cs, 3), {k: round(v, 2) for k, v in m.items()}, flush=True)
        if not improved:
            break
    return cur, m


ASSIGNMENT_FILE = HERE / "assignment.json"


def load_assignment(sl):
    if ASSIGNMENT_FILE.exists():
        return {k: tuple(v) for k, v in json.loads(ASSIGNMENT_FILE.read_text()).items()}
    return heuristic_assignment(sl)


def fan_routes(sl=None) -> tuple[dict, dict]:
    """Cached (out/fan_routes.json)."""
    sl = sl or slots()
    a = load_assignment(sl)
    cache = OUT / "fan_routes.json"
    key = json.dumps(
        {
            "a": a,
            "levels": SUB_Z,
            "mod": [MOD["alpha"], MOD["beta"], MOD["s0"]],
            "st": CURV_STAGES,
        }
    )
    if cache.exists():
        d = json.loads(cache.read_text())
        if d.get("key") == key:
            return {k: np.array(v) for k, v in d["tubes"].items()}, d["metrics"]
    r, m = route(sl, a, 1500)
    OUT.mkdir(exist_ok=True)
    cache.write_text(
        json.dumps({"key": key, "metrics": m, "tubes": {k: v.tolist() for k, v in r.items()}})
    )
    return r, m


def report() -> dict:
    r = module_checks(MOD)
    out = {
        "module": {"alpha": MOD["alpha"], "beta": MOD["beta"], "s0": MOD["s0"]},
        "module_checks": {k: round(v, 2) for k, v in r.items()},
        "cross_checks": {k: round(v, 2) for k, v in cross_checks(MOD).items()},
        "sub_z": SUB_Z,
        "top_plate": TOP_PLATE,
        "bottom": BOTTOM,
        "fan_start": round(FAN_START, 2),
    }
    sl = slots()
    t = np.vstack([s[side]["tube"] for s in sl for side in ("A", "B")])
    out["tube_max_abs_x_y"] = [round(float(np.abs(t[:, 0]).max()), 2), round(float(np.abs(t[:, 1]).max()), 2)]
    return out


if __name__ == "__main__":
    sl = slots()
    print(json.dumps(report(), indent=1))
    if "--search" in sys.argv:
        a = load_assignment(sl)
        a, m = local_search(sl, a)
        ASSIGNMENT_FILE.write_text(json.dumps({k: list(v) for k, v in a.items()}, indent=1))
    r, m = fan_routes(sl)
    print({k: round(v, 2) for k, v in m.items()})
