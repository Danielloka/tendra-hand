"""Numeric layout of the hand-servo bay: servo slots, strand paths, sheath routes (numpy only, fast).

Frames: **bay frame** = wrist frame axes, z = 0 at the lowest left spool centre. `BAY_Z0` (in params of the
assembly) shifts it into the wrist frame: z_wrist = z_bay + BAY_Z0.

Per servo (slot) there are two lanes: "flex" = the hub groove (inner column |x| = COL_FLEX) and "ext" = the
tensioner groove (outer column). Which strand of the joint runs in which lane is set by ASSIGNMENT (a flipped
slot puts the joint's extensor on the hub: the ratchet does not care, the firmware sign does). Both strands run
straight toward the column's channel (+Y for column A, -Y for B), turn 90 deg up over an MR63ZZ idler
(a ball bearing), and enter their sheath at a stop shoulder right above the idler. In the bay every sheath stays in its own lane (x, row y);
above z_free all sheaths fan together to their wrist comb cells with ONE shared S-profile (a "ribbon"), so no
two sheaths ever cross.
"""

from __future__ import annotations

import itertools
import json
import math
from pathlib import Path

import numpy as np
import params as P

HERE = Path(__file__).resolve().parent
ROUTES = P.PALM.__file__ and Path(P.PALM.__file__).parent / "out" / "routes.json"

JOINTS = [  # the 16 servo joints (V1 order is irrelevant here: any joint can sit on any slot)
    "index_pip",
    "index_mcp_flex",
    "index_mcp_abd",
    "thumb_ip",
    "thumb_mcp_flex",
    "thumb_cmc_flex",
    "thumb_cmc_rot",
    "middle_pip",
    "middle_mcp_flex",
    "middle_mcp_abd",
    "ring_pip",
    "ring_mcp_flex",
    "ring_mcp_abd",
    "little_pip",
    "little_mcp_flex",
    "little_mcp_abd",
]


def comb_cells() -> dict:
    """(x, y) of each strand's cell in the wrist comb (wrist frame), from the palm's routes.json."""
    d = json.loads(ROUTES.read_text())
    out = {}
    for s in d["strands"]:
        c = np.array(s["cell"][:2]) - np.array(P.W[:2])
        out[s["name"]] = np.round(c, 3)  # exact cell centres (the grid may have an odd count)
    return out


def targets() -> dict:
    """Where every sheath ends at the comb plane (wrist frame xy): the hand strands' comb cells."""
    return comb_cells()


def strand_names(joint: str) -> tuple[str, str]:
    return joint + "_flex", joint + "_ext"


# -----------------------------------------------------------------------------------------------------
# slots and in-bay strand geometry
# -----------------------------------------------------------------------------------------------------
def slots() -> list[dict]:
    out = []
    for name, side, col, level, origin, ex, ez in P.servo_frames():
        s = P.COLUMNS[col]  # channel direction in y
        sx = -1 if side == "L" else 1
        zc = origin[2]
        y0 = origin[1]
        row = P.row_y(level)
        # Handedness: AL and BR are the same servo turned 180 deg about z; AR and BL are their mirror images.
        # So that ONE ratchet design fits every slot, the mirrored slots let the hub strand leave at the bottom
        # (mirror + upside down = a plain rotation). Then the strand tension always pulls the tensioner the
        # same way in its own frame.
        r = P.SPOOL_R
        hub_dz = r if sx * s < 0 else -r
        lanes = {}
        for kind, colx, dz in (("flex", P.COL_FLEX, hub_dz), ("ext", P.COL_EXT, -hub_dz)):
            x = sx * colx
            zs = zc + dz  # strand height on its way to the idler
            drop = P.IDLER_DROP if level == P.LEVELS - 1 and kind == "ext" and dz < 0 else 0.0
            zi = zs + P.WRAP_R - drop
            idler_c = np.array([x, s * (row - P.WRAP_R), zi])  # the strand leaves it straight up at y = row
            # common tangent under the spool (radius r) and under the idler: slope phi (0 without a drop)
            cy, cz = row - P.WRAP_R - abs(y0), zc - zi
            phi = math.acos((r - P.WRAP_R) / math.hypot(cy, cz)) - math.atan2(cy, cz) if drop else 0.0
            tan = np.array([x, y0 - s * r * math.sin(phi), zc - r * math.cos(phi)]) if drop else np.array([x, y0, zs])
            z_stop = zi + P.IDLER_R + P.STOP_GAP  # bottom of the stop shelf
            lanes[kind] = {
                "x": x,
                "y": s * row,
                "z_strand": zs,
                "tangent": tan,
                "phi": phi,
                "idler": idler_c,
                "z_stop": z_stop,
                "z_sheath": z_stop + 1.5,  # the sheath end sits on the 1.5 mm shoulder
            }
        out.append(
            {
                "name": name,
                "side": side,
                "column": col,
                "level": level,
                "sign": s,
                "origin": np.array(origin),
                "ex": np.array(ex),
                "ez": np.array(ez),
                "lanes": lanes,
            }
        )
    return out


def strand_polyline(lane: dict, sign: int, n_arc: int = 12) -> np.ndarray:
    """Spool tangent -> idler (90 deg wrap) -> up to the stop shoulder (the free strand only)."""
    x = lane["x"]
    yc, zc = lane["idler"][1], lane["idler"][2]
    pts = [lane["tangent"]]
    for a in np.linspace(-lane["phi"], math.pi / 2, n_arc):
        pts.append(np.array([x, yc + sign * P.WRAP_R * math.sin(a), zc - P.WRAP_R * math.cos(a)]))
    pts.append(np.array([x, lane["y"], lane["z_stop"] + 1.5]))
    return np.array(pts)


def z_free(sl: list[dict]) -> float:
    """Above this every sheath may leave its lane (the highest sheath start + the top shelf)."""
    return max(ln["z_sheath"] for s in sl for ln in s["lanes"].values()) + 2.0


# -----------------------------------------------------------------------------------------------------
# sheath routes: lane top -> comb cell
# -----------------------------------------------------------------------------------------------------
def _herm(p0, t0, p1, t1, n):
    s = np.linspace(0, 1, n)[:, None]
    return (
        (2 * s**3 - 3 * s**2 + 1) * p0
        + (s**3 - 2 * s**2 + s) * t0
        + (-2 * s**3 + 3 * s**2) * p1
        + (s**3 - s**2) * t1
    )


def bend_radii(p: np.ndarray) -> np.ndarray:
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = np.linalg.norm(b - a, axis=1)
    bc = np.linalg.norm(c - b, axis=1)
    ca = np.linalg.norm(a - c, axis=1)
    cr = np.linalg.norm(np.cross(b - a, c - b), axis=1)
    with np.errstate(divide="ignore"):
        return np.where(cr > 1e-9, ab * bc * ca / (2 * cr + 1e-30), np.inf)


def fan_curve(p_lane: np.ndarray, p_cell: np.ndarray, k: float = 0.75, n: int = 60) -> np.ndarray:
    """Vertical at both ends (a smooth S), from the lane top up to the cell."""
    h = p_cell[2] - p_lane[2]
    t = np.array([0.0, 0.0, k * h])
    return _herm(p_lane, t, p_cell, t, n)


def seg_dist(p: np.ndarray, q: np.ndarray) -> float:
    """Smallest distance between two polylines (sampled: point -> segment both ways)."""

    def pt_seg(pts, a, b):
        ab = b - a
        L2 = np.einsum("ij,ij->i", ab, ab) + 1e-12
        t = np.clip(np.einsum("kij,ij->ki", pts[:, None, :] - a[None], ab) / L2, 0, 1)
        proj = a[None] + t[..., None] * ab[None]
        return np.linalg.norm(pts[:, None, :] - proj, axis=2).min()

    return min(pt_seg(p, q[:-1], q[1:]), pt_seg(q, p[:-1], p[1:]))


def routes(
    assign: dict, sl: list[dict], z_lane_top: float, z_cell: float, z_straight: float
) -> dict:
    """assign: slot name -> joint. Returns strand name -> polyline (bay frame) from the lane top to the cell.
    z_straight: below the cell the sheath stays vertical down to here (inside the wrist's interface opening)."""
    cells = comb_cells()
    out = {}
    for s in sl:
        j = assign[s["name"]]
        for kind, sname in zip(("flex", "ext"), strand_names(j)):
            ln = s["lanes"][kind]
            c = cells[sname]
            p0 = np.array([ln["x"], ln["y"], z_lane_top])
            p1 = np.array([c[0], c[1], z_straight])
            fan = fan_curve(p0, p1)
            top = np.array([[c[0], c[1], z_straight], [c[0], c[1], z_cell]])
            out[sname] = np.vstack([fan, top[1:]])
    return out


def score(rts: dict) -> tuple[float, float]:
    """(smallest centre distance between two different sheaths, smallest bend radius). Vectorised: all
    sample points against all others (the curves are sampled densely enough: ~1.5 mm steps)."""
    names = list(rts)
    pts = np.vstack([rts[n] for n in names])
    owner = np.concatenate([np.full(len(rts[n]), i) for i, n in enumerate(names)])
    d = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=2)
    d[owner[:, None] == owner[None, :]] = np.inf
    rmin = min(bend_radii(r).min() for r in rts.values())
    return float(d.min()), float(rmin)


def pair_gap(a1, b1, a2, b2) -> float:
    """Gap between two fan curves that share the same S-profile (all sheaths do): at every height the two
    points are p1 = a1 + h (b1 - a1) and p2 = a2 + h (b2 - a2), so their difference moves on the straight
    segment from (a1 - a2) to (b1 - b2): the gap is that segment's distance from the origin (in plan)."""
    u, v = a1 - a2, b1 - b2
    w = v - u
    t = np.clip(-np.dot(u, w) / (np.dot(w, w) + 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(u + t * w))


def lane_xy(sl) -> dict:
    return {(s["name"], k): np.array([s["lanes"][k]["x"], s["lanes"][k]["y"]]) for s in sl for k in ("flex", "ext")}


def assignment_gap(assign: dict, sl, cells=None) -> float:
    cells = cells or comb_cells()
    lanes = lane_xy(sl)
    items = []
    for s in sl:
        j = assign[s["name"]]
        for k, sname in zip(("flex", "ext"), strand_names(j)):
            items.append((lanes[(s["name"], k)], cells[sname]))
    return min(pair_gap(a1, b1, a2, b2) for (a1, b1), (a2, b2) in itertools.combinations(items, 2))


COLUMN_JOINTS = {  # comb cells at +y go to column A (channel +Y), the others to B: then in every comb column
    # the A cells lie above the B cells, so the two halves slide in without crossing
    "A": ["little_pip", "little_mcp_flex", "little_mcp_abd", "index_pip", "index_mcp_flex", "index_mcp_abd",
          "thumb_ip", "thumb_cmc_rot"],
    "B": ["ring_pip", "ring_mcp_flex", "ring_mcp_abd", "middle_pip", "middle_mcp_flex", "middle_mcp_abd",
          "thumb_mcp_flex", "thumb_cmc_flex"],
}  # fmt: skip

# Result of search_assignment() (2026-12-11: new 9 x 4 comb + the 4 wrist sheaths as fixed lanes; per column ~9 min,
# then the best 300 / 2000 of each column paired: same answer). Smallest plan gap 1.50 (column B, ring/middle): each
# column alone reaches 1.84, but none of those B orders clears column A's index_mcp_abd. slot -> (joint, flipped).
# flipped = the joint's extensor runs on the hub (inner) lane, its flexor on the tensioner.
ASSIGNMENT = {
    "AL0": ("thumb_cmc_rot", 0), "AR0": ("thumb_ip", 0), "AL1": ("little_pip", 1),
    "AR1": ("index_pip", 0), "AL2": ("little_mcp_flex", 1), "AR2": ("index_mcp_flex", 0),
    "AL3": ("little_mcp_abd", 1), "AR3": ("index_mcp_abd", 0),
    "BL0": ("ring_mcp_abd", 1), "BR0": ("thumb_mcp_flex", 0), "BL1": ("ring_mcp_flex", 1),
    "BR1": ("middle_pip", 1), "BL2": ("ring_pip", 1), "BR2": ("middle_mcp_flex", 1),
    "BL3": ("middle_mcp_abd", 1), "BR3": ("thumb_cmc_flex", 0),
}  # fmt: skip

FAN_H = 62.0  # fan height (bay top -> comb); was 80 (two R 51 arcs). 62: R 20 low arc, same 51.5 deg tilt (friction)
FAN_R_LOW = 20.0  # bottom arc of the largest move (just above the lane plate); PTFE minimum is 15
FAN_THETA = 51.5146  # deg, largest tilt of the largest move = the old 80 mm S: same total wrap, same friction


def lane_strands(assign: dict = ASSIGNMENT) -> dict:
    """(slot, lane kind) -> strand name (the hand strands, by the assignment)."""
    out = {}
    for slot, (j, flip) in assign.items():
        f, e = strand_names(j)
        out[(slot, "flex")], out[(slot, "ext")] = (e, f) if flip else (f, e)
    return out


def _gaps_vec(A, B, I, J):
    """A: (n, 2) lane points; B: (k, n, 2) target sets; pairs I, J -> (k, pairs) plan gaps."""
    u = (A[I] - A[J])[None]
    v = B[:, I] - B[:, J]
    w = v - u
    t = np.clip(-(u * w).sum(-1) / ((w * w).sum(-1) + 1e-12), 0, 1)
    return np.linalg.norm(u + t[..., None] * w, axis=-1)


def search_assignment(sl, keep: int = 300) -> tuple[dict, float]:
    """Exhaustive per column: 8! joint orders x 2^8 flips, scored by the smallest plan-view gap of the shared
    S-profile fan (pair_gap) inside the column (the wrist sheaths of that column included as fixed lanes). In every
    comb column A's cells lie above B's, so the columns hardly interact; but sheaths of the two columns that end in
    neighbouring comb columns can still come close, so the best `keep` candidates of each column are then paired
    exhaustively and the pair with the largest overall smallest gap wins."""
    cells = targets()
    lanes = lane_xy(sl)
    flips = np.array(list(itertools.product([0, 1], repeat=8)))
    cand = {}
    for col, joints in COLUMN_JOINTS.items():
        slots_c = [s["name"] for s in sl if s["column"] == col and s["level"] >= 0]
        fixed = []  # (the 4 wrist sheaths were fixed lanes here until 2026-12-13)
        A = np.array([lanes[(n, k)] for n in slots_c for k in ("flex", "ext")] + [lanes[k] for k, _ in fixed])
        Bw = np.zeros((0, 2))
        I, J = np.array(list(itertools.combinations(range(len(A)), 2))).T
        top = []  # (gap, perm, flips)
        floor = -1.0
        for perm in itertools.permutations(joints):
            Bf = np.array([cells[j + "_flex"] for j in perm])
            Be = np.array([cells[j + "_ext"] for j in perm])
            B = np.empty((len(flips), 16 + len(Bw), 2))
            B[:, 0:16:2] = np.where(flips[:, :, None] == 0, Bf[None], Be[None])
            B[:, 1:16:2] = np.where(flips[:, :, None] == 0, Be[None], Bf[None])
            B[:, 16:] = Bw[None]
            g = _gaps_vec(A, B, I, J).min(1)
            for k in np.nonzero(g > floor)[0]:
                top.append((float(g[k]), perm, flips[k], B[k]))
            if len(top) > 4 * keep:
                top.sort(key=lambda t: -t[0])
                top = top[:keep]
                floor = top[-1][0]
        top.sort(key=lambda t: -t[0])
        cand[col] = (slots_c, A, top[:keep])
    (sa, Aa, ta), (sb, Ab, tb) = cand["A"], cand["B"]
    Bb = np.array([t[3] for t in tb])  # (kb, n, 2)
    gb = np.array([t[0] for t in tb])
    I, J = np.array(list(itertools.product(range(len(Aa)), range(len(Ab))))).T
    best = (-1.0, None, None)
    for ca in ta:
        ga, Ba = ca[0], ca[3]
        if ga <= best[0]:
            break
        u = (Aa[I] - Ab[J])[None]
        v = Ba[I][None] - Bb[:, J]
        w = v - u
        t = np.clip(-(u * w).sum(-1) / ((w * w).sum(-1) + 1e-12), 0, 1)
        cross = np.linalg.norm(u + t[..., None] * w, axis=-1).min(1)
        tot = np.minimum(np.minimum(cross, gb), ga)
        k = int(tot.argmax())
        if tot[k] > best[0]:
            best = (float(tot[k]), ca, tb[k])
    out = {}
    for slots_c, (_, perm, fl, _) in ((sa, best[1]), (sb, best[2])):
        out.update({n: (j, int(f)) for n, j, f in zip(slots_c, perm, fl)})
    return out, best[0]


def fan_reference(H: float = None, r_low: float = None, theta_deg: float = None) -> np.ndarray:
    """(lateral, height) polyline of the largest move (DMAX_REF): vertical at the lanes, arc r_low, a straight
    piece at theta, an arc R_top back to vertical under the comb. R_top follows from the height and the move:
    R_low + R_top = (H sin th - d cos th) / (1 - cos th). The top stays gentle (it lies inside the wrist frame,
    between the drive parts); the turn is made low, in the transition."""
    H = FAN_H if H is None else H
    r1 = FAN_R_LOW if r_low is None else r_low
    th = math.radians(FAN_THETA if theta_deg is None else theta_deg)
    d = DMAX_REF
    s_, c = math.sin(th), math.cos(th)
    rs = (H * s_ - d * c) / (1 - c)
    r2 = rs - r1
    L = (H - rs * s_) / c
    if r2 < r1 or L < 0:
        raise ValueError(f"fan: no S with H {H}, R_low {r1}, theta {math.degrees(th):.1f} (R_top {r2:.1f}, L {L:.1f})")
    t = np.linspace(0, th, 40)
    lo = np.c_[r1 * (1 - np.cos(t)), r1 * np.sin(t)]
    x1, z1 = lo[-1]
    u = np.linspace(0, L, 12)[1:]
    st = np.c_[x1 + u * s_, z1 + u * c]
    x2, z2 = (st[-1] if len(st) else lo[-1])
    cx, cz = x2 - r2 * c, z2 + r2 * s_
    t = np.linspace(th, 0, 60)[1:]
    hi = np.c_[cx + r2 * np.cos(t), cz - r2 * np.sin(t)]
    return np.vstack([lo, st, hi])


def fan_profile(h: np.ndarray) -> np.ndarray:
    """Share of the lateral move done at height fraction h (0..1), from fan_reference. Every sheath uses it,
    scaled to its own lateral move, so the fan is a ribbon (no crossings: see search_assignment)."""
    ref = fan_reference()
    return np.interp(np.asarray(h) * FAN_H, ref[:, 1], ref[:, 0]) / DMAX_REF


DMAX_REF = 46.4  # 2026-12-15 (later): 46.38, the horn disc top is 5.8 not 3.3 (measured) so the lanes moved 2.5 out; 44.78 with the columns 4 mm further apart (cable slab). Largest lateral move (lane -> cell or wrist exit) of the ASSIGNMENT (41.73 since the rows moved out 0.5 for the idlers, 2026-12-14; 38.6 with the 6 x 6 comb); the profile's reference


def fan_routes(sl, z0: float, assign: dict = ASSIGNMENT, n: int = 41) -> dict:
    """strand -> polyline (bay frame) from z0 (top of the lanes) up to z0 + FAN_H (the comb cell / wrist exit x, y)."""
    cells = targets()
    lanes = lane_xy(sl)
    h = np.linspace(0, 1, n)
    f = fan_profile(h)
    out = {}
    for (slot, kind), sn in lane_strands(assign).items():
        a, b = lanes[(slot, kind)], cells[sn]
        xy = a[None] + f[:, None] * (b - a)[None]
        out[sn] = np.c_[xy, z0 + h * FAN_H]
    return out


def check(sl, assign: dict = ASSIGNMENT) -> dict:
    zf = z_free(sl)
    r = fan_routes(sl, zf, assign)
    cells = targets()
    lanes = lane_xy(sl)
    items = [(lanes[k], cells[sn]) for k, sn in lane_strands(assign).items()]
    gap = min(pair_gap(a1, b1, a2, b2) for (a1, b1), (a2, b2) in itertools.combinations(items, 2))
    dmax = max(float(np.linalg.norm(b - a)) for a, b in items)
    rmin = min(float(bend_radii(p).min()) for p in r.values())
    return {"z_free": zf, "fan_gap": gap, "max_lateral": dmax, "fan_bend_r_min": rmin}


if __name__ == "__main__":
    import sys

    sl = slots()
    if "--search" in sys.argv:
        a, g = search_assignment(sl)
        print("best smallest plan gap", round(g, 3))
        print(a)
    print({k: round(v, 2) for k, v in check(sl).items()})
