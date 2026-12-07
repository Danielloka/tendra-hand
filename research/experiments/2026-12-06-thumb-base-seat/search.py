"""Where should the thumb base sit on the new palm?

The V2 thumb (roll-pitch CMC, intersecting axes) stays as it is. A candidate is a rigid
placement of that whole thumb on the V1 palm: CMC centre P, a rotation that aims the
cmc_rot axis, and a twist about that axis (where the rotation range sits).

Scores, in the V1 frame (mm, +Z to the fingers, -Y palm side, +X thumb side):
- pad opposition to each V1 finger, index tip pinch, key pinch, little-finger base
- whether the bearing stack is inside the palm thickness or floating in front of it
- how the 21 mm housing meets the current palm outline (buried, straddling, or a bulge)
- whether the base sweep cuts the finger palm
- whether the 8 strands can leave along -a1 toward the wrist bundle

Run from the repo root:
    uv run python research/experiments/2026-12-06-thumb-base-seat/search.py
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.path import Path as MplPath
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "cloud-claude" / "2026-11-09-v2-hand-cad" / "cad"))
import thumb_kinematics as K  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "palm_params", ROOT / "hardware" / "cad" / "palm" / "params.py"
)
palm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(palm)

D2R = np.pi / 180.0
OUT = Path(__file__).resolve().parent
FACE_Y = palm.PALM_FACE_Y  # 12.5, palm surface; smaller Y is in front of the palm
BACK_Y = 36.5
HOUSING_R = 11.4  # octagon corner (10.5 across flats)
SWEEP_R = 18.0
# Bearing stack along a1 (negative = into the palm). From palm/params.py.
STATIONS = (-30.0, -24.0, -18.0, -14.0)
BLOCK_TOP = -12.9
SLEEVE_END = -26.6

V2_TO_V1 = np.array(palm.V2_TO_V1)
DESIGN = K.ThumbDesign.from_json(
    json.loads((ROOT / "cloud-claude/2026-11-09-v2-hand-cad/out/thumb/thumb_design.json").read_text())
)
A1_0 = K.unit(DESIGN.joints[0][1])
P_0 = np.array(palm.THUMB_P)

# V1 fingers: abd pivot, flex/pip/dip share (x, y), lengths prox / mid / dist (dist from the sim tip site).
FINGERS = {
    "index": {"abd": (-8.5306, 12.523, 59.9764), "flex": (-14.0306, 19.023, 78.9764), "L": (40.0, 23.0, 22.04),
              "w": 16.0, "h": 14.0},
    "middle": {"abd": (-27.5306, 20.023, 63.9764), "flex": (-26.5306, 19.023, 82.9764), "L": (44.0, 26.0, 22.04),
               "w": 16.0, "h": 14.0},
    "ring": {"abd": (-46.5306, 20.023, 60.9764), "flex": (-45.5306, 19.023, 79.9764), "L": (41.0, 25.0, 22.04),
             "w": 15.0, "h": 13.5},
    "little": {"abd": (-65.5306, 20.023, 52.9764), "flex": (-64.5306, 19.023, 71.9764), "L": (32.0, 19.0, 22.04),
               "w": 14.0, "h": 13.0},
}
# Finger palm (the flat part the thumb must not dig into). The thenar, x > -1, is the thumb's own bay.
PALM_PATH = MplPath(np.array(palm.OUTLINE_XZ))
LITTLE_BASE = np.array(FINGERS["little"]["flex"]) + np.array([0.0, -8.0, -6.0])


def rot(axis, ang):
    return K.rot(K.unit(axis), ang)


def rot_align(a, b):
    """Smallest rotation taking unit vector a onto b."""
    a, b = K.unit(a), K.unit(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    s = np.linalg.norm(v)
    if s < 1e-9:
        if c > 0:
            return np.eye(3)
        axis = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0])
        return rot(np.cross(a, axis), np.pi)
    axis = v / s
    return rot(axis, np.arctan2(s, c))


def place(a1, twist_deg, P):
    """Rigid placement: aim cmc_rot along a1, twist the range about it, put the CMC centre at P."""
    R = rot(a1, twist_deg * D2R) @ rot_align(A1_0, a1)
    P0 = DESIGN.joints[0][0]

    def apply(p):
        return P + R @ (np.asarray(p, float) - P0)

    joints = [(apply(p), R @ np.asarray(a, float)) for p, a in DESIGN.joints]
    td = K.ThumbDesign(
        "seat", joints, apply(DESIGN.tip), R @ DESIGN.pad_n0, DESIGN.ranges, cmc_hub=apply(DESIGN.cmc_hub)
    )
    return td


def a1_of(theta_deg, phi_deg):
    """theta = angle from +Z (toward the fingers). phi = atan2(y, x): -90 is straight out of the palm."""
    th, ph = theta_deg * D2R, phi_deg * D2R
    return np.array([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])


def basis(a1):
    a = K.unit(a1)
    tmp = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0.0, 0, 1.0])
    u = K.unit(np.cross(tmp, a))
    v = np.cross(a, u)
    return u, v


def ring(P, a1, s, radius, n=16):
    u, v = basis(a1)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c = P + s * a1
    return c + radius * (np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v)


def in_palm_body(pts):
    """Inside the current chassis: outline, between the palm face and the back, above the wrist."""
    xz = np.column_stack([pts[:, 0], pts[:, 2]])
    return PALM_PATH.contains_points(xz) & (pts[:, 1] > FACE_Y) & (pts[:, 1] < BACK_Y) & (pts[:, 2] > 5.0)


def packaging(P, a1):
    body = np.vstack([ring(P, a1, s, HOUSING_R) for s in STATIONS])
    inside = in_palm_body(body)
    buried = float(inside.mean())
    proud_x = float(max(0.0, body[:, 0].max() - palm.RADIAL_X))
    in_front = float(max(0.0, FACE_Y - body[:, 1].min()))  # bearings floating in front of the face
    out_back = float(max(0.0, body[:, 1].max() - BACK_Y))
    into_wrist = float(max(0.0, 6.0 - body[:, 2].min()))
    # A ring that is half inside the old outline is the awkward cut-through look.
    straddle = float(4.0 * buried * (1.0 - buried))
    # Sweep disk just above the housing: how much of it eats the finger palm (x < 0).
    disk = ring(P, a1, BLOCK_TOP, SWEEP_R, n=24)
    eat = in_palm_body(disk) & (disk[:, 0] < 0.0)
    sweep_eat = float(eat.mean())
    # Index post: housing material in the knuckle.
    post = (body[:, 0] < 0.0) & (body[:, 2] > 48.0)
    post_hit = float(post.mean())
    neck = P + SLEEVE_END * a1
    d = -K.unit(a1)
    cells = [np.array(palm_cell(c, r)) for c in (4, 5) for r in range(6)]
    turns = []
    for c in cells:
        v = c - neck
        dist = np.linalg.norm(v)
        ang = np.degrees(np.arccos(np.clip(np.dot(d, v / dist), -1, 1)))
        turns.append((ang, dist))
    ang, dist = min(turns, key=lambda t: t[0] + max(0.0, 18.0 - t[1]))
    guide = max(0.0, ang - 100.0) / 30.0 + max(0.0, 16.0 - dist) / 10.0
    return {
        "buried": round(buried, 2),
        "proud_x": round(proud_x, 1),
        "in_front": round(in_front, 1),
        "out_back": round(out_back, 1),
        "into_wrist": round(into_wrist, 1),
        "straddle": round(straddle, 2),
        "sweep_eat": round(sweep_eat, 2),
        "post_hit": round(post_hit, 2),
        "guide_turn": round(float(ang), 0),
        "guide_dist": round(float(dist), 1),
        "guide": round(float(guide), 2),
        "neck": [round(float(x), 1) for x in neck],
        "pack": round(
            6.0 * in_front + 4.0 * out_back + 8.0 * into_wrist + 5.0 * straddle + 14.0 * sweep_eat
            + 20.0 * post_hit + 3.0 * guide + 0.15 * proud_x,
            2,
        ),
    }


def palm_cell(col, row):
    z = palm.WRIST_Z + palm.CLAMP_TOP_DZ
    return (
        palm.WRIST_X + (col - 2.5) * palm.CELL_PITCH,
        palm.WRIST_Y + (row - 2.5) * palm.CELL_PITCH,
        z,
    )


def finger_axis_flex(name):
    """Positive rotation curls the finger toward the palm (-Y)."""
    return np.array([1.0, 0.0, 0.0])


def finger_axis_abd(abd_p, flex_p):
    """Positive rotation swings the finger toward the thumb (+X)."""
    y = np.array([0.0, 1.0, 0.0])
    for a in (y, -y):
        tip = flex_p + rot(a, 20 * D2R) @ (flex_p - abd_p) * 0  # placeholder
        moved = abd_p + rot(a, 15 * D2R) @ (flex_p - abd_p)
        if moved[0] > flex_p[0]:
            return a
    return y


def build_fingers():
    objs = {}
    for name, f in FINGERS.items():
        abd_p = np.array(f["abd"], float)
        m = np.array(f["flex"], float)
        L = f["L"]
        z = np.array([0.0, 0.0, 1.0])
        ax = finger_axis_flex(name)
        aa = finger_axis_abd(abd_p, m)
        joints = [(abd_p, aa), (m, ax), (m + L[0] * z, ax), (m + (L[0] + L[1]) * z, ax)]
        fi = K.Finger(name, m, L, f["w"], f["h"])
        fi.chain = K.Chain(joints)
        objs[name] = fi
    return objs


def finger_grid(fi):
    """Coarse reachable pads: abd, mcp, pip. Returns pads (N,3), normals (N,3), sides for the index."""
    pads, norms, sides, siden = [], [], [], []
    for abd in (-10.0, 0.0, 12.0):
        for mcp in (15.0, 40.0, 65.0):
            for pip in (20.0, 50.0, 80.0):
                fk = K.finger_fk(fi, (abd, mcp, pip))
                pads.append(fk["pad"])
                norms.append(fk["pad_n"])
                sides.append(fk["side"])
                siden.append(fk["side_n"])
    return np.array(pads), np.array(norms), np.array(sides), np.array(siden)


def thumb_cloud(td):
    pads, norms, tips, pens = [], [], [], []
    rots = np.linspace(-31, 110, 8)
    flexs = np.linspace(-37, 63, 6)
    mcps = (-10.0, 25.0, 60.0)
    ips = (-15.0, 30.0, 75.0)
    for qr in rots:
        for qf in flexs:
            for qm in mcps:
                for qi in ips:
                    T = K.thumb_fk(td, (qr, qf, qm, qi))
                    pads.append(T["pad"])
                    norms.append(T["pad_n"])
                    tips.append(T["tipc"])
                    pens.append(finger_palm_pen(T))
    return np.array(pads), np.array(norms), np.array(tips), np.array(pens)


def finger_palm_pen(T):
    """How far thumb capsules dig into the finger palm (x < -1, behind the palm face)."""
    s, r = K._cap_samples(T["caps"])
    xz = np.column_stack([s[:, 0], s[:, 2]])
    inside = PALM_PATH.contains_points(xz) & (s[:, 0] < -1.0) & (s[:, 2] > 8.0)
    pen = np.where(inside, np.maximum(0.0, s[:, 1] + r - FACE_Y), 0.0)
    return float(pen.max()) if len(pen) else 0.0


def screen(td):
    pads, norms, tips, pens = thumb_cloud(td)
    # Drop poses that pass through the finger palm; keep a few if every pose clips.
    free = pens < 1.0
    if free.sum() < 30:
        free = pens < 4.0
    use = free if free.any() else np.ones(len(pens), dtype=bool)
    out = {}
    for name, fi in FINGER_OBJS.items():
        fp, fn, side, sn = FINGER_CACHE[name]
        d = np.linalg.norm(pads[use, None, :] - fp[None, :, :], axis=2)
        i, j = np.unravel_index(np.argmin(d), d.shape)
        n_t, n_f = norms[use][i], fn[j]
        ang = np.degrees(np.arccos(np.clip(-np.dot(n_t, n_f), -1, 1)))
        out[name] = (float(d[i, j]), float(ang), float(pens[use][i]))
    # Tip pinch and key pinch use the index grids.
    fp, fn, side, sn = FINGER_CACHE["index"]
    d = np.linalg.norm(tips[use, None, :] - fp[None, :, :], axis=2)
    out["tip"] = (float(d.min()), 0.0, 0.0)
    d = np.linalg.norm(pads[use, None, :] - side[None, :, :], axis=2)
    i, j = np.unravel_index(np.argmin(d), d.shape)
    ang = np.degrees(np.arccos(np.clip(-np.dot(norms[use][i], sn[j]), -1, 1)))
    out["key"] = (float(d[i, j]), float(ang), float(pens[use][i]))
    out["little_base"] = (float(np.linalg.norm(tips[use] - LITTLE_BASE, axis=1).min()), 0.0, 0.0)
    out["rest_pen"] = finger_palm_pen(K.thumb_fk(td, (0, 0, 0, 0)))
    return out


def reach_cost(sc):
    names = ("index", "middle", "ring", "little")
    gap = sum(sc[n][0] for n in names) + 1.3 * sc["tip"][0] + sc["key"][0] + 0.7 * sc["little_base"][0]
    ang = 0.05 * sum(sc[n][1] for n in names) + 0.04 * sc["key"][1]
    pen = 6.0 * sc["rest_pen"] + 2.0 * sum(sc[n][2] for n in names)
    return gap + ang + pen


def describe(a1):
    th = np.degrees(np.arccos(np.clip(a1[2], -1, 1)))
    ph = np.degrees(np.arctan2(a1[1], a1[0]))
    return round(float(th), 0), round(float(ph), 0)


# --- refine a shortlist with the same least-squares tasks, on the V1 fingers -------------------
KN = 12.0
W_PEN = 4.0


def _solve(fun, lo, hi, starts):
    best = None
    for x0 in starts:
        x0 = np.clip(x0, lo + 1e-6, hi - 1e-6)
        r = least_squares(fun, x0, bounds=(lo, hi), max_nfev=50, diff_step=1e-3, x_scale=10.0)
        if best is None or r.cost < best.cost:
            best = r
    return best


def _starts(lo, hi, n=2):
    rng = np.random.default_rng(2)
    pts = [0.5 * (lo + hi)]
    for _ in range(n - 1):
        pts.append(lo + rng.random(len(lo)) * (hi - lo))
    return pts


def refine(td):
    """Accurate gaps (mm) and pad angles (deg) once a pose has passed the screen."""
    r = td.ranges
    lo = np.array([r["cmc_rot"][0], r["cmc_flex"][0], r["mcp_flex"][0], r["ip"][0]], float)
    hi = np.array([r["cmc_rot"][1], r["cmc_flex"][1], r["mcp_flex"][1], r["ip"][1]], float)
    out = {}

    def oppose(name, mode):
        fi = FINGER_OBJS[name]
        extra_lo = np.array([-8.0, 20.0, 25.0])
        extra_hi = np.array([15.0, 75.0, 85.0])
        lo2 = np.concatenate([lo, extra_lo])
        hi2 = np.concatenate([hi, extra_hi])
        kp, kn = ("pad", "pad_n") if mode == "pad" else ("tipc", "tipc_n")

        def res(x):
            T = K.thumb_fk(td, x[:4])
            Fk = K.finger_fk(fi, x[4:])
            err = list(T[kp] - Fk[kp]) + list(KN * (T[kn] + Fk[kn]))
            return np.array(err + [W_PEN * finger_palm_pen(T)])

        best = _solve(res, lo2, hi2, _starts(lo2, hi2))
        T = K.thumb_fk(td, best.x[:4])
        Fk = K.finger_fk(fi, best.x[4:])
        ang = np.degrees(np.arccos(np.clip(-np.dot(T[kn], Fk[kn]), -1, 1)))
        return {"dist": round(float(np.linalg.norm(T[kp] - Fk[kp])), 2),
                "angle": round(float(ang), 0), "pen": round(finger_palm_pen(T), 2),
                "q": [round(float(v), 0) for v in best.x[:4]]}

    for name in FINGERS:
        out[name] = oppose(name, "pad")
    out["tip"] = oppose("index", "tip")

    fi = FINGER_OBJS["index"]
    lo2 = np.concatenate([lo, [-12.0, 30.0, 40.0]])
    hi2 = np.concatenate([hi, [15.0, 90.0, 95.0]])

    def res_key(x):
        T = K.thumb_fk(td, x[:4])
        Fk = K.finger_fk(fi, x[4:])
        err = list(T["pad"] - Fk["side"]) + list(KN * (T["pad_n"] + Fk["side_n"]))
        return np.array(err + [W_PEN * finger_palm_pen(T)])

    best = _solve(res_key, lo2, hi2, _starts(lo2, hi2))
    T = K.thumb_fk(td, best.x[:4])
    Fk = K.finger_fk(fi, best.x[4:])
    ang = np.degrees(np.arccos(np.clip(-np.dot(T["pad_n"], Fk["side_n"]), -1, 1)))
    out["key"] = {"dist": round(float(np.linalg.norm(T["pad"] - Fk["side"])), 2),
                  "angle": round(float(ang), 0), "pen": round(finger_palm_pen(T), 2),
                  "q": [round(float(v), 0) for v in best.x[:4]]}

    # Thumb tip onto the base of the little finger (Kapandji), finger curled out of the way.
    lo2 = lo.copy()
    hi2 = hi.copy()

    def res_base(x):
        T = K.thumb_fk(td, x)
        return np.array(list(T["tipc"] - LITTLE_BASE) + [W_PEN * finger_palm_pen(T)])

    best = _solve(res_base, lo2, hi2, _starts(lo2, hi2, 4))
    T = K.thumb_fk(td, best.x)
    out["little_base"] = {"dist": round(float(np.linalg.norm(T["tipc"] - LITTLE_BASE)), 2),
                          "pen": round(finger_palm_pen(T), 2),
                          "q": [round(float(v), 0) for v in best.x]}
    return out


def refine_cost(ev):
    s = 0.0
    for n in FINGERS:
        s += ev[n]["dist"] + 0.12 * ev[n]["angle"] + 4 * ev[n]["pen"]
    s += 1.4 * (ev["tip"]["dist"] + 0.1 * ev["tip"]["angle"])
    s += ev["key"]["dist"] + 0.08 * ev["key"]["angle"] + 3 * ev["key"]["pen"]
    s += 0.6 * ev["little_base"]["dist"] + 3 * ev["little_base"]["pen"]
    return round(s, 2)


def skeleton(td, q):
    T = K.thumb_fk(td, q)
    return np.array([td.joints[0][0], T["mcp"], T["ip"], T["tip"]])


def draw(rows, path):
    fig, axes = plt.subplots(1, 2, figsize=(11.2, 7.2))
    outline = np.array(palm.OUTLINE_XZ)
    colors = {"current": "#9aa0a6", "fusion 45°": "#e67e22", "best": "#0066CC", "in the palm": "#0066CC"}
    for ax, view in zip(axes, ("palm", "side")):
        if view == "palm":
            ax.plot(outline[:, 0], outline[:, 1], color="#222", lw=1.2)
            ax.scatter([f["flex"][0] for f in FINGERS.values()], [f["flex"][2] for f in FINGERS.values()],
                       c="#222", s=18, zorder=3)
            ax.set_xlabel("x  (mm, + toward the thumb side)")
            ax.set_ylabel("z  (mm, toward the fingers)")
            ax.set_title("From the palm side")
        else:
            ax.plot([FACE_Y, FACE_Y], [-5, 100], color="#222", lw=0.8, ls="--")
            ax.set_xlabel("y  (mm, palm face at 12.5, front is to the left)")
            ax.set_ylabel("z  (mm)")
            ax.set_title("From the thumb side")
        for row in rows:
            td = row["td"]
            col = colors.get(row["name"], "#0066CC")
            P = np.array(td.joints[0][0])
            a1 = K.unit(td.joints[0][1])
            circ = ring(P, a1, -22.0, HOUSING_R, n=40)
            if view == "palm":
                ax.plot(circ[:, 0], circ[:, 2], color=col, lw=1.6, label=row["name"])
                sk = skeleton(td, (0, 0, 0, 0))
                ax.plot(sk[:, 0], sk[:, 2], color=col, lw=1.0, alpha=0.9)
                if "little" in row.get("ev", {}):
                    sk2 = skeleton(td, row["ev"]["little"]["q"])
                    ax.plot(sk2[:, 0], sk2[:, 2], color=col, lw=1.0, ls=":")
            else:
                ax.plot(circ[:, 1], circ[:, 2], color=col, lw=1.6, label=row["name"])
                sk = skeleton(td, (0, 0, 0, 0))
                ax.plot(sk[:, 1], sk[:, 2], color=col, lw=1.0)
        ax.set_aspect("equal")
        ax.invert_xaxis() if view == "palm" else None
        ax.grid(True, lw=0.3, alpha=0.5)
        ax.legend(frameon=False, fontsize=8)
    fig.suptitle("Thumb base on the palm  —  housing at the bearings, thumb at rest (solid) and on the little finger (dotted)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    positions = {
        "as built": (13.26, 3.16, 37.42),
        "7 mm ulnar": (6.26, 3.16, 37.42),
        "tucked": (2.0, 6.0, 34.0),
        "on the face": (8.0, 12.0, 34.0),
        "human thenar": (10.0, 8.0, 26.0),
        "low corner": (6.0, 10.0, 20.0),
        "mid bulge": (12.0, 8.0, 30.0),
        "proud thenar": (16.0, 6.0, 28.0),
    }
    thetas = (32.0, 45.0, 58.0)
    phis = (-90.0, -70.0, -50.0, -30.0)
    twists = (0.0, 40.0, 80.0)

    rows = []
    # The two poses already on the table, exactly.
    named = [
        ("current", A1_0, 0.0, P_0),
        ("fusion 45°", a1_of(45.0, -90.0), 0.0, np.array([6.26, 3.16, 37.42])),
    ]
    for name, a1, tw, P in named:
        td = place(a1, tw, P)
        sc = screen(td)
        pk = packaging(P, K.unit(a1))
        rows.append({"name": name, "td": td, "a1": K.unit(a1), "twist": tw, "P": P, "screen": sc,
                     "reach": reach_cost(sc), "pack": pk})

    for pname, P in positions.items():
        for th in thetas:
            for ph in phis:
                for tw in twists:
                    if pname == "as built" and abs(th - 45) < 1 and abs(ph + 54) < 8 and tw == 0:
                        continue
                    a1 = a1_of(th, ph)
                    P = np.array(P, float)
                    td = place(a1, tw, P)
                    sc = screen(td)
                    pk = packaging(P, a1)
                    rows.append({
                        "name": f"{pname}  {th:.0f}°/{ph:.0f}° twist {tw:.0f}",
                        "td": td, "a1": a1, "twist": tw, "P": P, "screen": sc,
                        "reach": reach_cost(sc), "pack": pk,
                    })

    def total(r):
        return r["reach"] + r["pack"]["pack"]

    rows.sort(key=total)
    print(f"{'pose':<42} {'reach':>7} {'pack':>7} {'sum':>7}  gaps i/m/r/l  key  base  proud infront sweep")
    for r in rows[:18]:
        sc = r["screen"]
        gaps = "/".join(f"{sc[n][0]:.0f}" for n in ("index", "middle", "ring", "little"))
        pk = r["pack"]
        print(f"{r['name'][:42]:<42} {r['reach']:7.1f} {pk['pack']:7.1f} {total(r):7.1f}  {gaps:>14}  "
              f"{sc['key'][0]:4.0f}  {sc['little_base'][0]:4.0f}  {pk['proud_x']:5.1f} {pk['in_front']:6.1f} {pk['sweep_eat']:5.2f}")

    # Refine the current pose, the Fusion pose, and the best few that are not those two.
    short = [rows_by(rows, "current"), rows_by(rows, "fusion 45°")]
    for r in rows:
        if r["name"] in ("current", "fusion 45°"):
            continue
        if any(np.linalg.norm(r["P"] - s["P"]) < 3 and abs(r["twist"] - s["twist"]) < 15
               and np.dot(r["a1"], s["a1"]) > 0.98 for s in short):
            continue
        short.append(r)
        if len(short) >= 5:
            break

    print("\nRefining", len(short), "poses...")
    refined = []
    for r in short:
        ev = refine(r["td"])
        r["ev"] = ev
        r["refine"] = refine_cost(ev)
        refined.append(r)
        g = "  ".join(f"{n[0]} {ev[n]['dist']:.1f}/{ev[n]['angle']:.0f}°" for n in FINGERS)
        print(f"  {r['name'][:48]:<48} score {r['refine']:6.1f}  {g}  tip {ev['tip']['dist']:.1f}  "
              f"key {ev['key']['dist']:.1f}  base {ev['little_base']['dist']:.1f}  pack {r['pack']['pack']:.1f}")

    refined.sort(key=lambda r: r["refine"] + 0.85 * r["pack"]["pack"])
    best = refined[0]
    show = [rows_by(refined, "current"), rows_by(refined, "fusion 45°"), best]
    # unique
    seen, uniq = set(), []
    for r in show:
        if id(r) in seen:
            continue
        seen.add(id(r))
        uniq.append(r)
    if best["name"] not in ("current", "fusion 45°"):
        uniq[-1] = {**best, "name": "best"}
    draw(uniq, OUT / "seats.png")

    def dump(r):
        th, ph = describe(r["a1"])
        return {
            "name": r["name"], "P": [round(float(x), 2) for x in r["P"]],
            "a1": [round(float(x), 4) for x in r["a1"]],
            "theta_from_fingers_deg": th, "phi_deg": ph, "twist_deg": r["twist"],
            "screen_reach": round(r["reach"], 2), "pack": r["pack"],
            "refine": r.get("refine"), "eval": r.get("ev"),
        }

    report = {"best": dump(best), "shortlist": [dump(r) for r in refined]}
    (OUT / "results.json").write_text(json.dumps(report, indent=2))
    print("\nBEST", best["name"], "combined", round(best["refine"] + 0.85 * best["pack"]["pack"], 2))
    print("wrote", OUT / "results.json")


def rows_by(rows, name):
    for r in rows:
        if r["name"] == name:
            return r
    raise KeyError(name)


FINGER_OBJS = build_fingers()
FINGER_CACHE = {n: finger_grid(fi) for n, fi in FINGER_OBJS.items()}


if __name__ == "__main__":
    # Sanity: positive flexion must drop the index tip toward the palm.
    tip0 = K.finger_fk(FINGER_OBJS["index"], (0, 0, 0))["tip"]
    tip1 = K.finger_fk(FINGER_OBJS["index"], (0, 40, 0))["tip"]
    abd = K.finger_fk(FINGER_OBJS["index"], (20, 0, 0))["tip"]
    assert tip1[1] < tip0[1] - 5, (tip0, tip1)
    assert abd[0] > tip0[0] + 2, (tip0, abd)
    main()
