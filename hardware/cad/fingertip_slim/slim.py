"""The full sensing tip fitted into the owner's finger tip (ref/finger_tip.stl): 13 x 16 mm, own DIP joint. About 1 min.

  uv run --no-project --with numpy --with scipy --with trimesh --with manifold3d --with shapely --with networkx --with rtree python hardware/cad/fingertip_slim/slim.py

Frame (mm): origin on the DIP axis, X = axis, -Y = pad, +Z = tip. Sizes that stay the same come from ../fingertip_v3.
Order after a change here: this file (writes out/board.json) -> layout.py and gen_board.py of the flex with TENDRA_BOARD=slim
-> this file again (it reads the parts' places) -> viewer/make_viewer.py. Folding: see fold().
"""

import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import manifold3d as m3
import numpy as np
import shapely.geometry as shp
import trimesh
from scipy.spatial import ConvexHull, HalfspaceIntersection
from shapely.geometry.polygon import orient

HERE = Path(__file__).resolve().parent
V3 = HERE.parent / "fingertip_v3"
OUT = HERE / "out"


def load(name, path):
    s = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(s)
    s.loader.exec_module(m)
    return m


P = load("slim_params", V3 / "full_params.py")
AXIS = {
    "finger_tip": (-88.531, 19.03, 141.0),
    "finger_2": (-8.531, 19.03, 141.0),
    "finger_3": (-8.531, 19.03, 141.0),
    "finger_end": (-8.531, 19.03, 141.0),
}
Z0, Z_JOINT = 7.7, 7.2  # shell starts; the owner's joint part ends (0.5 apart: the shell floats)
SKIN = 0.8
FACE = SKIN + P.FILM + P.FLEX + P.TAPE  # surface to the shell's pad face
HALF = 5.0  # sheet half width
SAG = 0.9  # the sheet's middle stands this much further out than its edges: curved sideways too (owner, 2026-12-26)
Z_CURVE = 17.55  # from here it also bends along the finger, so here the slit starts
XC = 2.35  # middle line of each petal: above Z_CURVE one slit splits the sheet, so it can bend both ways
S0, S1 = 7.8, 27.35  # sheet, along the pad curve (s = z at the start)
FLOOR = -3.80  # board floor in the shell
SPLIT, NAIL = 1.2, 5.7  # pad half / nail half; flat under the electronics
STOP, PT = P.STOP, P.PAD_T
MAIN, FRONT = (4.4, -2.4, 20.0), (4.2, -0.75, 23.0)  # cavity steps: half width, y0, z end
UPPER, TOP = (3.2, 4.2), (2.4, 4.5)  # half width, y end
RIB, NOTCH = (12.6, 14.8, 2.4), (12.2, 15.2, 2.0)
SCREW_Z, HEAD_Y, SCREW_L = 24.7, 7.7, 6.0  # M1.6 x 6 brass
BEND_Z = 7.4  # centre of the U-bend
Z_LINE = 16.2  # the sheet is straight (tilted) up to here: the strip round the side leaves there
BOARD_JSON = HERE.parents[1] / "electronics/fingertip_slim_flex/layout.json"

# what wrench.py and the viewer read
P.BOARD_FLOOR = FLOOR
P.RELIEF = (4.2, FLOOR + P.BOARD[1] + P.SOLDER + P.CHIP[2] + P.CHIP_GAP, 9.4, 17.5)
P.MAG_Y = P.RELIEF[1]
P.BONE_MAG_Y = MAIN[1] + STOP
P.PADS = {
    **{
        f"side_low_{'pn'[s < 0]}{i}": ((s * (MAIN[0] - 0.4), -0.65, z), (2.6, 2.8), "x")
        for s in (1, -1)
        for i, z in enumerate(P.Z_ROWS)
    },
    **{
        f"side_up_{'pn'[s < 0]}{i}": ((s * (UPPER[0] - 0.4), 2.75, z), (2.1, 2.8), "x")
        for s in (1, -1)
        for i, z in enumerate(P.Z_ROWS)
    },
    "top_0": ((0, TOP[1] - 0.4, 9.7), (3.2, 2.8), "y"),
    "top_1": ((0, TOP[1] - 0.4, 18.5), (3.2, 2.8), "y"),
    "pad_end": ((0, MAIN[1] + 0.4, 18.6), (6.0, 1.9), "y"),
    "pad_joint": ((0, FLOOR + P.BOARD[1] + 0.4, 8.75), (5.0, 1.3), "y"),
    "end_p": ((2.0, 0.25, 22.6), (2.0, 1.5), "z"),
    "end_n": ((-2.0, 0.25, 22.6), (2.0, 1.5), "z"),
    "axial": ((0, 3.4, 15.2), (3.0, 1.8), "z"),
}


def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_y(x, z, y0, y1, d, d2=None):
    return (
        m3.Manifold.cylinder(y1 - y0, d / 2, (d if d2 is None else d2) / 2, 48)
        .rotate((-90, 0, 0))
        .translate((x, y0, z))
    )


def cyl_x(y, z, x0, x1, d):
    return m3.Manifold.cylinder(x1 - x0, d / 2, d / 2, 48).rotate((0, 90, 0)).translate((x0, y, z))


def union(*a):
    return m3.Manifold.batch_boolean(list(a), m3.OpType.Add)


def to_mf(t):
    m = m3.Manifold(
        m3.Mesh(
            vert_properties=np.asarray(t.vertices, np.float32),
            tri_verts=np.asarray(t.faces, np.uint32),
        )
    )
    assert m.status() == m3.Error.NoError, m.status()
    return m


def to_tm(m):
    q = m.to_mesh()
    return trimesh.Trimesh(
        np.asarray(q.vert_properties)[:, :3], np.asarray(q.tri_verts), process=True
    )


def owner(name):
    t = trimesh.load(HERE / "ref" / f"{name}.stl")
    t.merge_vertices()
    return t.apply_translation(-np.array(AXIS[name]))


def convex(pts):
    return m3.Manifold.hull_points(np.asarray(pts, np.float64))


def offset(pts, d):
    """Convex body moved inward by d on every face but the open end at Z0."""
    pts = np.vstack(
        [pts, pts[pts[:, 2] < Z0 + 1e-6] - [0, 0, 6]]
    )  # longer below, so the end can't tilt; cut off later
    e = np.unique(ConvexHull(pts).equations.round(6), axis=0)
    e[:, 3] += d
    return HalfspaceIntersection(e, np.array([0, 1.0, 15.0])).intersections


TIP = owner("finger_tip")
_line = TIP.section(plane_origin=[0.01, 0, 0], plane_normal=[1, 0, 0]).discrete
_p = np.vstack([q[:, 1:] for q in _line])
_p = _p[(_p[:, 1] > 9.05) & (_p[:, 0] < 6)]
_p = _p[np.argsort(_p[:, 1])]


def _curve():
    """The owner's pad line at x = 0, smoothed: s -> (z, y, slope angle of the face)."""
    z = np.linspace(Z0 - 1, 28.2, 500)
    y = np.interp(z, np.r_[0, _p[:, 1]], np.r_[_p[0, 0], _p[:, 0]])
    k = np.exp(-0.5 * (np.arange(-30, 31) / 10) ** 2)
    y = np.convolve(np.pad(y, 30, mode="edge"), k / k.sum(), "valid")
    return z, y


CZ, OWNER_Y = _curve()


def _line_y():
    """The sheet's edges: a straight line up to Z_CURVE, then a smooth curve near the owner's (least squares; never tighter than 11 mm)."""
    dz = CZ[1] - CZ[0]
    a, b = (float(np.interp(z, CZ, OWNER_Y)) for z in (Z0, Z_LINE))
    y = a + (b - a) * (CZ - Z0) / (Z_LINE - Z0)
    i = int(np.searchsorted(CZ, Z_CURVE))
    n = len(CZ) - i
    d3 = np.diff(np.eye(n + 3), 3, axis=0) / dz**3 * math.sqrt(30 * dz)
    y[i:] = np.linalg.lstsq(
        np.vstack([np.eye(n) * math.sqrt(dz), d3[:, 3:]]),
        np.r_[OWNER_Y[i:] * math.sqrt(dz), -d3[:, :3] @ y[i - 3 : i]],
        rcond=None,
    )[0]
    return y, math.atan((b - a) / (Z_LINE - Z0))


CY, TAU = _line_y()  # TAU = tilt of the sheet's edges


def layer(d):
    """The pad line moved inward by d: points (z, y)."""
    a = np.arctan(np.gradient(CY, CZ))
    return np.column_stack([CZ - d * np.sin(a), CY + d * np.cos(a)])


_ang = np.arctan(np.gradient(CY, CZ))
_ang[CZ < Z_CURVE] = TAU
_mid = layer(SKIN + P.FILM)
_len = np.r_[0, np.cumsum(np.linalg.norm(np.diff(_mid, axis=0), axis=1))]
_s = _len - np.interp(S0, _mid[:, 0], _len) + S0


_sag = SAG * np.interp(_s, np.linspace(S0, 19.5, 60), (lambda t: np.where(t < 0.6, t, t - (t - 0.6) ** 2 / 0.8) / 0.8)(np.linspace(0, 1, 60)))  # flat across at the joint's fold, then growing evenly, full from s 19.5  # fmt: skip
_h = lambda x: 1 - np.clip(np.abs(x) / HALF, 0, 1) ** 2  # noqa: E731  shape across

# flat length along the petals' middle lines, and how far those lines turn outward in the flat sheet: bending along makes the
# lines nearer the middle longer, so a petal that is a straight stripe on the finger is a slightly curved one on the table
_k = np.where(CZ > Z_CURVE, np.gradient(_ang, _s), 0.0)
_f = 1 + _k * _sag * (
    _h(XC) - 0.16
)  # 0.16: shares the left-over stretch between a petal's middle and its edges
_t = np.r_[0, np.cumsum(0.5 * (_f[1:] + _f[:-1]) * np.diff(_s))]
_t += S0 - np.interp(S0, _s, _t)
_kg = _k * _sag * 2 * XC / HALF**2 / _f
_psi = np.r_[0, np.cumsum(0.5 * (_kg[1:] + _kg[:-1]) * np.diff(_t))]
_cu = XC + np.r_[0, np.cumsum(np.sin(0.5 * (_psi[1:] + _psi[:-1])) * np.diff(_t))]
_ct = np.r_[0, np.cumsum(np.cos(0.5 * (_psi[1:] + _psi[:-1])) * np.diff(_t))]
_ct += S0 - np.interp(S0, _s, _ct)
T1 = float(np.interp(S1, _s, _t))  # end of the flat sheet
T_LINE = float(np.interp(Z_CURVE, _mid[:, 0], _t))


def petal(a, t):
    """Stripe place on the finger (a across along the surface, t along) -> place in the flat sheet."""
    if t <= T_LINE:
        return a, t
    g, q = (1 if a >= 0 else -1), np.interp(t, _t, _psi)
    d = abs(a) - XC
    return g * (np.interp(t, _t, _cu) + d * math.cos(q)), float(
        np.interp(t, _t, _ct) - d * math.sin(q)
    )


def unpetal(u, q):
    """The other way round."""
    if q <= T_LINE:
        return u, q
    g, u, t = (1 if u >= 0 else -1), abs(u), q
    for _ in range(6):
        c, w = np.interp(t, _t, _psi), (np.interp(t, _t, _cu), np.interp(t, _t, _ct))
        t += (u - w[0]) * math.sin(c) + (q - w[1]) * math.cos(c)
    c, w = np.interp(t, _t, _psi), (np.interp(t, _t, _cu), np.interp(t, _t, _ct))
    return g * (XC + (u - w[0]) * math.cos(c) - (q - w[1]) * math.sin(c)), float(t)


def sheet_point(a, t, d=SKIN + P.FILM + P.FLEX / 2):
    """Stripe place -> point at depth d (square to the surface) under the pad's skin line."""
    s = float(np.interp(t, _t, _s))
    g, z, y, w = (float(np.interp(s, _s, v)) for v in (_sag, CZ, CY, _ang))
    c = (2 * g / HALF**2) ** 2 / 6
    x = a - c * a**3
    d = d * math.hypot(1, 2 * g * x / HALF**2) - g * _h(x)
    return np.array([x, y + d * math.cos(w), z - d * math.sin(w)])


def pad_curve(s):
    """Middle line of the pad: flat length s -> (z, y, angle), like full_params.pad_curve."""
    q = sheet_point(0, s, SKIN + P.FILM)
    e = sheet_point(0, s + 0.05, SKIN + P.FILM) - sheet_point(0, s - 0.05, SKIN + P.FILM)
    return float(q[2]), float(q[1]), math.atan2(e[1], e[2])


def domed(d0, d1, half, s0=S0, s1=S1, extra=0.0, n=40):
    """Like slab(), but following the sideways curve. extra: the d0 face goes this much deeper towards the edges."""
    k = np.unique(np.linspace(*np.searchsorted(_s, (s0, s1)), 90).astype(int).clip(0, len(_s) - 1))
    x = np.linspace(-half, half, n + 1)
    x = np.unique(np.r_[x, -HALF, HALF][np.abs(np.r_[x, -HALF, HALF]) <= half])
    X, K = np.meshgrid(x, k, indexing="ij")
    lean = np.where(np.abs(X) < HALF, np.hypot(1, 2 * _sag[K] * X / HALF**2), 1)
    f = []
    for d in (d0 + extra * np.clip(np.abs(X) / HALF, 0, 1) ** 2, d1):
        e = d * lean - _sag[K] * _h(X)
        f.append(np.stack([X, CY[K] + e * np.cos(_ang[K]), CZ[K] - e * np.sin(_ang[K])], -1))
    m, w = X.shape
    v = np.vstack([q.reshape(-1, 3) for q in f])
    i = np.arange(m * w).reshape(m, w)
    a, b, c, e = i[:-1, :-1].ravel(), i[1:, :-1].ravel(), i[1:, 1:].ravel(), i[:-1, 1:].ravel()
    N = m * w
    t = [np.c_[a, b, c], np.c_[a, c, e], np.c_[a, c, b] + N, np.c_[a, e, c] + N]
    rim = np.r_[i[:-1, 0], i[-1, :-1], i[:0:-1, -1], i[0, :0:-1]]
    nx = np.roll(rim, -1)
    t += [np.c_[rim, rim + N, nx], np.c_[nx, rim + N, nx + N]]
    q = trimesh.Trimesh(v, np.vstack(t), process=False)
    if q.volume < 0:
        q.invert()
    assert q.is_watertight
    return to_mf(q)


def slab(d0, d1, half, s0=S0, s1=S1):
    """Layer between depths d0 < d1 under the owner's pad line, from s0 to s1 (cut square to the curve)."""
    k = (_s >= s0) & (_s <= s1)
    a, b = layer(d0)[k][::4], layer(d1)[k][::4]
    q = np.vstack([a, b[::-1]])  # (z, y)
    c = m3.CrossSection([q[:, ::-1].tolist()])  # (y, z), extruded along x
    m = m3.Manifold.extrude(c, 2 * half)
    if m.volume() <= 1e-9:
        m = m3.Manifold.extrude(m3.CrossSection([q[::-1, ::-1].tolist()]), 2 * half)
    return m.transform(np.array([[0, 0, 1, -half], [1, 0, 0, 0], [0, 1, 0, 0]], float))


# --- how the flat board folds. Flat coordinates as in layout.py: u across, s along; "sheet" s = the board's s + SHIFT
_ym = lambda z: float(np.interp(z, *(layer(SKIN + P.FILM + P.FLEX / 2).T)))  # noqa: E731  middle of the flex at the sheet's edges
TAU_M = TAU - math.atan(
    float(np.interp(9.0, _s, np.gradient(_sag, _s)))
)  # tilt of the middle line, which goes into the U-bend
Y_HALL = FLOOR + P.BOARD[1] - P.FLEX / 2  # middle of the flex in the Hall section
# circle that touches the tilted sheet and the upright Hall section, centre at BEND_Z
_a = float(sheet_point(0, S0)[1] + (8.0 - sheet_point(0, S0)[2]) * math.tan(TAU_M))
_n = np.array([-math.cos(TAU_M), math.sin(TAU_M)])  # (y, z), out of the pad
_d = float(np.dot(_n, [Y_HALL - _a, BEND_Z - 8.0]))
R_FOLD = -_d / (1 - _n[0])  # n . (centre - a) = -R, centre = (Y_HALL - R, BEND_Z)
YC = Y_HALL - R_FOLD
S_IN = float(
    S0 + (BEND_Z + R_FOLD * math.sin(TAU_M) - sheet_point(0, S0)[2]) / math.cos(TAU_M)
)  # s where the bend begins
HALL_S = S_IN - R_FOLD * (math.pi + TAU_M) + BEND_Z  # Hall section: z = HALL_S - s
SKIN_MIN = 0.5
DOME = (
    0.15,
    0.15,
)  # skin: this much thinner than SKIN in the middle, and again at the sheet's edge
U_EDGE, EDGE_R = (
    4.7,
    1.0,
)  # the strip turns off the sheet here: the grid's copper and the coverlay's edge end at 4.65
SIDE_X, Y_FLAT, ARM_R = (
    U_EDGE + EDGE_R,
    -2.0,
    1.2,
)  # flat along the side, then one bend onto the back
TAB_X, TAB_Z, TAB_MID = -0.4, 15.45, 15.3  # the tab's middle: z in the finger, s on the board
_path = {}


def arm_path():
    """The strip round the +x side: (1) round the sheet's edge about the tilted edge itself, (2) flat along the side, x = SIDE_X,
    (3) over the shell's shoulder about z, onto the back. In the flat part (2) the fold lines may change direction."""
    top = TAB_TOP - P.FLEX / 2
    ap = (
        shp.Polygon([(-9, -9), (SIDE_X, -9), (SIDE_X, top), (-9, top)])
        .buffer(-ARM_R)
        .buffer(ARM_R, 32)
    )
    c = np.array(ap.exterior.coords)[:-1]
    c = c[(c[:, 0] >= -1e-9) & (c[:, 1] >= Y_FLAT)]
    c = np.vstack([[SIDE_X, Y_FLAT], c[np.lexsort((-c[:, 0], c[:, 1]))], [0, top]])
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
    g = np.linspace(0, t[-1], 400)
    c = np.c_[np.interp(g, t, c[:, 0]), np.interp(g, t, c[:, 1])]
    s12 = float(np.interp(12.0, _mid[:, 0], _s))
    m_ = np.array([[math.cos(TAU), math.sin(TAU)], [-math.sin(TAU), math.cos(TAU)]])
    d, ds = np.linalg.solve(
        m_, [Y_FLAT + t[-1] - TAB_X - _ym(12.0), TAB_Z - 12.0]
    )  # travel to the middle of the back
    u = U_EDGE + d + (math.pi / 2 - 1) * EDGE_R
    t0, t1 = (
        float(g[k]) for k in (np.argmax(c[:, 0] < SIDE_X - 1e-4), np.argmax(c[:, 1] > top - 1e-4))
    )
    _path.update(
        bend=(t0, t1),
        g=g,
        c=c,
        end=t[-1],
        s12=s12,
        shift=s12 + ds - TAB_MID,
        tab_u=u - P.TAB_FLEX["half"],
        shape=ap,
    )
    return _path


def fold(u, s):
    """Board (u, s of layout.py) -> middle of the flex in the finger."""
    q = s + _path["shift"]
    a_, t_ = unpetal(u, q)
    if u > U_EDGE and not (t_ > T_LINE and u < HALF + 0.05 + (np.interp(t_, _t, _cu) - XC) + 0.3):
        a, b = u - U_EDGE, q - _path["s12"]
        # the sheet arrives at its edge already leaning; the rest of the quarter turn ends on the same flat side
        g = float(np.interp(np.interp(q, _t, _s), _s, _sag))
        xe = U_EDGE - (2 * g / HALF**2) ** 2 / 6 * U_EDGE**3
        ph = math.atan(2 * g * xe / HALF**2)
        R = (SIDE_X - xe) / (1 - math.sin(ph))
        L = R * (math.pi / 2 - ph)
        f = ph + min(a / R, math.pi / 2 - ph)
        x = xe + R * (math.sin(f) - math.sin(ph))
        d = -g * _h(xe) + R * (math.cos(ph) - math.cos(f)) + max(0, a - L)
        # a few 0.01 mm of difference along the edge, spread over the flat side
        miss = -g * _h(xe) + R * math.cos(ph) - (L - EDGE_R * math.pi / 2 + EDGE_R)
        d -= miss * float(np.clip((a - L) / 4, 0, 1))
        y0, z0 = _ym(12.0) + b * math.sin(TAU), 12.0 + b * math.cos(TAU)
        y, z = y0 + d * math.cos(TAU), z0 - d * math.sin(TAU)
        t = y - Y_FLAT
        if t <= 0:
            return np.array([x, y, z])
        if t > _path["end"]:
            return np.array([_path["end"] - t, _path["c"][-1, 1], z])
        return np.array(
            [
                np.interp(t, _path["g"], _path["c"][:, 0]),
                np.interp(t, _path["g"], _path["c"][:, 1]),
                z,
            ]
        )
    if q >= S0:
        return sheet_point(a_, t_)
    if q >= S_IN:  # straight on into the bend
        p = sheet_point(u, S0)
        return p + [0, (q - S0) * math.sin(TAU_M), (q - S0) * math.cos(TAU_M)]
    f = (S_IN - q) / R_FOLD - TAU_M
    if f <= math.pi:
        return np.array([u, YC - R_FOLD * math.cos(f), BEND_Z - R_FOLD * math.sin(f)])
    return np.array([u, Y_HALL, HALL_S - q])


def in_bend(u, s):
    """Which bend of the folded board this flat point lies in, if any."""
    q = s + _path["shift"]
    if q > T_LINE and u < 7:
        return None  # a petal's outer rim, not the strip
    if u <= U_EDGE:
        return "U" if HALL_S - BEND_Z < q < S_IN else None
    if u < U_EDGE + EDGE_R * math.pi / 2:
        return "edge"
    d = u - U_EDGE - (math.pi / 2 - 1) * EDGE_R
    t = _ym(12.0) + (q - _path["s12"]) * math.sin(TAU) + d * math.cos(TAU) - Y_FLAT
    return "shoulder" if _path["bend"][0] < t < _path["bend"][1] else None


def strip_solid(d):
    """All that lies inside the strip, its faces moved out by d from the middle of the flex."""
    a = m3.Manifold.extrude(
        m3.CrossSection([np.array(orient(_path["shape"].buffer(d, 16)).exterior.coords)[:-1]]), 40
    )
    # below the sheet and inside the bend round its edge: sections along the tilted edge, as fold() bends them
    sec = []
    for t in np.linspace(S0 - 1.5, 18.5, 24):
        g = float(np.interp(t, _s, _sag))
        xe = U_EDGE - (2 * g / HALF**2) ** 2 / 6 * U_EDGE**3
        ph = math.atan(2 * g * xe / HALF**2)
        R = (SIDE_X - xe) / (1 - math.sin(ph))
        f = np.linspace(ph, math.pi / 2, 12)
        x = np.linspace(-9 + 1e-3, xe, 60)
        q = [(-9, 30), *zip(x, -g * _h(x), strict=True)]
        q += list(
            zip(
                xe + R * (np.sin(f) - math.sin(ph)),
                -g * _h(xe) + R * (math.cos(ph) - np.cos(f)),
                strict=True,
            )
        )[1:] + [(SIDE_X, 30)]
        q = np.array(shp.Polygon(q).convex_hull.buffer(d, 16).exterior.coords)[:-1]
        z = 12 + (t - _path["s12"]) * math.cos(TAU)
        sec.append(
            np.c_[
                q[:, 0],
                _ym(12.0) + (t - _path["s12"]) * math.sin(TAU) + q[:, 1] * math.cos(TAU),
                z - q[:, 1] * math.sin(TAU),
            ]
        )
    b = union(*[convex(np.vstack(k)) for k in zip(sec[:-1], sec[1:], strict=True)])
    assert (a ^ b).volume() > 1000, "empty: outline the wrong way round?"
    return a ^ b


def on_tab(m):
    """From the tab's own frame (as in fingertip_v3: x across, z = the board's s) to its place, turned by TAU."""
    return (
        m.translate((0, 0, -TAB_MID))
        .rotate((0, -math.degrees(TAU), 0))
        .translate((TAB_X, 0, TAB_Z))
    )


def pad_box(c, size, n, g=0.0, t=PT):
    (x, y, z), (a, b) = c, size
    a, b = a / 2 + g, b / 2 + g
    h = {"x": (t / 2, a, b), "y": (a, t / 2, b), "z": (a, b, t / 2)}[n]
    return box(x - h[0], x + h[0], y - h[1], y + h[1], z - h[2], z + h[2])


# the stiffener under the electronics (TABS in gen_board.py): it must lie on the flat back only
STIFF_TAB = lambda u: [(u + 0.05, 7.35), (u + 6.7, 7.35), (u + 6.7, 22.8), (u + 0.05, 22.8)]  # noqa: E731


def tab_parts():
    """Biggest bodies under the cap, from the present board: name, x0, x1, z0, z1, height."""
    f = (
        BOARD_JSON
        if BOARD_JSON.exists()
        else HERE.parents[1] / "electronics/fingertip_v3_flex/layout.json"
    )
    d = json.loads(f.read_text())
    out = []
    for q in d["parts"]:
        if q["at"][0] > d["tab"][0] and q["fp"] in P.BODY and q["fp"] != "JST":
            _, (w, h), t = P.BODY[q["fp"]]
            w, h = (h, w) if round(q["rot"]) % 180 == 90 else (w, h)
            x, z = P.TAB_FLEX["half"] - (q["at"][0] - d["tab"][0]), q["at"][1]
            out.append((q["ref"], x - w / 2, x + w / 2, z - h / 2, z + h / 2, t + P.SOLDER))
    return out


TAB_TOP = NAIL + 0.36


def cavity(g=0.0):
    """Hollow of the shell; g > 0 = the bone, g smaller all round."""
    lo = -40
    return [box(-MAIN[0] + g, MAIN[0] - g, MAIN[1] + g, SPLIT - g, lo, MAIN[2] - g), box(-FRONT[0] + g, FRONT[0] - g, FRONT[1] + g, SPLIT - g, lo, FRONT[2] - g),
            box(-UPPER[0] + g, UPPER[0] - g, SPLIT - g - 0.01, UPPER[1] - g, lo, 23 - g), box(-TOP[0] + g, TOP[0] - g, 3, TOP[1] - g, lo, 23 - g)]  # fmt: skip


def build():
    b = TIP.vertices[TIP.vertices[:, 2] > 7.55]
    base = TIP.section(plane_origin=[0, 0, Z0 + 0.05], plane_normal=[0, 0, 1]).vertices
    b = np.vstack([b, base * [1, 1, 0] + [0, 0, Z0]])
    pad = to_tm(domed(0.0, 0.6, HALF + 0.45, Z0, S1 + 0.3)).vertices
    pts = np.vstack([b, pad])
    pts = pts[pts[:, 2] >= Z0 - 1e-6]
    # the skin follows the curved sheet
    dome = to_tm(domed(DOME[0], 1.0, HALF + 0.2, Z0 - 0.6, S1 + 0.4, extra=DOME[1])).vertices
    dome = dome[(dome[:, 2] >= Z0) & (dome[:, 2] <= 28)]
    foot = dome[dome[:, 2] < Z0 + 0.4] * [1, 1, 0] + [0, 0, Z0]
    arm_path()
    q = to_tm(
        strip_solid(P.FLEX / 2 + SKIN_MIN) ^ box(0, 9, -12, 1, Z0, 16.6)
    ).vertices  # enough skin over the strip's corner; same on the other side
    outer, body = (
        convex(np.vstack([b, dome, foot, q, q * [-1, 1, 1]])) ^ box(-9, 9, -12, 12, Z0, 40),
        convex(offset(pts, SKIN)),
    )
    ap = arm_path()
    p = {}
    env = {f"pad_{n}": pad_box(*v) for n, v in P.PADS.items()}
    y = FLOOR + P.BOARD[1] + P.SOLDER
    w = P.BOARD[0] / 2
    env["hall_stiff"] = box(-w, w, FLOOR, FLOOR + 0.44, P.HALL_STIFF_Z, P.BOARD[2])
    for i, ((x, z, _), (hx, hz)) in enumerate(zip(P.CHIPS_AT, P.HALLS, strict=True)):
        env[f"chip_{i}"] = box(
            x - P.CHIP[0] / 2,
            x + P.CHIP[0] / 2,
            y,
            y + P.CHIP[2],
            z - P.CHIP[1] / 2,
            z + P.CHIP[1] / 2,
        )
        env[f"mag_{i}"] = cyl_y(hx, hz, P.MAG_Y, P.MAG_Y + P.MAGNET[1], P.MAGNET[0])
    for i, (x, z) in enumerate(P.SMALL):
        env[f"small_{i}"] = box(x - 0.28, x + 0.28, y, y + 0.55, z - 0.55, z + 0.55)
    # --- shell
    face = domed(-3, FACE, 9, Z0 - 0.6, S1 + 0.3)
    cav = union(*cavity(), box(-4.26, 4.26, FLOOR, SPLIT, -40, 17.2))
    screw = cyl_y(0, SCREW_Z, -0.7, 12, 1.9)
    pins = [(sx * 3.2, 24.9) for sx in (1, -1)]
    groove = (
        box(-9, 9, -12, NAIL, 9.3, 10.3)
        - convex(offset(pts, SKIN + 0.45))
        - box(-9, 9, -12, FLOOR + 1.5, 0, 40)
    )
    arm = box(3, 9, -8, 12, 7.0, 17.0) - strip_solid(-P.FLEX / 2)
    r = R_FOLD
    bendcut = (
        box(-2.9, 2.9, _a - 1.5, Y_HALL + 0.4, 0, 8.6)
        - cyl_x(YC, BEND_Z, -4, 4, 2 * (r - 0.15))
        - box(-4, 4, float(sheet_point(0, 8.6)[1]) + 0.12, Y_HALL - 0.15, BEND_Z, 9)
    )
    low = body ^ box(-9, 9, -12, SPLIT, Z0, 40)
    p["shell_pad"] = low - face - cav - bendcut - arm - groove - cyl_y(0, SCREW_Z, 1.1, 12, 1.3)
    boss = lambda g: box(-1.8 - g, 1.8 + g, SPLIT - 0.01, 4.3 + g, 23.45 - g, 40)  # noqa: E731  post on the pad half: the screw bites here
    p["shell_pad"] += (body ^ boss(0)) - cyl_y(0, SCREW_Z, 1.1, 12, 1.3)
    p["shell_pad"] += union(*[cyl_y(x, z, SPLIT - 0.5, SPLIT + 1.2, 1.4) for x, z in pins])
    up = (
        (body ^ box(-9, 9, SPLIT, NAIL, Z0, 40))
        - boss(0.1)
        - box(-1.9, 1.9, SPLIT - 0.01, 4.4, 22.9, 23.45)  # else a 0.35 wall stays before the post
        - cav
        - arm
        - groove
        - screw
        - union(*[cyl_y(x, z, SPLIT - 1, SPLIT + 1.4, 1.6) for x, z in pins])
    )
    rib = union(
        box(-UPPER[0] - 0.3, UPPER[0] + 0.3, RIB[2], UPPER[1] + 0.3, RIB[0], RIB[1]),
        box(-TOP[0] - 0.3, TOP[0] + 0.3, 4, TOP[1] + 0.3, RIB[0], RIB[1]),
    )
    p["shell_nail"] = up + rib
    # --- skin: from the pad up to the cap's edge
    under = union(
        # not where the convex body bulges out past the film: the skin must lie on it
        (body - domed(-3, SKIN, HALF, Z0 - 0.6, S1 + 0.3)) ^ box(-9, 9, -12, NAIL + 1, Z0, 40),
        domed(SKIN, FACE + 0.6, HALF, Z0, S1),
        strip_solid(P.FLEX / 2) ^ box(3, 9, -12, NAIL + 1, 7.0, 16.6),
    )
    p["sleeve"] = (outer - under) ^ box(-9, 9, -12, NAIL, Z0, 40)
    # --- cap
    parts = tab_parts()
    hh = P.TAB_FLEX["half"]
    env["tab"] = on_tab(box(-hh, hh, NAIL, TAB_TOP, 7.8, 22.8))
    for n, x0, x1, z0, z1, h in parts:
        env[f"el_{n}"] = on_tab(box(x0, x1, TAB_TOP, TAB_TOP + h, z0, z1))
    c, g = P.CAP_ROOM, 0.2
    pocket = [
        box(x0 - g, x1 + g, 5, TAB_TOP + h + c, z0 - g, z1 + g) for _, x0, x1, z0, z1, h in parts
    ]
    pocket += [
        box(-3.0, 3.0, 5, TAB_TOP + 0.6 + c, 8.6, 22.5),
        box(-3.5, 3.5, 5, TAB_TOP + 0.05, 0, 22.95),
        box(-3.5, 1.75, 5, TAB_TOP + 1.0, 0, 8.8),
    ]
    pocket = [on_tab(union(*pocket)), box(2.4, 5.75, 5, TAB_TOP + 0.05, 0, 14.5)]
    p["cap"] = (
        (outer ^ box(-9, 9, NAIL, 12, 7.9, 40))
        - union(*pocket)
        - screw
        - cyl_y(0, SCREW_Z, HEAD_Y - 0.65, HEAD_Y, 1.9, 3.2)
        - cyl_y(0, SCREW_Z, HEAD_Y - 0.001, 12, 3.2)
    )
    # --- the owner's joint, then the bone on it
    joint = to_mf(TIP) ^ box(-9, 9, -12, 12, -20, Z_JOINT)
    joint -= box(
        -9, 9, -12, FLOOR + 0.95, BEND_Z - r - 0.55, 9
    )  # room for the board's fold when the shell moves
    joint -= box(-3.6, 9, 4.6, 5.65, 5.9, 9) + box(
        -3.6, 2.2, 5.6, 7.0, 5.9, 9
    )  # trench: the 4 wires leave to the +x side
    joint -= cyl_x(
        7.2, 6.05, 3.5, 9, 1.3
    )  # M1.6 x 4 + a drop of glue: holds the lid of the wire tray (../finger_wiring)
    bone = union(
        *[q ^ box(-9, 9, -12, 12, 7.6, 40) for q in cavity(STOP)],
        *[q ^ box(-2.5, 2.5, -12, 12, Z_JOINT - 0.6, 8) for q in cavity(STOP)],
        box(-2.9, 2.9, FLOOR + P.BOARD[1] + 0.8, 0, 8.1, 9.4),
    )
    cuts = [box(-RIB_W, RIB_W, NOTCH[2], 9, NOTCH[0], NOTCH[1]) for RIB_W in (9,)]
    cuts += [
        box(-P.RELIEF[0], P.RELIEF[0], -9, P.RELIEF[1], P.RELIEF[2], P.RELIEF[3]),
        box(-2, 2, NOTCH[2], 9, 15.2, 15.6),
    ]
    for z in P.Z_ROWS:
        for s in (1, -1):
            a, b_ = MAIN[0] - 0.8, UPPER[0] - 0.8
            cuts += [
                box(min(s * a, s * 9), max(s * a, s * 9), -9, SPLIT - 0.2, z - 1.75, z + 1.75),
                box(min(s * b_, s * 9), max(s * b_, s * 9), SPLIT - 0.2, 9, z - 1.75, z + 1.75),
            ]
        cuts.append(box(-9, 9, TOP[1] - 0.8, 9, z - 1.75, z + 1.75))
    cuts += [box(-9, 9, -9, MAIN[1] + 0.8, 17.25, 21), box(-9, 9, -2, SPLIT + 0.2, 22.2, 24)]
    cuts += [cyl_y(x, z, -9, P.MAG_Y + P.MAGNET[1] + 0.05, P.MAG_HOLE) for x, z in P.HALLS]
    p["bone"] = joint + (bone - union(*cuts))
    # --- flat things for the picture
    sheet = domed(SKIN + P.FILM, SKIN + P.FILM + P.FLEX, HALF, S0, S1)
    ring = (
        cyl_x(YC, BEND_Z, -2.6, 2.6, 2 * r + P.FLEX) - cyl_x(YC, BEND_Z, -3, 3, 2 * r - P.FLEX)
    ) ^ box(-3, 3, -12, 12, 0, BEND_Z)
    grid0 = P.GRID["z0"]
    if BOARD_JSON.exists():  # the film starts with the board's first row
        _, t0, _, h0 = json.loads(BOARD_JSON.read_text())["cells"][0]
        grid0 = t0 - h0 / 2
    env |= {"sheet": sheet, "bend": ring, "film": domed(SKIN, SKIN + P.FILM, 4.65, grid0, S1), "hall_flex": box(-w, w, Y_HALL - P.FLEX / 2, Y_HALL + P.FLEX / 2, Z0, P.BOARD[2]),
            "screw": union(cyl_y(0, SCREW_Z, HEAD_Y - SCREW_L, HEAD_Y - 0.6, 1.6), cyl_y(0, SCREW_Z, HEAD_Y - 0.65, HEAD_Y, 1.7, 3.1))}  # fmt: skip
    for i in range(4):  # wires: from the pads into the trench, there as 2 x 2, out at +x
        x, dy, dz = -1.6 + i, 0.18 * (1 if i % 2 else -1), 0.18 * (1 if i > 1 else -1)
        path = [
            tuple(np.array(fold(_path["tab_u"] + P.TAB_FLEX["half"] - x, q)) + [0, 0.3, 0])
            for q in (8.3, 7.3)
        ]
        path += [
            (min(x + 0.8, 1.2), 5.9, 6.45 + dz),
            (1.5, 5.45 + dy, 6.45 + dz),
            (2.2, 5.1 + dy, 6.45 + dz),
            (6.5, 5.1 + dy, 6.45 + dz),
        ]
        env[f"wire_{i}"] = union(
            *[
                m3.Manifold.batch_hull([m3.Manifold.sphere(0.165, 12).translate(q) for q in ab])
                for ab in zip(path[:-1], path[1:], strict=True)
            ]
        )
    return p, env, dict(outer=outer, body=body, pts=pts, cav=cav, r=r, face=face, arm=ap)


def checks(p, env, g):
    v = lambda a, b: round(float((a ^ b).volume()), 4)  # noqa: E731
    pick = lambda *k: union(*[q for n, q in env.items() if n.startswith(k)])  # noqa: E731
    r = {"one_piece": {}, "zero": {}}
    for n, q in p.items():
        r["one_piece"][n] = len([d for d in q.decompose() if d.volume() > 0.02])
    z = r["zero"]
    names = list(p)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            z[f"{a} in {b}"] = v(p[a], p[b])
    shell = union(p["shell_pad"], p["shell_nail"], p["cap"])
    z["wires in solid"] = v(pick("wire_"), union(shell, p["bone"]))
    hall = pick("chip_", "small_", "hall_")
    z["silicone pads in bone"] = v(pick("pad_"), p["bone"])
    z["silicone pads in shell"] = v(pick("pad_"), shell)
    z["swollen pads (0.3) in bone"] = v(
        union(*[pad_box(c, s, n, 0.3) for k, (c, s, n) in P.PADS.items() if k != "pad_joint"]),
        p["bone"],
    )
    z["magnet board in shell"] = v(hall, shell)
    z["tab parts in cap"] = v(pick("el_", "tab"), shell)
    z["flex in shell"] = v(pick("sheet", "bend", "film"), shell)
    moving = union(shell, hall, pick("bend", "tab", "el_"), p["sleeve"])
    for n, d in {
        "+x": (0.3, 0, 0),
        "-x": (-0.3, 0, 0),
        "+y": (0, 0.3, 0),
        "-y": (0, -0.3, 0),
        "+z": (0, 0, 0.3),
        "-z": (0, 0, -0.3),
    }.items():
        z[f"shell moved 0.3 {n} hits bone"] = v(moving.translate(d), p["bone"])
    z["cavity nearer than 0.9 to the shell's outside"] = round(
        float(
            (g["cav"] ^ box(-9, 9, -12, NAIL, Z0, 40)).volume()
            - (
                g["cav"] ^ box(-9, 9, -12, NAIL, Z0, 40) ^ convex(offset(g["pts"], SKIN + 0.88))
            ).volume()
        ),
        4,
    )
    z["cavity nearer than 1.0 to the pad face"] = v(
        g["cav"], domed(-3, FACE + 1.0, 9, Z0, S1 + 0.3)
    )
    z["cap roof thinner than 0.8"] = v(
        union(
            *[q.translate((0, P.CAP_ROOM + 0.8, 0)) for n, q in env.items() if n.startswith("el_")]
        )
        ^ box(-9, 9, 8.49, 12, 0, 40),
        box(-9, 9, 8.49, 12, 0, 40),
    )
    z["screw tip nearer than 0.4 to the pad face"] = v(
        cyl_y(0, SCREW_Z, HEAD_Y - SCREW_L, 5, 1.6), domed(-3, FACE + 0.4, 9, Z0, S1 + 0.3)
    )
    # the joint: the owner's own tip and this one, turned against the owner's finger 2
    t = owner("finger_2")
    trimesh.repair.fill_holes(t)
    trimesh.repair.fix_normals(t)
    r["finger_2_closed"] = bool(t.is_watertight)
    f2 = to_mf(t)
    room = box(
        -2.6 - 0.1, 2.6 + 0.1, YC - R_FOLD - 0.4, Y_HALL + 0.4, BEND_Z - R_FOLD - 0.35, 8
    )  # the fold, with the shell pushed any way
    ours, his = union(*p.values(), room ^ box(-2.65, 2.65, -9, 9, 0, 9)), to_mf(TIP)
    r["bend_overlap_mm3 (deg: owner's tip, this tip)"] = {
        a: [v(q.rotate((a, 0, 0)), f2) for q in (his, ours)]
        for a in (-10, -5, 0, 15, 30, 45, 60, 75, 85, 95)
    }
    b = p["bone"]
    r["bone_area_mm2"] = {
        q: round(float((b ^ box(-9, 9, -12, 12, q - 0.05, q + 0.05)).volume() / 0.1), 1)
        for q in (6.5, 7.4, 9.7, 13.5, 15.4, 18.5)
    }
    bb = to_tm(ours).bounds
    r["size"] = {"this": bb.round(2).tolist(), "owner": TIP.bounds.round(2).tolist()}
    # the folded board: every point of it against the solid parts, and nothing stretched
    if BOARD_JSON.exists():
        from shapely.geometry import Polygon

        o = Polygon(json.loads(BOARD_JSON.read_text())["outline"])
        import shapely

        gu, gs = np.meshgrid(np.arange(-5.2, 27, 0.2), np.arange(-13, 26, 0.2))
        flat = np.c_[gu.ravel(), gs.ravel()]
        flat = flat[shapely.contains_xy(o.buffer(-0.02), flat[:, 0], flat[:, 1])]
        flat = flat[~((flat[:, 0] > 12) & (flat[:, 1] < 7.35))]  # the tail is cut off
        at = np.array([fold(*q) for q in flat])
        r["board_inside_mm (deepest)"] = {
            n: round(float(trimesh.proximity.signed_distance(to_tm(q), at).max()), 3)
            for n, q in p.items()
        }
        # stretch in the worst direction at every point (not across the slit). Small steps: the side strip's model
        # leaves the sheet with a tiny jump at U_EDGE, which a long step would read as strain; checked by itself
        e = 0.02
        r["jump where the strip leaves the sheet_mm"] = round(
            max(
                float(np.linalg.norm(np.subtract(fold(U_EDGE + 1e-5, k), fold(U_EDGE - 1e-5, k))))
                for k in np.arange(5.3, 13.6, 0.1)
            ),
            3,
        )
        inner = o.buffer(-e - 0.02)
        st = []
        for a, b in flat[shapely.contains_xy(inner, flat[:, 0], flat[:, 1])][::3]:
            jac = np.column_stack(
                [
                    (np.array(fold(a + du, b + ds)) - fold(a - du, b - ds)) / (2 * e)
                    for du, ds in ((e, 0), (0, e))
                ]
            )
            st.append(np.linalg.svd(jac, compute_uv=False) - 1)
        st = np.array(st)
        a = at[
            (flat[:, 0] > 4)
            & (flat[:, 0] < 14)
            & (at[:, 1] < NAIL)
            & (at[:, 2] < 16)
            & (at[:, 2] > 8.4)
        ]  # (the skin ends at Z0)
        r["skin over the strip, thinnest"] = round(
            float(trimesh.proximity.signed_distance(to_tm(g["outer"]), a).min()) - P.FLEX / 2, 2
        )
        # nothing but film, board and tape may lie between skin and shell over the grid
        over = domed(-3, SKIN, 4.65, Z0 + 0.1, S1 - 0.1)
        r["gap between skin and film_mm3"] = round(
            float((over ^ g["outer"]).volume() - (over ^ p["sleeve"]).volume()), 2
        )
        gx, gz = np.meshgrid(np.linspace(-4.6, 4.6, 9), np.linspace(9, 25.5, 8))
        top_ = np.array([sheet_point(a, t) for a, t in zip(gx.ravel(), gz.ravel(), strict=True)])
        d_ = (
            trimesh.proximity.signed_distance(to_tm(g["outer"]), top_).reshape(gx.shape)
            - P.FLEX / 2
            - P.FILM
        )
        r["skin over the grid, middle -> edge (mean)"] = [
            round(float(q), 2) for q in (d_.mean(0)[4:])
        ]
        r["skin over the grid, thinnest"] = round(float(d_.min()), 2)
        d_ = json.loads(BOARD_JSON.read_text())
        ring = [(0.24 * math.cos(k), 0.24 * math.sin(k)) for k in np.arange(8) * math.pi / 4]
        r["vias in a bend"] = [
            (q["net"], *q["at"])
            for q in d_["vias"]
            if any(in_bend(q["at"][0] + a, q["at"][1] + b) for a, b in ring)
        ]
        st_ = shapely.Polygon(STIFF_TAB(d_["tab"][0]))
        r["stiffener in a bend_mm2"] = round(
            0.01
            * sum(
                in_bend(a, b) is not None
                for a in np.arange(d_["tab"][0], d_["tab"][0] + 6.8, 0.1)
                for b in np.arange(7.35, 22.85, 0.1)
                if st_.contains(shapely.Point(a, b))
            ),
            2,
        )
        r["board_strain_pct (squeezed, stretched)"] = [
            round(100 * float(q), 2) for q in (st.min(), st.max())
        ]
        r["board over 1 % strain_mm2"] = round(0.12 * int((np.abs(st).max(1) > 0.01).sum()), 1)
    r["added_outside_owner_mm3"] = round(float((ours - his).volume()), 1)
    r["not_zero"] = {k: q for k, q in z.items() if q > 0.01}
    # the shell's side walls are there: seen from each side, solid shell from the pad to the nail at every height
    sm = to_tm(union(p["shell_pad"], p["shell_nail"]))
    yz = np.array(
        [
            (y, z)
            for y in (-1.0, 0.5, 2.5, 4.5)
            for z in (8.4, 9.0, 10.6, 13.0, 15.0, 16.5, 19.0, 22.0)
        ]
    )
    r["side_wall_mm (thinnest: -x, +x)"] = []
    for sx in (-1, 1):
        xs_ = np.arange(2.6, 6.5, 0.05)
        q = np.array([(sx * x, y, z) for y, z in yz for x in xs_])
        r["side_wall_mm (thinnest: -x, +x)"].append(
            round(0.05 * float(sm.contains(q).reshape(len(yz), -1).sum(1).min()), 2)
        )
    walls = min(r["side_wall_mm (thinnest: -x, +x)"]) >= 0.8
    if BOARD_JSON.exists():
        r["folded_ok"] = (
            max(
                r["board_inside_mm (deepest)"][n]
                for n in ("shell_pad", "shell_nail", "cap", "bone")
            )
            < 0
            and r["skin over the strip, thinnest"] > 0.44
            and r["skin over the grid, thinnest"] > 0.5
            and max(map(abs, r["board_strain_pct (squeezed, stretched)"])) < 2.5
            and r["board over 1 % strain_mm2"] < 8
            and r["jump where the strip leaves the sheet_mm"] < 0.05  # outward: it only bends
            and r["gap between skin and film_mm3"] < 0.2
            and not r["vias in a bend"]
            and r["stiffener in a bend_mm2"] == 0
        )
    r["PASS"] = (
        walls
        and r.get("folded_ok", True)
        and not r["not_zero"]
        and set(r["one_piece"].values()) == {1}
        and all(
            abs(b_) <= a_ + 0.05
            for a_, b_ in r["bend_overlap_mm3 (deg: owner's tip, this tip)"].values()
        )
    )
    return r


def force():
    W = load("slim_wrench", V3 / "wrench.py")
    W.P, y = P, float(sheet_point(0, 14, DOME[0])[1])
    W.SKIN = y
    q = {
        n: ([a[0], y if a[1] == W.LOADS["pad 20 N"][0][1] else a[1], a[2]], f)
        for n, (a, f) in W.LOADS.items()
    }
    q["pad end 20 N"] = ([0, float(sheet_point(0, 24.3, DOME[0])[1]), 24], [0, 18, -8])
    q["side 10 N"] = ([6.5, 0, 16], [-10, 0, 0])
    q["nail tip 10 N"] = ([0, 8.5, 26], [0, -10, 0])
    a, f = q["20 N + 12 N shear"]
    q["rated: 15 N + 9 N shear"] = (a, [0.75 * k for k in f])
    W.LOADS = q
    return W, W.design(W.CHIP, W.gap_now(), P.MAGNET, W.cad_pads(), 200)


def film_template():
    """The pressure film's shape, 1:1: two petals like the board's opening. A straight slit would let them overlap by 0.9 mm."""
    q = shp.Polygon(json.loads(BOARD_JSON.read_text())["window"]).buffer(-0.05, join_style="mitre")
    x0, y0, x1, y1 = q.bounds
    pts = [(x - x0 + 5, y1 - y + 5) for x, y in q.exterior.coords[:-1]]
    w, h = x1 - x0 + 10, y1 - y0 + 24
    path = " L".join(f"{x:.3f} {y:.3f}" for x, y in pts)
    (OUT / "film_template.svg").write_text(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w + 10:.2f}mm" height="{h:.2f}mm" viewBox="0 0 {w + 10:.2f} {h:.2f}">'
        f'<path d="M{path}Z" fill="none" stroke="#000" stroke-width="0.05"/>'
        f'<path d="M5 {h - 9:.2f}h20" stroke="#000" stroke-width="0.2"/>'
        f'<text x="5" y="{h - 5:.2f}" font-size="2.2" font-family="sans-serif">this line is 20 mm long</text></svg>\n',
        newline="\n",
    )
    dxf = ["0", "SECTION", "2", "ENTITIES", "0", "POLYLINE", "8", "film", "66", "1", "70", "1"]
    for x, y in q.exterior.coords[:-1]:
        dxf += ["0", "VERTEX", "8", "film", "10", f"{x:.4f}", "20", f"{y:.4f}"]
    (OUT / "film_template.dxf").write_text(
        "\n".join([*dxf, "0", "SEQEND", "0", "ENDSEC", "0", "EOF", ""]), newline="\n"
    )
    return [round(x1 - x0, 2), round(y1 - y0, 2)]


if __name__ == "__main__":
    t0 = time.time()
    OUT.mkdir(exist_ok=True)
    parts, env, geo = build()
    ap = geo["arm"]
    (OUT / "board.json").write_text(
        json.dumps(
            dict(
                shift=round(ap["shift"], 4),
                tab_u=round(ap["tab_u"], 3),
                hall_s=round(HALL_S, 4),
                s1=round(T1, 3),
                petal=dict(
                    xc=XC,
                    t=np.round(_t[::4], 4).tolist(),
                    u=np.round(_cu[::4], 4).tolist(),
                    s=np.round(_ct[::4], 4).tolist(),
                    turn=np.round(_psi[::4], 5).tolist(),
                    start=round(T_LINE, 3),
                ),
                tilt_deg=round(math.degrees(TAU), 3),
                turn=round(U_EDGE + EDGE_R * math.pi / 2 + 0.13, 2),
            )
        ),
        newline="\n",
    )
    print(
        "board.json written; petals: flat end",
        round(T1, 2),
        "turned",
        round(math.degrees(float(np.interp(T1, _t, _psi))), 1),
        "deg, moved out",
        round(float(np.interp(T1, _t, _cu)) - XC, 2),
    )
    print(f"built {time.time() - t0:.0f} s, U-bend radius {geo['r']:.2f}")
    r = checks(parts, env, geo)
    r["force"] = force()[1]
    # up to the rated load the shell must stay off its hard stop, or force passes the sensor by
    r["PASS"] = bool(r["PASS"] and r["force"]["move_mm"]["rated: 15 N + 9 N shear"] < STOP - 0.05)
    if BOARD_JSON.exists():
        r["film_size_mm"] = film_template()
    for n, q in parts.items():
        to_tm(q).export(OUT / f"{n}.stl")
    (OUT / "checks.json").write_text(json.dumps(r, indent=1), newline="\n")
    print(json.dumps(r, indent=1), f"{time.time() - t0:.0f} s")
    sys.exit(not r["PASS"])
