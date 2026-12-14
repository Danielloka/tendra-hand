"""Sensing tips on the owner's reference tip shapes (finger + thumb): a look-only preview.

The owner modelled the finger tip and the thumb tip in Fusion (2026-12-07, `../ref/owner_*_tip.stl`). This
script keeps each model's **joint part unchanged** (everything below the tip block: knuckle hub, pin stubs,
neck) and turns the **tip block into the sensing fingertip**: the owner's outer surface becomes the skin
surface, and inside it sit the PETG core, the TT5 flex PCB (2 x 2 pad chips + the tip chip on a folded
tab), the 5 magnets, the two silicone layers (Dragon Skin 20 shell, Dragon Skin 10 soft layer), the printed
nail and the screws. Stack numbers come from `../params.py` (the magnetics and PCB studies).

It works on meshes (trimesh + manifold3d + an SDF offset), so it runs in about a minute. It makes no moulds and
no STEP files: once the owner likes the look, the shape moves into the CadQuery build (`../fingertip.py`).

Run from the repo root:
  uv run --no-project --python 3.12 --with trimesh --with manifold3d --with libigl --with scikit-image \
      --with shapely --with numpy --with matplotlib python hardware/cad/fingertip/ref_tip/build_ref_tip.py
Outputs (git-ignored): ref_tip/out/<tip>/*.stl, sections_<tip>.png, report.json, ref_tip_viewer.html
"""

from __future__ import annotations

import base64
import json
import sys
from pathlib import Path

import igl
import manifold3d as m3
import numpy as np
import shapely
import trimesh
from shapely.geometry import Point, Polygon, box
from skimage.measure import marching_cubes

HERE = Path(__file__).resolve().parent
TIP = HERE.parent
OUT = HERE / "out"
sys.path.insert(0, str(TIP))
import params as P

# ---------------------------------------------------------------------------------------------------
# The two reference tips. Frame = the fingertip frame of ../README.md: origin on the joint axis (measured
# from the Ø3.96 pin bores), X = joint axis, -Y = pad, +Y = back (nail), +Z = toward the tip.
# ---------------------------------------------------------------------------------------------------
Z_KEEP = P.Z_KEEP  # below this: the owner's joint part, untouched
COLLAR_T = 1.5  # bare PETG band at the bottom of the tip block; the skin's lower edge sits on it
TIPS = {
    "finger": {
        "stl": TIP / "ref" / "owner_finger_tip.stl",
        "axis": (-88.531, 19.03, 141.0),  # world position of the joint axis centre
        "board_w": 10.8,  # 13 wide tip: 1 mm skin each side leaves 11 mm, so a 10.8 board (TT5 is 12)
        "nail_half_w": 5.0,
        "nail_z0": 12.0,
        "nail_screw_z": (13.8, 18.6),  # below the tip tab
        "tail_end_z": Z_KEEP
        + 0.4,  # tail runs down into the solid neck (wires on to the hollow +x pin)
        "joint_note": "DIP, driven by the linkage (no tendon)",
    },
    "thumb": {
        "stl": TIP / "ref" / "owner_thumb_tip.stl",
        "axis": (-143.781, 19.03, 145.15),
        "board_w": P.PAD_BOARD[0],  # 15 wide tip: the standard 12 mm TT5 board fits
        "nail_half_w": 6.0,
        "nail_z0": 12.5,
        "nail_screw_z": (14.3, 19.6),
        "tail_end_z": 8.2,  # short stub: the IP tendon runs through the hub centre: wire exit still open
        "joint_note": "IP, tendon-driven",
    },
}

SKIN_T = P.SHELL_T  # outer shell (and minimum side skin)
SKIN_OVER_CHIP = P.MAG_COVER + P.MAG_T + P.SOFT_GAP  # 5.5: surface -> chip top
CHIP_TOP = P.CHIP_TOP_ABOVE_FLOOR  # chip top above the board floor (1.45 flex)
STIFF = P.STIFFENER_T + P.STIFF_ADH_T  # 0.25: stiffener + adhesive under the flex
BOARD_T = P.BOARD_T  # 0.45 modelled board under the chips
CHIP = P.PAD_CHIP  # 3 x 3 x 1
PITCH = P.PAD_PITCH
GRID_Z = (
    P.PAD_GRID_Z + 1.0
)  # 14: the owner's block is cut away underneath (z 7.6 at |x| > 2.5), so the board starts at z 9
BOARD_LEN = P.PAD_BOARD[1]
TAB_LEN = P.TIP_CHIP_FROM_EDGE + CHIP[1] / 2 + 1.0  # 4.6 (TT5's tab is 6.0)
TILT = np.radians(P.TIP_TILT_DEG)
SDF_STEP = 0.12


# ----------------------------------------------------------------------------- mesh helpers
def to_mf(tm: trimesh.Trimesh) -> m3.Manifold:
    mesh = m3.Mesh(
        vert_properties=np.asarray(tm.vertices, np.float32),
        tri_verts=np.asarray(tm.faces, np.uint32),
    )
    mf = m3.Manifold(mesh)
    if mf.status() != m3.Error.NoError:
        raise RuntimeError(f"not a manifold: {mf.status()}")
    return mf


def to_tm(mf: m3.Manifold) -> trimesh.Trimesh:
    m = mf.to_mesh()
    return trimesh.Trimesh(
        np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=True
    )


def frame_matrix(origin, ex, ey, ez) -> np.ndarray:
    """3x4 transform taking local x/y/z to the given axes, placed at origin."""
    return np.column_stack([ex, ey, ez, origin]).astype(np.float64)


def local_box(size, origin, ex, ey, ez) -> m3.Manifold:
    """Box centred on origin with half sizes along ex/ey/ez = size/2."""
    return m3.Manifold.cube(tuple(size), center=True).transform(frame_matrix(origin, ex, ey, ez))


def local_cyl(r, h0, h1, origin, axis, seg=48) -> m3.Manifold:
    """Cylinder of radius r along `axis` from origin + h0*axis to origin + h1*axis."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    t = np.cross(a, [1, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1, 0])
    t /= np.linalg.norm(t)
    b = np.cross(a, t)
    c = m3.Manifold.cylinder(h1 - h0, r, r, seg).translate((0, 0, h0))
    return c.transform(frame_matrix(origin, t, b, a))


def extrude_yz(poly: Polygon, x0: float, x1: float) -> m3.Manifold:
    """A (y, z) polygon extruded along X."""
    poly = shapely.geometry.polygon.orient(poly, 1.0)
    cs = m3.CrossSection([np.asarray(poly.exterior.coords[:-1], np.float64)])
    # local (a, b, e) -> (x, y, z) = (e, a, b): a cyclic permutation, keeps orientation
    return m3.Manifold.extrude(cs, x1 - x0).transform(
        frame_matrix((x0, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0))
    )


def extrude_zx(poly: Polygon, y0: float, y1: float) -> m3.Manifold:
    """A (z, x) polygon extruded along Y."""
    poly = shapely.geometry.polygon.orient(poly, 1.0)
    cs = m3.CrossSection([np.asarray(poly.exterior.coords[:-1], np.float64)])
    # local (a, b, e) -> (z, x, y): x = b, y = e, z = a
    return m3.Manifold.extrude(cs, y1 - y0).transform(
        frame_matrix((0, y0, 0), (0, 0, 1), (1, 0, 0), (0, 1, 0))
    )


def big_box(x=(-30, 30), y=(-30, 30), z=(-30, 60)) -> m3.Manifold:
    return m3.Manifold.cube((x[1] - x[0], y[1] - y[0], z[1] - z[0])).translate((x[0], y[0], z[0]))


def sweep_strip(path: np.ndarray, width: float, thick: float) -> m3.Manifold:
    """A flat strip (width along X, thickness normal to the path in YZ) swept along a YZ path."""
    path = np.asarray(path, float)
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-4]
    path = path[keep]
    tang = np.gradient(path, axis=0)
    tang /= np.linalg.norm(tang, axis=1)[:, None]
    nrm = np.cross(tang, [1.0, 0, 0])  # in the YZ plane, normal to the path
    corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    verts = []
    for p, nv in zip(path, nrm):
        for cx, cn in corners:
            verts.append(p + np.array([cx * width / 2, 0, 0]) + nv * cn * thick / 2)
    verts = np.array(verts)
    faces = []
    n = len(path)
    for i in range(n - 1):
        a, b = 4 * i, 4 * (i + 1)
        for k in range(4):
            k2 = (k + 1) % 4
            faces += [[a + k, b + k, b + k2], [a + k, b + k2, a + k2]]
    faces += [[0, 2, 1], [0, 3, 2]]
    e = 4 * (n - 1)
    faces += [[e, e + 1, e + 2], [e, e + 2, e + 3]]
    tm = trimesh.Trimesh(verts, np.array(faces), process=False)
    trimesh.repair.fix_winding(tm)
    trimesh.repair.fix_inversion(tm)
    return to_mf(tm)


# ----------------------------------------------------------------------------- geometry
def load_ref(cfg) -> trimesh.Trimesh:
    m = trimesh.load(cfg["stl"])
    m = max(
        m.split(only_watertight=False), key=lambda b: abs(b.volume)
    )  # drop a stray zero-volume sliver
    m.apply_translation(-np.asarray(cfg["axis"]))
    m.merge_vertices()
    assert m.is_watertight, "reference is not watertight"
    return m


def offset_inside(ref: trimesh.Trimesh, d: float, z_min: float) -> m3.Manifold:
    """The solid that lies at least d inside the reference surface (above z_min), via an SDF level set."""
    lo = ref.bounds[0].copy()
    hi = ref.bounds[1].copy()
    lo[2] = z_min
    axes = [np.arange(lo[i] - 0.3, hi[i] + 0.3, SDF_STEP) for i in range(3)]
    g = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    V = ref.vertices.astype(np.float64)
    F = ref.faces.astype(np.int64)
    inside = igl.fast_winding_number(V, F, g) > 0.5
    s = np.sqrt(igl.point_mesh_squared_distance(g, V, F)[0]) * np.where(inside, -1.0, 1.0)
    vol = s.reshape(len(axes[0]), len(axes[1]), len(axes[2])) + d  # < 0 where deeper than d
    vol = np.pad(
        vol, 1, constant_values=1.0
    )  # close the level set at the grid's walls (and at z_min)
    v, f, _, _ = marching_cubes(vol, 0.0, spacing=(SDF_STEP,) * 3)
    v += np.array([a[0] for a in axes]) - SDF_STEP
    # the raw marching-cubes mesh is closed; trimesh's processing would drop slivers and open it
    mf = m3.Manifold(m3.Mesh(vert_properties=v.astype(np.float32), tri_verts=f.astype(np.uint32)))
    if mf.status() != m3.Error.NoError or mf.volume() <= 0:
        mf = m3.Manifold(
            m3.Mesh(vert_properties=v.astype(np.float32), tri_verts=f[:, ::-1].astype(np.uint32))
        )
    pieces = mf.decompose()
    return max(pieces, key=lambda p: p.volume())


def ray_depth(ref: trimesh.Trimesh, origins, direction) -> np.ndarray:
    """Distance from each origin along direction to the reference surface."""
    d = np.tile(np.asarray(direction, float), (len(origins), 1))
    loc, idx, _ = ref.ray.intersects_location(np.asarray(origins, float), d, multiple_hits=False)
    out = np.full(len(origins), np.nan)
    out[idx] = np.linalg.norm(loc - np.asarray(origins)[idx], axis=1)
    return out


def place_pad(ref: trimesh.Trimesh) -> dict:
    """Tilt and place the pad board so all 4 chips sit SKIN_OVER_CHIP under the (curved) pad surface."""
    theta = 0.0
    c = np.array([0.0, -2.0, GRID_Z])  # centre of the chip-top plane
    for _ in range(12):
        u = np.array([0, np.sin(theta), np.cos(theta)])  # along the board, toward the tip
        n = np.array([0, -np.cos(theta), np.sin(theta)])  # board normal, out through the pad
        pts = [
            c + x * np.array([1, 0, 0]) + uu * u for uu in (-PITCH / 2, PITCH / 2) for x in (-3, 3)
        ]
        d = ray_depth(ref, pts, n)
        prox, dist = d[:2].mean(), d[2:].mean()
        theta += (prox - dist) / PITCH
        c = c + n * (d.mean() - SKIN_OVER_CHIP)
        c[2] = GRID_Z  # keep the grid centre at the same height
    u = np.array([0, np.sin(theta), np.cos(theta)])
    n = np.array([0, -np.cos(theta), np.sin(theta)])
    return {"c": c, "u": u, "n": n, "theta": np.degrees(theta), "depths": d}


def place_tip(ref: trimesh.Trimesh) -> dict:
    """Tip taxel where the outer surface faces 30 deg from +Z toward the pad (as in the CadQuery design)."""
    t = np.array([0, -np.sin(TILT), np.cos(TILT)])
    cen = ref.triangles_center
    fn = ref.face_normals
    sel = (np.abs(cen[:, 0]) < 0.6) & (cen[:, 2] > 15)
    dots = fn[sel] @ t
    best = dots > dots.max() - 2e-3
    p = cen[sel][best].mean(0)
    p[0] = 0.0
    # chip top straight below that surface point
    top = p - t * SKIN_OVER_CHIP
    depth = ray_depth(ref, [top], t)[0]
    top = top + t * (depth - SKIN_OVER_CHIP)
    ut = np.array(
        [0, np.cos(TILT), np.sin(TILT)]
    )  # along the tab, away from the fold (toward the back)
    return {"top": top, "n": t, "u": ut, "surface": top + t * SKIN_OVER_CHIP}


def half(p0, nrm) -> Polygon:
    """Big YZ polygon on the side of the line through p0 where (p - p0) . nrm <= 0."""
    nrm2 = np.array([nrm[1], nrm[2]]) / np.hypot(nrm[1], nrm[2])
    tan2 = np.array([-nrm2[1], nrm2[0]])
    o = np.array([p0[1], p0[2]])
    return Polygon(
        [o + tan2 * 100, o + tan2 * 100 - nrm2 * 100, o - tan2 * 100 - nrm2 * 100, o - tan2 * 100]
    )


def largest(geom) -> Polygon:
    return max(getattr(geom, "geoms", [geom]), key=lambda g: g.area)


def _arc_end(p, phi, theta, r):
    """2D (y, z) arc from p at heading phi turning by theta (rad, + = counter-clockwise): centre, end."""
    if theta >= 0:
        c = p + r * np.array([-np.sin(phi), np.cos(phi)])
        return c, c + r * np.array([np.sin(phi + theta), -np.cos(phi + theta)])
    c = p + r * np.array([np.sin(phi), -np.cos(phi)])
    return c, c + r * np.array([-np.sin(phi + theta), np.cos(phi + theta)])


def fold_geometry(pad, tip) -> dict:
    """Largest inner bend radius (2.0 down to 1.2 mm) for which the neck closes; see _fold()."""
    for r_in in np.arange(P.FLEX_BEND_R, 1.15, -0.05):
        try:
            g = _fold(pad, tip, float(r_in))
        except AssertionError:
            continue
        g["r_inner"] = round(float(r_in), 2)
        g["json"]["r_inner"] = g["r_inner"]
        return g
    raise RuntimeError("the flex neck does not fit even at a 1.2 mm bend radius")


def _fold(pad, tip, r_in) -> dict:
    """Flex neck from the pad board's distal edge (A) to the tip tab's fold edge (B), in the YZ plane.

    Both ends are clamped flat (the flex is laminated to the stiffeners), so the neck leaves A along the pad
    board and arrives at B along the tab, bending nowhere tighter than FLEX_BEND_R. On the owner's shapes the
    tip chip sits almost level with the pad board's plane, so one arc does not fit between A and B: the neck
    is then an S (straight, a small outward arc, the main arc round the core corner). The core corner under
    the main arc is a cylinder that carries the flex (the raised band at stiffener height).
    """
    flex_t = BOARD_T - STIFF
    mid = STIFF + flex_t / 2
    rr = r_in + flex_t / 2  # flex mid-line radius
    u2 = np.array(pad["u"][1:])
    t2 = np.array(tip["u"][1:])
    fl1 = pad["c"] - pad["n"] * CHIP_TOP
    fl2 = tip["top"] - tip["n"] * CHIP_TOP
    a = (fl1 + pad["u"] * (BOARD_LEN / 2) + pad["n"] * mid)[1:]
    b = (fl2 - tip["u"] * P.TIP_CHIP_FROM_EDGE + tip["n"] * mid)[1:]
    phi0 = np.arctan2(u2[1], u2[0])
    beta = np.arctan2(t2[1], t2[0]) - phi0  # total turn (negative: toward the back)
    # single arc if it fits: tangent length on both lines
    m = np.array([u2, -t2]).T
    la, lb = np.linalg.solve(m, b - a)  # a + la*u = b - lb*t  (lb >= 0: x before b)
    tl = rr * np.tan(abs(beta) / 2)
    if la >= tl and lb >= tl:
        l0, alpha, l1 = la - tl, 0.0, lb - tl
    else:  # S: straight l0, arc1 (+alpha, outward), arc2 (beta - alpha) ending exactly at b
        from scipy.optimize import least_squares

        sg = -np.sign(beta)

        def end(x):
            l0_, al = x
            p0 = a + l0_ * u2
            _, p1 = _arc_end(p0, phi0, sg * al, rr)
            _, p2 = _arc_end(p1, phi0 + sg * al, beta - sg * al, rr)
            return p2 - b

        best = None
        for x0 in ([0.2, 0.3], [0.5, 0.5], [1.0, 0.7], [0.05, 0.9]):
            sol = least_squares(end, x0, bounds=([0, 0], [10, 1.4]))
            if best is None or sol.cost < best.cost:
                best = sol
        sol = best
        l0, alpha = sol.x
        l1 = 0.0
        assert np.abs(end(sol.x)).max() < 1e-6, "S-fold did not close"
    sg = -np.sign(beta)
    p0 = a + l0 * u2
    c1, p1 = _arc_end(p0, phi0, sg * alpha, rr)
    c2, p2 = _arc_end(p1, phi0 + sg * alpha, beta - sg * alpha, rr)
    # dense path for meshes
    pts = [a, p0]
    for c, ps, th in ((c1, p0, sg * alpha), (c2, p1, beta - sg * alpha)):
        a0 = np.arctan2(*(ps - c)[::-1])
        for k in np.linspace(0, 1, 24)[1:]:
            pts.append(c + rr * np.array([np.cos(a0 + th * k), np.sin(a0 + th * k)]))
    pts.append(b)
    path = np.array(pts)
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-5]
    path = path[keep]
    # core profile: behind both floors, minus the main arc's sector beyond the flex, plus the band cylinder
    big = box(-30, -30, 30, 60)
    base = big.intersection(half(fl1, pad["n"])).intersection(half(fl2, tip["n"]))
    d1, d2 = (p1 - c2), (p2 - c2)
    a1, a2 = np.arctan2(d1[1], d1[0]), np.arctan2(d2[1], d2[0])
    da = (a2 - a1 + np.pi) % (2 * np.pi) - np.pi
    sector = Polygon(
        [tuple(c2)]
        + [
            tuple(c2 + 30 * np.array([np.cos(a1 + da * k), np.sin(a1 + da * k)]))
            for k in np.linspace(0, 1, 40)
        ]
    )
    disk = Point(*c2).buffer(rr - flex_t / 2, quad_segs=64)
    prof = base.difference(sector).union(disk.intersection(sector))
    prof = largest(prof.buffer(0.001).buffer(-0.001))
    lift = max(
        0.0, float(np.max((path - a) @ (-pad["n"][1:]) * -1))
    )  # how far the neck rises off the pad line

    def p3(q):
        return [0.0, float(q[0]), float(q[1])]

    return {
        "prof": prof,
        "path": path,
        "length": float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))),
        "kind": "single arc" if alpha == 0 else "S",
        "lift": lift,
        "json": {
            "r_mid": rr,
            "a": p3(a),
            "p0": p3(p0),
            "b": p3(b),
            "l0": float(l0),
            "l1": float(l1),
            "arcs": [
                {
                    "c": p3(c1),
                    "start": p3(p0),
                    "end": p3(p1),
                    "turn_deg": float(np.degrees(sg * alpha)),
                },
                {
                    "c": p3(c2),
                    "start": p3(p1),
                    "end": p3(p2),
                    "turn_deg": float(np.degrees(beta - sg * alpha)),
                },
            ],
        },
    }


def build(name: str, cfg: dict) -> dict:
    ref = load_ref(cfg)
    zb = ref.bounds
    ref_mf = to_mf(ref)
    joint = ref_mf ^ big_box(z=(-30, Z_KEEP))
    collar = ref_mf ^ big_box(z=(Z_KEEP, Z_KEEP + COLLAR_T))
    skin_zone = ref_mf ^ big_box(z=(Z_KEEP + COLLAR_T, 60))
    inner1 = offset_inside(ref, SKIN_T, Z_KEEP - 1.0)  # 1 mm inside the outer surface

    pad = place_pad(ref)
    tip = place_tip(ref)
    ex = np.array([1.0, 0, 0])
    c, u, n = pad["c"], pad["u"], pad["n"]
    floor_c = c - n * CHIP_TOP  # board floor centre

    # --- core (PETG): 1 mm inside the skin, behind both boards, plus the collar; union with the joint part
    fold = fold_geometry(pad, tip)
    prof = fold["prof"]
    region = extrude_yz(prof, -20, 20)
    core = (inner1 ^ region) + collar
    # tail slot down the core's pad face
    tail_len = (floor_c[2] - BOARD_LEN / 2 * u[2]) - cfg["tail_end_z"]
    tail_mid = floor_c - u * (BOARD_LEN / 2 + tail_len / 2)
    slot = local_box((P.TAIL_W + 0.2, tail_len + 0.4, 0.8), tail_mid - n * 0.4 + n * 0.0, ex, u, n)
    core = core - slot

    # --- nail (PETG, printed): a U-shaped plate on the flat back, 1.2 thick
    w = cfg["nail_half_w"]
    z0 = cfg["nail_z0"]
    y_back = float(zb[1, 1])
    u_shape = box(z0 + w * 0.7, -w, 60, w).union(
        Polygon(
            [(z0 + w * 0.7 - w * 0.7 * np.sin(a), w * np.cos(a)) for a in np.linspace(0, np.pi, 40)]
        ).buffer(0)
    )
    nail_slab = extrude_zx(u_shape, y_back - P.NAIL_T, y_back + 1)
    nail = nail_slab ^ ref_mf
    core = core - nail_slab
    screws = []
    for zs in cfg["nail_screw_z"]:
        head = local_cyl(P.NAIL_SCREW["head_d"] / 2, -0.35, 0.0, (0, y_back, zs), (0, 1, 0))
        shank = local_cyl(
            P.NAIL_SCREW["d"] / 2, -P.NAIL_SCREW["length"], -0.3, (0, y_back, zs), (0, 1, 0)
        )
        nail = nail - head - local_cyl(P.NAIL_SCREW["clear"] / 2, -3, 0, (0, y_back, zs), (0, 1, 0))
        core = core - local_cyl(P.NAIL_SCREW["pilot"] / 2, -6, 0, (0, y_back, zs), (0, 1, 0))
        screws.append(head + shank)
    nail_screws = m3.Manifold.batch_boolean(screws, m3.OpType.Add)

    # --- pad board: stiffener + flex, 4 chips, caps, brass screw
    bw = cfg["board_w"]
    stiff = local_box((bw, BOARD_LEN, STIFF), floor_c + n * STIFF / 2, ex, u, n)
    flex_t = BOARD_T - STIFF
    flex_pad = local_box((bw, BOARD_LEN, flex_t), floor_c + n * (STIFF + flex_t / 2), ex, u, n)
    chip_c = {
        "pad_dist_r": (3.0, PITCH / 2),
        "pad_dist_l": (-3.0, PITCH / 2),
        "pad_prox_r": (3.0, -PITCH / 2),
        "pad_prox_l": (-3.0, -PITCH / 2),
    }
    chips, caps, magnets, taxels, cap_layout = [], [], [], {}, []
    for key, (x, uu) in chip_c.items():
        top = c + ex * x + u * uu
        chips.append(local_box((CHIP[0], CHIP[1], CHIP[2]), top - n * CHIP[2] / 2, ex, u, n))
        mag_c = top + n * (P.SOFT_GAP + P.MAG_T / 2)
        magnets.append(local_cyl(P.MAG_D / 2, -P.MAG_T / 2, P.MAG_T / 2, mag_c, n, 32))
        taxels[key] = {"chip_top": top.round(2).tolist(), "magnet": mag_c.round(2).tolist()}
    for tax, dx, du, ax in P.CAPS.values():
        if tax is None:
            cx, cu = dx, du - P.PAD_GRID_Z
        elif tax == "tip":
            continue
        else:
            cx, cu = chip_c[tax][0] + dx, chip_c[tax][1] + du
        size = (1.0, 0.5, 0.5) if ax == "x" else (0.5, 1.0, 0.5)
        cc = c - n * (CHIP[2] - 0.25) + ex * cx + u * cu
        caps.append(local_box(size, cc, ex, u, n))
        cap_layout.append({"c": cc.tolist(), "size": size, "u": u.tolist(), "n": n.tolist()})
    bs = P.BOARD_SCREW
    brass = local_cyl(bs["head_d"] / 2, 0, bs["head_h"], c - n * CHIP[2], n, 32) + local_cyl(
        bs["d"] / 2, -bs["length"], 0, c - n * CHIP[2], n, 24
    )
    core = core - local_cyl(bs["pilot"] / 2, -4, 0, floor_c, n, 24)

    # --- tip tab: board, chip, cap, magnet
    tt, tn, tu = tip["top"], tip["n"], tip["u"]
    tfloor = tt - tn * CHIP_TOP
    tab_c = tfloor + tu * (TAB_LEN / 2 - P.TIP_CHIP_FROM_EDGE)
    stiff_t = local_box((P.TIP_BOARD[0], TAB_LEN, STIFF), tab_c + tn * STIFF / 2, ex, tu, tn)
    flex_tip = local_box(
        (P.TIP_BOARD[0], TAB_LEN, flex_t), tab_c + tn * (STIFF + flex_t / 2), ex, tu, tn
    )
    chips.append(local_box(CHIP, tt - tn * CHIP[2] / 2, ex, tu, tn))
    # C5 beside the chip (not past it as on TT5), so the tab ends 1 mm past the chip and stays off the nail
    c5 = tt - tn * (CHIP[2] - 0.25) + ex * 2.3
    caps.append(local_box((0.5, 1.0, 0.5), c5, ex, tu, tn))
    cap_layout.append(
        {"c": c5.tolist(), "size": (0.5, 1.0, 0.5), "u": tu.tolist(), "n": tn.tolist()}
    )
    tip_mag = tt + tn * (P.SOFT_GAP + P.MAG_T / 2)
    magnets.append(local_cyl(P.MAG_D / 2, -P.MAG_T / 2, P.MAG_T / 2, tip_mag, tn, 32))
    taxels["tip"] = {"chip_top": tt.round(2).tolist(), "magnet": tip_mag.round(2).tolist()}

    # --- flex neck round the fold (follows the core corner + band) and the tail down to the solder pads
    pts = fold["path"]
    path3 = np.column_stack([np.zeros(len(pts)), pts[:, 0], pts[:, 1]])
    neck = sweep_strip(path3, P.FLEX_W, flex_t)
    tail_top = floor_c - u * (BOARD_LEN / 2) + n * (STIFF + flex_t / 2) * 0
    tail = local_box(
        (P.TAIL_W, tail_len, P.TAIL_T),
        tail_top - u * tail_len / 2 + n * P.TAIL_T / 2 - n * 0.4,
        ex,
        u,
        n,
    )
    neck_len = fold["length"]

    flex = m3.Manifold.batch_boolean([flex_pad, flex_tip, neck, tail], m3.OpType.Add)
    stiffeners = stiff + stiff_t
    chips_m = m3.Manifold.batch_boolean(chips, m3.OpType.Add)
    caps_m = m3.Manifold.batch_boolean(caps, m3.OpType.Add)
    magnets_m = m3.Manifold.batch_boolean(magnets, m3.OpType.Add)
    core = core - flex - stiffeners - chips_m - caps_m - brass
    board_hole = local_cyl(bs["board_hole"] / 2, -2, 0.1, c - n * CHIP[2], n, 24)
    flex = flex - board_hole
    stiffeners = stiffeners - board_hole

    printed = core + joint  # one print: the owner's joint part + the new core
    hard = m3.Manifold.batch_boolean(
        [printed, nail, nail_screws, flex, stiffeners, chips_m, caps_m, brass, magnets_m],
        m3.OpType.Add,
    )
    skin = skin_zone - hard
    shell = skin - inner1
    soft = skin ^ inner1

    parts = {
        "core": printed,
        "nail": nail,
        "nail_screws": nail_screws,
        "board_screw": brass,
        "stiffeners": stiffeners,
        "flex": flex,
        "chips": chips_m,
        "caps": caps_m,
        "magnets": magnets_m,
        "skin_shell": shell,
        "skin_soft": soft,
    }

    # --- checks
    def vol(m):
        return float(m.volume())

    rep = {
        "joint_note": cfg["joint_note"],
        "outer_mm": {
            "width": round(float(zb[1, 0] - zb[0, 0]), 2),
            "thickness": round(float(zb[1, 1] - zb[0, 1]), 2),
            "tip_from_axis": round(float(zb[1, 2]), 2),
        },
        "pad_board": {"width": bw, "length": BOARD_LEN, "tilt_deg": round(pad["theta"], 1)},
        "skin_over_pad_chips": np.round(pad["depths"], 2).tolist(),
        "tip_surface_point": tip["surface"].round(2).tolist(),
        "taxels": taxels,
        "neck_length": round(neck_len, 2),
        "neck_shape": fold["kind"],
        "neck_bend_r_inner": fold["r_inner"],
        "neck_lift": round(fold["lift"], 2),
        "volumes_mm3": {k: round(vol(v), 1) for k, v in parts.items()},
        "joint_unchanged": bool(abs(vol(joint) - vol(printed ^ big_box(z=(-30, Z_KEEP)))) < 1e-3),
        "overlap_mm3": {},
    }
    names = list(parts)
    for i, p in enumerate(names):
        for q in names[i + 1 :]:
            if {p, q} in ({"core", "nail_screws"}, {"core", "board_screw"}):
                continue  # screws cut their own thread into the PETG pilots
            ov = vol(parts[p] ^ parts[q])
            if ov > 1e-3:
                rep["overlap_mm3"][f"{p}/{q}"] = round(ov, 3)
    # hard parts that leave the outer surface or eat into the 1 mm shell zone
    outer_band = ref_mf - inner1
    rep["in_shell_zone_mm3"] = {
        k: round(vol(parts[k] ^ outer_band ^ big_box(z=(Z_KEEP + COLLAR_T, 60))), 3)
        for k in ("flex", "stiffeners", "chips", "caps", "magnets", "board_screw")
    }
    rep["in_shell_zone_where"] = {
        k: np.round(
            (parts[k] ^ outer_band ^ big_box(z=(Z_KEEP + COLLAR_T, 60))).bounding_box(), 2
        ).tolist()
        for k, v in rep["in_shell_zone_mm3"].items()
        if v > 0.01
    }
    rep["outside_ref_mm3"] = {k: round(vol(parts[k] - ref_mf), 3) for k in parts}
    # the soft layer: minimum silicone over each magnet
    rep["mag_depth_from_surface"] = [
        round(float(ray_depth(ref, [np.array(t["magnet"])], d)[0] - P.MAG_T / 2), 2)
        for t, d in [(taxels[k], n) for k in chip_c] + [(taxels["tip"], tn)]
    ]

    def v3(a):
        return [round(float(x), 5) for x in a]

    layout = {
        "axis_world": list(cfg["axis"]),
        "board_w": bw,
        "nail_half_w": cfg["nail_half_w"],
        "nail_z0": cfg["nail_z0"],
        "nail_screw_z": list(cfg["nail_screw_z"]),
        "y_back": round(y_back, 4),
        "tail_len": round(float(tail_len), 4),
        "pad": {"c": v3(c), "u": v3(u), "n": v3(n)},
        "tip": {"top": v3(tt), "n": v3(tn), "u": v3(tu)},
        "chips": [
            {"top": v3(c + ex * x + u * uu), "u": v3(u), "n": v3(n)} for x, uu in chip_c.values()
        ]
        + [{"top": v3(tt), "u": v3(tu), "n": v3(tn)}],
        "caps": cap_layout,
        "fold": fold["json"],
    }
    return {
        "parts": {k: to_tm(v) for k, v in parts.items()},
        "report": rep,
        "layout": layout,
        "ref": ref,
        "pad": pad,
        "tip": tip,
    }


# ----------------------------------------------------------------------------- outputs
COLORS = {
    "core": ("#c9ced6", 1.0),
    "nail": ("#f3efe8", 1.0),
    "nail_screws": ("#9aa0a8", 1.0),
    "board_screw": ("#c9a24a", 1.0),
    "stiffeners": ("#5f7f55", 1.0),
    "flex": ("#c8801f", 1.0),
    "chips": ("#1d1f22", 1.0),
    "caps": ("#b58b5a", 1.0),
    "magnets": ("#d5d9de", 1.0),
    "skin_shell": ("#e9c9b5", 0.55),
    "skin_soft": ("#f4ddcf", 0.35),
}
LABELS = {
    "core": "Core + your joint (PETG, one print)",
    "nail": "Nail (PETG)",
    "nail_screws": "Nail screws (2 × M2, A2/brass)",
    "board_screw": "Board screw (M1.6 brass)",
    "stiffeners": "FR4 stiffeners",
    "flex": "Flex PCB (pad, neck, tip tab, tail)",
    "chips": "MLX90393 chips (5)",
    "caps": "Capacitors",
    "magnets": "N52 magnets Ø2 × 1 (5)",
    "skin_shell": "Skin: outer shell (Dragon Skin 20)",
    "skin_soft": "Skin: soft layer (Dragon Skin 10)",
}


def section_png(res: dict, path: Path, name: str) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cuts = [
        ("x = 0 (centre)", [1, 0, 0], [0, 0, 0], (1, 2)),
        ("x = 3 (chip column)", [1, 0, 0], [3, 0, 0], (1, 2)),
        ("z = 13 (pad grid)", [0, 0, 1], [0, 0, 13], (0, 1)),
    ]
    fig, axs = plt.subplots(1, 3, figsize=(16, 7))
    for ax, (title, nrm, org, (i, j)) in zip(axs, cuts):
        order = [
            "skin_soft",
            "skin_shell",
            "core",
            "nail",
            "stiffeners",
            "flex",
            "chips",
            "caps",
            "magnets",
            "board_screw",
            "nail_screws",
        ]
        for k in order:
            s = res["parts"][k].section(nrm, org)
            if s is None:
                continue
            for poly in s.discrete:
                ax.fill(
                    poly[:, i],
                    poly[:, j],
                    color=COLORS[k][0],
                    alpha=0.95 if COLORS[k][1] > 0.9 else 0.8,
                    lw=0.3,
                    ec="#333",
                )
        s = res["ref"].section(nrm, org)
        if s is not None:
            for poly in s.discrete:
                ax.plot(poly[:, i], poly[:, j], "k--", lw=0.6)
        ax.set_aspect("equal")
        ax.set_title(f"{name}: {title}")
        ax.set_xlabel("xyz"[i] + " (mm)")
        ax.set_ylabel("xyz"[j] + " (mm)")
        ax.grid(alpha=0.2)
    plt.tight_layout()
    plt.savefig(path, dpi=110)
    plt.close(fig)


def pack(tm: trimesh.Trimesh) -> dict:
    v = np.asarray(tm.vertices, np.float32)
    f = np.asarray(tm.faces, np.uint32)
    return {
        "v": base64.b64encode(v.tobytes()).decode(),
        "f": base64.b64encode(f.tobytes()).decode(),
    }


def main() -> None:
    OUT.mkdir(exist_ok=True)
    data, reports, layouts = {}, {}, {}
    for name, cfg in TIPS.items():
        print(f"building {name} ...", flush=True)
        res = build(name, cfg)
        d = OUT / name
        d.mkdir(exist_ok=True)
        for k, tm in res["parts"].items():
            tm.export(d / f"{k}.stl")
        section_png(res, OUT / f"sections_{name}.png", name)
        reports[name] = res["report"]
        layouts[name] = res["layout"]
        data[name] = {
            "parts": [
                dict(key=k, label=LABELS[k], color=COLORS[k][0], opacity=COLORS[k][1], **pack(tm))
                for k, tm in res["parts"].items()
            ],
            "report": res["report"],
        }
        print(json.dumps(res["report"], indent=1))
    (OUT / "report.json").write_text(json.dumps(reports, indent=1))
    consts = {
        "Z_KEEP": Z_KEEP,
        "COLLAR_T": COLLAR_T,
        "SKIN_T": SKIN_T,
        "CHIP_TOP": CHIP_TOP,
        "STIFF": STIFF,
        "BOARD_T": BOARD_T,
        "CHIP": list(CHIP),
        "BOARD_LEN": BOARD_LEN,
        "TAB_LEN": TAB_LEN,
        "TIP_CHIP_FROM_EDGE": P.TIP_CHIP_FROM_EDGE,
        "TIP_BOARD_W": P.TIP_BOARD[0],
        "FLEX_W": P.FLEX_W,
        "BAND_W": P.NECK_BAND[0],
        "CORNER_R": P.FLEX_BEND_R - 0.25,
        "MAG_D": P.MAG_D,
        "MAG_T": P.MAG_T,
        "SOFT_GAP": P.SOFT_GAP,
        "TAIL_W": P.TAIL_W,
        "TAIL_T": P.TAIL_T,
        "NAIL_T": P.NAIL_T,
        "NAIL_SCREW": P.NAIL_SCREW,
        "BOARD_SCREW": P.BOARD_SCREW,
    }
    (HERE / "fusion_layout.json").write_text(
        json.dumps({"consts": consts, "tips": layouts}, indent=1)
    )
    html = (HERE / "viewer_template.html").read_text(encoding="utf-8")
    (OUT / "ref_tip_viewer.html").write_text(
        html.replace("/*DATA*/null", json.dumps(data)), encoding="utf-8"
    )
    print("wrote", OUT / "ref_tip_viewer.html")


if __name__ == "__main__":
    main()
