"""Geometry for the 3D viewer: the real STLs, plus the flex folded from layout.json and the bought parts -> data.js. ~20 s.

uv run --no-project --with numpy --with trimesh --with shapely --with scipy --with networkx --with mapbox-earcut python hardware/cad/fingertip_v3/viewer/make_viewer.py

Then open index.html (needs internet for three.js). Frame and units as in params.py: -Y pad, +Z tip, mm.
"""

import base64
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import MultiPoint, Polygon, box

HERE = Path(__file__).resolve().parent
CAD = HERE.parent
_s = importlib.util.spec_from_file_location("full_params", CAD / "full_params.py")
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)
_s = importlib.util.spec_from_file_location("wrench", CAD / "wrench.py")
W = importlib.util.module_from_spec(_s)
_s.loader.exec_module(W)
D = json.loads((CAD.parents[1] / "electronics/fingertip_v3_flex/layout.json").read_text())
STL = {k: trimesh.load(CAD / "out_full" / f"{k}.stl") for k in ("sleeve", "shell_pad", "shell_nail", "bone", "cap")}
TAB_U, HALL_S = D["tab"][0], D["hall_s"]
TAB_H = P.TAB_FLEX["half"]
FOLD = 7.6  # the U-bend starts here (z), layout.py
Y_IN = P.BOARD_FLOOR + P.BOARD[1] - P.FLEX  # under the Hall section's flex (stiffener + glue below it)
Y_TAB = P.TAB_TOP - P.FLEX
Q = 1000  # stored as 1/1000 mm


def arm_path():
    """Round the shell's +x side, from the edge of the sheet to the edge of the tab."""
    a, b = np.array([5.0, P.PAD_Y]), np.array([TAB_H, Y_TAB])
    pts = [a, b, a * [-1, 1], b * [-1, 1]]
    for k in ("shell_pad", "shell_nail"):
        pts += [v[:2] for q in STL[k].section(plane_normal=[0, 0, 1], plane_origin=[0, 0, 11.0]).discrete for v in q if v[1] < P.NAIL_Y]
    h = np.array(MultiPoint(pts).convex_hull.exterior.coords)[:-1]
    h = h[(h[:, 0] > 0)]
    h = h[np.argsort(np.arctan2(h[:, 1] + 1.5, h[:, 0]))]
    i, j = (int(np.argmin(np.linalg.norm(h - q, axis=1))) for q in (a, b))
    h = h[i : j + 1]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(h, axis=0), axis=1))]
    t = np.linspace(0, 1, 120)
    p = np.c_[np.interp(t * s[-1], s, h[:, 0]), np.interp(t * s[-1], s, h[:, 1])]
    k = np.hanning(9) / np.hanning(9).sum()  # round the corners a little
    q = np.c_[[np.convolve(np.pad(c, 4, mode="edge"), k, "valid") for c in p.T]].T
    print(f"arm: {s[-1]:.2f} mm round the shell, {TAB_U - 5:.2f} mm of flex")
    return t, q


ARM_T, ARM = arm_path()
S_CONN, S_TAB = D["conn"]["s"][1], P.TONGUE["z"]
Z_CONN = P.CONN_SEAT["z"][1] - 0.3  # the seat is nearer than the tail is long, so it bows
Y_CONN = P.TAIL_GROOVE[1] - P.CONN_SEAT["deep"] + 0.05


def _tail(a, t):
    e = t * t * (3 - 2 * t)
    return np.c_[Z_CONN + (S_TAB - Z_CONN) * t, Y_CONN + (Y_TAB - Y_CONN) * e + a * np.sin(math.pi * t) ** 2]


TT = np.linspace(0, 1, 400)
lo, hi = 0.0, 8.0
for _ in range(40):
    m = (lo + hi) / 2
    lo, hi = (m, hi) if np.linalg.norm(np.diff(_tail(m, TT), axis=0), axis=1).sum() < S_TAB - S_CONN else (lo, m)
TAIL = _tail(lo, TT)
TAIL_S = S_CONN + np.r_[0, np.cumsum(np.linalg.norm(np.diff(TAIL, axis=0), axis=1))]


def point(u, s):
    """Flat board -> folded: a point on the board's inner face."""
    if u >= TAB_U or (u > 12 and s < 7.85):
        x = TAB_H - (u - TAB_U)
        if s >= S_TAB:
            return np.array([x, Y_TAB, s])
        if s <= S_CONN:
            return np.array([x, Y_CONN, Z_CONN + s - S_CONN])
        return np.array([x, np.interp(s, TAIL_S, TAIL[:, 1]), np.interp(s, TAIL_S, TAIL[:, 0])])
    if u > 5:
        t = (u - 5) / (TAB_U - 5)
        return np.array([np.interp(t, ARM_T, ARM[:, 0]), np.interp(t, ARM_T, ARM[:, 1]), s])
    if s >= FOLD:
        z, y, _ = P.pad_curve(s)
        return np.array([u, y, z])
    r = (Y_IN - P.PAD_Y) / 2
    f = (FOLD - s) / (FOLD - (HALL_S - FOLD)) * math.pi
    return np.array([u, Y_IN, HALL_S - s]) if f >= math.pi else np.array([u, P.PAD_Y + r - r * math.cos(f), FOLD - r * math.sin(f)])


def frame(u, s, e=0.03):
    a, b = point(u + e, s) - point(u - e, s), point(u, s + e) - point(u, s - e)
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    n = np.cross(a, b)
    return a, b, n / np.linalg.norm(n)


def sheet(poly, d, step=0.35):
    """A flat outline, cut in small cells and folded; d = height over the inner face. Returns verts, normals, faces, uv."""
    key, V, N, UV, F = {}, [], [], [], []

    def add(p):
        k = (round(p[0], 4), round(p[1], 4))
        if k not in key:
            key[k] = len(V)
            n = frame(*k)[2]
            V.append(point(*k) + d * n)
            N.append(n)
            UV.append(k)
        return key[k]

    x0, y0, x1, y1 = poly.bounds
    for i in range(math.floor(x0 / step), math.ceil(x1 / step)):
        for j in range(math.floor(y0 / step), math.ceil(y1 / step)):
            c = poly.intersection(box(i * step, j * step, (i + 1) * step, (j + 1) * step))
            for g in getattr(c, "geoms", [c]):
                if g.geom_type != "Polygon" or g.area < 1e-5:
                    continue
                v, f = trimesh.creation.triangulate_polygon(g, engine="earcut")
                ids = [add(q) for q in v]
                for t in f:
                    a, b, c3 = v[t]
                    ccw = (b[0] - a[0]) * (c3[1] - a[1]) - (b[1] - a[1]) * (c3[0] - a[0]) > 0
                    F.append([ids[q] for q in (t if ccw else t[::-1])])
    return np.array(V), np.array(N), np.array(F), np.array(UV)


def on_flex(u, s, size, rot=0, d=0.0):
    """Box standing on the flex's outward face."""
    a, b, n = frame(u, s)
    m = np.eye(4)
    c, q = math.cos(math.radians(rot)), math.sin(math.radians(rot))
    m[:3, :3] = np.c_[a * c + b * q, b * c - a * q, n]
    m[:3, 3] = point(u, s) + n * (P.FLEX + d + size[2] / 2)
    return trimesh.creation.box(size, m)


def bx(x0, x1, y0, y1, z0, z1):
    return trimesh.creation.box(bounds=[(x0, y0, z0), (x1, y1, z1)])


def rod(d, y0, y1, x, z, r1=None):
    prof = [(0, 0), (d / 2, 0), (r1 or d / 2, y1 - y0), (0, y1 - y0)]
    m = trimesh.creation.revolve(prof, sections=40)
    m.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
    m.apply_translation([x, y0, z])
    return m


def silicone(c, size, n):
    (x, y, z), (a, b), t = c, size, P.PAD_T
    e = {"x": (t, a, b), "y": (a, t, b), "z": (a, b, t)}[n]
    return bx(x - e[0] / 2, x + e[0] / 2, y - e[1] / 2, y + e[1] / 2, z - e[2] / 2, z + e[2] / 2)


def shaded(m, crease=35):
    """Corner normals: smooth on round faces, sharp at edges. Then equal corners are merged."""
    m = trimesh.Trimesh(m.vertices, m.faces, process=False)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces())
    fn, ang, vf, lim = m.face_normals, m.face_angles, m.vertex_faces, math.cos(math.radians(crease))
    nrm = np.zeros((len(m.faces), 3, 3))
    for i, f in enumerate(m.faces):
        for k, v in enumerate(f):
            q = vf[v]
            q = q[q >= 0]
            q = q[fn[q] @ fn[i] > lim]
            w = (ang[q] * (m.faces[q] == v)).sum(1)
            n = (fn[q] * w[:, None]).sum(0)
            nrm[i, k] = n / (np.linalg.norm(n) + 1e-12)
    c = np.c_[np.round(m.vertices[m.faces].reshape(-1, 3) * Q), np.round(nrm.reshape(-1, 3) * 127)].astype(int)
    u, inv = np.unique(c, axis=0, return_inverse=True)
    return u[:, :3], u[:, 3:], inv.reshape(-1, 3)


def pack(v, n, f, uv=None):
    b = lambda a, t: base64.b64encode(np.ascontiguousarray(a, t).tobytes()).decode()  # noqa: E731
    assert len(v) < 65536 and abs(v).max() < 32767
    return dict(v=b(v, "<i2"), n=b(n, "i1"), f=b(f, "<u2")) | ({"uv": b(np.round(uv * Q), "<i2")} if uv is not None else {})


SIZE = dict(TSOP6=(2.9, 1.6, 1.05), C0402=(1.0, 0.5, 0.5), R0402=(1.0, 0.5, 0.35), QFN28=(4, 4, 0.55), RA4=(2.0, 1.0, 0.45), LGA14=(3.0, 2.5, 0.86))
groups = {k: [] for k in ("hall", "imu", "mcu", "small", "plug")}
for p in D["parts"]:
    if p["fp"] in SIZE:
        k = {"TSOP6": "hall", "QFN28": "mcu", "LGA14": "imu"}.get(p["fp"], "small")
        groups[k].append(on_flex(*p["at"], SIZE[p["fp"]], p["rot"], 0.02))
cu = TAB_U + TAB_H
groups["plug"].append(on_flex(cu, -11.2, (6.0, 4.3, 2.95)))
stiff = [bx(-P.BOARD[0] / 2, P.BOARD[0] / 2, P.BOARD_FLOOR, Y_IN - 0.02, P.HALL_STIFF_Z, P.BOARD[2]), bx(-TAB_H, TAB_H, P.NAIL_Y, Y_TAB - 0.02, *P.TAB_FLEX["z"])]
mags = {1: [], -1: []}
for (x, z), k in zip(P.HALLS, (1, -1, -1, 1), strict=True):  # checkerboard, wrench.py SIGNS
    mags[k].append(rod(P.MAGNET[0], P.MAG_Y, P.MAG_Y + P.MAGNET[1], x, z))
s = P.SCREW
cone = (s["head"] - s["d"]) / 2
screw = [rod(s["d"], s["head_top"] - 8, s["head_top"] - cone, 0, s["z"]), rod(s["d"], s["head_top"] - cone, s["head_top"], 0, s["z"], s["head"] / 2)]
sol = {**STL, **groups, "stiff": stiff, "mag_n": mags[1], "mag_s": mags[-1], "pads": [silicone(*v) for v in P.PADS.values()], "screw": screw}
out = {k: pack(*shaded(trimesh.util.concatenate(m) if isinstance(m, list) else m)) for k, m in sol.items()}

board = Polygon(D["outline"]).buffer(0)
for k, d in (("flex_front", P.FLEX), ("flex_back", 0.0)):
    v, n, f, uv = sheet(board, d)
    out[k] = pack(np.round(v * Q), np.round(n * 127), f, uv)
film = box(-4.7, P.GRID["z0"] - 0.15, 4.7, 27.25)
v, n, f, _ = sheet(film, P.FLEX + P.FILM)
out["film"] = pack(np.round(v * Q), np.round(n * 127), f)


def follow():
    """Per stored vertex of the silicone pads: 1 = glued to the shell (moves with it), 0 = glued to the bone."""
    v, w = np.frombuffer(base64.b64decode(out["pads"]["v"]), "<i2").reshape(-1, 3) / Q, []
    for q in v:
        (c, size, n) = next(k for k in P.PADS.values() if np.all(np.abs(q - k[0]) <= max(*k[1], P.PAD_T) / 2 + 1e-3) and abs(q["xyz".index(k[2])] - k[0]["xyz".index(k[2])]) < P.PAD_T / 2 + 2e-3)
        i = "xyz".index(n)
        w.append(int(q[i] < c[i] if n == "z" or c[i] < 0 else q[i] > c[i]))  # the lengthwise pad: the shell's rib is on its joint side
    assert 0.4 < np.mean(w) < 0.6
    return w


out["pads"]["w"] = follow()


def model():
    """Numbers for model.js, straight from wrench.py. The magnets' charged discs with fewer points."""
    r, w = np.polynomial.legendre.leggauss(4)
    r, w = 0.25 * (r + 1), 0.25 * w * 0.25 * (r + 1)
    t = np.arange(12) * 2 * np.pi / 12
    W.DISC = np.column_stack([np.outer(r, np.cos(t)).ravel(), np.zeros(48), np.outer(r, np.sin(t)).ravel()])
    W.DISC_W = np.repeat(w * 2 * np.pi / 12, 12)
    obs, mag = W.layout(W.CHIP, W.gap_now(), P.MAGNET)
    pts, q = W.discs(mag, P.MAGNET, W.SIGNS)
    corners = [[sx * 4.1, y, z] for sx in (-1, 1) for y in (P.BONE_MAG_Y, 0.2) for z in (8, 22.6)]
    g = P.GRID
    return dict(centre=W.CENTRE.tolist(), ki=np.linalg.inv(W.stiffness(W.cad_pads())).tolist(), obs=obs.round(4).tolist(), stop=P.STOP, corners=corners,
                src=[[*a.round(4).tolist(), float(f"{b:.5g}")] for a, b in zip(pts, q, strict=True)],
                grid=dict(cols=g["cols"], rows=g["rows"], px=g["px"], pz=g["pz"], z0=g["z0"], arcZ=P.ARC_Z, arcR=P.ARC_R, padY=P.PAD_Y, depth=P.FLEX + P.FILM + P.SKIN_T),
                cells=[[*(point(u, z) + n * (P.FLEX + 0.03)).round(3).tolist(), *n.round(4).tolist()] for j in range(g["rows"]) for i in range(g["cols"])
                       for u, z in [((i - (g["cols"] - 1) / 2) * g["px"], g["z0"] + (j + 0.5) * g["pz"])] for n in [frame(u, z)[2]]])  # fmt: skip


x0, y0, x1, y1 = board.bounds
art = dict(box=[x0, y0, x1, y1], outline=D["outline"], pads=[[*p["at"], *p["size"], p["r"]] for p in D["pads"] if p["ref"] == "GRID"],
           tracks=[[t["layer"], t["w"], t["pts"]] for t in D["tracks"]], vias=[v["at"] for v in D["vias"]])  # fmt: skip
(HERE / "data.js").write_text("// made by make_viewer.py\nconst TIP = " + json.dumps(dict(mesh=out, art=art, model=model()), separators=(",", ":")) + ";\n", newline="\n")
print({k: len(base64.b64decode(m["f"])) // 6 for k, m in out.items()}, f"{(HERE / 'data.js').stat().st_size / 1e6:.2f} MB")
allp = np.concatenate([np.frombuffer(base64.b64decode(out["flex_front"]["v"]), "<i2").reshape(-1, 3) / Q])
print("flex box", allp.min(0), allp.max(0))
