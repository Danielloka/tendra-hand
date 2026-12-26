"""3D view of the owner's finger with the slim sensing tip -> data.js. Run after ../slim.py and ../../finger_wiring/wiring.py; same command, this file."""

import base64
import json
import math
import sys
from pathlib import Path

import numpy as np
import shapely
import trimesh

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1] / "finger_wiring")]
import slim as S  # noqa: E402
import tray  # noqa: E402
import wiring as FW  # noqa: E402

P, Q = S.P, 1000  # stored as 1/1000 mm
b64 = lambda a, t: base64.b64encode(np.ascontiguousarray(a, t).tobytes()).decode()  # noqa: E731


def pack(m, crease=35):
    """Corner normals: smooth on round faces, sharp at edges."""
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
            n = (fn[q] * (ang[q] * (m.faces[q] == v)).sum(1)[:, None]).sum(0)
            nrm[i, k] = n / (np.linalg.norm(n) + 1e-12)
    top = abs(m.vertices).max()
    Q = 1000 if top < 32 else 300 if top < 109 else 200
    c = np.c_[
        np.round(m.vertices[m.faces].reshape(-1, 3) * Q), np.round(nrm.reshape(-1, 3) * 127)
    ].astype(int)
    u, inv = np.unique(c, axis=0, return_inverse=True)
    assert len(u) < 65536 and abs(u).max() < 32767
    return dict(
        q=Q, v=b64(u[:, :3], "<i2"), n=b64(u[:, 3:], "i1"), f=b64(inv.reshape(-1, 3), "<u2")
    )


parts, env, _ = S.build()
pick = lambda *k: trimesh.util.concatenate([S.to_tm(q) for n, q in env.items() if n.startswith(k)])  # noqa: E731
small = [n for n in env if n.startswith("el_") and n not in ("el_U5", "el_U6", "el_J2")]
sol = {n: S.to_tm(q) for n, q in parts.items()}
sol |= {"film": pick("film"),
        "stiff": trimesh.util.concatenate([pick("hall_stiff"), S.to_tm(S.on_tab(S.box(-3.35, 3.35, S.NAIL, S.TAB_TOP - 0.13, 7.8, 22.8)))]),
        "hall": pick("chip_"), "mcu": pick("el_U5"), "imu": pick("el_U6"), "small": pick("small_", *small), "wires": pick("wire_"), "screw": pick("screw"),
        "pads": pick("pad_"), "mag_n": pick("mag_0", "mag_3"), "mag_s": pick("mag_1", "mag_2")}  # fmt: skip

# the finger's wiring
WO = HERE.parents[1] / "finger_wiring/out"
sol |= {
    n: trimesh.load(WO / f"{n}.stl") for n in ("finger_2", "finger_3", "finger_end", "clip_palm")
}
sol |= {
    f"plate_{n}": trimesh.util.concatenate(
        [trimesh.load(q) for q in (WO / f"top_{n}.stl", WO / f"base_{n}.stl") if q.exists()]
    )
    for n in ("tip", "finger_2", "finger_3", "finger_end")
}
sol |= {"pins_3": S.to_tm(FW.pins("finger_3")), "pins_end": S.to_tm(FW.pins("finger_end"))}
R_ = json.loads((WO / "route.json").read_text())


def four(path, side=(1, 0, 0)):
    """The 4 wires as 2 x 2 along a path."""
    p = np.asarray(path, float)
    t = np.gradient(p, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    a = np.cross(t, np.broadcast_to(np.array(side, float), t.shape))
    bad = np.linalg.norm(a, axis=1) < 0.3
    a[bad] = np.cross(t[bad], [0, 0, 1.0])
    a /= np.linalg.norm(a, axis=1)[:, None]
    b = np.cross(t, a)
    keep = [0, *[i for i in range(2, len(p) - 1, 2)], len(p) - 1]
    return trimesh.util.concatenate(
        [
            S.to_tm(FW.tube((p + 0.17 * (i * a + j * b))[keep], 0.165, 8))
            for i in (-1, 1)
            for j in (-1, 1)
        ]
    )


on = lambda q: np.c_[np.full(len(q), FW.X0 + FW.W_MID), np.asarray(q)]  # noqa: E731
sol["wires"] = trimesh.util.concatenate(
    [
        sol["wires"],
        four(
            FW.fillet3(
                [
                    (6.0, 5.1, 6.45),
                    (FW.X0 + FW.W_MID, 5.1, 6.45),
                    (FW.X0 + FW.W_MID, 4.86, 5.7),
                    (FW.X0 + FW.W_MID, 4.6, 4.9),
                ],
                [0.6, 0.3],
            ),
            (0, 0, 1),
        ),
    ]
)
sol |= {
    "wire_2": four(on(R_["finger_2"])),
    "wire_3": four(on(R_["finger_3"])),
    "wire_end": four(R_["finger_end3"]),
}
xa, za = FW.FINGERS["index"]
PALM = np.array([-xa, -19.03, -za + FW.ABD])  # the palm as this finger, the index, sees it
sag = FW.fillet3(
    [
        (0, FW.Y_ABD, FW.Z_BASE - 1.2),
        (0, FW.Y_ABD + 0.9, -81.5),
        (0, FW.Y_ABD, FW.Z_PALM + 0.6),
        (0, FW.Y_ABD, FW.Z_PALM - 4.6),
    ],
    [12, 12],
)
sol["wire_palm"] = trimesh.util.concatenate(
    [four(sag)] + [four(np.array(p) + PALM) for p in R_["palm"].values()]
)
clips = []
for f, (x, z) in FW.FINGERS.items():
    m = trimesh.load(WO / "clip_palm.stl")
    m.apply_translation([x - xa, 0, z - za])
    clips.append(m)
sol["clip_palm"] = trimesh.util.concatenate(clips)
hub = S.box(-63, -23, 29.9, 30.9, 14.4, 32.4) - S.union(
    *[S.box(x - 1.5, x + 1.5, 20, 40, FW.HUB_NOTCH_Z, 40) for x in FW.HUB_X]
)
hub = S.to_tm(hub + S.box(-46, -39, 30.9, 31.8, 19, 26) + S.box(-60, -54, 30.9, 32.4, 18, 24))
hub.apply_translation(PALM)
sol["hub"] = hub
for n in ("palm_chassis", "palm_cover_hub"):
    sol[n] = trimesh.load(HERE.parents[1] / f"palm/out/{n}.stl")
    sol[n].apply_translation(PALM)
out = {n: pack(m) for n, m in sol.items()}

# the real board, folded, with its copper as a picture on both sides
D = json.loads(S.BOARD_JSON.read_text())
board = shapely.Polygon(D["outline"]).difference(shapely.box(12, -99, 99, 7.35))


def frame(u, s):
    e = 0.02
    q = lambda a, b: S.fold(a, b)  # noqa: E731
    a, b = q(u + e, s) - q(u - e, s), q(u, s + e) - q(u, s - e)
    n = np.cross(a, b)
    return n / np.linalg.norm(n)


V, N, UV, F, key = [], [], [], [], {}
step = 0.4
x0, y0, x1, y1 = board.bounds
for i in range(math.floor(x0 / step), math.ceil(x1 / step)):
    for j in range(math.floor(y0 / step), math.ceil(y1 / step)):
        c = board.intersection(shapely.box(i * step, j * step, (i + 1) * step, (j + 1) * step))
        for g in getattr(c, "geoms", [c]):
            if g.geom_type != "Polygon" or g.area < 1e-5:
                continue
            g = shapely.geometry.polygon.orient(g)
            ids = []
            for k in list(g.exterior.coords)[:-1]:
                k = (round(k[0], 4), round(k[1], 4))
                if k not in key:
                    key[k] = len(V)
                    V.append(S.fold(*k)), N.append(frame(*k)), UV.append(k)
                ids.append(key[k])
            F += [
                [ids[0], a, b] for a, b in zip(ids[1:-1], ids[2:], strict=True)
            ]  # the cells are convex but for a few slivers
V, N, UV = map(np.array, (V, N, UV))
for n, d in (("flex_front", P.FLEX / 2), ("flex_back", -P.FLEX / 2)):
    out[n] = dict(
        q=1000,
        v=b64(np.round((V + d * N) * 1000), "<i2"),
        n=b64(np.round(N * 127 * np.sign(d)), "i1"),
        f=b64(np.array(F), "<u2"),
        uv=b64(np.round(UV * 1000), "<i2"),
    )
art = dict(box=[x0, y0, x1, y1], outline=D["outline"], pads=[[*p["at"], *p["size"], p["r"], p.get("turn", 0)] for p in D["pads"] if p["ref"] == "GRID"],
           tracks=[[t["layer"], t["w"], t["pts"]] for t in D["tracks"]], vias=[v["at"] for v in D["vias"]])  # fmt: skip
ANG = list(range(-10, 96, 5))
trays = [
    dict(angles=ANG, pts=[np.round(q[4], 3).tolist() for q in tray.shapes(c, tray.FREE, ANG)])
    for c in (tray.CHILD, tray.CHILD, tray.CHILD_TIP)
]  # MCP, PIP, DIP

v, w = np.frombuffer(base64.b64decode(out["pads"]["v"]), "<i2").reshape(-1, 3) / Q, []
for q in v:  # silicone pads: 1 = the side glued to the shell
    c, _s, n = next(
        k
        for k in P.PADS.values()
        if np.all(
            np.abs(q - k[0])
            <= [
                k[1][0] / 2 + 0.01
                if a != "xyz".index(k[2]) and a == (1 if k[2] == "x" else 0)
                else k[1][1] / 2 + 0.01
                if a != "xyz".index(k[2])
                else P.PAD_T / 2 + 0.01
                for a in range(3)
            ]
        )
    )
    i = "xyz".index(n)
    axial = n == "z" and c[1] > 2
    w.append(int(q[i] < c[i] if axial or (n != "z" and c[i] < 0) else q[i] > c[i]))
assert 0.4 < np.mean(w) < 0.6
out["pads"]["w"] = w

W, res = S.force()
r, g = np.polynomial.legendre.leggauss(4)
r, g = 0.25 * (r + 1), 0.25 * g * 0.25 * (r + 1)
t = np.arange(12) * 2 * np.pi / 12
W.DISC = np.column_stack(
    [np.outer(r, np.cos(t)).ravel(), np.zeros(48), np.outer(r, np.sin(t)).ravel()]
)
W.DISC_W = np.repeat(g * 2 * np.pi / 12, 12)
obs, mag = W.layout(W.CHIP, W.gap_now(), P.MAGNET)
pts, k = W.discs(mag, P.MAGNET, W.SIGNS)
G = P.GRID
curve = [
    np.round(
        [t, *(np.interp(np.interp(t, S._t, S._s), S._s, v) for v in (S.CZ, S.CY, S._ang, S._sag))],
        4,
    ).tolist()
    for t in np.linspace(S.S0, S.T1, 80)
]
cells = []
for a, t, w, h in D["cells"]:
    p = S.sheet_point(a, t, S.SKIN + P.FILM - 0.03)
    q = np.cross(  # square to the surface, leaning sideways too
        S.sheet_point(a + 0.02, t) - S.sheet_point(a - 0.02, t),
        S.sheet_point(a, t + 0.02) - S.sheet_point(a, t - 0.02),
    )
    q *= -np.sign(q[1])
    cells.append(np.round([*p, *(q / np.linalg.norm(q)), w - 0.24, h - 0.4], 4).tolist())
model = dict(centre=W.CENTRE.tolist(), ki=np.linalg.inv(W.stiffness(W.cad_pads())).tolist(), obs=obs.round(4).tolist(), stop=P.STOP,
             corners=[[sx * 4.1, y, z] for sx in (-1, 1) for y in (P.BONE_MAG_Y, 0.2) for z in (8, 22.6)],
             src=[[*a.round(4).tolist(), float(f"{b:.5g}")] for a, b in zip(pts, k, strict=True)],
             grid=dict(cols=G["cols"], rows=G["rows"], z0=G["z0"], long=17.0, half=S.HALF, skin=S.DOME, curve=curve, at=D["cells"]), cells=cells, noise=res["noise_mN_30_frames"])  # fmt: skip
f = HERE / "data.js"
f.write_text(
    "// made by make_viewer.py\nconst TIP = "
    + json.dumps(
        dict(mesh=out, model=model, art=art, trays=dict(x=FW.X0 + FW.W_MID, joints=trays)),
        separators=(",", ":"),
    )
    + ";\n",
    newline="\n",
)

# model.js must give the same numbers as wrench.py
import subprocess  # noqa: E402

js = "const fs=require('fs');const c=fs.readFileSync(process.argv[1],'utf8')+fs.readFileSync(process.argv[2],'utf8')+';console.log(JSON.stringify([[0,17,20,0],[2,22,10,6],[-3,12,8,-5]].map(a=>TipModel.touch(...a))))';(0,eval)(c)"
got = json.loads(
    subprocess.run(
        ["node", "-e", js, str(f), str(HERE / "model.js")],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
)
src = W.discs(mag, P.MAGNET, W.SIGNS)
worst = 0
for q in got:
    m = np.linalg.inv(W.stiffness(W.cad_pads())) @ W.wrench(q["p"], q["f"])
    worst = max(
        worst,
        abs((W.field(m, src, obs) - W.field(np.zeros(6), src, obs)) * 1e3 - q["dB"]).max(),
        abs(m - q["q"]).max(),
    )
assert worst < 2e-3, worst
print(
    f"{f.stat().st_size / 1e6:.2f} MB, page model agrees with wrench.py to {worst:.1e} mT; pressed 20 N: {got[0]['travel']:.3f} mm"
)
