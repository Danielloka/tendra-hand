"""Picture of the full sensing tip from out_full/*.stl: exploded, assembled, and two cuts. A few seconds.

uv run --no-project --with numpy --with matplotlib --with trimesh --with scipy --with networkx --with shapely --with rtree python render_full.py
"""

import importlib.util
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = Path(__file__).resolve().parent
OUT = HERE / "out_full"
_s = importlib.util.spec_from_file_location("full_params", HERE / "full_params.py")
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)
COL = {"shell_pad": "#4a90d9", "shell_nail": "#9cc4ea", "bone": "#d9d2c0", "cap": "#5b6570", "sleeve": "#e9b7a0"}
M = {k: trimesh.load(OUT / f"{k}.stl") for k in COL}
D = json.loads((HERE.parents[1] / "electronics/fingertip_v3_flex/layout.json").read_text())
fig = plt.figure(figsize=(15, 9))


def view(pos, items, elev, azim, title, grid=None):
    ax = fig.add_subplot(2, 3, pos, projection="3d")
    lim = []
    for k, off in items:
        t = M[k].triangles + np.array(off)
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.6, 0.7]), 0, 1)
        ax.add_collection3d(Poly3DCollection(t, facecolors=np.array(matplotlib.colors.to_rgb(COL[k]))[None] * sh[:, None]))
        lim.append(t.reshape(-1, 3))
    if grid is not None:
        cells = []
        for p in D["pads"]:
            (u, s), (w, h) = p["at"], p["size"]
            q = [P.pad_curve(s + d) for d in (-h / 2, h / 2)]
            y = [a[1] - 0.25 + grid for a in q]
            cells.append([(u - w / 2, y[0], q[0][0]), (u + w / 2, y[0], q[0][0]), (u + w / 2, y[1], q[1][0]), (u - w / 2, y[1], q[1][0])])
        ax.add_collection3d(Poly3DCollection(cells, facecolors="#d6a900", zorder=10))
    p = np.vstack(lim)
    lo, hi = p.min(0), p.max(0)
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2]), title=title)
    ax.set_box_aspect(hi - lo)
    ax.view_init(elev, azim)
    ax.set_axis_off()


O = (0, 0, 0)
view(1, [("sleeve", (0, -16, 0)), ("shell_pad", (0, -7, 0)), ("bone", O), ("shell_nail", (0, 8, 0)), ("cap", (0, 14, 0))], 18, -28, "exploded")
view(2, [("shell_pad", O), ("shell_nail", O), ("cap", O), ("bone", O)], 12, -68, "touch grid on the pad (sleeve off)", grid=0)
view(3, [("sleeve", O), ("cap", O), ("bone", O), ("shell_nail", O)], 18, 50, "assembled")
extra = {  # drawn from the numbers: flex + film, Hall board, electronics
    "x": [("#d6a900", [(P.pad_curve(s)[1] - d * np.cos(P.pad_curve(s)[2]), P.pad_curve(s)[0] + d * np.sin(P.pad_curve(s)[2])) for d, ss in ((0, np.linspace(7.8, 27.3, 40)), (0.21, np.linspace(27.3, 7.8, 40))) for s in ss]),
          ("#2e7d4f", [(P.BOARD_FLOOR, 8.0), (P.BOARD_FLOOR + 0.55, 8.0), (P.BOARD_FLOOR + 0.55, 17.0), (P.BOARD_FLOOR, 17.0)]),
          ("#2e7d4f", [(P.NAIL_Y, 7.35), (P.TAB_TOP, 7.35), (P.TAB_TOP, 22.8), (P.NAIL_Y, 22.8)]),
          ("#222", [(P.TAB_TOP, 11.8), (P.TAB_TOP + 0.6, 11.8), (P.TAB_TOP + 0.6, 15.8), (P.TAB_TOP, 15.8)]),
          ("#222", [(P.TAB_TOP, 19.37), (P.TAB_TOP + 0.86, 19.37), (P.TAB_TOP + 0.86, 21.87), (P.TAB_TOP, 21.87)])],
}  # fmt: skip
for pos, (org, nrm, ij, name) in enumerate((([0.05, 0, 0], [1, 0, 0], (2, 1), "cut x = 0"), ([0, 0, 15.0], [0, 0, 1], (0, 1), "cut z = 15 through chips and magnets")), 4):
    ax = fig.add_subplot(2, 3, pos)
    for k in COL:
        s = M[k].section(plane_normal=nrm, plane_origin=org)
        for q in s.discrete if s is not None else ():
            ax.fill(q[:, ij[0]], q[:, ij[1]], fc=COL[k], ec="k", lw=0.5, alpha=0.85)
    if ij[0] == 2:
        for c, q in extra["x"]:
            ax.fill([b for _, b in q], [a for a, _ in q], fc=c, ec="none", zorder=5)
    else:
        y = P.BOARD_FLOOR + P.BOARD[1] + P.SOLDER
        ax.add_patch(plt.Rectangle((-P.BOARD[0] / 2, P.BOARD_FLOOR), P.BOARD[0], P.BOARD[1], fc="#2e7d4f", zorder=5))
        for (cx, *_), (mx, _) in zip(P.CHIPS_AT[:2], P.HALLS[:2], strict=True):
            ax.add_patch(plt.Rectangle((cx - 1.45, y), 2.9, 1.05, fc="#7a3fb0", zorder=5))
            ax.plot(mx, y + P.CHIP_TOP - P.HALL_DEPTH, "w+", ms=7, zorder=6)
            ax.add_patch(plt.Rectangle((mx - 0.75, P.MAG_Y), 1.5, 0.5, fc="#c2362b", zorder=5))
    ax.set(aspect="equal", title=name, ylim=(-10, 9), xlim=(3, 31) if ij[0] == 2 else (-9, 9))
    ax.grid(alpha=0.3)
ax = fig.add_subplot(2, 3, 6)
o = np.array([*D["outline"], D["outline"][0]])
ax.fill(o[:, 0], o[:, 1], fc="#e8c46a", ec="k", lw=0.8)
for p in D["pads"]:
    ax.add_patch(plt.Rectangle((p["at"][0] - p["size"][0] / 2, p["at"][1] - p["size"][1] / 2), *p["size"], fc="#a87800"))
for t in D["tracks"]:
    q = np.array(t["pts"])
    ax.plot(q[:, 0], q[:, 1], color="#b33" if t["layer"] == "F" else "#36a", lw=0.5)
ax.set(aspect="equal", title="the one flex board, flat")
fig.tight_layout()
fig.savefig(OUT / "views.png", dpi=90)
