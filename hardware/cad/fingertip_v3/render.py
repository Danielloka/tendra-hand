"""Picture of the parts and a cut through the middle, from the STLs. A few seconds.

uv run --no-project --with numpy --with matplotlib --with trimesh --with scipy --with networkx --with shapely --with rtree python render.py
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = Path(__file__).resolve().parent / "out"
COL = {"shell_pad": "#4a90d9", "shell_nail": "#9cc4ea", "bone": "#d9d2c0", "env": "#e07b39"}
M = {k: trimesh.load(OUT / f"{k}.stl") for k in COL}
fig = plt.figure(figsize=(15, 9))


def view(pos, items, elev, azim, title, clip=None):
    ax = fig.add_subplot(2, 3, pos, projection="3d")
    lim = []
    for k, off in items:
        m = M[k]
        t = m.triangles + np.array(off)
        if clip is not None:
            t = t[m.triangles_center[:, 2] > clip]
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.6, 0.7]), 0, 1)
        c = np.array(matplotlib.colors.to_rgb(COL[k]))[None] * sh[:, None]
        ax.add_collection3d(Poly3DCollection(t, facecolors=c))
        lim.append(t.reshape(-1, 3))
    p = np.vstack(lim)
    lo, hi = p.min(0), p.max(0)
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2]), title=title)
    ax.set_box_aspect(hi - lo)
    ax.view_init(elev, azim)
    ax.set_axis_off()


view(1, [("shell_pad", (0, -8, 0)), ("shell_nail", (0, 8, 0)), ("bone", (0, 0, 0))], 20, -35, "exploded")
view(2, [("shell_pad", (0, 0, 0))], 25, 90, "pad half, inside")
view(3, [("bone", (0, 0, 0)), ("env", (0, 0, 0))], 15, -60, "bone, pads, magnets, board (above z = 6)", clip=6)
for pos, (org, nrm, ax_ij, name) in enumerate(
    (([0.05, 0, 0], [1, 0, 0], (2, 1), "cut x = 0"), ([2.525, 0, 0], [1, 0, 0], (2, 1), "cut x = 2.5 (magnets)"),
     ([0, 0, 10.0], [0, 0, 1], (0, 1), "cut z = 10")), 4,
):  # fmt: skip
    ax = fig.add_subplot(2, 3, pos)
    for k in ("shell_pad", "shell_nail", "bone", "env"):
        s = M[k].section(plane_normal=nrm, plane_origin=org)
        if s is None:
            continue
        for q in s.discrete:
            ax.fill(q[:, ax_ij[0]], q[:, ax_ij[1]], fc=COL[k], ec="k", lw=0.5, alpha=0.8)
    ax.set(aspect="equal", title=name, xlim=(-20, 30) if ax_ij[0] == 2 else (-9, 9), ylim=(-10, 10))
    if ax_ij[0] == 2:
        ax.set_xlim(3, 30)
    ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(OUT / "views.png", dpi=90)
