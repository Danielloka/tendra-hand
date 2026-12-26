"""Writes software/tendra/pad_v35s.json: where every touch cell of the slim tip sits, for the PC software.

Same run command as slim.py (~5 s). Run it after the board's layout.py and slim.py. Units in the file: m, m2.
"""

import json
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import slim as S

ROOT = HERE.parents[2]
L = json.loads((ROOT / "hardware/electronics/fingertip_slim_flex/layout.json").read_text())
ROWS, COLS, GAP = (
    S.P.GRID["rows"],
    S.P.GRID["cols"],
    0.25,
)  # GAP: layout.py GAP_R, inside each cell's height

SKIN = trimesh.load(S.OUT / "sleeve.stl").triangles


THICK = []


def skin(a, t):
    """Point on the skin over a cell, and the outward normal there."""
    u = 0.02
    n = np.cross(
        S.sheet_point(a + u, t) - S.sheet_point(a - u, t),
        S.sheet_point(a, t + u) - S.sheet_point(a, t - u),
    )
    n /= np.linalg.norm(n) * (1 if n[1] < 0 else -1)
    p = S.sheet_point(a, t)
    # straight out from the cell to the outer face of the real skin
    e1, e2 = SKIN[:, 1] - SKIN[:, 0], SKIN[:, 2] - SKIN[:, 0]
    q = np.cross(n, e2)
    det = (e1 * q).sum(1)
    det[abs(det) < 1e-12] = np.nan
    r = p - SKIN[:, 0]
    u = (r * q).sum(1) / det
    w = np.cross(r, e1)
    v, far = w @ n / det, (e2 * w).sum(1) / det
    hit = far[(u >= -1e-7) & (v >= -1e-7) & (u + v <= 1 + 1e-7) & (far > 0) & (far < 3)]
    THICK.append(float(hit.max()))
    return p + hit.max() * n, n


def shares(mid, size, ends):
    """Every bare gap belongs half to each neighbour, so that the areas add up to the whole pad."""
    e = np.r_[ends[0], (mid[:-1] + size[:-1] / 2 + mid[1:] - size[1:] / 2) / 2, ends[1]]
    return np.diff(e)


c = np.array(L["cells"]).reshape(ROWS, COLS, 4)
pts, nrm = (
    np.array(v) for v in zip(*(skin(a, t) for a, t in c[..., :2].reshape(-1, 2)), strict=True)
)
x, w, z, h = c[0, :, 0], c[0, :, 2], c[:, 0, 1], c[:, 0, 3]
wide = shares(x, w, (x[0] - w[0] / 2, x[-1] + w[-1] / 2))
tall = shares(z, h, (z[0] - h[0] / 2, z[-1] + h[-1] / 2))
gap = (z[1:] - h[1:] / 2) - (z[:-1] + h[:-1] / 2) + GAP

out = dict(
    name="v3.5s",
    source="made by hardware/cad/fingertip_slim/make_pad.py, do not edit",
    cells_mm=L["cells"],
    points=np.round(pts * 1e-3, 8).tolist(),
    normals=np.round(nrm, 6).tolist(),
    area=np.round(np.outer(tall, wide) * 1e-6, 12).tolist(),
    row_gap=np.round(gap * 1e-3, 7).tolist(),
    col_width=round(float(w[0]) * 1e-3, 7),
)
f = ROOT / "software/tendra/pad_v35s.json"
f.write_text(json.dumps(out) + "\n", encoding="utf8", newline="\n")
print(
    f.name,
    "area",
    round(np.outer(tall, wide).sum(), 2),
    "mm2; gaps",
    np.round(gap, 3),
    "tall",
    np.round(tall, 3),
    "wide",
    np.round(wide, 3),
)
print("cell to skin surface", np.round(np.reshape(THICK, (ROWS, COLS))[:, [0, 3]], 2).tolist())
