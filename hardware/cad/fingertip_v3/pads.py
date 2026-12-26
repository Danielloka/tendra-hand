"""Harder check of the silicone bed: pads that can only push, slip (friction) and stiffen when squeezed. ~10 s.

  uv run --no-project --with numpy python hardware/cad/fingertip_v3/pads.py         (full tip; add "old" for params.py)

wrench.py is linear (small forces, everything bonded). This one solves the real balance load by load. "stop" = largest
use of the 0.4 mm gap at the bone's corners; "chip" = how far a chip comes toward the bone (0.5 allowed). Model by the mechanical review of 2026-12-22, vectorised.
"""

import json
import sys

import numpy as np
import wrench as W

P, C, E = W.P, W.CENTRE, W.E_PAD
POS, SIZE, NRM, NAMES = [], [], [], list(P.PADS)
for name, (c, s, _) in P.PADS.items():  # normal = direction the pad pushes the shell
    POS.append(c)
    SIZE.append(s)
    NRM.append([np.sign(c[0]), 0, 0] if name.startswith("side") else [0, 1, 0] if name.startswith("top") else [0, -1, 0]
               if name.startswith("pad") else [0, 0, -1] if name == "axial" else [0, 0, 1])  # fmt: skip
R, SIZE, NRM = np.array(POS, float) - C, np.array(SIZE), np.array(NRM, float)
AREA = SIZE.prod(1)
_g = P.STOP
_x, _u, _t = P.CAV_MAIN[0] - _g, P.CAV_UPPER[0] - _g, P.CAV_TOP[2] - _g  # the bone: half width, upper half width, back
_y, _z = P.CAV_MAIN[1] + _g, (7.7, P.CAV_MAIN[3] - _g)
CORNERS = [(ax, sg, np.array([(x, y, z) for x in xs for y in ys for z in zs], float) - C) for ax, sg, xs, ys, zs in (
    (0, -1, (_x,), (_y, 0.2), _z), (0, 1, (-_x,), (_y, 0.2), _z),
    (0, -1, (_u,), (0.6, 2.6), (7.7, 22.6)), (0, 1, (-_u,), (0.6, 2.6), (7.7, 22.6)),
    (1, 1, (-_x, _x), (_y,), _z), (1, -1, (-1.6, 1.6), (_t,), (7.7, 22.6)),
    (2, -1, (-4, 4), (-3, 0.2), (22.6,)), (2, 1, (-2.8, 2.8), (0.8, 2.6), (15.2,)),
)]  # fmt: skip
# corners of the four chips' tops: how far they come toward the bone (allowed: P.CHIP_GAP at the tallest chip)
CHIP_TOPS = np.array([(x + a * P.CHIP[0] / 2, P.BOARD_FLOOR + P.BOARD[1] + P.CHIP[2], z + b * 0.85) for x, z, _ in P.CHIPS_AT for a in (1, -1) for b in (1, -1)], float) - C if hasattr(P, "CHIPS_AT") else None  # fmt: skip


def forces(q, mu, sheet, glued):
    u = q[:3] + np.cross(q[3:], R)
    un = (u * NRM).sum(1)
    t = np.maximum(P.PAD_T + un, 0.05)
    s = AREA / (2 * SIZE.sum(1) * sheet)
    lam = t / sheet
    n = E * (1 + 2 * s * s) * AREA * (lam**-2 - lam) / 3
    ft = -(E / 3 * AREA / t)[:, None] * (u - un[:, None] * NRM)
    if not glued:
        n = np.maximum(n, 0)
        m = np.linalg.norm(ft, axis=1)
        ft *= np.minimum(1, mu * n / np.maximum(m, 1e-9))[:, None]
    f = n[:, None] * NRM + ft
    return np.r_[f.sum(0), np.cross(R, f).sum(0)], n, ft


def solve(w, **kw):
    q, sc = np.zeros(6), np.r_[1, 1, 1, 8, 8, 8]
    for lam in np.linspace(0, 1, 11):
        for _ in range(60):
            r = forces(q, **kw)[0] + w * lam
            if abs(r / sc).max() < 2e-3:
                break
            h = 1e-5 / sc
            j = np.array([(forces(q + e, **kw)[0] - forces(q - e, **kw)[0]) / 2 / e.sum() for e in np.diag(h)]).T
            dq = np.linalg.lstsq(j - 1e-6 * np.eye(6), -r, rcond=None)[0]
            dq *= min(1, 0.03 / abs(dq * sc).max())
            a = min((1, 0.5, 0.25, 0.1, 0.03), key=lambda a: abs((forces(q + dq * a, **kw)[0] + w * lam) / sc).max())
            q = q + dq * a
        else:
            return q, float(lam)
    return q, None


def stop(q):
    return max(float((sg * (q[:3] + np.cross(q[3:], p))[:, ax]).max()) for ax, sg, p in CORNERS)


if __name__ == "__main__":
    out = {}
    cases = {
        "grip 0.6": {},
        "slippery 0.15": {"mu": 0.15},
        "sheet 0.9": {"sheet": 0.9},
        "sheet 1.1": {"sheet": 1.1},
        "glued": {"glued": True},
    }
    loads = {"rest": None, **W.LOADS, "pull off 10 N": ([0, W.SKIN, 14], [0, 0, 10])}
    for case, kw in cases.items():
        kw = {"mu": 0.6, "sheet": 1.0, "glued": False} | kw
        print("==", case)
        for name, ld in loads.items():
            q, fail = solve(np.zeros(6) if ld is None else W.wrench(*ld), **kw)
            _, n, _ = forces(q, **kw)
            row = dict(
                stop=round(stop(q), 3),
                chip=None if CHIP_TOPS is None else round(float((q[:3] + np.cross(q[3:], CHIP_TOPS))[:, 1].max()), 3),
                lifted=[NAMES[i] for i in np.flatnonzero(n < 0.05)],
                max_pad_N=round(float(n.max()), 1),
                fails_at=fail,
            )
            out[f"{case} | {name}"] = row
            print(f"  {name:18s}", row)
    bad = [k for k, v in out.items() if v["fails_at"] or v["stop"] > P.STOP or (v["chip"] or 0) > getattr(P, "CHIP_GAP", 1)]
    print("over the stop or no balance:", bad or "none")
    (W.HERE / ("out/pads.json" if W.OLD else "out_full/pads.json")).write_text(json.dumps(out, indent=1), newline="\n")
    sys.exit(bool(bad))
