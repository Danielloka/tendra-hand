"""The insides of the hand for hand-to-glb.py: 32 tendons in PTFE tubes, motor cables.

Everything in design mm. Tendon routes come from v1_export/tendon_routes.json (drums and spools measured in Fusion, the path
between them schematic). The motor cables are drawn where the forearm has room for them. Nothing electronic in the palm or
the fingers: the real hand has no sensing fingertips yet (owner, 2026-12-26).
"""

import numpy as np

TUBE_R = 1.0  # PTFE tube, 2 mm outside
CORD_R = 0.2  # 0.4 mm braided line
FINGERS = ("index", "middle", "ring", "little")


def smooth(points, step: float = 2.0) -> np.ndarray:
    """Centripetal Catmull-Rom through the points (the same curve three.js draws for the glowing cords)."""
    p = np.asarray(points, float)
    p = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]])
    out = []
    for i in range(1, len(p) - 2):
        a, b, c, d = p[i - 1 : i + 3]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(b - a) ** 0.5, 1e-4)
        t2 = t1 + max(np.linalg.norm(c - b) ** 0.5, 1e-4)
        t3 = t2 + max(np.linalg.norm(d - c) ** 0.5, 1e-4)
        t = np.linspace(t1, t2, max(2, int(np.linalg.norm(c - b) / step) + 1))[:, None]
        a1 = (t1 - t) / (t1 - t0) * a + (t - t0) / (t1 - t0) * b
        a2 = (t2 - t) / (t2 - t1) * b + (t - t1) / (t2 - t1) * c
        a3 = (t3 - t) / (t3 - t2) * c + (t - t2) / (t3 - t2) * d
        b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
        b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
        out.append(((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)[: None if i == len(p) - 3 else -1])
    return np.vstack(out)


def sweep(path: np.ndarray, r: float, sides: int = 6) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Round tube along a path: vertices, normals, triangles (ends closed by a point)."""
    t = np.gradient(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    n = np.cross(t[0], [1, 0, 0] if abs(t[0][0]) < 0.9 else [0, 1, 0])
    v, nn = [], []
    ang = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    for p, d in zip(path, t, strict=True):
        n = n - d * (n @ d)
        n /= np.linalg.norm(n)
        ring = np.cos(ang)[:, None] * n + np.sin(ang)[:, None] * np.cross(d, n)
        v.append(p + ring * r)
        nn.append(ring)
    k = len(path)
    f = []
    for i in range(k - 1):
        for j in range(sides):
            a, b = i * sides + j, i * sides + (j + 1) % sides
            f += [[a, b, a + sides], [b, b + sides, a + sides]]
    v, nn = np.vstack([*v, path[:1], path[-1:]]), np.vstack([*nn, -t[:1], t[-1:]])
    for j in range(sides):
        j1 = (j + 1) % sides
        f += [[k * sides, j1, j], [k * sides + 1, (k - 1) * sides + j, (k - 1) * sides + j1]]
    return v, nn, np.array(f)


def merge(parts) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    v, n, f, base = [], [], [], 0
    for a, b, c in parts:
        v.append(a)
        n.append(b)
        f.append(c + base)
        base += len(a)
    return np.vstack(v), np.vstack(n), np.vstack(f)


def box(lo, hi) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    v, n, f = [], [], []
    for ax in range(3):
        for s in (0, 1):
            u, w = (ax + 1) % 3, (ax + 2) % 3
            quad = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                p = np.empty(3)
                p[ax], p[u], p[w] = (lo, hi)[s][ax], (lo, hi)[a][u], (lo, hi)[b][w]
                quad.append(p)
            e = np.zeros(3)
            e[ax] = 2 * s - 1
            k = len(v)
            v += quad if s else quad[::-1]
            n += [e] * 4
            f += [[k, k + 1, k + 2], [k, k + 2, k + 3]]
    return np.array(v), np.array(n), np.array(f)


def strands(routes: dict) -> list[dict]:
    """The 32 tendons, spool -> palm -> where the tube ends. The thumb's eight end in a small ring, not in one point."""
    out, k = [], 0
    for s in routes["strands"]:
        p = np.array(s["points_mm"][::-1], float)
        if s["joint"].startswith("thumb"):
            p[-1] += np.array([np.cos(k * np.pi / 4), 0.4 * np.sin(k * np.pi / 4), np.sin(k * np.pi / 4)]) * 3.0
            k += 1
        out.append({"joint": s["joint"], "side": s["side"], "points": p})
    return out


def tubes(all_strands: list[dict]) -> dict[str, tuple]:
    """PTFE tubes, cut where the parts meet so each piece moves with its part in the exploded view."""
    cuts = {"forearm": (-138, -100), "wrist_link": (-100, -17), "hand": (-17, 90)}
    pieces: dict[str, list] = {k: [] for k in cuts}
    for s in all_strands:
        path = smooth(s["points"], 4.0)
        for where, (lo, hi) in cuts.items():
            keep = path[(path[:, 2] >= lo - 0.01) & (path[:, 2] <= hi + 0.01)]
            if len(keep) > 1:
                pieces[where].append(sweep(keep, TUBE_R))
    return {k: merge(v) for k, v in pieces.items()}


def servo_leads(lo: np.ndarray, hi: np.ndarray, mirror: bool) -> dict[str, list]:
    """The 3-wire bus cable of one servo: out of its side, then down the forearm's side channel."""
    sgn = -1.0 if mirror else 1.0
    x, z = (lo[0] if mirror else hi[0]), (lo[2] + hi[2]) / 2
    y = 34.0 if (lo[1] + hi[1]) / 2 > 26 else 17.0
    out: dict[str, list] = {}
    for q, colour in enumerate(("wire_black", "wire_red", "wire_white")):
        yy = y + (q - 1) * 1.1
        path = [[x - sgn * 4, yy, z - 3], [x + sgn * 1.5, yy, z - 3.2], [x + sgn * 4.0, yy, z - 7], [x + sgn * 4.2, yy, z - 14]]
        if z - 24 > -271:
            path.append([x + sgn * 4.2, yy, -271])
        out[colour] = [sweep(smooth(path, 3.0), 0.5, 5)]
    return out
