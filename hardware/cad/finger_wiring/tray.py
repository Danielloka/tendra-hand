"""Wire shape in a finger-joint tray: an elastic wire of fixed length between two clamps, kept inside the ring.

Tray frame: origin on the joint axis, u = toward the finger's back, v = toward the fingertip. Bending by q turns the child clamp by +q.
"""

import numpy as np
from scipy.optimize import minimize

N = 26
R = 6.6 - 0.35  # ring minus the bundle's half width
PARENT = (-2.0, -6.08, -120.0)  # u, v, heading (deg) of the wires as they enter the parent's clamp
CHILD = (1.5, 6.22, -90.0)  # ... as they leave the child's clamp: PIP and MCP
CHILD_TIP = (4.6, 4.9, -100.0)  # DIP: the wires come out of the fingertip further back
FREE = 14.5


def solve(child, length, angles, parent=PARENT):
    """[(q, smallest bend radius, end gap, largest radius from the axis, points)], each solved from the one before."""
    h, out, th = length / N, [], None
    x, a1 = np.array(parent[:2]), np.radians(parent[2])
    for q in np.radians(angles):
        c, s = np.cos(q), np.sin(q)
        p0, a0 = (
            np.array([c * child[0] - s * child[1], s * child[0] + c * child[1]]),
            np.radians(child[2]) + q,
        )

        def f(t, w, p0=p0, a0=a0):
            c, s = np.cos(t), np.sin(t)
            p = p0 + h * np.cumsum(np.c_[c, s], 0)
            r, d, e = np.linalg.norm(p, axis=1), np.diff(np.r_[a0, t, a1]), p[-1] - x
            o = np.maximum(r[:-2] - R, 0) * (np.arange(N - 2) > 1)
            g = np.zeros((N, 2))
            g[-1] = 2 * w * e
            g[:-2] = (2 * w * o / np.maximum(r[:-2], 1e-6))[:, None] * p[:-2]
            g = np.cumsum(g[::-1], 0)[::-1]
            k = 2 * d / h
            return (d @ d) / h + w * (e @ e + o @ o), h * (-s * g[:, 0] + c * g[:, 1]) + k[:-1] - k[
                1:
            ]

        best = None
        for t in (
            [th]
            if th is not None
            else [
                np.linspace(a0, a1, N) + b * np.sin(np.linspace(0, np.pi, N))
                for b in (-2, -1, 0, 1, 2)
            ]
        ):
            for w in (3, 30, 300, 3000):
                t = minimize(
                    f, t, args=(w,), jac=True, method="L-BFGS-B", options=dict(maxiter=400)
                ).x
            if best is None or f(t, 3000)[0] < best[0]:
                best = (f(t, 3000)[0], t)
        th = best[1]
        p = np.vstack([p0, p0 + h * np.cumsum(np.c_[np.cos(th), np.sin(th)], 0)])
        k = abs(np.diff(np.r_[a0, th, a1])) / h
        out.append(
            (
                float(np.degrees(q)),
                float(1 / k[1:-1].max()),
                float(np.linalg.norm(p[-1] - x)),
                float(np.linalg.norm(p[2:-3], axis=1).max()),
                p,
            )
        )
    return out


def shapes(child, length=FREE, angles=range(-10, 96, 5)):
    """All angles, solved outward from 45 deg."""
    a = sorted(angles)
    m = min(range(len(a)), key=lambda i: abs(a[i] - 45))
    return solve(child, length, a[m::-1])[::-1] + solve(child, length, a[m:])[1:]
