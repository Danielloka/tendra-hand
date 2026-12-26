"""Where is ONE touch, from the 4 magnet sensors alone? Simulated readings with chip noise -> force and torque -> point on the pad.

Same run command as slim.py (~10 s). Perfect calibration and one touch assumed: a real tip will be worse. Two touches at once give one
point in between, which is why the touch grid is there.
"""

import functools
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import slim as S

W, _ = S.force()
obs, mag = W.layout(W.CHIP, W.gap_now(), S.P.MAGNET)
src = W.discs(mag, S.P.MAGNET, W.SIGNS)
soft = np.linalg.inv(W.stiffness(W.cad_pads()))
noise = W.CHIPS[W.CHIP]["noise"][[0, 2, 1]]
rng = np.random.default_rng(0)
zz = np.linspace(9, 27, 400)


def surface(u, z):
    """y of the domed skin."""
    k = math.floor(u / 0.25)
    a, b = (np.interp(z, *_skin(i).T) for i in (k, k + 1))
    return a + (b - a) * (u / 0.25 - k)


@functools.cache
def _skin(i):
    u = np.clip(0.25 * i, -6.5, 6.5)
    d = S.DOME[0] + S.DOME[1] * (u / S.HALF) ** 2
    return np.array([S.sheet_point(u, t, d)[[2, 1]] for t in np.linspace(S.S0, S.T1, 120)])


def jac(q):
    d = np.diag([1e-3] * 3 + [1e-4] * 3)
    return np.stack(
        [((W.field(q + e, src, obs) - W.field(q - e, src, obs)) / 2 / e.max()).ravel() for e in d],
        1,
    )


for f in (0.2, 0.5, 1, 2, 5, 10):
    err = []
    for u, z in ((0, 12), (0, 17), (3, 17), (-3, 22), (0, 24)):
        b = W.field(
            soft @ W.wrench(np.array([u, surface(u, z), z]), np.array([0.15 * f, f, -0.2 * f])),
            src,
            obs,
        )
        for _ in range(40):  # mean of 8 readings
            m, x = b + rng.normal(0, 1, (4, 3)) * noise / np.sqrt(8), np.zeros(6)
            for _ in range(6):
                x = (
                    x
                    + np.linalg.lstsq(
                        jac(x) / np.tile(noise, 4)[:, None],
                        ((m - W.field(x, src, obs)) / noise).ravel(),
                        rcond=None,
                    )[0]
                )
            w = np.linalg.solve(soft, x)
            r0 = W.CENTRE + np.cross(w[:3], w[3:]) / (
                w[:3] @ w[:3]
            )  # the force's line; where does it cross the skin?
            t = (surface(u, zz) - r0[1]) / w[1]
            p = r0 + t[:, None] * w[:3]
            i = np.argmin(abs(p[:, 2] - zz))
            err.append(np.hypot(p[i, 0] - u, zz[i] - z))
    print(
        f"{f:4} N: typical error {np.median(err):.2f} mm, 95 % within {np.percentile(err, 95):.2f} mm"
    )
