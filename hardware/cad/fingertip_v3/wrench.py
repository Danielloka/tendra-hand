"""Size the floating shell's force sensor: silicone bed (pads) + 4 magnets + 4 Hall chips. ~3 min (the random builds).

  uv run --no-project --with numpy python hardware/cad/fingertip_v3/wrench.py        (full tip)
  uv run --no-project --with numpy python hardware/cad/fingertip_v3/wrench.py old    (superseded wrench tip, params.py)

Rigid shell on small silicone pads (each a 3-D spring), magnets fixed to the bone, chips fixed to the shell. Gives the
movement at full load, the peak field, the noise of each force/torque, the error from a steel plate, and how evenly the
six axes are measured. Fingertip frame, mm and N: X = DIP axis, -Y = pad, +Z = tip.

Magnets are real discs: two charged faces, summed over points (checked against the closed formula on the axis). A point
dipole reads 38 % too high at this distance. NOT in the model: creep, hysteresis and temperature of the silicone,
bending of the shell, and the chips' own drift.
"""

import importlib.util
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OLD = "old" in sys.argv[1:]
_s = importlib.util.spec_from_file_location("tip_params", HERE / ("params.py" if OLD else "full_params.py"))
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)

BR = 1.45  # N52 remanence, T (data sheets: 1.43-1.48)
BR_PER_K = -0.0012  # EXPECTED, typical for NdFeB, not measured
E_PAD = 1.4  # ASSUMED: 40 A silicone sheet, N/mm2 (Gent: 40 A ~ 1.6, 30 A ~ 1.1)
CENTRE = np.array([0, -1.0, 15.0])  # torques are taken about this point
SKIN = P.PAD_Y - P.FLEX - P.FILM - P.SKIN_T if hasattr(P, "PAD_Y") else -9.4  # outer surface of the pad
LOADS = {  # point on the outer surface -> force on the shell
    "pad 20 N": ([0, SKIN, 14], [0, 20, 0]),
    "pad near the joint 20 N": ([0, SKIN, 10.5], [0, 20, 0]),
    "pad end 20 N": ([0, -8.0, 24], [0, 18, -8]),
    "tip 15 N": ([0, -1, 29], [0, 0, -15]),
    "side 10 N": ([7.3, -3, 16], [-10, 0, 0]),
    "nail tip 10 N": ([0, 5.0, 26], [0, -10, 0]),
    "pull off 5 N": ([0, SKIN, 14], [0, 0, 5]),
    "shear along 10 N": ([0, SKIN, 14], [0, 10, 10]),
    "shear across 10 N": ([0, SKIN, 14], [10, 10, 0]),
    "20 N + 12 N shear": ([0, SKIN, 14], [8.5, 20, 8.5]),
}
CHIPS = {  # Hall point and top above the board incl. solder (mm), noise (T rms, x y z in chip frame, 1 sample), usable field
    # datasheet 1.2: top 1.05 usual, point 0.65 below it; noise 0.1 mT typical at 25 C (0.25 xy / 0.5 z at most, hot);
    # linear to 160 mT at least, 200 usual. One count = 0.13 mT
    "TLE493D-W2B6": dict(hall=1.10 - 0.65, h=1.10, noise=np.full(3, np.hypot(0.1, 0.13 / 12**0.5)) * 1e-3, bmax=160e-3),
    "TLI493D-W2BW": dict(hall=0.21 + 0.05, h=0.65, noise=np.array([85, 85, 75]) * 1e-6, bmax=150e-3),  # discontinued
}
CHIP = "TLI493D-W2BW" if OLD else "TLE493D-W2B6"
SIGNS = np.array([1, -1, -1, 1.0])  # checkerboard
AVG = 8  # frames averaged (about 300 a second)


def skew(r):
    x, y, z = r
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def pad_spring(a, b, t, n):
    """3x3 stiffness (N/mm) of a clamped silicone pad a x b x t with normal n."""
    s = a * b / (2 * (a + b) * t)
    kn, ks = E_PAD * (1 + 2 * s * s) * a * b / t, E_PAD / 3 * a * b / t
    n = np.array(n, float)
    return ks * np.eye(3) + (kn - ks) * np.outer(n, n)


def stiffness(pads):
    k = np.zeros((6, 6))
    for pos, a, b, t, n in pads:
        g = np.hstack([np.eye(3), -skew(np.array(pos) - CENTRE)])  # movement of the pad point from (shift, turn)
        k += g.T @ pad_spring(a, b, t, n) @ g
    return k


def wrench(point, force):
    return np.r_[force, np.cross(np.array(point) - CENTRE, force)]


# points and weights on a disc of diameter 1 (Gauss across the radius, even round the circle)
_g, _w = np.polynomial.legendre.leggauss(8)
_r, _w = 0.25 * (_g + 1), 0.25 * _w * 0.25 * (_g + 1)
_t = np.arange(20) * 2 * np.pi / 20
DISC = np.column_stack([np.outer(_r, np.cos(_t)).ravel(), np.zeros(160), np.outer(_r, np.sin(_t)).ravel()])
DISC_W = np.repeat(_w * 2 * np.pi / 20, 20)


def discs(mags, size, scale):
    """Magnet centres (axis y), (dia, thickness), signed strength -> charged points and their weights (Br dA / 4 pi)."""
    pts, q = [], []
    for m, k in zip(mags, np.broadcast_to(scale, len(mags)), strict=True):
        for f in (1, -1):
            pts.append(m + DISC * size[0] + [0, f * size[1] / 2, 0])
            q.append(f * k * BR * DISC_W * size[0] ** 2 / 4 / np.pi)
    return np.vstack(pts), np.hstack(q)


def field(q, src, obs, steel=None):
    """Field at each chip (T, shell frame) when the shell has moved by q = (shift mm, turn rad). src = discs(...)."""
    m = (src[0] - CENTRE - q[:3]) @ (np.eye(3) + skew(q[3:])) + CENTRE  # in the shell's frame the magnets move
    w = src[1]
    if steel is not None:  # plate in contact with the pad surface, plane y = steel: mirror image
        m, w = np.vstack([m, m * [1, -1, 1] + [0, 2 * steel, 0]]), np.r_[w, -w]
    d = obs[:, None] - m[None]
    return (w[None, :, None] * d / np.linalg.norm(d, axis=2)[..., None] ** 3).sum(1)


def cad_pads(size=1.0):
    out = []
    for (x, y, z), (a, b), n in P.PADS.values():
        out.append(([x, y, z], a * size, b * size, P.PAD_T, {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}[n]))
    return out


def layout(chip, gap, mag):
    """Hall points and magnet centres. gap = usual chip top to magnet face; magnets sit over the Hall points."""
    c = CHIPS[chip]
    xz = np.array(getattr(P, "HALLS", [(sx * P.MAG_X, z) for z in P.CHIP_Z for sx in (-1, 1)]))
    y = P.BOARD_FLOOR + P.BOARD[1]
    put = lambda v: np.column_stack([xz[:, 0], np.full(4, v), xz[:, 1]])  # noqa: E731
    return put(y + c["hall"]), put(y + c["h"] + gap + mag[1] / 2)


def builds(chip, gap, mag, ki, n, err=0.1, seed=0):
    """Peak field (mT) over all loads for n tips with random errors: every chip and magnet off by err (1 sigma) per axis, Br 3 %."""
    rng, (obs, mags) = np.random.default_rng(seed), layout(chip, gap, mag)
    qs = [np.zeros(6)] + [ki @ wrench(*ld) for ld in LOADS.values()]
    out = []
    for _ in range(n):
        src = discs(mags + rng.normal(0, err, (4, 3)), mag, SIGNS * rng.normal(1, 0.03, 4))
        o = obs + rng.normal(0, err, (4, 3))
        out.append(1e3 * max(abs(field(q, src, o)).max() for q in qs))
    return np.array(out)


def design(chip, gap, mag, pads, n=0):
    """n = number of random builds to try (0 = none)."""
    c, (obs, mags) = CHIPS[chip], layout(chip, gap, mag)
    src = discs(mags, mag, SIGNS)
    ki = np.linalg.inv(stiffness(pads))
    b0 = field(np.zeros(6), src, obs)
    jq = np.zeros((12, 6))
    for i, s in enumerate((1e-3,) * 3 + (1e-4,) * 3):
        e = np.eye(6)[i] * s
        jq[:, i] = ((field(e, src, obs) - field(-e, src, obs)) / 2 / s).ravel()
    nz = np.tile(c["noise"][[0, 2, 1]], 4)  # chip z looks along y
    jw = (jq @ ki) / nz[:, None]
    cov = np.linalg.inv(jw.T @ jw)
    est = cov @ jw.T
    sd = np.sqrt(np.diag(cov))
    ph = est @ ((field(np.zeros(6), src, obs, steel=SKIN) - b0).ravel() / nz)
    warm = est @ (BR_PER_K * b0.ravel() / nz)
    move, bpk = {}, abs(b0).max()
    # worst movement of the bone's corners toward the shell, per axis (the hard stop is at P.STOP)
    pts = np.array([[sx * 4.1, y, z] for sx in (-1, 1) for y in (P.BONE_MAG_Y, 0.2) for z in (8, 22.6)]) - CENTRE
    for name, (p, f) in LOADS.items():
        q = ki @ wrench(p, f)
        move[name] = round(float(abs(q[:3] + np.cross(q[3:], pts)).max()), 3)
        bpk = max(bpk, abs(field(q, src, obs)).max())
    sv = np.linalg.svd(jw * np.r_[1, 1, 1, 8, 8, 8], compute_uv=False)
    r = {
        "rest_mT": round(1e3 * float(abs(b0).max()), 1),
        "peak_mT": round(1e3 * float(bpk), 1),
        "noise_mN_1_frame": (1e3 * sd[:3]).round(0).tolist(),
        f"noise_mN_{AVG}_frames": (1e3 * sd[:3] / AVG**0.5).round(0).tolist(),
        "noise_mN_30_frames": (1e3 * sd[:3] / 30**0.5).round(0).tolist(),
        f"noise_mNmm_{AVG}_frames": (1e3 * sd[3:] / AVG**0.5).round(0).tolist(),
        "steel_N": (ph[:3]).round(3).tolist(),
        "steel_Nmm": ph[3:].round(2).tolist(),
        "warm_N_per_K": warm[:3].round(3).tolist(),
        "evenness": round(float(sv[0] / sv[-1]), 1),
        "move_mm": move,
        "k_N_per_mm": np.diag(np.linalg.inv(ki))[:3].round(0).tolist(),
    }
    if n:
        pk = builds(chip, gap, mag, ki, n)
        r["builds"] = dict(n=n, median_mT=round(float(np.median(pk)), 1), p99_mT=round(float(np.percentile(pk, 99)), 1), over_160_mT_pct=round(100 * float((pk > 160).mean()), 2))
    return r


def gap_now(chip=CHIP):
    """Usual chip top to magnet face, as in the CAD."""
    return getattr(P, "MAG_Y", P.BONE_MAG_Y) - (P.BOARD_FLOOR + P.BOARD[1] + CHIPS[chip]["h"])


if __name__ == "__main__":
    # the disc sum against the closed formula on the axis of one magnet
    (dia, t), z = P.MAGNET, 1.2
    one = field(np.zeros(6), discs(np.zeros((1, 3)), P.MAGNET, [1]), np.array([[0, t / 2 + z, 0]]))[0, 1]
    exact = BR / 2 * ((z + t) / np.hypot(z + t, dia / 2) - z / np.hypot(z, dia / 2))
    assert abs(one / exact - 1) < 1e-3, (one, exact)
    now, res = design(CHIP, gap_now(), P.MAGNET, cad_pads(), 0 if OLD else 3000), []
    print("CAD now, gap", round(gap_now(), 3), json.dumps(now, indent=1))
    print("force that reaches the stop, N:", {n: round(float(np.linalg.norm(LOADS[n][1]) * P.STOP / m), 1) for n, m in now["move_mm"].items()})
    if not OLD:
        for mag, gap in product(((1.5, 0.5), (1.5, 1.0), (2.0, 0.5), (2.0, 1.0), (1.0, 1.0)), (0.5, 0.55, 0.6, 0.7, 0.85, 1.0)):
            r = design(CHIP, gap, mag, cad_pads(), 200)
            res.append(dict(gap=gap, magnet=mag, **r))
            print(gap, mag, {k: r[k] for k in ("rest_mT", "peak_mT", "builds", "noise_mN_30_frames", "steel_N", "evenness")}, flush=True)
    (HERE / ("out/wrench.json" if OLD else "out_full/wrench.json")).write_text(json.dumps({"cad": now, "sweep": res}, indent=1), newline="\n")
