"""Magnet + sensor layout study for the Tendra sensing fingertip (magpylib).

Run:  PYTHONIOENCODING=utf-8 uv run --no-project --with magpylib --with numpy --with matplotlib python sim.py
Writes tables.md and PNG plots next to this file. Units: mm in geometry, mT for fields.
Fingertip frame: X = DIP axis, -Y = palm pad, +Z = toward tip (see hardware/cad/fingertip/README.md).

Geometry convention: the OUTER skin surface is fixed (pad plane y = -9.0, tip surface point on the r5 arc,
normal tilted 30 deg). Each sensor chip sits (gap + magnet length + 1 mm skin cover) below that surface along its
outward normal; the magnet sits 'gap' above the chip top. So a bigger gap = thicker skin, chips deeper in the core.
"""

from __future__ import annotations

import itertools
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import magpylib as magpy
import numpy as np
from scipy.spatial.transform import Rotation as R

OUT = Path(__file__).parent
BR = 1.43  # T, N52 remanence [assumption, typical 1.42-1.48]
HALL_DEPTH = 0.35  # mm below package top [assumption: not found in the datasheet text]
COVER = 1.0  # mm of skin outside the magnet [assumption, lead's baseline]
PAD_SURF_Y = -9.0  # outer pad surface, uncompressed
# Sensor limits at MLX90393 GAIN_SEL=0, RES=0 = 32768 LSB x sensitivity. Sensitivity 0.751 uT/LSB (XY), Z about 1.83x
# coarser (ratio from 0.294/0.161 at GAIN_SEL=7). [datasheet, gain-0 value from an older table revision, +-7 %]
SENS_XY0 = 0.751e-3
GAINS = {
    7: 0.161e-3,
    6: 0.200e-3,
    5: 0.250e-3,
    4: 0.300e-3,
    3: 0.376e-3,
    2: 0.451e-3,
    1: 0.601e-3,
    0: 0.751e-3,
}
ZRATIO = 0.294 / 0.161
LIM_XY, LIM_Z = 32768 * SENS_XY0, 32768 * SENS_XY0 * ZRATIO  # ~24.6 and ~44.9 mT
NOISE_XY, NOISE_Z = 3e-3, 5e-3  # mT RMS [assumption, bench to confirm]
K_SKIN = 70e3 * 36e-6 / 2.5e-3 / 1000  # N/mm, linear Ecoflex 00-30 model [assumption]
N1 = 1.0 / K_SKIN  # mm of compression for 1 N

NAMES = ["m1(-3,10)", "m2(+3,10)", "m3(-3,16)", "m4(+3,16)", "tip"]
XHAT = np.array([1.0, 0, 0])
_nt = np.array([0, -np.sin(np.radians(30)), np.cos(np.radians(30))])
SURF_TIP = np.array(
    [0, -2.5 - 5 * np.sin(np.radians(30)), 20.5 + 5 * np.cos(np.radians(30))]
)  # on the r5 arc
PAD_XZ = [(-3, 10), (3, 10), (-3, 16), (3, 16)]


class Cfg:
    def __init__(self, d=2.0, L=1.0, g=2.5, br=BR):
        self.d, self.L, self.g, self.br = d, L, g, br

    def label(self):
        return f"Ø{self.d:g}x{self.L:g} g{self.g:g}"

    @property
    def depth(self):  # chip top below the outer surface
        return self.g + self.L + COVER


_cache = {}


def sensors(cfg):
    key = (cfg.g, cfg.L)
    if key not in _cache:
        S = []
        for x, z in PAD_XZ:
            S.append(dict(T=np.array([x, PAD_SURF_Y + cfg.depth, z]), n=np.array([0, -1.0, 0])))
        S.append(dict(T=SURF_TIP - cfg.depth * _nt, n=_nt))
        for s in S:
            s["e1"] = XHAT
            s["e2"] = np.cross(s["n"], XHAT)
            s["P"] = s["T"] - HALL_DEPTH * s["n"]
        _cache[key] = S
    return _cache[key]


def rot_z_to(v):
    v = np.asarray(v, float) / np.linalg.norm(v)
    z = np.array([0, 0, 1.0])
    c = np.cross(z, v)
    if np.linalg.norm(c) < 1e-9:
        return R.identity() if v[2] > 0 else R.from_euler("x", 180, degrees=True)
    return R.from_rotvec(c / np.linalg.norm(c) * np.arccos(np.clip(z @ v, -1, 1)))


def mag_specs(cfg, signs, disp=None, sx=None, sz=None):
    disp = np.zeros(5) if disp is None else np.asarray(disp, float)
    sx = np.zeros(5) if sx is None else np.asarray(sx, float)
    sz = np.zeros(5) if sz is None else np.asarray(sz, float)
    out = []
    for i, s in enumerate(sensors(cfg)):
        c = s["T"] + (cfg.g + cfg.L / 2 - disp[i]) * s["n"] + sx[i] * s["e1"] + sz[i] * s["e2"]
        out.append((c, s["n"].copy(), signs[i]))
    return out


def build(specs, cfg):
    return [
        magpy.magnet.Cylinder(
            position=tuple(c),
            orientation=rot_z_to(a),
            dimension=(cfg.d, cfg.L),
            polarization=(0, 0, sg * cfg.br),
        )
        for c, a, sg in specs
    ]


def field(mags, pts):
    """B in mT at points (N,3)."""
    return 1000 * np.asarray(magpy.getB(mags, np.asarray(pts, float), sumup=True)).reshape(-1, 3)


def spts(cfg):
    return np.array([s["P"] for s in sensors(cfg)])


def chip_comps(cfg, B):
    out = np.zeros((5, 3))
    for i, s in enumerate(sensors(cfg)):
        out[i] = [B[i] @ s["e1"], B[i] @ s["e2"], B[i] @ s["n"]]
    return out


def sens_field(cfg, signs, **kw):
    return field(build(mag_specs(cfg, signs, **kw), cfg), spts(cfg))


def sat_ratio(comps, scale=1.0):
    r = np.abs(comps) / (np.array([LIM_XY, LIM_XY, LIM_Z]) * scale)
    return r.max(axis=1)


def reflect_specs(specs, p0, u):
    """Image of magnets in an infinite mu->inf plane through p0 with normal u.
    Rule: mirror the geometry and FLIP the polarity sign (image carries OPPOSITE magnetic charge)."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    return [(c - 2 * ((c - p0) @ u) * u, a - 2 * (a @ u) * u, -sg) for c, a, sg in specs]


def fmt(a, nd=1):
    return f"{a:.{nd}f}"


def sg(*s):
    return np.array(s, float)


NAMED = {
    "A all same": sg(1, 1, 1, 1, 1),
    "B checker, tip=m4": sg(1, -1, -1, 1, 1),
    "C rows alternate, tip opp. top row": sg(1, 1, -1, -1, 1),
    "D columns alternate, tip=+": sg(1, -1, 1, -1, 1),
}
CHK = NAMED["B checker, tip=m4"]
ALL16 = [np.array([1, *t], float) for t in itertools.product([1, -1], repeat=4)]

tables = []


def T(title, header, rows, note=""):
    s = f"\n#### {title}\n\n| " + " | ".join(header) + " |\n|" + "---|" * len(header) + "\n"
    for r in rows:
        s += "| " + " | ".join(str(x) for x in r) + " |\n"
    if note:
        s += f"\n{note}\n"
    tables.append(s)
    print(s)


# ================================================================= helpers for far field
def farfield_pts(cfg, signs, r, n=240):
    """Points whose distance to the NEAREST magnet centre is r, in n directions from the tip centre."""
    cents = np.array([c for c, _, _ in mag_specs(cfg, signs)])
    k = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * k / n)
    th = np.pi * (1 + 5**0.5) * k
    dirs = np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)
    c0 = cents.mean(0)
    pts = []
    for d in dirs:
        lo, hi = 0.0, r + 40
        for _ in range(40):
            mid = (lo + hi) / 2
            if np.min(np.linalg.norm(cents - (c0 + mid * d), axis=1)) < r:
                lo = mid
            else:
                hi = mid
        pts.append(c0 + hi * d)
    return np.array(pts)


def moment(cfg, signs):
    V = np.pi * (cfg.d / 2) ** 2 * cfg.L * 1e-9
    return sum(
        s_ * cfg.br / (4e-7 * np.pi) * V * ax["n"] for s_, ax in zip(signs, sensors(cfg))
    )  # A m^2


# ================================================================= pinch helpers
def tip2_specs(cfg, signs2, comp, dx=0.0, dz=0.0):
    out = []
    c0 = 2 * (
        PAD_SURF_Y + comp
    )  # tip-2 frame: y -> -y + c0 puts its (compressed) surface on the contact plane
    for c, a, s in mag_specs(cfg, signs2, disp=[comp] * 5):
        out.append(
            (np.array([-c[0] + dx, -c[1] + c0, c[2] + dz]), np.array([-a[0], -a[1], a[2]]), s)
        )
    return out


def pinch(cfg, s1, s2, comp=1.0, dx=0.0, dz=0.0):
    sp1 = mag_specs(cfg, s1, disp=[comp] * 5)
    base = field(build(sp1, cfg), spts(cfg))
    both = field(build(sp1 + tip2_specs(cfg, s2, comp, dx, dz), cfg), spts(cfg))
    return chip_comps(cfg, both - base)


def mirror_x(s):
    return np.array([s[1], s[0], s[3], s[2], s[4]])


OFFS = [(0, 0), (3, 0), (-3, 0), (0, 3), (0, -3), (3, 3), (-3, -3), (3, -3), (-3, 3)]


def pinch_stats(cfg, s1, s2):
    norms = np.array([np.linalg.norm(pinch(cfg, s1, s2, 1.0, dx, dz), axis=1) for dx, dz in OFFS])
    return norms.max(), (norms.max(0) - norms.min(0)).max()  # worst, spread (cannot be tared)


# ================================================================= steel helpers
def steel_case(cfg, signs, p0, u, comp=0.0):
    sp = mag_specs(cfg, signs, disp=[comp] * 5)
    base = field(build(sp, cfg), spts(cfg))
    with_s = field(build(sp + reflect_specs(sp, np.array(p0, float), u), cfg), spts(cfg))
    return chip_comps(cfg, with_s - base)


def signal_1N(cfg, signs):
    return np.linalg.norm(sens_field(cfg, signs, disp=[N1] * 5) - sens_field(cfg, signs), axis=1)


def xtalk_matrix(cfg, signs, delta=1.0):
    base = sens_field(cfg, signs)
    M = np.zeros((5, 5))
    for i in range(5):
        d = np.zeros(5)
        d[i] = delta
        M[i] = np.linalg.norm(sens_field(cfg, signs, disp=d) - base, axis=1)
    return M


# ================================================================= sections
def section_baseline(cfg, tag):
    rows = []
    for nm, sgn in NAMED.items():
        comps = chip_comps(cfg, sens_field(cfg, sgn))
        sr = sat_ratio(comps)
        for i in range(5):
            rows.append(
                [
                    nm if i == 0 else "",
                    NAMES[i],
                    *[fmt(v) for v in comps[i]],
                    fmt(100 * sr[i], 0) + " %",
                ]
            )
    T(
        f"1 [{tag}]. Rest field at each sensor, {cfg.label()} N52 [sim]",
        ["polarity", "sensor", "B_x mT", "B_inplane mT", "B_normal mT", "% of range used (gain 0)"],
        rows,
        f"All 5 magnets present. Range used = max over axes of |B|/limit; limits at GAIN_SEL=0, RES=0: XY ±{LIM_XY:.1f} mT, "
        f"Z ±{LIM_Z:.1f} mT [datasheet-derived]. 'normal' = chip Z axis (chip faces its magnet).",
    )

    # normal press, one at a time and together
    rows = []
    for dd in sorted({0, 0.5, 1.0, 1.5, 1.8, 2.0, 2.5, round(cfg.g - 0.5, 2)}):
        one = chip_comps(cfg, sens_field(cfg, CHK, disp=[dd, 0, 0, 0, 0]))
        alln = chip_comps(cfg, sens_field(cfg, CHK, disp=[dd] * 5))
        rows.append(
            [
                f"{dd:g}",
                fmt(abs(one[0][2])),
                fmt(100 * sat_ratio(one).max(), 0) + " %",
                fmt(np.abs(alln[:, 2]).max()),
                fmt(100 * sat_ratio(alln).max(), 0) + " %",
            ]
        )
    T(
        f"2 [{tag}]. Normal press, checkerboard B, {cfg.label()} [sim]",
        [
            "press mm",
            "m1 alone: |B_n| at own sensor mT",
            "range used",
            "all 5 pressed: max |B_n| mT",
            "range used",
        ],
        rows,
        "Above 100 % the sensor saturates at gain 0 (clipped, still monotone but no longer linear).",
    )
    M = xtalk_matrix(cfg, CHK)
    T(
        f"2c [{tag}]. Crosstalk matrix: |dB| mT at sensor (column) when ONE magnet (row) moves 1 mm toward its chip [sim]",
        ["pressed \\ sensor", *NAMES],
        [[NAMES[i], *[fmt(M[i, j], 2) for j in range(5)]] for i in range(5)],
        "Field is linear in each magnet's moment, so this matrix does NOT depend on the polarity pattern (only signs flip).",
    )


def section_shear(cfg, tag):
    rows = []
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for i in [0, 4]:
        for axis in ["x", "z"]:
            pos = np.linspace(0, 1.0, 11)
            res = []
            for p in pos:
                s = np.zeros(5)
                s[i] = p
                d = np.zeros(5)
                d[i] = 0.2
                res.append(
                    chip_comps(
                        cfg,
                        sens_field(cfg, CHK, disp=d, **({"sx": s} if axis == "x" else {"sz": s})),
                    )[i]
                )
            res = np.array(res)
            s0 = (res[1] - res[0]) / (pos[1] - pos[0])
            sa = (res[-1] - res[0]) / 1.0
            rows.append(
                [
                    NAMES[i],
                    "X" if axis == "x" else "Z / tangent",
                    *[fmt(v, 2) for v in s0],
                    *[fmt(v, 2) for v in sa],
                    fmt(NOISE_XY * 1000 / abs(s0[0 if axis == "x" else 1]) * 1000 / 1000, 2),
                ]
            )
            for c, lab in enumerate(["x", "in-plane", "normal"]):
                ax[0 if axis == "x" else 1].plot(
                    pos, res[:, c] - res[0, c], label=f"{NAMES[i]} {lab}"
                )
    for a, t in zip(ax, ["magnet moves along X", "magnet moves along Z / tangent"]):
        a.set(
            xlabel="shear (mm)",
            ylabel="change in B at own sensor (mT)",
            title=f"{t} (0.2 mm pressed), {cfg.label()}",
        )
        a.legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(OUT / "fig3_shear.png", dpi=130)
    plt.close(fig)
    T(
        f"3 [{tag}]. Shear sensitivity at the own sensor, 0.2 mm pressed, {cfg.label()}, one magnet moving [sim]",
        [
            "magnet",
            "shear dir",
            "dBx/dmm @0",
            "dB_inpl/dmm @0",
            "dBn/dmm @0",
            "dBx avg 0-1 mm",
            "dB_inpl avg",
            "dBn avg",
            "1-sigma resolution µm (3 µT noise)",
        ],
        rows,
        "mT per mm. Noise is an [assumption] (3 µT RMS in-plane, 5 µT on Z at gain 0, fast filter). The magnitude is the same for any "
        "polarity pattern (single-magnet effect); neighbours add at most the ~2 % crosstalk of table 2c.",
    )


def section_far(cfg, tag):
    rows = []
    for nm, sgn in NAMED.items():
        mags = build(mag_specs(cfg, sgn), cfg)
        row = [nm, fmt(np.linalg.norm(moment(cfg, sgn)) * 1e3, 2)]
        for r in [10, 20, 30]:
            B = np.linalg.norm(field(mags, farfield_pts(cfg, sgn, r)), axis=1)
            row += [fmt(B.max() * 1000, 0), fmt(B.mean() * 1000, 0)]
        # neighbouring finger: x = +-20 mm, over the volume a neighbour sensor could occupy
        pts = [[sx, y, z] for sx in (20, -20) for y in (-8, -4, 0, 4, 8) for z in (6, 12, 18, 24)]
        row.append(fmt(np.linalg.norm(field(mags, pts), axis=1).max() * 1000, 0))
        rows.append(row)
    T(
        f"4 [{tag}]. Far field of one fingertip (5 magnets), {cfg.label()} [sim]",
        [
            "polarity",
            "net moment mA·m²",
            "10 mm max µT",
            "10 mm mean",
            "20 mm max µT",
            "20 mm mean",
            "30 mm max µT",
            "30 mm mean",
            "neighbour finger (20 mm in X) max µT",
        ],
        rows,
        "Distances are measured from the nearest magnet centre. One Ø2x1 N52 magnet has a moment of 3.6 mA·m². For comparison the Earth's field is ~50 µT.",
    )
    fig, ax = plt.subplots(figsize=(6, 4))
    rr = np.array([8, 10, 15, 20, 30, 40])
    for nm, sgn in NAMED.items():
        mags = build(mag_specs(cfg, sgn), cfg)
        ax.loglog(
            rr,
            [
                np.linalg.norm(field(mags, farfield_pts(cfg, sgn, r, 120)), axis=1).max() * 1000
                for r in rr
            ],
            "o-",
            ms=3,
            label=nm,
        )
    ax.axhline(50, color="gray", ls=":", label="Earth field")
    ax.set(
        xlabel="distance from nearest magnet (mm)",
        ylabel="max |B| (µT)",
        title=f"Far field by polarity, {cfg.label()}",
    )
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "fig4_farfield.png", dpi=130)
    plt.close(fig)


def section_pinch(cfg, tag):
    rows = []
    for nm, s1 in NAMED.items():
        for pn, s2 in [("same pattern", s1), ("inverted", -s1), ("x-mirrored", mirror_x(s1))]:
            w, sp_ = pinch_stats(cfg, s1, s2)
            rows.append([nm if pn == "same pattern" else "", pn, fmt(w, 2), fmt(sp_, 2)])
    T(
        f"5a [{tag}]. Pinch (other tip pad-to-pad, both skins 1 mm compressed), same pattern family on both tips, {cfg.label()} [sim]",
        [
            "our polarity",
            "other tip",
            "worst extra |B| over ±3 mm offsets, mT",
            "spread over offsets, mT (cannot be tared)",
        ],
        rows,
        "Other tip = identical hardware rotated 180° about Z (its X is mirrored). Offsets = 9 shifts of the other tip in X and Z (0, ±3 mm). "
        "Global polarity inversion of the other tip only flips signs, so 'inverted' equals 'same' in magnitude by linearity.",
    )
    # cross pairs: our pattern x partner pattern from all 16
    rows = []
    best = {}
    for nm, s1 in NAMED.items():
        res = []
        for s2 in ALL16:
            w, sp_ = pinch_stats(cfg, s1, s2)
            res.append((sp_, w, "".join("+" if v > 0 else "-" for v in s2)))
        res.sort()
        best[nm] = res
        rows.append(
            [
                nm,
                f"{res[0][2]}: spread {res[0][0]:.2f}, worst {res[0][1]:.2f}",
                f"{res[1][2]}: {res[1][0]:.2f}, {res[1][1]:.2f}",
                f"{res[-1][2]}: {res[-1][0]:.2f}, {res[-1][1]:.2f}",
            ]
        )
    T(
        f"5b [{tag}]. Best and worst partner patterns for the other tip (all 16, sorted by spread, mT) {cfg.label()} [sim]",
        ["our polarity", "best partner (spread, worst)", "second best", "worst partner"],
        rows,
        "Pattern letters = (m1 m2 m3 m4 tip), '+' = N pole pointing out of the skin.",
    )
    return best


def section_steel(cfg, tag):
    sig1 = {nm: signal_1N(cfg, sgn) for nm, sgn in NAMED.items()}
    rows = []
    for nm, sgn in NAMED.items():
        e_pad = np.linalg.norm(steel_case(cfg, sgn, [0, PAD_SURF_Y, 0], [0, 1, 0]), axis=1)
        e_pad1 = np.linalg.norm(
            steel_case(cfg, sgn, [0, PAD_SURF_Y + N1, 0], [0, 1, 0], comp=N1), axis=1
        )
        e_tip = np.linalg.norm(steel_case(cfg, sgn, SURF_TIP, _nt), axis=1)
        rows.append(
            [
                nm,
                fmt(e_pad[:4].max(), 2),
                fmt(100 * (e_pad[:4] / sig1[nm][:4]).max(), 0) + " %",
                fmt(e_pad1[:4].max(), 2),
                fmt(100 * (e_pad1[:4] / sig1[nm][:4]).max(), 0) + " %",
                fmt(e_tip.max(), 2),
                fmt(100 * (e_tip / sig1[nm]).max(), 0) + " %",
                fmt(sig1[nm][:4].min(), 1),
            ]
        )
    T(
        f"6 [{tag}]. Steel plate touching the skin, {cfg.label()} [sim]",
        [
            "polarity",
            "pad plate at 0 N: false |dB| mT",
            "= % of a 1 N press",
            "pad plate while pressed 1 N: false |dB| mT",
            "= % of 1 N",
            "tip plate (normal to tip axis) at 0 N: mT",
            "= % of 1 N",
            "1 N signal mT",
        ],
        rows,
        f"Image rule: a mu->infinity half-space acts like an electrostatic conductor for magnetic charge, so the image of a magnet is its mirror "
        f"with the polarity sign FLIPPED (opposite charge; the same-sign rule belongs to mu->0). Equivalent: normal moment component kept, tangential component reversed. "
        f"1 N = {N1:.2f} mm of compression with k = {K_SKIN:.2f} N/mm (Ecoflex 00-30, E 70 kPa, 6x6 mm taxel, 2.5 mm layer) [assumption]. "
        "Real steel (finite mu, thin sheet, saturating) gives equal or smaller values, so this is an upper bound.",
    )
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    dist = np.array([0, 0.5, 1, 2, 3, 4, 6, 8, 12, 16])
    for nm, sgn in NAMED.items():
        y = [
            np.linalg.norm(
                steel_case(cfg, sgn, [0, PAD_SURF_Y - dd, 0], [0, 1, 0])[:4], axis=1
            ).max()
            for dd in dist
        ]
        ax.semilogy(dist, y, "o-", ms=3, label=nm)
    ax.axhline(sig1["B checker, tip=m4"][:4].min(), color="gray", ls="--", label="1 N press signal")
    ax.axhline(NOISE_Z * 3, color="k", ls=":", label="3x noise")
    ax.set(
        xlabel="steel plate distance from skin surface (mm)",
        ylabel="false |dB| at worst pad sensor (mT)",
        title=f"Steel plate in front of the pad, {cfg.label()}",
    )
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "fig5_steel.png", dpi=130)
    plt.close(fig)

    # reference sensor, deep in the core
    REF = np.array([0.0, 3.0, 13.0])
    rows = []
    for nm, sgn in NAMED.items():
        sp = mag_specs(cfg, sgn)
        pts = np.vstack([spts(cfg), REF])
        rest = np.linalg.norm(field(build(sp, cfg), [REF])[0])
        dB = field(
            build(sp + reflect_specs(sp, np.array([0, PAD_SURF_Y, 0.0]), [0, 1, 0]), cfg), pts
        ) - field(build(sp, cfg), pts)
        nref, npad = np.linalg.norm(dB[5]), np.linalg.norm(dB[:4], axis=1).max()
        rows.append(
            [
                nm,
                fmt(rest * 1000, 0),
                fmt(nref * 1000, 0),
                fmt(npad, 2),
                fmt(100 * nref / npad, 1) + " %",
            ]
        )
    T(
        f"6b [{tag}]. Reference sensor at (0, +3, 13): what it sees [sim]",
        [
            "polarity",
            "own magnets at rest, µT",
            "touching steel plate (pad), false µT",
            "worst pad sensor, same plate, mT",
            "reference / pad sensor",
        ],
        rows,
        "The steel disturbance is the field of the magnets' own images, strong at the pad, weak 10 mm deeper. The reference would cancel a UNIFORM outside "
        "field (earth, far magnets) but only sees a few percent of the steel effect.",
    )


def section_enum(cfg, tag):
    rows = []
    for s in ALL16:
        tagp = "".join("+" if v > 0 else "-" for v in s)
        mags = build(mag_specs(cfg, s), cfg)
        ff = np.linalg.norm(field(mags, farfield_pts(cfg, s, 20, 120)), axis=1).max() * 1000
        e = np.linalg.norm(steel_case(cfg, s, [0, PAD_SURF_Y, 0], [0, 1, 0]), axis=1)
        st = (e[:4] / signal_1N(cfg, s)[:4]).max()
        sp_ = max(pinch_stats(cfg, s, s2)[1] for s2 in (s, mirror_x(s)))
        rest = np.linalg.norm(sens_field(cfg, s), axis=1).max()
        rows.append((st, [tagp, fmt(ff, 0), fmt(100 * st, 1) + " %", fmt(sp_, 2), fmt(rest, 1)]))
    rows.sort(key=lambda r: r[0])
    T(
        f"7 [{tag}]. All 16 polarity patterns (m1 m2 m3 m4 tip), sorted by steel false signal, {cfg.label()} [sim]",
        [
            "pattern",
            "20 mm far field µT",
            "steel (pad) % of 1 N",
            "pinch spread mT (same-pattern partner)",
            "max rest |B| mT",
        ],
        [r for _, r in rows],
    )


# ================================================================= grids
def section_grid():
    rows = []
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ds = np.linspace(0, 2.5, 26)
    for d, L in [(2, 1), (3, 1), (2, 2), (3, 1.5)]:
        for g in [2.0, 2.5, 3.0, 3.5]:
            cfg = Cfg(d, L, g)
            r0 = chip_comps(cfg, sens_field(cfg, CHK))
            pk15 = chip_comps(cfg, sens_field(cfg, CHK, disp=[1.5] * 5))
            pkmax = chip_comps(cfg, sens_field(cfg, CHK, disp=[g - 0.5] * 5))
            bn = lambda dd: abs(chip_comps(cfg, sens_field(cfg, CHK, disp=[dd] * 5))[0][2])  # noqa: E731
            sens = (bn(0.6) - bn(0.4)) / 0.2
            pm = 0.0
            while pm < g - 0.3 and bn(pm + 0.05) < 0.9 * LIM_Z:
                pm += 0.05
            rows.append(
                [
                    cfg.label(),
                    fmt(np.abs(r0[:4, 2]).max()),
                    fmt(100 * sat_ratio(r0).max(), 0) + " %",
                    fmt(np.abs(pk15[:, 2]).max()),
                    fmt(100 * sat_ratio(pk15).max(), 0) + " %",
                    fmt(100 * sat_ratio(pkmax).max(), 0) + " %",
                    fmt(sens, 1),
                    fmt(pm, 2),
                    fmt(cfg.depth, 1),
                ]
            )
        # curves at gap 3.5 and 2.5
    for g, a in [(2.5, ax[0]), (3.5, ax[1])]:
        for d, L in [(2, 1), (3, 1), (2, 2), (3, 1.5)]:
            cfg = Cfg(d, L, g)
            a.plot(
                ds[ds < g - 0.4],
                [
                    abs(chip_comps(cfg, sens_field(cfg, CHK, disp=[dd] * 5))[0][2])
                    for dd in ds[ds < g - 0.4]
                ],
                label=cfg.label(),
            )
        a.axhline(LIM_Z, color="r", ls="--", label="Z limit, gain 0")
        a.set(
            xlabel="all magnets pressed (mm)",
            ylabel="|B_normal| at m1 sensor (mT)",
            title=f"gap {g} mm",
        )
        a.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "fig2_size_gap.png", dpi=130)
    plt.close(fig)
    T(
        "2a. Size and gap grid, checkerboard B, all 5 magnets pressed together [sim]",
        [
            "magnet, gap",
            "rest |B_n| pad mT",
            "rest range used",
            "peak |B_n| at 1.5 mm press mT",
            "range used at 1.5 mm",
            "range used at (gap-0.5) mm",
            "dB/dmm at 0.5 mm press",
            "max press for 90 % of Z range, mm",
            "skin thickness above chip mm",
        ],
        rows,
        "Gain 0, RES 0 limits (Z ±44.9 mT). 'gap-0.5' = magnet pressed to 0.5 mm from the chip top (practical stop). >100 % = saturated. "
        "Skin thickness = gap + magnet length + 1 mm cover.",
    )


def fig_normal(cfg):
    ds = np.linspace(0, cfg.g - 0.5, 20)
    curve = np.array([chip_comps(cfg, sens_field(cfg, CHK, disp=[dd] * 5)) for dd in ds])
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for i in range(5):
        ax[0].plot(ds, np.abs(curve[:, i, 2]), label=NAMES[i])
        ax[1].plot(ds, np.abs(curve[:, i, 0]), label=NAMES[i] + " x")
        ax[1].plot(ds, np.abs(curve[:, i, 1]), "--", label=NAMES[i] + " in-plane")
    ax[0].axhline(LIM_Z, color="r", ls="--", label="Z limit gain 0")
    ax[1].axhline(LIM_XY, color="r", ls="--", label="XY limit gain 0")
    ax[0].set(
        xlabel="compression of all magnets (mm)",
        ylabel="|B| chip normal axis (mT)",
        title=f"Normal axis, {cfg.label()}, checker B",
    )
    ax[1].set(
        xlabel="compression (mm)",
        ylabel="|B| in-plane axes (mT)",
        title="In-plane axes (symmetric, small)",
    )
    ax[0].legend(fontsize=7)
    ax[1].legend(fontsize=5)
    fig.tight_layout()
    fig.savefig(OUT / "fig1_normal_press.png", dpi=130)
    plt.close(fig)


def section_gain(cfg):
    rows = []
    STOP = cfg.g - 1.7
    pk = np.abs(chip_comps(cfg, sens_field(cfg, CHK, disp=[STOP] * 5)))
    pk15 = np.abs(chip_comps(cfg, sens_field(cfg, CHK, disp=[1.5] * 5)))
    for gs, sx in GAINS.items():
        limxy, limz = 32768 * sx, 32768 * sx * ZRATIO
        ok = (pk[:, :2] < 0.95 * limxy).all() and (pk[:, 2] < 0.95 * limz).all()
        rows.append(
            [
                gs,
                fmt(sx * 1000, 3),
                fmt(sx * 1000 * ZRATIO, 3),
                fmt(limxy, 1),
                fmt(limz, 1),
                fmt(100 * max(pk15[:, :2].max() / limxy, pk15[:, 2].max() / limz), 0) + " %",
                fmt(100 * max(pk[:, :2].max() / limxy, pk[:, 2].max() / limz), 0) + " %",
                "yes" if ok else "no",
            ]
        )
    T(
        f"9. MLX90393 GAIN_SEL choice (RES=0), {cfg.label()}, checker B [sim + datasheet]",
        [
            "GAIN_SEL",
            "XY µT/LSB",
            "Z µT/LSB",
            "XY full scale mT",
            "Z full scale mT",
            "range used at 1.5 mm press",
            f"range used at {STOP:g} mm press (hard stop 1.7 mm above chip)",
            "fits (<95 %)?",
        ],
        rows,
        "Sensitivities are from the Melexis table (0.161 µT/LSB at GAIN_SEL=7; the others are the table values as I remember them, ±7 %: check with the real datasheet). "
        "Z ≈ 1.83x coarser than XY. Full scale = 32768 LSB x sensitivity. RES=0 keeps the 16-bit full scale; RES 1-3 lower the range further.",
    )


def main():
    BASE = Cfg(2, 1, 2.5)
    REC = Cfg(2, 1, 3.5)
    section_grid()
    for cfg, tag in [(BASE, "baseline"), (REC, "recommended")]:
        section_baseline(cfg, tag)
    fig_normal(REC)
    section_shear(REC, "recommended")
    section_shear(BASE, "baseline") if False else None
    for cfg, tag in [(BASE, "baseline"), (REC, "recommended")]:
        if cfg is REC:
            section_far(cfg, "same for every gap: magnet positions are fixed by the surface")
        section_pinch(cfg, tag)
        section_steel(cfg, tag)
    section_enum(REC, "recommended")
    section_gain(REC)

    # steel distance table + TMAG5273
    rows = []
    for dd in [0, 1, 2, 4, 6, 8, 12, 16, 24]:
        row = [dd]
        for nm in ["A all same", "B checker, tip=m4"]:
            row.append(fmt(np.linalg.norm(steel_case(REC, NAMED[nm], [0, PAD_SURF_Y - dd, 0], [0, 1, 0])[:4], axis=1).max() * 1000, 0))
        rows.append(row)
    T("6c [recommended]. Steel plate in front of the pad: false |dB| (µT) at the worst pad sensor vs distance from the skin, Ø2x1 g3.5 [sim]",
      ["distance mm", "A all same µT", "B checker µT"], rows, "3x noise is about 15 µT (assumption), 1 N press is about 9400 µT.")
    rows = []
    for dd in [0, 1.0, 1.5, 1.8, 2.0]:
        pk = np.abs(chip_comps(REC, sens_field(REC, CHK, disp=[dd] * 5)))
        rows.append([dd, fmt(pk[:, 2].max()), fmt(pk[:, :2].max()), fmt(100 * max(pk.max() / 40, 0), 0) + " %", fmt(100 * pk.max() / 80, 0) + " %", fmt(100 * pk.max() / 133, 0) + " %"])
    T("9b [recommended]. If the TMAG5273 is used instead: peak axis field vs its ranges [sim + datasheet]",
      ["press mm", "max normal mT", "max in-plane mT", "of ±40 mT (A1)", "of ±80 mT (A1)", "of ±133 mT (A2)"], rows,
      "TMAG5273 A1: ±40 / ±80 mT, A2: ±133 / ±266 mT, same range on all three axes (TI datasheet SLYS045).")
    # chip positions the CAD needs
    rows = []
    for cfg in [BASE, REC]:
        for nm, s in zip(NAMES, sensors(cfg)):
            m = s["T"] + (cfg.g + cfg.L / 2) * s["n"]
            rows.append(
                [
                    cfg.label(),
                    nm,
                    ", ".join(fmt(v, 2) for v in s["T"]),
                    ", ".join(fmt(v, 2) for v in m),
                    ", ".join(fmt(v, 3) for v in s["n"]),
                ]
            )
    T(
        "10. Positions for the CAD (fingertip frame, mm) [sim geometry]",
        ["config", "sensor", "chip top centre", "magnet centre", "outward normal"],
        rows,
        "Outer pad surface fixed at y = -9.0; tip surface point at (0, -5.0, 24.83) with normal (0, -0.5, 0.866); chip top = surface - (gap + L + 1 mm cover) along the normal.",
    )
    (OUT / "tables.md").write_text("".join(tables), encoding="utf-8")
    print("done")


if __name__ == "__main__":
    main()
