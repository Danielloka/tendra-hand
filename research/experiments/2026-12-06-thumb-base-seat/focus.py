"""Second pass: keep the bearings in the palm, and keep the pad pinches off the rotation stop.

Run: uv run python -u research/experiments/2026-12-06-thumb-base-seat/focus.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import search as S  # noqa: E402

# (name, theta from the fingers, phi, twist, P)
# phi -90 = straight out of the palm. The current axis is 44° / -54°.
# z stays near 38: at 45° the bearing stack reaches ~21 mm back toward the wrist,
# so a lower centre puts the bore through the palm base into the wrist gap.
CANDIDATES = [
    ("face 45", 45.0, -90.0, 18.0, (5.0, 10.0, 38.0)),
    ("face radial", 45.0, -75.0, 12.0, (6.0, 10.0, 38.0)),
    ("face 50", 50.0, -80.0, 16.0, (5.0, 9.0, 36.0)),
    ("pinch high", 42.0, -65.0, 10.0, (7.0, 11.0, 40.0)),
]


def a1_of(th, ph, name):
    if th is None:
        return S.A1_0
    return S.a1_of(th, ph)


def index_clearance(P, a1):
    """Gap from the housing surface to a straight stand-in for the index sheaths."""
    zb = S.palm.socket_bottom_z("index")
    x = S.palm.FINGER_ABD["index"][0]
    p0 = np.array([x, 19.0, zb])
    cell = np.array(S.palm_cell(2, 4))  # index block is C-back, near the thumb column
    samples = [p0 * (1 - t) + cell * t for t in np.linspace(0, 1, 12)]
    a, b = P - 32.0 * a1, P - 12.0 * a1
    ab = b - a
    gap = 99.0
    for q in samples:
        t = float(np.clip(np.dot(q - a, ab) / np.dot(ab, ab), 0, 1))
        gap = min(gap, np.linalg.norm(q - (a + t * ab)) - S.HOUSING_R)
    return float(gap)


def main():
    print(f"{'pose':<22} {'score':>6} {'pack':>6} {'rot used':>10}  pads (mm/deg)                 key   base  proud front")
    ranked = []
    for name, th, ph, tw, P in CANDIDATES:
        P = np.array(P, float)
        a1 = a1_of(th, ph, name)
        td = S.place(a1, tw, P)
        ev = S.refine(td)
        pk = S.packaging(P, S.K.unit(a1))
        rots = [ev[n]["q"][0] for n in ("index", "middle", "ring", "little", "tip", "key")]
        rots.append(ev["little_base"]["q"][0])
        margin = min(r - (-31) for r in rots)  # degrees clear of the open stop
        # Pinches parked on the stop are not a usable grasp.
        stop = sum(12.0 for r in rots[:4] if r <= -29)
        score = S.refine_cost(ev) + 0.7 * pk["pack"] + stop
        pads = " ".join(f"{ev[n]['dist']:.1f}/{ev[n]['angle']:.0f}@{ev[n]['q'][0]:.0f}" for n in S.FINGERS)
        print(f"{name:<22} {score:6.1f} {pk['pack']:6.1f} {min(rots):5.0f}..{max(rots):4.0f}  {pads}")
        print(f"    key {ev['key']['dist']:.1f}@{ev['key']['q'][0]:.0f}  base {ev['little_base']['dist']:.1f}"
              f"@{ev['little_base']['q'][0]:.0f}  proud {pk['proud_x']:.1f} front {pk['in_front']:.1f} "
              f"back {pk['out_back']:.1f} wrist {pk['into_wrist']:.1f} sweep {pk['sweep_eat']:.2f} "
              f"straddle {pk['straddle']:.2f} buried {pk['buried']:.2f}")
        ranked.append((score, name, P, a1, tw, ev, pk, td))
        sheath = index_clearance(P, S.K.unit(a1))
        print(f"    index-sheath clearance {sheath:.1f} mm (housing surface to the index socket line)")
    ranked.sort(key=lambda r: r[0])
    best = ranked[0]
    print("\nBest:", best[1], "P", [round(float(x), 1) for x in best[2]],
          "a1", [round(float(x), 3) for x in best[3]], "twist", best[4])
    show = []
    for label, th, ph, tw, P in (
        ("current", None, None, 0.0, S.P_0),
        ("fusion 45°", 45.0, -90.0, 0.0, np.array([6.26, 3.16, 37.42])),
        ("in the palm", 45.0, -90.0, 18.0, np.array([5.0, 10.0, 38.0])),
    ):
        a1 = S.A1_0 if th is None else S.a1_of(th, ph)
        td = S.place(a1, tw, np.array(P, float))
        ev = S.refine(td)
        show.append({"name": label, "td": td, "ev": ev})
    S.draw(show, S.OUT / "seats.png")
    # Housing extent, so the palm outline can be drawn around it.
    P, a1 = best[2], S.K.unit(best[3])
    body = np.vstack([S.ring(P, a1, s, S.HOUSING_R) for s in S.STATIONS])
    print(f"housing x {body[:, 0].min():.1f}..{body[:, 0].max():.1f}  "
          f"y {body[:, 1].min():.1f}..{body[:, 1].max():.1f}  "
          f"z {body[:, 2].min():.1f}..{body[:, 2].max():.1f}")


if __name__ == "__main__":
    main()
