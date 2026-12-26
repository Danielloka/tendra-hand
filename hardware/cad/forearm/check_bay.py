"""Interference check of the bay (out/bay/*.stl): overlap volume of every pair of groups and inside groups.
Run: uv run --no-project --python 3.12 --with trimesh --with manifold3d --with numpy python check_bay.py"""

import itertools
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh

OUT = Path(__file__).resolve().parent / "out" / "bay"
GROUPS = ["servos", "horns", "spools", "idlers", "dowels", "strands", "sheaths", "fan_sheaths", "fan",
          "spine", "frame_A", "frame_B", "beam_A", "beam_B", "plate_bottom", "lane_plate", "transition", "transition_cover", "cover_L", "cover_R", "hatch_AL", "hatch_AR", "hatch_BL", "hatch_BR", "tip_bearings", "cables"]  # fmt: skip
# intended contacts (press fits, seats): reported but not failures
EXPECTED = {("horns", "servos"), ("dowels", "frame_A"), ("dowels", "frame_B"), ("dowels", "idlers"), ("idlers", "strands"),
            ("horns", "spools"), ("spools", "strands"),
            ("servos", "spools"),  # the centre screw threaded into the servo shaft
            ("horns", "horns"),  # the set-screw pins in the horn's threaded holes
            ("spools", "spools"),  # pawl tips resting on a tooth slope (flexure preload, ~1.4 mm3 per spool)
            ("tip_bearings", "cover_L"), ("tip_bearings", "cover_R"),  # bearings pressed into the cover bosses
            ("tip_bearings", "spools"),  # the hat in the bearing's bore (slide fit)
            ("fan_sheaths", "sheaths"),  # each sheath continuing from the bay into the fan
            ("cables", "servos")}  # each cable leaving its grommet (face contact)  # fmt: skip
# Known, not fixed: fan_sheaths|fan_sheaths = 2 mm tubes touching lightly where the fan converges (2026-12-07).


def _tube(p: np.ndarray, r: float, n: int = 32) -> trimesh.Trimesh:
    """One closed tube along a polyline (a ring of n points per polyline point, flat ends)."""
    t = np.gradient(p, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = np.cross(t, [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u, axis=1)[:, None]
    w = np.cross(t, u)
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    v = p[:, None] + r * (np.cos(a)[None, :, None] * u[:, None] + np.sin(a)[None, :, None] * w[:, None])
    m, k = len(p), np.arange(n)
    k1 = (k + 1) % n
    f = [np.c_[i * n + k, i * n + k1, (i + 1) * n + k1] for i in range(m - 1)]
    f += [np.c_[i * n + k, (i + 1) * n + k1, (i + 1) * n + k] for i in range(m - 1)]
    c0, c1 = m * n, m * n + 1
    f += [np.c_[np.full(n, c0), k1, k], np.c_[np.full(n, c1), (m - 1) * n + k, (m - 1) * n + k1]]
    out = trimesh.Trimesh(np.vstack([v.reshape(-1, 3), p[0], p[-1]]), np.vstack(f), process=False)
    if out.volume < 0:
        out.invert()
    assert out.is_volume
    return out


def fan_tubes() -> list[trimesh.Trimesh]:
    """The 32 fan sheaths, each one closed solid, straight from layout.fan_routes. (The exported fan_sheaths.stl is
    ~11 000 loose slivers that manifold rejects: until 2026-12-22 those ~94 000 failed intersections were silently
    counted as 'no overlap'.)"""
    import layout as LY
    import params as P

    s = json.loads((OUT / "summary.json").read_text())
    z0, w = s["bay_frame"]["z_top"], s["wrist_frame"]
    to_world = np.array(P.W) + [0, 0, w["BAY_Z0"]]
    out = []
    for p in LY.fan_routes(LY.slots(), z0, n=161).values():
        top = [p[-1][0], p[-1][1], w["comb_z"] - w["BAY_Z0"]]
        out.append(_tube(np.vstack([p, top]) + to_world, P.TUBE_OD / 2))
    return out


def parts(name):
    if name == "fan_sheaths":
        return fan_tubes()
    m = trimesh.load(OUT / f"{name}.stl")
    ps = list(m.split(only_watertight=False))
    assert all(p.is_volume for p in ps), f"{name}: a piece is not a closed solid, its overlaps can't be computed"
    return ps


def overlap(a, b):
    try:
        v = a.intersection(b, engine="manifold").volume
    except Exception:
        return float("nan")
    return float(v)


def spool_removal() -> dict:
    """Side cover off: does every hub + tensioner slide out past the frames, idlers and dowels? Straight along x while
    on the pins (3 mm), then 0.35 mm toward the middle (y) on its way out. Returns the slots that touch (mm3)."""
    import params as P

    fixed = [p for n in ("frame_A", "frame_B", "idlers", "dowels", "spine", "servos") for p in parts(n)]
    bad = {}
    for sp in parts("spools"):
        c = sp.bounds.mean(axis=0) - P.W
        if np.ptp(sp.bounds[:, 1]) < 15:  # the screws (they come out with the spool or stay in the servo)
            continue
        sx, sy = np.sign(c[0]), np.sign(c[1])
        for lift in [0.5, 1.5, 2.9, *np.arange(3.3, 20.0, 0.7)]:
            m = sp.copy()
            m.apply_translation([sx * lift, -sy * 0.35 if lift > 3 else 0.0, 0.0])
            v = 0.0
            for f in fixed:
                if np.all(np.maximum(m.bounds[0], f.bounds[0]) < np.minimum(m.bounds[1], f.bounds[1])):
                    v += overlap(m, f)
            if not v < 1e-3:
                key = f"x{sx:+.0f} y{sy:+.0f} z{c[2]:.0f}"
                bad[key] = max(bad.get(key, 0.0), round(v, 3))
    return bad


WORKERS = 3  # of the laptop's 4 cores; ~0.5 GB each
CHUNK = 4000  # piece pairs per job
_PARTS: dict = {}


def _load(names):
    for n in names:
        if n not in _PARTS:
            ps = parts(n)
            _PARTS[n] = (ps, np.array([p.bounds for p in ps]))  # bounds: (pieces, 2, 3)
    return _PARTS


def _init():
    _load(GROUPS)


def _job(job):
    g1, g2, pairs = job
    A, B = _PARTS[g1][0], _PARTS[g2][0]
    v = np.array([overlap(A[i], B[j]) for i, j in pairs])
    hit = v > 1e-3
    return g1, g2, float(v[hit].sum()), int(hit.sum()), int(np.isnan(v).sum())


def main(only=None):
    """only: check just the pairs that involve one of these groups. Every pair of pieces whose bounding boxes overlap
    is intersected, spread over WORKERS processes."""
    P = _load(GROUPS)
    jobs = []
    for g1, g2 in itertools.combinations_with_replacement(GROUPS, 2):
        if only and g1 not in only and g2 not in only:
            continue
        A, B = P[g1][1], P[g2][1]
        hit = np.all(np.maximum(A[:, None, 0], B[None, :, 0]) < np.minimum(A[:, None, 1], B[None, :, 1]), axis=2)
        ij = np.argwhere(hit)
        if g1 == g2:
            ij = ij[ij[:, 1] > ij[:, 0]]
        jobs += [(g1, g2, ij[k : k + CHUNK]) for k in range(0, len(ij), CHUNK)]
    res: dict = {}
    failed = 0
    with ProcessPoolExecutor(WORKERS, initializer=_init) as ex:
        for g1, g2, tot, n, nan in ex.map(_job, jobs):
            failed += nan
            if n:
                t0, n0 = res.get(f"{g1}|{g2}", (0.0, 0))
                res[f"{g1}|{g2}"] = (t0 + tot, n0 + n)
    res = {k: (round(t, 3), n) for k, (t, n) in res.items()}
    bad = {k: v for k, v in res.items() if tuple(sorted(k.split("|"))) not in {tuple(sorted(e)) for e in EXPECTED}}
    print(json.dumps(res, indent=1))
    print("UNEXPECTED:", json.dumps(bad, indent=1))
    if not only:
        rem = spool_removal()
        print("SPOOL REMOVAL:", rem or "all 16 slide out")
    if failed:
        raise SystemExit(f"FAILED intersections (not checked): {failed}")
    return bad


if __name__ == "__main__":
    import sys

    main(sys.argv[1:] or None)
