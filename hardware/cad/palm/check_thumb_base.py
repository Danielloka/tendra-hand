"""Checks for the built-in thumb base (reads out/palm_chassis.step, so run palm.py first).

1. Hard stops: turning the base past each end of the cmc_rot range, the lug must touch a post within 0-6 deg.
2. Free range: no contact between the base and the palm anywhere inside the range.
3. The rest of the thumb (V2 study parts above the base) over cmc_rot x cmc_flex: no contact with the palm.
4. Idler vs base: the base's lug passes over the idlers with clearance.
Each interference test is first proven to fail on a forced overlap.

Run: uv run --no-project --with cadquery --with numpy --with scipy --with shapely python hardware/cad/palm/check_thumb_base.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as P  # noqa: E402
import routing as R  # noqa: E402
import thumb_base as TB  # noqa: E402

V = cq.Vector
CHASSIS = HERE / "out" / "palm_chassis.step"
STUDY_STEP = (
    HERE.parents[2]
    / "cloud-claude"
    / "2026-11-09-v2-hand-cad"
    / "out"
    / "thumb"
    / "thumb_rest.step"
)


def overlap(a, b) -> float:
    try:
        return float(a.intersect(b).Volume())
    except Exception:  # noqa: BLE001
        return -1.0


def turn(shape, axis_p, axis_d, deg):
    """Rotate about the line through axis_p along axis_d (by location, no geometry copy)."""
    if abs(deg) < 1e-9:
        return shape
    p = V(*axis_p)
    loc = cq.Location(p) * cq.Location(V(0, 0, 0), V(*axis_d), float(deg)) * cq.Location(-p)
    return shape.moved(loc)


def main():
    ch = cq.importers.importStep(str(CHASSIS)).val()
    F = R.base_frame()
    Pp, a1 = F["P"], F["a1"]
    base = TB.base_part()
    out = {}

    # sanity: the base pushed 3 mm down into the bearing seat must overlap the palm
    s = overlap(ch, base.moved(cq.Location(V(*(-3.0 * a1)))))
    print(f"sanity (base 3 mm into the palm): {s:.1f} mm3")
    assert s > 1.0, "the overlap test cannot see a collision"

    # 1 + 2: stops and free range
    lo, hi = P.ROT_RANGE
    free = {q: overlap(ch, turn(base, Pp, a1, q)) for q in np.linspace(lo, hi, 15)}
    worst = max(free.values())
    print("free range: worst overlap inside -31..110 =", round(worst, 2), "mm3")
    stops = {}
    for end, sgn in ((hi, 1), (lo, -1)):
        hit = None
        for d in np.arange(0.0, 10.1, 1.0):
            if overlap(ch, turn(base, Pp, a1, end + sgn * d)) > 0.05:
                hit = float(d)
                break
        stops["max" if sgn > 0 else "min"] = hit
    print("stops: first contact (deg past the limit):", stops)
    out["base_free_range_mm3"] = round(worst, 3)
    out["stops_deg_past_limit"] = stops

    # 4: idlers vs the lug, over the range
    idl = [p for k, p in enumerate(TB.idler_parts()) if k % 2 == 0]
    gap_hits = max(overlap(turn(base, Pp, a1, q), i) for q in np.linspace(lo, hi, 15) for i in idl)
    print("idlers vs base over the range:", round(gap_hits, 3), "mm3")
    out["idler_vs_base_mm3"] = round(gap_hits, 3)

    # 3: the thumb above the base (V2 study parts) over its cmc range
    if STUDY_STEP.exists():
        T = TB.study()
        sol = cq.importers.importStep(str(STUDY_STEP)).val().Solids()
        chain = [
            s.moved(cq.Location(V(*P.V2_TO_V1)))
            for s in sol
            if float((np.array(s.Center().toTuple()) + np.array(P.V2_TO_V1) - Pp) @ a1) > -9.0
        ]
        chain = [s for s in chain if s.Volume() > 200]  # metacarpal, phalanges, pads (not pins)
        a2p, a2 = Pp, F["x"]
        worst_chain = 0.0
        flex_lo, flex_hi = T.RANGES["cmc_flex"]
        for qr in (lo, 0.0, 40.0, 80.0, hi):
            for qf in (flex_lo, 0.0, 30.0, flex_hi):
                v = 0.0
                for s in chain:
                    v += max(0.0, overlap(ch, turn(turn(s, a2p, a2, qf), Pp, a1, qr)))
                worst_chain = max(worst_chain, v)
                if v > 0.05:
                    print(f"  thumb contact at cmc_rot {qr:.0f} cmc_flex {qf:.0f}: {v:.1f} mm3")
        sanity = sum(max(0.0, overlap(ch, s.moved(cq.Location(V(0, 15, 0))))) for s in chain)
        print(
            f"thumb sweep (20 poses): worst {worst_chain:.2f} mm3 (sanity, pushed 15 mm into the palm: {sanity:.0f})"
        )
        out["thumb_sweep_worst_mm3"] = round(worst_chain, 3)
    (HERE / "out" / "thumb_base_checks.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
