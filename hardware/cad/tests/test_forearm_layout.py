"""Hand-servo bay layout (numpy only): 16 hand servos, one lane per strand, the shared fan to the wrist."""

import importlib
import sys
from pathlib import Path

import numpy as np
import pytest

FOREARM = Path(__file__).resolve().parents[1] / "forearm"
# the palm and the forearm both have a module called `params`: load the forearm's, then take both names out of
# sys.modules again (layout keeps its own reference) so the palm tests still import theirs
_saved = {k: sys.modules.pop(k) for k in ("params", "layout") if k in sys.modules}
sys.path.insert(0, str(FOREARM))
P = importlib.import_module("params")
LY = importlib.import_module("layout")
sys.path.remove(str(FOREARM))
for _k in ("params", "layout"):
    sys.modules.pop(_k, None)
sys.modules.update(_saved)


@pytest.fixture(scope="module")
def sl():
    return LY.slots()


def test_sixteen_servos(sl):
    # the wrist's 2 servos left the bay on 2026-12-13 (lead-screw modules under the joint, see ../wrist)
    assert len(sl) == 16
    assert all(s["level"] >= 0 for s in sl)


def test_every_strand_has_a_lane(sl):
    ls = LY.lane_strands()
    assert len(ls) == 32
    assert len(set(ls.values())) == 32
    names = {n for j in LY.JOINTS for n in LY.strand_names(j)}
    assert set(ls.values()) == names
    xy = [tuple(np.round(v, 3)) for v in LY.lane_xy(sl).values()]
    assert len(set(xy)) == len(xy)  # no two lanes share a (x, y)


def test_fan_leaves_room_for_the_wrist_servos(sl):
    # the wrist servos lie across the forearm (shaft up, case pointing inward) in the fan's split gap, right above
    # the lane plate: every hand sheath clears both cases and their tabs
    wp = P.WP
    pts = np.vstack(list(LY.fan_routes(sl, 0.0, n=161).values()))
    pts[:, 2] += wp.FRAME_Z_BOTTOM - LY.FAN_H  # bay fan -> wrist frame (the fan ends under the comb)
    sx = wp.SCREW_XY[0]
    zt = wp.SERVO_TOP_Z
    boxes = [(sx - P.HLS_X1, sx - P.HLS_X0, -P.HLS_HALF_W, P.HLS_HALF_W, zt - P.HLS["H"], zt),
             (sx - P.HLS_TAB_X[1], sx - P.HLS_TAB_X[0], -P.HLS_HALF_W, P.HLS_HALF_W, zt + P.HLS_TAB_Z[0], zt + P.HLS_TAB_Z[1])]  # fmt: skip
    q = np.c_[np.abs(pts[:, 0]), pts[:, 1:]]  # both sides at once (mirror images)
    for b in boxes:
        lo, hi = np.array(b[0::2]), np.array(b[1::2])
        d = np.linalg.norm(np.maximum(np.maximum(lo - q, q - hi), 0), axis=1) - P.TUBE_OD / 2
        assert d.min() >= 1.0, (b, d.min())


def test_fan_has_no_crossings_and_gentle_bends(sl):
    c = LY.check(sl)
    # plan-view centre distance of the shared S-profile: the 2 mm tubes press ~0.5 mm at one height (accepted
    # 2026-12-11: the best order for the 9 x 4 comb, see layout.ASSIGNMENT)
    assert c["fan_gap"] >= 1.45
    assert c["max_lateral"] <= LY.DMAX_REF + 1e-6  # the profile was sized for this move
    assert c["fan_bend_r_min"] >= P.R_MIN_SHEATH


def test_column_split_holds():
    # search_assignment treats the columns separately: in every comb column the A cells lie above the B cells
    cells = LY.comb_cells()
    a = {n for j in LY.COLUMN_JOINTS["A"] for n in LY.strand_names(j)}
    for x in {round(float(v[0]), 2) for v in cells.values()}:
        ya = [v[1] for n, v in cells.items() if round(float(v[0]), 2) == x and n in a]
        yb = [v[1] for n, v in cells.items() if round(float(v[0]), 2) == x and n not in a]
        assert not ya or not yb or min(ya) > max(yb), x
