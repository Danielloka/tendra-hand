"""Hand-servo bay layout (numpy only): 16 hand + 2 wrist servos, one lane per strand, the shared fan to the wrist."""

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


def test_eighteen_servos(sl):
    assert len(sl) == 18
    wrist = [s for s in sl if s["level"] < 0]
    assert sorted(s["name"] for s in wrist) == ["AW", "BW"]
    assert all(
        s["side"] == "R" for s in wrist
    )  # both wrist servos on +x, where their sheath exits are


def test_every_strand_has_a_lane(sl):
    ls = LY.lane_strands()
    assert len(ls) == 36
    assert len(set(ls.values())) == 36
    names = {n for j in LY.JOINTS for n in LY.strand_names(j)} | set(P.WRIST_LANES.values())
    assert set(ls.values()) == names
    xy = [tuple(np.round(v, 3)) for v in LY.lane_xy(sl).values()]
    assert len(set(xy)) == len(xy)  # no two lanes share a (x, y)


def test_wrist_lanes_match_the_wrist_frame(sl):
    t = LY.targets()
    got = sorted(tuple(np.round(t[sn], 3)) for sn in P.WRIST_LANES.values())
    assert got == sorted(tuple(np.round(xy, 3)) for xy in P.WP.WRIST_SHEATHS)
    for (slot, _), sn in P.WRIST_LANES.items():  # servo R (column A) pulls (+x,-y) and (-x,+y)
        c = P.WRIST_CORNER[sn]
        assert (c[0] * c[1] < 0) == (slot == "AW")
    for s in sl:
        if s["level"] < 0:
            for ln in s["lanes"].values():
                assert abs(ln["z_strand"] - s["origin"][2]) == pytest.approx(P.WRIST_SPOOL_R)
    assert P.WRIST_SPOOL_R == P.SPOOL_R  # the wrist servos carry the hand's ratchet spool (2026-12-13)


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
