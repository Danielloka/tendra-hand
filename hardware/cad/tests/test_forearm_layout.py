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


def test_strand_pull_matches_the_ratchet(sl):
    # servo frame: z = shaft (ez), x = case length (ex). The hub strand must pull to +theta and the tensioner strand to
    # -theta in EVERY slot: the ratchet locks the tensioner against -theta, and parts._tunnel's knot ends follow the pull
    for s in sl:
        for kind, want in (("flex", 1), ("ext", -1)):
            ln = s["lanes"][kind]
            p = LY.strand_polyline(ln, s["sign"])
            pull = (p[1] - p[0]) / np.linalg.norm(p[1] - p[0])
            arm = (p[0] - s["origin"]) * [0, 1, 1]
            assert np.linalg.norm(arm) == pytest.approx(P.SPOOL_R)
            assert arm @ pull == pytest.approx(0.0, abs=1e-6)  # tangent to the spool
            assert np.sign(np.cross(arm, pull) @ s["ez"]) == want, (s["name"], kind)


def test_side_cover_holds_the_tip_bearing():
    z = P.Z
    cover_out = P.BOSS_Z[1] + P.COVER_T
    assert cover_out - z["hat"][1] == pytest.approx(P.COVER_OUT)  # nothing sticks out of the forearm
    assert cover_out - z["bearing"][1] >= 0.8  # shoulder in front of the outer race
    assert z["bearing"][0] - z["t_flange1"][1] >= 0.4  # the turning flange clears the bearing and its boss
    assert P.BOSS_Z[1] - z["t_flange1"][1] >= 1.0


def test_key_and_knot():
    assert P.HAT_D < P.SHOULDER_HOLE_D  # the key reaches the hat through the cover
    assert P.HAT_D / 2 - P.HEAD_RECESS_D / 2 >= 1.5  # key lug length
    assert P.HEAD_RECESS_D > P.HEAD[0]  # the lock screw stays in; the hollow key goes round it (parts.key_checks)
    assert P.TUNNEL_D >= P.STRAND_D + 0.3
    assert P.KNOT_STRESS_STALL < 30.0  # MPa at full stall with the dead turns on (PETG yields at ~45)


def test_bay_is_no_wider_than_the_wrist():
    assert P.BAY_HALF_X + P.COVER_T <= P.WP.SHELL_HALF_X


def test_spools_pull_out_past_their_outer_idler(sl):
    # the ratchet cup slides out along x past the idler in the tensioner's lane
    for s in sl:
        d = np.linalg.norm((s["lanes"]["ext"]["idler"] - s["origin"])[1:])
        assert d - P.IDLER_R - P.CUP_R >= 0.25, s["name"]


def test_slack_strand_cannot_pass_beside_an_idler():
    assert P.SLOT_W - P.IDLER["B"] < P.STRAND_D
