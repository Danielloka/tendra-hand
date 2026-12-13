"""Wrist (cable drive) and sheath-bundle rules (numpy only; the CAD checks live in hardware/cad/wrist/wrist.py)."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

WRIST = Path(__file__).resolve().parents[1] / "wrist"
sys.path.insert(0, str(WRIST))
import kinematics as K
import wrist_params as P


def _palm_params():
    spec = importlib.util.spec_from_file_location(
        "palm_params_test", WRIST.parent / "palm" / "params.py"
    )
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.fixture(scope="module")
def cable():
    return K.cable_summary()  # 21 x 11 poses over the hard-stop range


def test_interface_matches_palm():
    pp = _palm_params()
    assert P.W == (pp.WRIST_X, pp.WRIST_Y, pp.WRIST_Z)
    assert P.PALM_BASE_DZ == pytest.approx(pp.Z_BASE - pp.WRIST_Z)
    assert P.FLANGE_Z[1] == pytest.approx(pp.Z_BASE - pp.WRIST_Z)
    assert [tuple(b) for b in pp.FLANGE_BOLTS] == P.FLANGE_BOLTS
    assert tuple(pp.BUNDLE_WINDOW) == tuple(P.BUNDLE_WINDOW)
    assert P.CLAMP_Z[1] == pytest.approx(pp.CLAMP_TOP_DZ)
    assert P.CELL_PITCH == pp.CELL_PITCH
    assert len(K.bundle_cells()) == 32


def test_palm_bolts_on_the_lug_tops():
    # the 4 palm screws go into inserts in the flange's lug top plates (x 19.4 .. 27.4), clear of the anchor forks
    for bx, by in P.FLANGE_BOLTS:
        assert P.PALM_LUG_X[0] + 2.5 <= abs(bx) <= P.PALM_LUG_OUT_X - 2.5
        assert abs(by) + P.INSERT_M3[0] / 2 + 1.0 <= P.ANCHOR_Y - P.FORK_BOSS_R


def test_servo_is_hls3606m_from_forearm_params():
    fa = P.FA
    assert P.TAU_RATED == fa.HLS_RATED_NM and P.TAU_STALL == fa.HLS_STALL_NM
    assert P.SERVO_SPEED == pytest.approx(fa.HLS_NO_LOAD_RPM * 6.0)


def test_torque_in_the_working_range():
    w = K.work_capacity()
    assert w["flex_cont_Nm"] >= P.TARGET_FLEX_CONT
    assert w["flex_peak_Nm"] >= P.TARGET_FLEX_PEAK
    assert w["dev_cont_Nm"] >= P.TARGET_DEV_CONT
    assert w["dev_peak_Nm"] >= P.TARGET_DEV_PEAK


def test_envelope():
    k = 2.0 ** (-1.0 / P.ENVELOPE_P)
    assert K.in_envelope(0, 0) and K.in_envelope(P.FLEX_STOP[1], 0) and K.in_envelope(0, P.DEV_STOP[0])
    assert K.in_envelope(k * P.FLEX_STOP[1] - 0.1, k * P.DEV_STOP[0] + 0.1)
    assert not K.in_envelope(P.FLEX_STOP[1], P.DEV_STOP[0])  # the rectangle's corner is outside
    assert all(P.FLEX_STOP[0] <= f <= P.FLEX_STOP[1] and P.DEV_STOP[0] <= d <= P.DEV_STOP[1]
               for f, d in K.envelope_grid())  # fmt: skip


def test_torque_floor_to_the_stops(cable):
    assert cable["flex_cont_Nm"] >= P.FULL_RANGE_FLOOR
    assert cable["dev_cont_Nm"] >= P.FULL_RANGE_FLOOR
    assert cable["jacobian_det_sign_changes"] == 0  # both motions stay controllable everywhere


def test_strand_and_dowel_loads(cable):
    # the firmware torque limit keeps the 0.4 mm line at ~2x safety (knotted ~185 N); the dowel takes both legs
    assert cable["strand_force_limit_N"] <= 95.0
    assert cable["dowel_force_limit_N"] == pytest.approx(2 * cable["strand_force_limit_N"])
    assert (
        2 * cable["dowel_force_limit_N"] <= 2 * P.C0_BRG
    )  # one corner's pull shared by two MR84 at most


def test_loop_length_only_slackens(cable):
    # the antagonistic pair never stretches (no overload from the geometry), and the slack stays small
    lo, hi = cable["loop_change_mm"]
    assert hi <= 0.1  # 0.06 at worst: ~2 N more tension in a 0.4 mm UHMWPE loop (E ~100 GPa, ~0.4 m)
    assert lo >= -2.0


def test_servo_travel_and_speed(cable):
    lo, hi = cable["spool_travel_deg"]
    assert max(-lo, hi) <= P.SERVO_TRAVEL / 2  # inside the HLS multi-turn window
    assert cable["flex_speed_min_deg_s"] >= 60.0
    assert cable["dev_speed_min_deg_s"] >= 30.0


def test_strands_enter_the_stops_straight(cable):
    assert cable["strand_tilt_at_stop_deg"] <= 13.0  # idler 1's pocket (1.2 mm extra each way along the track,
    # 0.3 + 1.35 across it: 8.6 deg across over the 2.5 mm pocket depth = 0.4 mm) takes this


def _seg_dist(a0, a1, b0, b1, n=60):
    ta = np.linspace(0, 1, n)[:, None]
    pa = a0 + ta * (a1 - a0)
    pb = b0 + ta * (b1 - b0)
    return float(np.linalg.norm(pa[:, None] - pb[None], axis=2).min())


def test_crossings():
    # every live strand ends on its servo's side (both wrist servos on +x, beside the bundle funnel), the four tracks
    # never come near each other, and the bare strands below the stops stay clear of the sheath bundle
    xs = {tuple(c): K.crossing(c) for c in K.CORNERS}
    h = K.funnel_half(P.FRAME_Z_BOTTOM) + P.FUNNEL_MARGIN
    for x in xs.values():
        assert x["e"][0] - P.SHEATH_BORE_W / 2 >= h
        assert x["length"] >= 2 * P.IDLER_WRAP_R + 2.0  # room for both idlers
    ks = list(xs)
    for i in range(4):
        for j in range(i + 1, 4):
            a, b = xs[ks[i]], xs[ks[j]]
            assert _seg_dist(a["s"], a["e"], b["s"], b["e"]) >= P.IDLER[2] + 1.0, (ks[i], ks[j])
    # the rails (bars RAIL_HALF either side of the track) clear the bundle by 0.3 inside the working envelope, and
    # still clear it (no touch) at the hard-stop rectangle's corners (reached only unpowered)
    rect = K.grid(9, 5) + [(f, d) for f in P.FLEX_STOP for d in P.DEV_STOP]
    for f, d, need in [(f, d, 0.3) for f, d in K.envelope_grid(9, 7)] + [(f, d, 0.0) for f, d in rect]:
        t = K.bundle_tubes(f, d).reshape(-1, 3)
        t = t[(t[:, 2] < P.RAIL_TOP + 0.5) & (t[:, 2] > P.Z_COMB)][:, :2]
        for x in xs.values():
            e = P.RAIL_END / x["length"]
            pts = x["s"] + np.linspace(-e, 1 + e, 60)[:, None] * (x["e"] - x["s"])
            gap = np.linalg.norm(t[:, None] - pts[None], axis=2).min() - P.TUBE_OD / 2 - P.RAIL_HALF
            assert gap >= need, (f, d, gap)


def test_strands_clear_the_bundle_and_ring():
    # inside the working envelope every leg stays clear of the sheath bundle (checked on the leg's whole length)
    for f, d in K.envelope_grid(9, 5):
        tubes = K.bundle_tubes(f, d).reshape(-1, 3)
        for c in K.CORNERS:
            for leg in (0, 1):
                p, s = K.legs(c)[leg]
                a = K.r_palm(f, d) @ p
                for t in np.linspace(0.0, 1.0, 30):
                    q = s + t * (a - s)
                    gap = np.linalg.norm(tubes - q, axis=1).min() - P.TUBE_OD / 2 - P.WRIST_STRAND_D / 2
                    assert gap >= 1.0, (c, leg, f, d, t, gap)


def test_strands_clear_the_ring():
    gap, where = K.ring_clearance(K.envelope_grid(17, 9))
    assert gap >= 0.5, where


def test_bundle_bend_and_ring():
    b = K.bundle_summary()
    assert b["min_bend_R"] >= P.R_MIN_PTFE_STOP  # hard-stop corners: only unpowered, no tendon load
    assert K.bundle_summary(K.envelope_grid(9, 7))["min_bend_R"] >= P.R_MIN_PTFE  # where the hand works
    e = K.bundle_summary(K.envelope_grid(9, 7))
    assert e["ring_envelope_half"][0] <= P.RING_IN[0] - 0.3 and e["ring_envelope_half"][1] <= P.RING_IN[1] - 0.3
    assert b["ring_envelope_half"][0] <= P.RING_IN[0] and b["ring_envelope_half"][1] <= P.RING_IN[1]  # hard stops


def test_clamp_pocket_swings_inside_the_ring():
    assert K.pocket_reach() <= P.RING_IN[1] - 0.5
    assert K.clamp_half_x() + P.CLEAR_SLIDE + P.POCKET_WALL <= P.RING_IN[0] - 0.2


def test_rotation_order():
    # flex about the ring's X axis, dev about the forearm's Y axis: R = Ry(dev) Rx(flex)
    r = K.r_palm(30, 20)
    assert np.allclose(r, K.ry(20) @ K.rx(30))
    assert (K.r_palm(50, 0) @ np.array([0, 0, 1.0]))[
        1
    ] < 0  # flex + -> fingers toward the palm side (-Y)
    assert (K.r_palm(0, 20) @ np.array([0, 0, 1.0]))[0] > 0  # dev + -> toward the thumb (+X)


def test_dead_adjusters_have_travel():
    for c in K.CORNERS:
        assert K.dead_layout(c)["travel"] >= 4.0, c


def test_dead_screw_reaches_the_nut_and_spares_the_rod():
    # M2 x 10 from outside the wall: with the slider at the pocket start it still runs >= 1 mm into the nut;
    # with the slider at the wall its tip stays short of the pocket start (the rod's side)
    L = P.DEAD_SCREW[1]
    for c in K.CORNERS:
        g = K.dead_layout(c)
        inside = L - P.SHELL_T
        assert inside - g["travel"] >= 0.6 + 1.0, c
        assert inside <= abs(g["yw"] - g["y0"]), c
        assert (g["zc"] - P.DEAD_KNOT[0] / 2) - (g["zs"] + P.M2_NUT[0] / 3**0.5 + 0.1) >= 0.3  # nut slot under the knot
        assert P.DEAD_KNOT[1] <= P.DEAD_SLIDER[1] - 1.5  # 1.5 mm of slider behind the knot
        assert P.DEAD_KNOT[0] >= 2 * P.DEAD_STRAND_HOLE + 0.6  # the knot can't be pulled into the hole
