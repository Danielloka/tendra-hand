"""Wrist (lead-screw rod drive) and sheath-bundle rules (numpy only; the CAD checks live in hardware/cad/wrist/wrist.py)."""

from __future__ import annotations

import importlib.util
import json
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
def drive():
    return K.drive_summary()  # every pose of the hard-stop rectangle


def _rect():
    return K.grid(13, 7)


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
    # the 4 palm screws go into inserts in the flange's lug top plates, outside the bearing seats
    for bx, _ in P.FLANGE_BOLTS:
        assert P.PALM_LUG_X[0] + 2.5 <= abs(bx) <= P.ROD_P[0]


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


def test_torque_floor_to_the_stops():
    c = K.full_range_capacity()
    assert c["flex_cont_min_Nm"] >= P.FULL_RANGE_FLOOR
    assert c["dev_cont_min_Nm"] >= P.FULL_RANGE_FLOOR


def test_both_motions_stay_controllable():
    # the 2 x 2 map from (flex, dev) to the nut heights never folds over inside the hard stops
    dets = [np.linalg.det(K.jacobian(f, d)) for f, d in _rect()]
    assert max(dets) < 0 or min(dets) > 0
    assert min(abs(x) for x in dets) >= 100.0  # mm^2/rad^2: far from singular


def test_ball_travel_fits_the_carriage_range(drive):
    lo, hi = drive["ball_z_range"]
    assert P.ROD_BALL_Z[0] - 0.01 <= lo and hi <= P.ROD_BALL_Z[1] + 0.01
    assert drive["screw_turns"] <= 7.0  # homed straight in the middle: +-3.5 turns, inside the HLS window (+-7 turns)


def test_nut_and_bearing_loads(drive):
    # at the torque limit the nut pushes ~150 N: the brass nut, the MR128ZZ (C0 ~ 0.6 kN, axial ~ 0.3 C0) and
    # the M3 ball link (~ 1 kN) all take it with margin; the HLS sees torque only (the coupler pins slip axially)
    assert drive["nut_force_peak_N"] <= 0.3 * 600.0
    assert drive["nut_force_cont_N"] >= 50.0


def test_speed(drive):
    w = K.work_capacity()
    assert w["flex_deg_s"] >= 55.0
    assert w["dev_deg_s"] >= 24.0


def test_u_joint_and_ball_angles(drive):
    a = drive["u_joint_deg"]
    assert -70.0 <= a["pin1"][0] and a["pin1"][1] <= 70.0  # the block turns on the screw shank: free
    assert -45.0 <= a["pin2"][0] and a["pin2"][1] <= 45.0  # the head's cheeks clear the block (2.2 mm below pin 2)
    assert a["ball"][1] <= P.BALL_MAX_DEG  # M3 ball link: +-25 deg


def test_rods_clear_the_bundle():
    assert K.rod_bundle_gap() >= 3.0  # rod surface to sheath surface, every pose of the hard-stop rectangle


def test_rod_length_is_one_value_for_both_sides():
    # one rod length for both sides; straight wrist = both balls at the same height
    assert K.ball_z(1, 0, 0) == pytest.approx(K.ball_z(-1, 0, 0), abs=1e-6)
    assert P.ROD_BALL_Z[0] < K.ball_z(1, 0, 0) < P.ROD_BALL_Z[1]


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


def test_wrist_link_build_is_clean():
    """The wrist link (wrist_link.py): the real wrist's length, no overlaps, screws reachable, tubes clear."""
    r = json.loads((WRIST / "out" / "link" / "summary.json").read_text())
    assert r["valid"] and r["solids"] == 1
    assert r["length_mm"] == pytest.approx(P.PALM_BASE_DZ - P.FRAME_Z_BOTTOM)
    for v in r["overlap_mm3"].values():
        assert max(v if isinstance(v, list) else [v]) < 0.05
    assert min(r["insert_wall_min_mm"].values()) >= 2.4
    assert r["tube_gap_min_mm"] > 0.1
    assert r["palm_hole_d_mm"] < 3.0 and r["palm_hole_solid_mm"] >= r["palm_screw_thread_mm"]  # M3 bites, all of it
    assert min(r["contact_mm2"].values()) > 500


def test_rigid_spacer_build_is_clean():
    """The rigid wrist spacer (rigid_spacer.py, for testing without the wrist): valid parts, no clashes with the bay,
    the palm, the clamp stack or the q = 0 sheaths. Reads the build's summary (run rigid_spacer.py to refresh it)."""
    import json

    f = WRIST / "out" / "rigid" / "summary.json"
    if not f.exists():
        pytest.skip("rigid spacer not built")
    s = json.loads(f.read_text())
    assert s["clashes"] == {}
    for k in ("wrist_spacer", "side_plug_R", "side_plug_L"):
        assert s[k]["valid"]
