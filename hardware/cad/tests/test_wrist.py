"""Wrist drive and sheath-bundle rules (numpy only; the CAD checks live in hardware/cad/wrist/wrist.py)."""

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
def drive():
    s = K.drive_summary(P.DRIVE)  # 21 x 11 poses over the hard-stop range
    assert s is not None, "the crank cannot reach some pose"
    return s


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


def test_servo_is_hls3606m_from_forearm_params():
    # the wrist reads the servo numbers from ../forearm/params.py (one source of truth)
    fa = P.FA
    assert P.TAU_RATED == fa.HLS_RATED_NM and P.TAU_STALL == fa.HLS_STALL_NM
    assert P.HLS is fa.HLS and P.HORN is fa.HORN
    assert P.SERVO_SPEED == pytest.approx(fa.HLS_NO_LOAD_RPM * 6.0)


def test_torque_targets(drive):
    # continuous at the HLS rated torque, peak at the firmware torque limit; gear efficiency included
    assert drive["flex_cont_Nm"] >= P.TARGET_FLEX_CONT
    assert drive["flex_peak_Nm"] >= P.TARGET_FLEX_PEAK
    assert drive["dev_cont_Nm"] >= P.TARGET_DEV_CONT
    assert drive["dev_peak_Nm"] >= P.TARGET_DEV_PEAK


def test_no_toggle_and_transmission(drive):
    assert drive["det_sign_changes"] == 0
    assert drive["transmission_min_deg"] >= P.MIN_TRANSMISSION_DEG


def test_rod_end_limits(drive):
    assert drive["mis_crank_max_deg"] <= P.ROD_END["mis_clevis"]
    assert (
        drive["servo_travel_deg"] <= P.SERVO_TRAVEL
    )  # inside the HLS multi-turn window (+-7 turns)


def test_absolute_sensor_single_turn(drive):
    # the idler (sensor magnet) must turn < 1 rev over the whole crank range incl. the hard stops, with margin
    assert drive["idler_travel_deg"] <= 345.0


def test_packaging(drive):
    assert K.packaging_penalty(P.DRIVE, drive) == 0.0
    gaps = K.train_gaps(P.DRIVE, drive)
    assert min(gaps.values()) >= 0.5, sorted(gaps.items(), key=lambda kv: kv[1])[:3]


def test_gear_teeth():
    assert P.G1_CENTRE == pytest.approx(P.G1_MODULE * (P.G1_PINION_T + P.G1_GEAR_T) / 2)
    assert P.G2_CENTRE == pytest.approx(P.G2_MODULE * (P.G2_PINION_T + P.G2_GEAR_T) / 2)
    assert P.GEAR_RATIO == pytest.approx(64 / 12 * 48 / 15)
    # steel S45C, Lewis: < 100 MPa at the rated torque (fatigue), < 200 MPa at the firmware torque limit
    assert max(K.gear_stresses(P.TAU_RATED).values()) < 100
    assert max(K.gear_stresses(P.TAU_STALL * P.SERVO_TORQUE_LIMIT).values()) < 200


def test_wrist_speed():
    sp = K.speeds(P.DRIVE)
    assert sp["flex_min_deg_s"] >= 60.0  # no load
    assert sp["dev_min_deg_s"] >= 20.0


def test_bundle_bend_and_ring():
    b = K.bundle_summary()
    assert b["min_bend_R"] >= P.R_MIN_PTFE
    assert b["ring_envelope_half"][0] <= P.RING_IN[0] - 0.5
    assert b["ring_envelope_half"][1] <= P.RING_IN[1] - 0.5


def test_rotation_order():
    # flex about the ring's X axis, dev about the forearm's Y axis: R = Ry(dev) Rx(flex)
    r = K.r_palm(30, 20)
    assert np.allclose(r, K.ry(20) @ K.rx(30))
    assert (K.r_palm(50, 0) @ np.array([0, 0, 1.0]))[
        1
    ] < 0  # flex + -> fingers toward the palm side (-Y)
    assert (K.r_palm(0, 20) @ np.array([0, 0, 1.0]))[0] > 0  # dev + -> toward the thumb (+X)


def test_rods_clear_fixed_parts():
    # numpy pre-check of the rods and gimbals against the frame, servos, gears and ring (the CAD check confirms)
    gaps = K.rod_clearances(P.DRIVE, K.grid(7, 4))
    assert min(gaps.values()) >= 0.0, sorted(gaps.items(), key=lambda kv: kv[1])[:3]
    assert min(K.bundle_gaps(P.DRIVE).values()) >= 0.5


def test_sheath_funnel_free():
    # below the comb the sheaths fan out to the hand-servo bay: nothing of the drive in the funnel, and the
    # interface opening is at least as wide as the funnel at the frame bottom
    s = K.drive_summary(P.DRIVE)
    gaps = {k: v for k, v in K.train_gaps(P.DRIVE, s).items() if "funnel" in k}
    assert gaps and min(gaps.values()) >= 1.0
    h = K.funnel_half(P.FRAME_Z_BOTTOM)
    assert min(P.INTERFACE_OPEN[:2]) >= h + P.FUNNEL_MARGIN
    # the crank gears / idler pinions / crank-end rod ends stay outside |x| <= funnel
    lowest = min(P.DRIVE["zA"]) - P.G2_MODULE * (P.G2_GEAR_T + 2) / 2
    assert P.GEAR_X[0] >= K.funnel_half(lowest) + 1.0
