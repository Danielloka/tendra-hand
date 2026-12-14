"""Tests for tendra.tendon (tendon force / stretch / pretension calculator)."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest
from tendra import tendon as t
from tendra.joints import V1

ROOT = Path(__file__).resolve().parents[2]


def _forearm_params():
    path = ROOT / "hardware" / "cad" / "forearm" / "params.py"
    spec = importlib.util.spec_from_file_location("forearm_params_for_test", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_constants_match_forearm_params():
    p = _forearm_params()
    assert t.SPOOL_R == pytest.approx(p.SPOOL_R / 1000)
    assert t.HLS3606M.stall_torque == pytest.approx(p.HLS_STALL_NM)
    assert t.HLS3606M.rated_torque == pytest.approx(p.HLS_RATED_NM)
    step = math.radians(360 / p.TEETH_N / p.PAWLS) * p.SPOOL_R / 1000
    assert t.RATCHET_STEP == pytest.approx(step)
    assert t.LINES["dyneema_0.40"].diameter == pytest.approx(p.STRAND_D / 1000)
    # the forearm's own load numbers agree with ours
    assert t.strand_force(t.HLS3606M.stall_torque) == pytest.approx(p.STRAND_STALL_N)


def test_drums_cover_every_v1_servo_joint():
    drums = t.joint_drums()
    assert set(drums) == set(V1.joint_names)  # joint_names = servo joints only
    assert all(0.003 < r < 0.01 for r in drums.values())


def test_strand_force_hls_numbers():
    # forearm README: ~118 N stall, ~29 N rated on the 5 mm spool (2026-12-10)
    assert t.strand_force(t.HLS3606M.stall_torque) == pytest.approx(117.7, abs=0.5)
    assert t.strand_force(t.HLS3606M.rated_torque) == pytest.approx(29.4, abs=0.5)


def test_capstan():
    assert t.capstan_efficiency(0.1, 0.0) == 1.0
    assert t.capstan_efficiency(0.1, math.pi) == pytest.approx(math.exp(-0.1 * math.pi))
    assert t.capstan_efficiency(0.2, 1.0) < t.capstan_efficiency(0.1, 1.0)


def test_thin_line_is_unsafe_at_stall_thick_line_is_not():
    thin = t.report(t.LINES["dyneema_0.15"])
    thick = t.report(t.LINES["dyneema_0.40"])
    assert thin.safety_stall < 1.0  # the log's warning: 0.15 mm can snap at HLS stall
    assert thick.safety_stall > 1.5  # ~2 with a 50 % knot
    # 5 mm spool (2026-12-10): 0.4 mm line needs the HLS torque capped at ~75 % of stall for safety 2
    assert thin.torque_limit_frac < 0.5 and 0.7 < thick.torque_limit_frac < 0.8


def test_loop_both_taut_below_threshold():
    k, r, t0 = 5000.0, 0.007, 3.0
    tau = 2 * t0 * r * 0.5
    s = t.loop_response(tau, r, k, pretension=t0)
    assert not s.slack
    assert s.loaded_tension + s.other_tension == pytest.approx(2 * t0)
    assert (s.loaded_tension - s.other_tension) * r == pytest.approx(tau)
    assert s.deflection == pytest.approx(tau / (2 * k * r * r))


def test_loop_continuous_at_slack_threshold_and_stiffness_halves():
    k, r, t0 = 5000.0, 0.007, 3.0
    tau0 = 2 * t0 * r
    below = t.loop_response(tau0 * (1 - 1e-9), r, k, pretension=t0)
    above = t.loop_response(tau0 * (1 + 1e-9), r, k, pretension=t0)
    assert not below.slack and above.slack
    assert above.deflection == pytest.approx(below.deflection, rel=1e-6)
    d = 1e-4
    a = t.loop_response(tau0 * 2, r, k, pretension=t0).deflection
    b = t.loop_response(tau0 * 2 + d, r, k, pretension=t0).deflection
    assert d / (b - a) == pytest.approx(k * r * r)  # half of the taut 2 k r^2


def test_loop_sign_and_slack_play():
    k, r = 5000.0, 0.006
    pos = t.loop_response(0.01, r, k, slack=0.0004)
    neg = t.loop_response(-0.01, r, k, slack=0.0004)
    assert neg.deflection == pytest.approx(-pos.deflection)
    stiff_only = t.loop_response(0.01, r, k).deflection
    assert pos.deflection - stiff_only == pytest.approx(0.0004 / (2 * r))
    with pytest.raises(ValueError):
        t.loop_response(0.01, r, k, pretension=1.0, slack=0.001)


def test_min_pretension_keeps_loop_taut():
    r = 0.007
    tau = 0.0066
    s = t.loop_response(tau, r, 5000.0, pretension=t.min_pretension(tau, r) * 1.01)
    assert not s.slack


def test_pretension_per_click_scales():
    line = t.LINES["dyneema_0.40"]
    one = t.pretension_per_click(line, 0.4)
    assert t.pretension_per_click(line, 0.2) == pytest.approx(2 * one)
    assert one == pytest.approx(t.RATCHET_STEP * line.ea / 0.8)


def test_cli_runs(capsys):
    t.main(["--pretension", "2"])
    out = capsys.readouterr().out
    assert "Dyneema 0.15 mm" in out and "Dyneema 0.40 mm" in out
    assert "can break at stall" in out
