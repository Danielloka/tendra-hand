"""Tests for hand variants and the v1 (16 servos, 20 joints) protocol. Run: uv run pytest"""

import math

import numpy as np
import pytest
from tendra import V1, SimHand, get_hand
from tendra.joints import DIP_PIP_RATIO

needs_v1_model = pytest.mark.skipif(
    not V1.model_path.exists(), reason=f"{V1.model_path.name} not generated yet"
)


def test_get_hand():
    assert get_hand("v1") is V1
    assert get_hand(V1) is V1
    with pytest.raises(ValueError):
        get_hand("v0")  # archived


def test_v1_spec_basics():
    assert V1.num_joints == 16
    assert V1.servo_ids == tuple(range(1, 17))
    assert V1.has_feedback
    assert V1.joint_index("little_mcp_abd") == 15
    with pytest.raises(ValueError):
        V1.joint_index("thumb_mcp")  # v0 name; on v1 it is thumb_mcp_flex
    with pytest.raises(ValueError):
        V1.joint_index("index_dip")  # coupled to index_pip: no servo
    fingers = ("index", "middle", "ring", "little")
    assert V1.all_joint_names == V1.joint_names + tuple(f"{f}_dip" for f in fingers)
    assert all(c.ratio == DIP_PIP_RATIO == 0.75 for c in V1.couplings)


def test_expand_adds_the_coupled_joints():
    q = np.arange(16, dtype=float) / 10
    full = V1.expand(q)
    assert full.shape == (20,) and np.array_equal(full[:16], q)
    for c in V1.couplings:
        i = V1.all_joint_names.index(c.joint)
        assert full[i] == pytest.approx(0.75 * q[V1.joint_index(c.driver)])
    assert V1.expand(np.stack([q, 2 * q])).shape == (2, 20)  # batches


@needs_v1_model
def test_v1_sim_model_matches_python():
    hand = SimHand(hand="v1")
    for name, (lo, hi) in zip(V1.joint_names, V1.joint_limits, strict=True):
        assert hand.model.joint(name).range == pytest.approx([lo, hi], abs=1e-5)


@needs_v1_model
def test_v1_sim_hand_follows_targets():
    hand = SimHand(hand="v1")
    assert hand.num_joints == 16
    q = np.clip(np.radians(np.full(16, 30.0)), V1.lower, V1.upper)
    hand.set_targets(q)
    hand.wait()
    assert np.degrees(np.abs(hand.positions() - q)).max() < 3.0
    # the DIPs follow their PIPs through the model's coupling
    assert np.degrees(np.abs(hand.all_positions() - V1.expand(hand.positions()))).max() < 1.0
    m = hand.model
    pip = np.radians(np.linspace(0, 90, 21))
    for i in range(m.neq):  # the linkage's curve (a quartic) stays close to the nominal ratio
        dip = sum(c * pip**k for k, c in enumerate(m.eq_data[i, :5]))
        assert np.degrees(np.abs(dip - DIP_PIP_RATIO * pip)).max() < 1.0


@needs_v1_model
def test_v1_set_positions_sets_the_coupled_dips():
    hand = SimHand(hand="v1")
    q = np.clip(np.radians(np.full(16, 40.0)), V1.lower, V1.upper)
    q[V1.joint_index("ring_pip")] = np.nan  # unknown: ring_pip and ring_dip stay where they are
    hand.set_positions(q)
    full = hand.all_positions()
    assert full.shape == (20,)
    assert full[V1.all_joint_names.index("index_dip")] == pytest.approx(0.75 * math.radians(40))
    assert full[V1.all_joint_names.index("ring_dip")] == 0.0
