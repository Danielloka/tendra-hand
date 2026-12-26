"""The real hand's export (full_hand.py): tendon_routes.json is fresh, 16 servos, 32 strands."""

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import full_hand
from tendra.joints import V1


def test_routes_file_is_up_to_date():
    saved = json.loads(full_hand.ROUTES.read_text(encoding="utf-8"))
    assert saved == json.loads(json.dumps(full_hand.routes())), "run full_hand.py --routes"


def test_servos_strands_and_drums():
    strands = full_hand.strands()
    assert len(strands) == 32 and len({s["name"] for s in strands}) == 32
    assert tuple(full_hand.SERVO_JOINTS) == V1.joint_names
    assert set(full_hand.SERVO_PLACE) == set(V1.servo_ids)
    for joint, ratio in zip(V1.joint_names, V1.servo_per_joint, strict=True):
        assert ratio == pytest.approx(full_hand.drum(joint) / full_hand.SPOOL_R)


def test_joint_axes_close_the_hand():
    spec = json.loads((full_hand.OUT / "hand_v1.json").read_text(encoding="utf-8"))
    assert spec["closing_positive"] and len(spec["joints"]) == 20
