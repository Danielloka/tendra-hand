"""Tests for hand variants and the v1 (16 servos, 20 joints) protocol. Run: uv run pytest"""

import math
import re

import numpy as np
import pytest
from tendra import V0, V1, HandError, RealHand, SimHand, get_hand
from tendra.fake_esp32 import SERVO_TICKS_PER_RAD, FakeEsp32
from tendra.joints import DIP_PIP_RATIO, JOINT_LIMITS, JOINT_NAMES, MODEL_PATH, NUM_JOINTS
from tendra.real_hand import parse_info

TPR_1_2 = 1.2 * SERVO_TICKS_PER_RAD  # index_pip: 6 mm drum / 5 mm spool

needs_v1_model = pytest.mark.skipif(
    not V1.model_path.exists(), reason=f"{V1.model_path.name} not generated yet"
)


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def esp(clock):
    return FakeEsp32(clock=clock, hand="v1")


@pytest.fixture
def real(esp):
    return RealHand(connection=esp)


# ----- the variant table -----


def test_v0_spec_keeps_the_old_constants():
    assert V0.joint_names == JOINT_NAMES
    assert V0.num_joints == NUM_JOINTS == 8
    assert V0.joint_limits == JOINT_LIMITS
    assert V0.model_path == MODEL_PATH
    assert not V0.has_feedback


def test_get_hand():
    assert get_hand("v1") is V1
    assert get_hand("V0") is V0
    assert get_hand(V1) is V1
    with pytest.raises(ValueError):
        get_hand("v3")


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
    assert V0.all_joint_names == V0.joint_names


def test_expand_adds_the_coupled_joints():
    q = np.arange(16, dtype=float) / 10
    full = V1.expand(q)
    assert full.shape == (20,) and np.array_equal(full[:16], q)
    for c in V1.couplings:
        i = V1.all_joint_names.index(c.joint)
        assert full[i] == pytest.approx(0.75 * q[V1.joint_index(c.driver)])
    assert V1.expand(np.stack([q, 2 * q])).shape == (2, 20)  # batches
    assert np.array_equal(V0.expand(np.ones(8)), np.ones(8))


def test_v1_firmware_config_matches_python():
    config = V1.firmware_config.read_text(encoding="utf-8")
    assert f"constexpr int kNumJoints = {V1.num_joints};" in config
    assert f'#define HAND_VARIANT "{V1.firmware_variant}"' in config
    rows = re.findall(r'\{"(\w+)",\s*(\d+),\s*(-?\d+) \* kDegToRad,\s*(-?\d+) \* kDegToRad', config)
    assert tuple(name for name, *_ in rows) == V1.joint_names
    assert tuple(int(sid) for _, sid, _, _ in rows) == V1.servo_ids
    for (_, _, lo, hi), (lo_rad, hi_rad) in zip(rows, V1.joint_limits, strict=True):
        assert math.radians(int(lo)) == pytest.approx(lo_rad)
        assert math.radians(int(hi)) == pytest.approx(hi_rad)
    ratios = re.findall(r'\{"\w+",[^}]*?,\s*([\d.]+)f,\s*-?\d+\}', config)
    assert tuple(float(r) for r in ratios) == pytest.approx(V1.servo_per_joint)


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
    pip = np.radians(np.linspace(-5, 95, 21))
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


def test_sim_hand_detects_variant_from_model():
    assert SimHand(MODEL_PATH).spec is V0
    with pytest.raises(ValueError):
        SimHand(MODEL_PATH, hand="v1")


def test_sim_set_positions_mirrors_and_skips_nan():
    hand = SimHand()
    q = np.radians([60, 45, 30, 10, 45, 30, 20, 20])
    q_nan = q.copy()
    q_nan[2] = np.nan
    hand.set_positions(q_nan)
    expected = q.copy()
    expected[2] = 0.0
    assert hand.positions() == pytest.approx(expected)
    assert hand.targets() == pytest.approx(expected)


# ----- parsing the real firmware's I line -----


def test_parse_info_v0_firmware():
    spec, joints = parse_info("I tendra-hand fw 0.1.0 joints=8 index_dip:648.72 index_pip:648.72")
    assert spec is V0
    assert joints[0].name == "index_dip" and joints[0].scale == pytest.approx(648.72)
    assert joints[0].zero_ticks is None


def test_parse_info_v1_firmware():
    spec, joints = parse_info(
        "I tendra-hand fw 0.5.0 hand=v1-hls joints=16 proto=2 cal=flash "
        "index_pip:782.28:2048:1 index_mcp_flex:912.66:1998:0"
    )
    assert spec is V1
    assert (joints[1].zero_ticks, joints[1].online) == (1998, False)


def test_parse_info_rejects_the_old_scs0009_firmware():
    with pytest.raises(HandError, match="SCS0009.*hand_v1_servo"):
        parse_info("I tendra-hand fw 0.4.0 hand=v1-servo joints=16 index_pip:234.68:512:1")
    with pytest.raises(HandError, match="flash"):
        parse_info("I tendra-hand fw 0.3.0 hand=v1-servo joints=20 index_dip:195.57:512:1")


def test_parse_info_rejects_unknown_variant():
    with pytest.raises(HandError):
        parse_info("I tendra-hand fw 9.0 hand=v9-laser joints=99")


# ----- FakeEsp32 v1 speaks the v1 protocol -----


def ask(esp: FakeEsp32, line: str) -> str:
    esp.write((line + "\n").encode())
    return esp.readline().decode().strip()


def test_fake_v1_replies(esp):
    info = ask(esp, "I").split()
    assert info[:8] == [
        "I", "tendra-hand", "fw", "0.5.0", "hand=v1-hls", "joints=16", "proto=2", "cal=flash"
    ]  # fmt: skip
    assert info[8] == f"index_pip:{TPR_1_2:.2f}:2048:1"
    status = ask(esp, "S").split()
    assert len(status) == 18 and status[-1] == "0"
    feedback = ask(esp, "F").split()
    assert len(feedback) == 17 and feedback[1] == "0.0000,0.0,30,5.0,0,0"
    assert ask(esp, "B") == "B " + " ".join(str(i) for i in range(1, 17))
    assert ask(esp, "P " + " ".join(["0.1"] * 16)) == "OK"
    assert ask(esp, "P 0.1 0.2") == "ERR P needs 16 finite values"
    assert ask(esp, "J 17 0.1").startswith("ERR bad command")
    assert ask(esp, "J 1 nan").startswith("ERR") and ask(esp, "PING").startswith("ERR")
    assert ask(esp, "P " + " ".join(["0.1"] * 17)).startswith("ERR")  # one too many


def test_fake_v1_offline_servos(clock):
    esp = FakeEsp32(clock=clock, hand="v1", offline={9, "little_mcp_abd"})
    assert ask(esp, "P " + " ".join(["0.1"] * 16)) == f"OK offline {(1 << 8) | (1 << 15)}"
    assert ask(esp, "J 9 0.1") == "ERR middle_mcp_flex offline"
    assert ask(esp, "M 16 10") == "ERR little_mcp_abd offline"
    assert ask(esp, "R") == "OK"  # B refuses while joints hold
    assert ask(esp, "F").split()[9] == "nan,0,0,0,0,16"  # offline
    assert "9" not in ask(esp, "B").split()
    assert ask(esp, "I").split()[8 + 8].endswith(":0")


def test_fake_v0_has_no_bus_and_no_feedback(clock):
    esp = FakeEsp32(clock=clock)
    assert ask(esp, "B").startswith("ERR")
    assert ask(esp, "F") == "F " + " ".join(["nan,0,0,0"] * 8)


# ----- RealHand v1 over the fake ESP32 -----


def test_auto_detects_v1(real):
    assert real.spec is V1
    assert real.num_joints == 16
    assert "hand=v1-hls" in real.firmware_info


def test_auto_detects_v0(clock):
    assert RealHand(connection=FakeEsp32(clock=clock)).spec is V0


def test_wrong_variant_is_refused(clock):
    with pytest.raises(HandError, match="expected hand v0"):
        RealHand(connection=FakeEsp32(clock=clock, hand="v1"), hand="v0")
    assert RealHand(connection=FakeEsp32(clock=clock, hand="v1"), hand="v1").spec is V1


def test_v1_moves_to_targets_over_time(real, clock):
    q = np.clip(np.radians(np.linspace(0, 60, 16)), V1.lower, V1.upper)
    real.set_targets(q)
    assert real.offline_mask == 0
    assert real.is_moving()
    clock.t += 5.0
    assert real.positions() == pytest.approx(q, abs=1e-3)
    assert not real.is_moving()
    with pytest.raises(ValueError):
        real.set_targets(np.zeros(8))  # a v0-sized command


def test_v1_targets_are_clamped(real, clock):
    real.set_joint("little_mcp_abd", 1.0)  # limit is 20 deg
    clock.t += 5.0
    assert real.positions()[15] == pytest.approx(math.radians(20), abs=1e-3)


def test_v1_limp_joint_is_measured_then_held(real, esp, clock):
    esp.move_by_hand("middle_pip", 0.5)  # limp at start: moved by hand
    assert real.positions()[7] == pytest.approx(0.5)
    real.set_joint("index_pip", 0.2)  # sends all targets; middle_pip's target is still 0
    clock.t += 5.0
    assert real.positions()[7] == pytest.approx(0.0, abs=1e-3)
    with pytest.raises(RuntimeError):
        esp.move_by_hand("middle_pip", 0.3)  # torque on now
    real.release()
    esp.move_by_hand("middle_pip", 0.3)
    assert real.positions()[7] == pytest.approx(0.3)


def test_v1_feedback(real, esp):
    esp.load[2] = -12.5
    esp.set_online("ring_pip", False)
    fb = real.feedback()
    assert len(fb) == 16 and fb[2].name == "index_mcp_abd"
    assert fb[2].load == pytest.approx(-12.5)
    assert fb[2].temperature == 30 and fb[2].voltage == pytest.approx(5.0)
    assert not fb[10].online and math.isnan(fb[10].position)
    online = real.online()
    assert online.sum() == 15 and not online[10]
    assert math.isnan(real.measured_positions()[10])


def test_v1_offline_servos(clock):
    esp = FakeEsp32(clock=clock, hand="v1", offline={5})
    real = RealHand(connection=esp)
    real.set_targets(np.full(16, 0.3))
    assert real.offline_mask == 1 << 4
    clock.t += 5.0
    assert real.positions()[4] == 0.0  # didn't move
    assert real.positions()[0] == pytest.approx(0.3, abs=1e-3)
    with pytest.raises(HandError, match="offline"):
        real.command("J 5 0.1")
    real.release()
    assert real.scan_bus() == [i for i in range(1, 17) if i != 5]
    info = real.info()
    assert info[4].online is False and info[0].online is True
    esp.set_online(5)
    real.set_targets(np.full(16, 0.3))
    assert real.offline_mask == 0


def test_v1_calibration(real, esp, clock):
    real.raw_move("index_pip", 2000)  # clamped to 1024 ticks
    clock.t += 5.0
    assert real.positions()[0] == pytest.approx(1024 / TPR_1_2, abs=1e-3)
    with pytest.raises(HandError, match="release first"):
        real.zero()  # only while every joint is limp
    real.release()
    real.zero()
    assert real.positions() == pytest.approx(np.zeros(16))
    assert real.info()[0].zero_ticks == 2048 + 1024
    real.raw_move("index_pip", 100)
    clock.t += 5.0
    with pytest.raises(HandError, match="R first"):
        real.set_scale("index_pip", 2 * TPR_1_2)  # holding: K would change its goal clamp
    real.release()
    real.set_scale("index_pip", 2 * TPR_1_2)  # same ticks, half the angle
    assert real.positions()[0] == pytest.approx(50 / TPR_1_2, abs=1e-3)


def test_v0_has_no_servo_bus(clock):
    real = RealHand(connection=FakeEsp32(clock=clock))
    with pytest.raises(HandError):
        real.scan_bus()
    assert not real.online().any()


# ----- v1 protocol 2: torque, calibration in flash, watchdog, faults, health -----


def test_v1_feedback_has_current_and_state(real, esp):
    esp.current[0] = 320
    real.set_joint("index_pip", 0.2)
    fb = real.feedback()
    assert fb[0].current == 320 and fb[0].holding
    assert not fb[0].state & 32  # calibrated
    esp.set_online("ring_pip", False)
    assert math.isnan(real.feedback()[10].current) and real.feedback()[10].state & 16


def test_v1_torque_limit_and_budget(real, esp):
    real.set_torque_limit(400, "index_pip")
    real.set_torque_limit(300)
    assert esp.torque_ma[0] == 300 and esp.torque_ma[15] == 300
    with pytest.raises(HandError, match="720"):
        real.set_torque_limit(2000)
    real.set_supply_budget(8000)
    assert real.calibration()["budget_ma"] == 8000
    real.save_calibration()
    esp.budget_ma = 2500  # a reboot: the budget is not in flash
    real.load_calibration()
    assert real.calibration()["budget_ma"] == 2500
    other = RealHand(connection=FakeEsp32(clock=FakeClock(), hand="v1"), supply_budget=6000)
    assert other.calibration()["budget_ma"] == 6000


def test_v1_calibration_in_flash(clock):
    esp = FakeEsp32(clock=clock, hand="v1", calibrated=False)
    real = RealHand(connection=esp)
    real.set_targets(np.full(16, 0.1))
    assert real.offline_mask == (1 << 16) - 1  # nothing calibrated: no joint takes a target
    with pytest.raises(HandError, match="not calibrated"):
        real.command("J 2 0.1")
    esp.move_by_hand("index_mcp_flex", 0.1)
    real.zero_joint("index_mcp_flex")
    real.set_direction("index_mcp_flex", -1)
    cal = real.calibration()
    joint = cal["joints"]["index_mcp_flex"]
    assert cal["dirty"] and not cal["flash"]
    assert joint["zeroed"] and joint["direction_set"] and joint["direction"] == -1
    assert joint["zero_ticks"] == 2048 + round(0.1 * 1.4 * TPR_1_2 / 1.2)
    real.save_calibration()
    assert not real.calibration()["dirty"] and "cal=flash" in real.command("I")
    real.command("C defaults")
    assert real.calibration()["joints"]["index_mcp_flex"]["direction"] == 1
    real.load_calibration()
    assert real.calibration()["joints"]["index_mcp_flex"]["direction"] == -1
    real.command("J 2 0.1")  # calibrated now
    real.zero_joint("index_pip")
    real.set_direction("index_pip", 1)
    real.set_joint("index_pip", 0.1)
    with pytest.raises(HandError, match="holds"):
        real.zero_joint("index_pip")  # never while holding


def test_v1_servo_setup(clock):
    esp = FakeEsp32(clock=clock, hand="v1", calibrated=False)
    real = RealHand(connection=esp)
    for joint in ("index_pip", "index_mcp_flex", "index_mcp_abd"):
        real.zero_joint(joint)
        real.set_direction(joint, 1)
    esp.zero_set[2] = esp.dir_set[2] = False
    esp.set_up[2] = False  # a factory (multi-turn) servo
    real.set_targets(np.full(16, 0.1))
    assert real.offline_mask & 0b111 == 1 << 2  # (joints 4..16 are not calibrated either)
    with pytest.raises(HandError, match="not set up"):
        real.command("J 3 0.1")
    real.release()
    real.init_servo("index_mcp_abd")
    real.center_servo("index_mcp_abd")  # no zero yet: spool off, centring allowed
    real.release()
    with pytest.raises(HandError, match="not calibrated"):
        real.write_servo_limits("index_mcp_abd")
    real.zero_joint("index_mcp_abd")
    real.set_direction("index_mcp_abd", 1)
    real.write_servo_limits("index_mcp_abd")
    lo, hi = real.calibration()["joints"]["index_mcp_abd"]["servo_limits"]
    assert lo < 2048 < hi and hi - lo == pytest.approx(2 * 15 * TPR_1_2 * math.pi / 180 + 92, abs=2)
    with pytest.raises(HandError, match="has a zero"):
        real.center_servo("index_pip")  # its tendon is on
    real.change_servo_id(1, 20)
    with pytest.raises(HandError, match="already"):
        real.change_servo_id(2, 3)


def test_v1_watchdog_faults_and_health(real, esp, clock):
    assert esp.watchdog == (2000, 3000)  # switched on at connect
    assert RealHand(connection=FakeEsp32(clock=clock, hand="v1"), watchdog=None).command("W") == (
        "W 0 2000 off"
    )
    real.set_watchdog(0.2, hold=1.0)
    assert esp.watchdog == (200, 1000)
    with pytest.raises(HandError):
        real.set_watchdog(0.01)  # 10 ms: too short
    real.set_joint("index_pip", 0.3)
    esp.inject_fault("index_pip")
    system, joints = real.faults()
    assert system == 0 and joints == {"index_pip": 2}
    assert real.feedback()[0].state & 2
    with pytest.raises(HandError, match="fault"):
        real.command("J 1 0.1")
    real.clear_faults()
    assert real.faults() == (0, {})
    real.set_joint("index_pip", 0.1)
    health = real.health()
    assert health["online"] == 16 and health["link"] == "ok" and health["supply_v"] == 5.0


def test_v0_has_no_v1_extras(clock):
    real = RealHand(connection=FakeEsp32(clock=clock))
    with pytest.raises(HandError, match="no servos"):
        real.set_torque_limit(300)
