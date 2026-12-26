"""RealHand: talks to the ESP32 firmware over USB serial (text protocol, firmware/README.md).

Both hands use the same base protocol with a different number of joints. The variant (v0: 8
steppers, v1: 16 HLS3606M servos, 20 joints) is read from the firmware's `I` line, or can be given.
The v1 firmware (0.5.0, protocol 2) adds torque limits, calibration in flash, a watchdog, faults
and health (see the v1 section below and firmware/README.md). Example:

    from tendra import RealHand
    with RealHand() as hand:            # finds the ESP32 and the hand variant automatically
        hand.set_joint("index_pip", 0.8)
        print(hand.positions())         # v1: measured by the servos; v0: counted steps
        print(hand.feedback())          # v1: position, load, temperature, voltage, current per joint
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
import serial
from serial.tools import list_ports

from tendra.hand import Hand, HandError
from tendra.joints import HANDS, V0, HandSpec, get_hand

ESPRESSIF_USB_VID = 0x303A  # native USB of the ESP32-S3


def find_port() -> str:
    """Serial port of the first connected ESP32-S3 (native USB)."""
    for port in list_ports.comports():
        if port.vid == ESPRESSIF_USB_VID:
            return port.device
    found = ", ".join(p.device for p in list_ports.comports()) or "none"
    raise HandError(f"No ESP32-S3 found on USB (ports: {found}). Is it plugged in?")


@dataclass(frozen=True)
class JointFeedback:
    """One joint's measured state (from `F`). Without data (offline servo, or v0): NaN."""

    name: str
    position: float  # rad, NaN if unknown
    load: float  # % of max torque, positive = pulling toward closing
    temperature: float  # deg C
    voltage: float  # V
    current: float = math.nan  # mA, positive = pulling toward closing (v1 protocol 2)
    # state bits: 1 torque on, 2 fault, 4 not set up, 8 derated, 16 offline, 32 not calibrated
    state: int = 0

    @property
    def online(self) -> bool:
        return not math.isnan(self.position)

    @property
    def holding(self) -> bool:
        return bool(self.state & 1)


@dataclass(frozen=True)
class JointInfo:
    """One joint's calibration, from the `I` line."""

    name: str
    scale: float  # native units (steps or servo ticks) per joint radian
    zero_ticks: int | None = None  # v1: servo reading at q = 0 (copy into config_v1.h)
    online: bool | None = None  # v1: does the servo answer?


def parse_info(line: str) -> tuple[HandSpec, list[JointInfo]]:
    """Hand variant and per-joint calibration from the firmware's `I` reply."""
    tokens = line.split()
    if not tokens or tokens[0] != "I":
        raise HandError(f"bad info reply: {line!r}")
    fields = dict(t.split("=", 1) for t in tokens if "=" in t)
    if fields.get("hand") == "v1-servo":
        raise HandError(
            "this board runs the old SCS0009 V1 firmware (0.4.x); the V1 hand now uses HLS3606M "
            f"servos: flash env hand_v1_servo (firmware 0.5.0) ({line!r})"
        )
    if "hand" in fields:
        spec = next((s for s in HANDS.values() if s.firmware_variant == fields["hand"]), None)
        if spec is None:
            raise HandError(f"unknown hand variant {fields['hand']!r} in {line!r}")
        if "joints" in fields and int(fields["joints"]) != spec.num_joints:
            # e.g. a board still on the 20-servo V1 firmware (0.3.x): its IDs mean other joints now
            raise HandError(
                f"the firmware reports {fields['joints']} joints, this software expects "
                f"{spec.num_joints} for {spec.name}: flash the current firmware ({line!r})"
            )
    elif "joints" in fields:
        n = int(fields["joints"])
        spec = next((s for s in HANDS.values() if s.num_joints == n), None)
        if spec is None:
            raise HandError(f"no known hand has {n} joints: {line!r}")
    else:
        spec = V0  # oldest firmware: no fields
    joints = []
    for t in tokens:
        name, *values = t.split(":")
        if name in spec.joint_names and values:
            joints.append(
                JointInfo(
                    name,
                    float(values[0]),
                    int(values[1]) if len(values) > 1 else None,
                    values[2] == "1" if len(values) > 2 else None,
                )
            )
    return spec, joints


class RealHand(Hand):
    def __init__(
        self,
        port: str | None = None,
        *,
        connection=None,
        timeout: float = 1.0,
        hand: str | HandSpec | None = None,
        watchdog: tuple[float, float] | None = (2.0, 3.0),
        supply_budget: float | None = None,
    ):
        """Open `port` (auto-detected if None), or use an existing serial-like `connection`.

        `hand` ("v0", "v1") is detected from the firmware if None; if given, it must match.
        v1 only: `watchdog` = (timeout, hold) in s, switched on at connect: if this program stops
        sending (crash, USB pulled) the hand holds `hold` s more, then relaxes (stops, 150 mA).
        Any command counts, so a long idle pause in a REPL also relaxes it; None leaves it off.
        `supply_budget` [mA] is sent at connect (the firmware does not store it; default 2500).
        """
        if connection is None:
            connection = serial.Serial(port or find_port(), 921600, timeout=timeout)
        self._conn = connection
        self._conn.reset_input_buffer()
        self.firmware_info = self.command("I")
        detected, _ = parse_info(self.firmware_info)
        if hand is not None and get_hand(hand) != detected:
            raise HandError(
                f"expected hand {get_hand(hand).name}, but the firmware runs {detected.name}: "
                f"{self.firmware_info!r}"
            )
        self.spec = detected
        self._targets = np.zeros(self.num_joints)
        self.offline_mask = 0  # v1: joints that didn't take the last P (bit i = joint i)
        if self.spec.has_feedback:
            if supply_budget is not None:
                self.set_supply_budget(supply_budget)
            if watchdog is not None:
                self.set_watchdog(*watchdog)

    # ----- protocol -----

    def command(self, line: str) -> str:
        """Send one command, return its reply line. Raises HandError on ERR or timeout."""
        self._conn.write((line + "\n").encode("ascii"))
        reply = self._conn.readline().decode("ascii", errors="replace").strip()
        if not reply:
            raise HandError(f"no reply to {line!r} (timeout)")
        if reply.startswith("ERR"):
            raise HandError(f"{line!r} -> {reply}")
        return reply

    def status(self) -> tuple[np.ndarray, int]:
        """(positions, moving bitmask). v0: counted steps; v1: measured by the servos."""
        parts = self.command("S").split()
        if parts[0] != "S" or len(parts) != self.num_joints + 2:
            raise HandError(f"bad status reply: {parts!r}")
        return np.array([float(v) for v in parts[1:-1]]), int(parts[-1])

    def feedback(self) -> list[JointFeedback]:
        """Measured state per joint (`F`). v0 and offline servos have NaN positions."""
        parts = self.command("F").split()
        if parts[0] != "F" or len(parts) != self.num_joints + 1:
            raise HandError(f"bad feedback reply: {parts!r}")
        result = []
        for name, part in zip(self.joint_names, parts[1:], strict=True):
            values = part.split(",")
            if len(values) not in (4, 6):
                raise HandError(f"bad feedback for {name}: {part!r}")
            q, load, temp, volt = (float(v) for v in values[:4])
            if len(values) == 6:
                current = math.nan if math.isnan(q) else float(values[4])
                result.append(JointFeedback(name, q, load, temp, volt, current, int(values[5])))
            else:
                result.append(JointFeedback(name, q, load, temp, volt))
        return result

    def measured_positions(self) -> np.ndarray:
        """Measured joint positions from `F`, NaN where a servo is offline (v0: all NaN)."""
        return np.array([fb.position for fb in self.feedback()])

    def online(self) -> np.ndarray:
        """Bool per joint: does its motor answer? (v0 steppers can't tell: all False.)"""
        return np.isfinite(self.measured_positions())

    def scan_bus(self) -> list[int]:
        """IDs of the servos that answer a ping (`B`, v1 only; takes up to ~0.5 s)."""
        if not self.spec.has_feedback:
            raise HandError(f"hand {self.spec.name} has no servo bus")
        parts = self.command("B").split()
        if parts[0] != "B":
            raise HandError(f"bad scan reply: {parts!r}")
        return [int(p) for p in parts[1:]]

    def info(self) -> list[JointInfo]:
        """Per-joint calibration (scale; v1 also zero ticks and online), read fresh from `I`."""
        return parse_info(self.command("I"))[1]

    # ----- Hand interface -----

    def set_targets(self, q: Sequence[float]) -> None:
        q = self._check(q)
        reply = self.command("P " + " ".join(f"{v:.4f}" for v in q))
        parts = reply.split()
        self.offline_mask = int(parts[2]) if parts[:2] == ["OK", "offline"] else 0
        self._targets = q.copy()

    def positions(self) -> np.ndarray:
        return self.status()[0]

    def targets(self) -> np.ndarray:
        return self._targets.copy()

    def is_moving(self) -> bool:
        return self.status()[1] != 0

    def stop(self) -> None:
        self.command("X")
        self._targets = self.positions()

    def release(self) -> None:
        self.command("R")

    def close(self) -> None:
        self._conn.close()

    # ----- setup and calibration (see the checklists in firmware/README.md) -----

    def zero(self) -> None:
        """Declare the current pose straight (q = 0). Straighten the joints by hand first."""
        self.command("Z")
        self._targets = np.zeros(self.num_joints)

    def raw_move(self, joint: int | str, steps: int) -> None:
        """Move one joint by raw motor units (steps / servo ticks), ignoring joint limits."""
        self.command(f"M {self.spec.joint_index(joint) + 1} {int(steps)}")

    def set_scale(self, joint: int | str, steps_per_rad: float) -> None:
        """Native units (steps / servo ticks) per joint radian. v1: only while the joint is limp."""
        self.command(f"K {self.spec.joint_index(joint) + 1} {steps_per_rad:.3f}")

    def set_limits(self, max_vel: float, max_acc: float, joint: int | str | None = None) -> None:
        """Velocity [rad/s] and acceleration [rad/s^2] limits for one joint, or all if None."""
        i = 0 if joint is None else self.spec.joint_index(joint) + 1
        self.command(f"V {i} {max_vel:.4f} {max_acc:.4f}")

    # ----- v1 (HLS firmware 0.5.0): torque, calibration in flash, watchdog, faults, health -----

    def _joint_or_all(self, joint: int | str | None) -> int:
        return 0 if joint is None else self.spec.joint_index(joint) + 1

    def _servo_only(self) -> None:
        if not self.spec.has_feedback:
            raise HandError(f"hand {self.spec.name} has no servos")

    def set_torque_limit(self, milliamps: float, joint: int | str | None = None) -> None:
        """Torque (current) limit in mA for one joint, or all if None (30..720; ~6.5 mA per unit)."""
        self._servo_only()
        self.command(f"T {self._joint_or_all(joint)} {milliamps:.0f}")

    def set_supply_budget(self, milliamps: float) -> None:
        """Supply current budget: above it the firmware scales every torque limit down together."""
        self._servo_only()
        self.command(f"G {milliamps:.0f}")

    def set_watchdog(self, timeout: float, hold: float = 2.0) -> None:
        """If no command arrives for `timeout` s, hold `hold` s more, then relax (stop + gentle torque).

        Any command (also `positions()`) counts as a sign of life. `timeout=0` turns it off."""
        self._servo_only()
        self.command(f"W {round(timeout * 1000)} {round(hold * 1000)}")

    def faults(self) -> tuple[int, dict[str, int]]:
        """(system fault bits, {joint: fault bits | servo error bits << 8}) for joints with a fault."""
        self._servo_only()
        parts = self.command("E").split()
        if parts[0] != "E" or len(parts) != self.num_joints + 2:
            raise HandError(f"bad fault reply: {parts!r}")
        joints = {n: int(v) for n, v in zip(self.joint_names, parts[2:], strict=True) if int(v)}
        return int(parts[1]), joints

    def clear_faults(self) -> None:
        """Clear latched faults. Joints stay limp until their next target."""
        self._servo_only()
        self.command("E clear")

    def health(self) -> dict[str, float | str]:
        """Bus and supervisor numbers from `H` (supply_v, current_ma, link, bus_timeouts, ...)."""
        self._servo_only()
        parts = self.command("H").split()
        if parts[0] != "H":
            raise HandError(f"bad health reply: {parts!r}")
        out: dict[str, float | str] = {}
        for p in parts[1:]:
            key, _, value = p.partition("=")
            try:
                out[key] = float(value)
            except ValueError:
                out[key] = value
        return out

    def calibration(self) -> dict:
        """Calibration from `C`: {"dirty", "flash", "budget_ma", "joints": {name: {...}}}."""
        self._servo_only()
        parts = self.command("C").split()
        if parts[0] != "C":
            raise HandError(f"bad calibration reply: {parts!r}")
        head = dict(p.split("=", 1) for p in parts[1:4])
        joints = {}
        for p in parts[4:]:
            name, zero, sign, tpr, ma, zeroed, setup, lo, hi = p.split(":")
            joints[name] = {
                "zero_ticks": int(zero),
                "direction": int(sign),
                "ticks_per_rad": float(tpr),
                "torque_ma": float(ma),
                "zeroed": bool(int(zeroed) & 1),
                "direction_set": bool(int(zeroed) & 2),
                "set_up": setup == "1",
                "servo_limits": (int(lo), int(hi)),
            }
        return {
            "dirty": head["dirty"] == "1",
            "flash": head["flash"] == "1",
            "budget_ma": float(head["budget"]),
            "joints": joints,
        }

    def save_calibration(self) -> None:
        """Store the calibration (zeros, directions, scales, torque and speed limits) in flash.

        Joint targets (P/J) are refused for a joint until it has a zero and a confirmed direction."""
        self._servo_only()
        self.command("C save")

    def load_calibration(self) -> None:
        self._servo_only()
        self.command("C load")

    def zero_joint(self, joint: int | str) -> None:
        """This joint's current pose is its zero (straighten it by hand, torque off)."""
        self._servo_only()
        self.command(f"C {self.spec.joint_index(joint) + 1} zero")

    def set_direction(self, joint: int | str, sign: int) -> None:
        """+1: more servo ticks close the joint; -1: they open it (torque off)."""
        self._servo_only()
        if sign not in (1, -1):
            raise ValueError("sign must be +1 or -1")
        self.command(f"C {self.spec.joint_index(joint) + 1} dir {sign}")

    def init_servo(self, joint: int | str) -> None:
        """Make a factory (multi-turn) servo a single-turn position servo (EEPROM, torque off)."""
        self._servo_only()
        self.command(f"C {self.spec.joint_index(joint) + 1} init")

    def write_servo_limits(self, joint: int | str) -> None:
        """Write the joint's range (+ margin) as the servo's own angle limits (EEPROM backstop)."""
        self._servo_only()
        self.command(f"C {self.spec.joint_index(joint) + 1} limits")

    def center_servo(self, joint: int | str) -> None:
        """Ramp the horn to the encoder centre (2048), before mounting a spool. Refused once the
        joint has a zero (its tendon is presumably on); `C defaults` first to redo a spool."""
        self._servo_only()
        self.command(f"C {self.spec.joint_index(joint) + 1} center")

    def change_servo_id(self, old: int, new: int) -> None:
        """Change a servo's bus ID (EEPROM). Connect only that servo; every joint limp."""
        self._servo_only()
        self.command(f"N {int(old)} {int(new)}")
