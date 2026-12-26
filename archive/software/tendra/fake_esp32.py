"""A software stand-in for the ESP32 firmware, for testing without hardware.

It speaks the same text protocol (firmware/README.md) and behaves like a serial port, so it can
be passed to `RealHand(connection=FakeEsp32())`. Motion is simplified: each joint moves toward
its target at constant maximum speed (the real firmware also ramps the acceleration).

    FakeEsp32()                              # v0: 8 steppers
    FakeEsp32(hand="v1")                     # v1: 16 HLS3606M servos, all online
    FakeEsp32(hand="v1", offline={9, 16})    # v1 with servos 9 and 16 not answering
    FakeEsp32(hand="v1", calibrated=False)   # v1 fresh from the factory: P/J refused until C i zero/dir

v1 emulates the HLS hand firmware 0.5.0 (firmware/src/hand_v1/): servos start limp (torque off)
and switch on with the first target; offline servos ignore `P`, refuse `J`/`M`
(`ERR <joint> offline`), report `nan,0,0,0,0,<state>` in `F` and are missing from `B`.
Calibration (`Z`, `C i zero|dir`) is only accepted while every joint is limp; joint targets need
a zero and a confirmed direction (by default the fake starts calibrated, as if loaded from flash). Numbers are parsed
strictly (nan/inf refused). A limp servo can be moved "by hand" with `move_by_hand()`, and `S`
reports the measured position. Faults can be injected with `inject_fault()`.
"""

import math
import time
from collections.abc import Iterable

import numpy as np

from tendra.joints import HandSpec, get_hand

# v0: 28BYJ-48 half-step
DEFAULT_STEPS_PER_RAD = 4075.772 / (2 * np.pi)
DEFAULT_MAX_VEL = 800 / DEFAULT_STEPS_PER_RAD  # rad/s, same as the firmware defaults
MAX_RAW_MOVE = 4096

# v1: HLS3606M (firmware/include/config_v1.h, firmware/src/hls_protocol.h)
SERVO_TICKS_PER_RAD = 4096 / (2 * np.pi)  # ~651.9
FIRMWARE_VERSION_V1 = "0.5.0"  # firmware/include/config_v1.h
PROTOCOL_VERSION_V1 = 2
SERVO_TICKS_MIN, SERVO_TICKS_MAX = 0, 4095
SERVO_ZERO_TICKS = 2048
SERVO_DEFAULT_MAX_VEL = 1.5  # rad/s
SERVO_MAX_TICKS_PER_S = 3000.0  # the firmware's hard cap on its own ramp
SERVO_MAX_RAW_MOVE = 1024
SERVO_LIMIT_MARGIN = 46  # ticks, `C i limits`
DEFAULT_TORQUE_MA, MIN_TORQUE_MA, MAX_TORQUE_MA = 500.0, 30.0, 720.0
DEFAULT_BUDGET_MA = 2500.0

# Per-joint state bits in F (firmware/src/hand_v1/hls_servo.h, namespace jstate)
STATE_TORQUE_ON, STATE_FAULT, STATE_NOT_SET_UP = 1, 2, 4
STATE_DERATED, STATE_OFFLINE, STATE_NOT_CALIBRATED = 8, 16, 32
# What `C save` keeps (the supply budget is not stored)
_CAL_KEYS = ("zero_ticks", "invert", "zero_set", "dir_set", "scale", "torque_ma", "max_vel")
# Fault bits in E (namespace fault)
FAULT_SERVO_ERROR, FAULT_HOT, FAULT_RESET, FAULT_LOST, FAULT_SUPPLY = 1, 2, 4, 8, 16


class _Err(Exception):
    """An ERR reply with a specific reason."""


def _num(token: str) -> float:
    v = float(token)
    if not math.isfinite(v):
        raise ValueError(token)
    return v


def _int(token: str) -> int:
    return int(token)  # "1.5" and "nan" raise ValueError, like strtol with a full-token check


class FakeEsp32:
    def __init__(
        self,
        clock=time.monotonic,
        *,
        hand: str | HandSpec = "v0",
        offline: Iterable[int | str] = (),
        calibrated: bool = True,
    ):
        self.spec = get_hand(hand)
        self.servo = self.spec.has_feedback
        n = self.spec.num_joints
        self._clock = clock
        self._t = clock()
        self.pos = np.zeros(n)  # v1: the measured (servo) position
        self.target = np.zeros(n)
        if self.servo:
            # ticks per joint radian = servo_per_joint (drum / spool) x ticks per servo radian
            self.scale = SERVO_TICKS_PER_RAD * np.array(self.spec.servo_per_joint or [1.0] * n)
            self.max_vel = np.full(n, SERVO_DEFAULT_MAX_VEL)
            self.zero_ticks = np.full(n, SERVO_ZERO_TICKS, dtype=int)
        else:
            self.scale = np.full(n, DEFAULT_STEPS_PER_RAD)
            self.max_vel = np.full(n, DEFAULT_MAX_VEL)
        # v0 steppers re-energise on any move, so they always count as "on".
        self.torque = np.full(n, not self.servo)
        self.online = np.ones(n, dtype=bool)
        for joint in offline:
            self.set_online(joint, False)
        # Feedback values reported by F (v1); tests may change them.
        self.load = np.zeros(n)  # % of max torque
        self.temperature = np.full(n, 30.0)  # deg C
        self.voltage = np.full(n, 5.0)  # V
        self.current = np.zeros(n)  # mA
        # v1 calibration and supervisor state
        self.invert = np.zeros(n, dtype=bool)
        self.zero_set = np.full(n, calibrated)
        self.dir_set = np.full(n, calibrated)
        self.torque_ma = np.full(n, DEFAULT_TORQUE_MA)
        self.set_up = np.ones(n, dtype=bool)  # position mode with real angle limits
        self.servo_limits = np.tile([SERVO_TICKS_MIN, SERVO_TICKS_MAX], (n, 1))
        self.faults = np.zeros(n, dtype=int)
        self.system_faults = 0
        self.budget_ma = DEFAULT_BUDGET_MA
        self.cal_dirty = False
        self.cal_flash = calibrated
        self.flash: dict | None = None  # what `C save` stored
        self.watchdog = (0, 2000)  # (timeout ms, hold ms)
        self.bus_ids = list(self.spec.servo_ids)  # IDs that answer a ping (for N)
        self._lo, self._hi = self.spec.lower, self.spec.upper
        self._replies: list[bytes] = []
        self.log: list[str] = []  # every command received, for tests

    # ----- serial-port-like interface -----

    def write(self, data: bytes) -> int:
        for line in data.decode("ascii").splitlines():
            if line.strip():
                self.log.append(line.strip())
                self._replies.append((self._handle(line.strip()) + "\n").encode("ascii"))
        return len(data)

    def readline(self) -> bytes:
        return self._replies.pop(0) if self._replies else b""

    def reset_input_buffer(self) -> None:
        self._replies.clear()

    def close(self) -> None:
        pass

    # ----- test helpers (the physical world) -----

    def _index(self, joint: int | str) -> int:
        """Joint name, or 1-based motor number / servo ID."""
        return self.spec.joint_index(joint) if isinstance(joint, str) else self._joint(str(joint))

    def set_online(self, joint: int | str, online: bool = True) -> None:
        """Connect or disconnect a servo (joint name or servo ID)."""
        i = self._index(joint)
        self.online[i] = online
        if not online:
            self.torque[i] = False if self.servo else self.torque[i]

    def move_by_hand(self, joint: int | str, q: float) -> None:
        """Move a limp (torque-off) joint by hand to `q` rad (joint name or servo ID)."""
        i = self._index(joint)
        self._advance()
        if self.torque[i]:
            raise RuntimeError("the servo is holding its position; release it (R) first")
        self.pos[i] = self.target[i] = q

    def inject_fault(self, joint: int | str, bits: int = FAULT_HOT) -> None:
        """A servo fault (latched, switches the servo off), like the firmware's addFault()."""
        i = self._index(joint)
        self._advance()
        self.faults[i] |= bits
        self.torque[i] = False
        self.target[i] = self.pos[i]

    # ----- firmware behaviour -----

    def _speed(self) -> np.ndarray:
        if self.servo:
            return np.minimum(self.max_vel, SERVO_MAX_TICKS_PER_S / self.scale)
        return self.max_vel

    def _advance(self) -> None:
        now = self._clock()
        dt, self._t = now - self._t, now
        step = self._speed() * dt
        moving = self.torque
        self.pos[moving] += np.clip(self.target - self.pos, -step, step)[moving]

    def _joint(self, token: str) -> int:
        i = int(token)
        if not 1 <= i <= self.spec.num_joints:
            raise ValueError(token)
        return i - 1

    def _moving_mask(self) -> int:
        return sum(1 << i for i in range(self.spec.num_joints) if self.pos[i] != self.target[i])

    def _ready(self, i: int) -> bool:
        return bool(self.online[i] and self.set_up[i] and self.faults[i] == 0)

    def _ready_for_joint(self, i: int) -> bool:
        return self._ready(i) and bool(self.zero_set[i] and self.dir_set[i])

    def _why_not(self, i: int) -> str:
        if not self.online[i]:
            return "offline"
        if self.faults[i]:
            return "fault (E)"
        if not self.set_up[i]:
            return "not set up (C i init)"
        if not self.zero_set[i]:
            return "not calibrated (C i zero)"
        if not self.dir_set[i]:
            return "direction not confirmed (C i dir 1|-1)"
        return "ok"

    def _switch_on(self, i: int) -> bool:
        """v1 HlsServo::ensureTorque(): only a ready servo can be switched on, holding still."""
        if not self.servo:
            return True
        if not self._ready(i):
            return False
        if not self.torque[i]:
            self.target[i] = self.pos[i]  # hold exactly where it is, then torque on
            self.torque[i] = True
        return True

    def _set_target(self, i: int, q: float) -> None:
        q = float(np.clip(q, self._lo[i], self._hi[i]))
        if self._switch_on(i):
            self.target[i] = q

    def _ticks(self, i: int, q: float) -> float:
        sign = -1 if self.invert[i] else 1
        return self.zero_ticks[i] + sign * self.scale[i] * q

    def _state_bits(self, i: int) -> int:
        b = 0
        if self.torque[i]:
            b |= STATE_TORQUE_ON
        if self.faults[i]:
            b |= STATE_FAULT
        if not self.set_up[i]:
            b |= STATE_NOT_SET_UP
        if self.online[i] and self.temperature[i] >= 60:
            b |= STATE_DERATED
        if not self.online[i]:
            b |= STATE_OFFLINE
        if not (self.zero_set[i] and self.dir_set[i]):
            b |= STATE_NOT_CALIBRATED
        return b

    def _info(self) -> str:
        n = self.spec.num_joints
        if self.servo:
            head = (
                f"I tendra-hand fw {FIRMWARE_VERSION_V1} hand={self.spec.firmware_variant} joints={n}"
                f" proto={PROTOCOL_VERSION_V1} cal={'flash' if self.cal_flash else 'defaults'}"
            )
            joints = (
                f"{name}:{self.scale[i]:.2f}:{self.zero_ticks[i]}:{int(self.online[i])}"
                for i, name in enumerate(self.spec.joint_names)
            )
        else:
            head = f"I tendra-hand fw 0.1.0 joints={n}"
            joints = (f"{name}:{self.scale[i]:.2f}" for i, name in enumerate(self.spec.joint_names))
        return " ".join((head, *joints))

    def _feedback(self) -> str:
        parts = []
        for i in range(self.spec.num_joints):
            if not self.servo:
                parts.append("nan,0,0,0")
            elif self.online[i]:
                parts.append(
                    f"{self.pos[i]:.4f},{self.load[i]:.1f},{self.temperature[i]:.0f},"
                    f"{self.voltage[i]:.1f},{self.current[i]:.0f},{self._state_bits(i)}"
                )
            else:
                parts.append(f"nan,0,0,0,0,{self._state_bits(i)}")
        return "F " + " ".join(parts)

    def _calibration_line(self) -> str:
        parts = [
            f"C dirty={int(self.cal_dirty)} flash={int(self.cal_flash)} budget={self.budget_ma:.0f}"
        ]
        for i, name in enumerate(self.spec.joint_names):
            lo, hi = self.servo_limits[i]
            parts.append(
                f"{name}:{self.zero_ticks[i]}:{-1 if self.invert[i] else 1}:{self.scale[i]:.2f}:"
                f"{self.torque_ma[i]:.0f}:{int(self.zero_set[i]) | 2 * int(self.dir_set[i])}:"
                f"{int(self.set_up[i])}:{lo}:{hi}"
            )
        return " ".join(parts)

    def _cal_snapshot(self) -> dict:
        return {k: getattr(self, k).copy() for k in _CAL_KEYS}

    def _handle(self, line: str) -> str:
        self._advance()
        cmd, *args = line.split()
        try:
            if len(cmd) != 1:
                raise ValueError(cmd)
            if self.servo:
                return self._handle_v1(cmd.upper(), args)
            return self._handle_v0(cmd.upper(), args)
        except _Err as e:
            return f"ERR {e}"
        except (ValueError, IndexError):
            return (
                "ERR bad command (send ? for the list)"
                if self.servo
                else "ERR bad command (send I for info)"
            )

    # ----- v0: steppers (firmware/src/main.cpp) -----

    def _handle_v0(self, cmd: str, args: list[str]) -> str:
        n = self.spec.num_joints
        match cmd:
            case "P":
                if len(args) < n:
                    return f"ERR P needs {n} values"
                for i, a in enumerate(args[:n]):
                    self._set_target(i, float(a))
            case "J":
                self._set_target(self._joint(args[0]), float(args[1]))
            case "S":
                return "S " + " ".join(f"{p:.4f}" for p in self.pos) + f" {self._moving_mask()}"
            case "F":
                return self._feedback()
            case "X":
                self.target = self.pos.copy()
            case "R":
                pass
            case "Z":
                if np.any(self.pos != self.target):
                    return "ERR joints are moving"
                self.pos[:] = 0
                self.target[:] = 0
            case "M":
                i = self._joint(args[0])
                raw = max(-MAX_RAW_MOVE, min(MAX_RAW_MOVE, int(args[1])))
                self.target[i] += raw / self.scale[i]
            case "K":
                i, scale = self._joint(args[0]), float(args[1])
                if scale <= 0:
                    raise ValueError(args[1])
                self.scale[i] = scale
            case "V":
                i, vel, acc = int(args[0]), float(args[1]), float(args[2])
                if not 0 <= i <= n or vel <= 0 or acc <= 0:
                    raise ValueError(cmd)
                self.max_vel[slice(None) if i == 0 else i - 1] = vel
            case "I":
                return self._info()
            case _:
                raise ValueError(cmd)
        return "OK"

    # ----- v1: HLS servos (firmware/src/hand_v1/commands.cpp) -----

    def _handle_v1(self, cmd: str, args: list[str]) -> str:
        n = self.spec.num_joints
        names = self.spec.joint_names
        match cmd:
            case "P":
                if len(args) != n:
                    raise _Err(f"P needs {n} finite values")
                try:
                    q = [_num(a) for a in args]
                except ValueError:
                    raise _Err(f"P needs {n} finite values") from None
                skipped = 0
                for i in range(n):
                    if self._ready_for_joint(i):
                        self._set_target(i, q[i])
                    else:
                        skipped |= 1 << i
                return f"OK offline {skipped}" if skipped else "OK"
            case "J" | "M":
                if len(args) != 2:
                    raise ValueError(cmd)
                i = self._joint(args[0])
                value = _num(args[1]) if cmd == "J" else _int(args[1])
                ready = self._ready_for_joint(i) if cmd == "J" else self._ready(i)
                if not ready:
                    raise _Err(f"{names[i]} {self._why_not(i)}")
                if cmd == "J":
                    self._set_target(i, value)
                else:
                    raw = max(-SERVO_MAX_RAW_MOVE, min(SERVO_MAX_RAW_MOVE, value))
                    self._switch_on(i)
                    sign = -1 if self.invert[i] else 1
                    # Clamped to the servo's own limits, not to the joint limits.
                    lo_t, hi_t = self.servo_limits[i]
                    t = np.clip(self._ticks(i, self.target[i]) + sign * raw, lo_t, hi_t)
                    self.target[i] = sign * (t - self.zero_ticks[i]) / self.scale[i]
            case "S" if not args:
                return "S " + " ".join(f"{p:.4f}" for p in self.pos) + f" {self._moving_mask()}"
            case "F" if not args:
                return self._feedback()
            case "X":
                self.target = self.pos.copy()
            case "R":
                self.target = self.pos.copy()
                self.torque[:] = False
            case "Z" if not args:
                if self.torque.any():
                    raise _Err("release first (R), then straighten the joints by hand")
                on = self.online
                self.zero_ticks[on] = np.round(
                    [self._ticks(i, self.pos[i]) for i in np.flatnonzero(on)]
                ).astype(int)
                self.zero_set[on] = True
                self.pos[on] = 0
                self.target[on] = 0
                self.cal_dirty = True
                return f"OK zeroed {int(on.sum())} joints (C save to keep)"
            case "K":
                i, scale = self._joint(args[0]), _num(args[1])
                if not 100 <= scale <= 5000:
                    raise _Err("scale must be 100..5000 ticks/rad")
                if self.torque[i]:
                    raise _Err(f"{self.spec.joint_names[i]} is holding: R first, then K")
                # The servo stays at the same ticks; only the conversion changes.
                self.pos[i] *= self.scale[i] / scale
                self.target[i] *= self.scale[i] / scale
                self.scale[i] = scale
                self.cal_dirty = True
            case "V":
                i, vel, acc = _int(args[0]), _num(args[1]), _num(args[2])
                if not 0 <= i <= n:
                    raise ValueError(cmd)
                if not (0 < vel <= 8.0 and 0 < acc <= 60.0):
                    raise _Err("need 0 < v <= 8.0 and 0 < a <= 60.0")
                for k in range(n):
                    if (i == 0 or k == i - 1) and self.pos[k] != self.target[k]:
                        name = self.spec.joint_names[k]
                        raise _Err(f"{name} moving: change V when it stands still")
                self.max_vel[slice(None) if i == 0 else i - 1] = vel
                self.cal_dirty = True
            case "T":
                i, ma = _int(args[0]), _num(args[1])
                if not 0 <= i <= n or len(args) != 2:
                    raise ValueError(cmd)
                if not MIN_TORQUE_MA <= ma <= MAX_TORQUE_MA:
                    raise _Err(f"torque limit must be {MIN_TORQUE_MA:.0f}..{MAX_TORQUE_MA:.0f} mA")
                self.torque_ma[slice(None) if i == 0 else i - 1] = ma
                self.cal_dirty = True
            case "G":
                ma = _num(args[0])
                if not 500 <= ma <= 30000:
                    raise _Err("budget must be 500..30000 mA")
                self.budget_ma = ma
                self.cal_dirty = True
            case "B" if not args:
                if self.torque.any():
                    raise _Err("release first (R): a scan pauses the goal stream")
                ids = [sid for sid, i in self._bus_map() if i is None or self.online[i]]
                return "B" + "".join(f" {sid}" for sid in sorted(ids))
            case "I" if not args:
                return self._info()
            case "C":
                return self._calibrate(args)
            case "W":
                if not args:
                    state = "off" if self.watchdog[0] == 0 else "ok"
                    return f"W {self.watchdog[0]} {self.watchdog[1]} {state}"
                ms, hold = _int(args[0]), _int(args[1]) if len(args) > 1 else 2000
                if ms != 0 and not 50 <= ms <= 10000:
                    raise _Err("timeout must be 0 (off) or 50..10000 ms")
                if not 0 <= hold <= 60000:
                    raise _Err("hold must be 0..60000 ms")
                self.watchdog = (ms, hold)
            case "E":
                if args == ["clear"]:
                    self.faults[:] = 0
                    self.system_faults = 0
                    return "OK faults cleared (joints stay limp until their next target)"
                if args:
                    raise _Err("usage: E | E clear")
                return f"E {self.system_faults} " + " ".join(str(int(f)) for f in self.faults)
            case "H" if not args:
                on = self.online
                link = "off" if self.watchdog[0] == 0 else "ok"
                return (
                    f"H online={int(on.sum())} holding={int(self.torque.sum())} link={link} "
                    f"supply_v={np.median(self.voltage[on]) if on.any() else 0:.2f} "
                    f"current_ma={np.abs(self.current[on]).sum():.0f} budget_ma={self.budget_ma:.0f} "
                    f"budget_scale=1.00 loop_max_us=1200 goal_frames=0 polls=0 bus_timeouts=0 "
                    f"bad_frames=0 sys_faults={self.system_faults}"
                )
            case "N":
                old, new = _int(args[0]), _int(args[1])
                if not (0 <= old <= 253 and 0 <= new <= 253) or len(args) != 2:
                    raise _Err("usage: N <old id> <new id>  (0..253)")
                if old == new:
                    raise _Err("bad IDs")
                if self.torque.any():
                    raise _Err("release first (R)")
                if old not in self.bus_ids:
                    raise _Err("old ID does not answer")
                if new in self.bus_ids:
                    raise _Err("new ID is already on the bus")
                self.bus_ids[self.bus_ids.index(old)] = new
                return f"OK servo {old} is now ID {new} (saved in the servo). Label it!"
            case "?":
                return "? P q1..q16 | J i q | ... (firmware/README.md)"
            case _:
                raise ValueError(cmd)
        return "OK"

    def _bus_map(self) -> list[tuple[int, int | None]]:
        """(bus ID, joint index or None) for every servo that is on the bus."""
        return [
            (sid, self.spec.servo_ids.index(sid) if sid in self.spec.servo_ids else None)
            for sid in self.bus_ids
        ]

    def _calibrate(self, args: list[str]) -> str:
        if not args:
            return self._calibration_line()
        names = self.spec.joint_names
        if args == ["save"]:
            self.flash = self._cal_snapshot()
            self.cal_dirty, self.cal_flash = False, True
            return "OK saved"
        if args in (["load"], ["defaults"]):
            if self.torque.any():
                raise _Err("release first (R)")
            if args == ["load"]:
                if self.flash is None:
                    raise _Err("no valid calibration in flash")
                for k, v in self.flash.items():
                    setattr(self, k, v.copy() if isinstance(v, np.ndarray) else v)
                self.cal_dirty, self.cal_flash = False, True
                return "OK"
            fresh = FakeEsp32(self._clock, hand=self.spec, calibrated=False)
            for k in _CAL_KEYS:
                setattr(self, k, getattr(fresh, k))
            self.cal_dirty, self.cal_flash = True, False
            return "OK header defaults (C save to keep)"
        i = self._joint(args[0])
        action, rest = (args[1], args[2:]) if len(args) > 1 else ("", [])
        name = names[i]
        if action == "center" and not rest:
            if self.zero_set[i]:
                raise _Err(
                    f"{name} has a zero (tendon on?): not centring. C defaults first if the spool is off"
                )
            if not self._ready(i):
                raise _Err(f"{name} {self._why_not(i)}")
            self._switch_on(i)
            sign = -1 if self.invert[i] else 1
            self.target[i] = sign * (SERVO_ZERO_TICKS - self.zero_ticks[i]) / self.scale[i]
            return f"OK {name} moving to the centre (2048)"
        if self.torque[i]:
            raise _Err(f"{name} holds: release first (R)")
        if not self.online[i] and action in ("zero", "init", "limits"):
            raise _Err(f"{name} offline")
        match action, rest:
            case "zero", []:
                self.zero_ticks[i] = round(float(self._ticks(i, self.pos[i])))
                self.zero_set[i] = True
                self.pos[i] = self.target[i] = 0.0
                self.cal_dirty = True
                return f"OK {name} zero = {self.zero_ticks[i]} (C save to keep)"
            case "dir", [d] if d in ("1", "-1"):
                ticks = self._ticks(i, self.pos[i])
                self.invert[i] = d == "-1"
                self.dir_set[i] = True
                sign = -1 if self.invert[i] else 1
                self.pos[i] = self.target[i] = sign * (ticks - self.zero_ticks[i]) / self.scale[i]
                self.cal_dirty = True
                return f"OK {name} dir {d} (C save to keep)"
            case "init", []:
                self.set_up[i] = True
                self.servo_limits[i] = (SERVO_TICKS_MIN, SERVO_TICKS_MAX)
                return f"OK {name} is a position servo, limits 0..4095 (saved in the servo)"
            case "limits", []:
                if not (self.zero_set[i] and self.dir_set[i]):
                    raise _Err(f"{name} not calibrated yet (C {i + 1} zero, C {i + 1} dir 1|-1)")
                a, b = self._ticks(i, self._lo[i]), self._ticks(i, self._hi[i])
                lo = round(float(min(a, b))) - SERVO_LIMIT_MARGIN
                hi = round(float(max(a, b))) + SERVO_LIMIT_MARGIN
                if lo < SERVO_TICKS_MIN or hi > SERVO_TICKS_MAX:
                    raise _Err(
                        f"{name} range {lo}..{hi} crosses the 0/4095 seam: "
                        "re-mount the spool near the centre"
                    )
                self.servo_limits[i] = (lo, hi)
                return f"OK {name} servo limits {lo}..{hi} (saved in the servo)"
        raise _Err("usage: C <joint> zero|dir 1|dir -1|init|limits|center")
