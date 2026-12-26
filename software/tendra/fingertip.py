"""Fingertip v3: decode the frames of the sensing tip and turn them into force, touch picture and slip.

    uv run python -m tendra.fingertip --port COM7          # live text view (starts and stops the stream)

Two boards send the same frames but have their cells in other places: PADS["v3.5s"] = the slim tip on the owner's finger
(curved both ways, uneven rows; the default), PADS["v3.2"] = the first, wider tip (even rows, flat across).
Hardware: hardware/electronics/fingertip_slim_flex and fingertip_v3_flex, firmware: firmware/src/fingertip (env fingertip_v3).
Two sensors that check each other:
  * the shell (4 Hall chips) gives the true total: 3 forces + 3 torques (WrenchCalibration)
  * the 8 x 11 touch grid gives the picture: where, how big, what shape (TouchMap). Film sensors drift,
    so `fuse` scales the picture until its sum equals the shell's press force.
Units: N, N m, m, s, tesla, siemens, m/s2. Frame: x = DIP axis, -y = pad, +z = tip, origin on the DIP axis.
"""

from __future__ import annotations

import argparse
import binascii
import json
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROWS, COLS, HALLS, MAX_IMU, VERSION = 11, 8, 4, 16, 2
SYNC = b"\xa5\x5b"
FULL_SCALE = 4 * 4095  # four 12-bit samples summed by the ADC
R_COLUMN = 2200.0  # pull-down on every column, ohm
R_DRIVER = 40.0  # ASSUMED: output resistance of a row pin at 3.3 V
R_FILM = 31e3  # ASSUMED: the film's resistance along itself, ohm per square
R_GAP = R_FILM * 0.25 / 1.15  # V3.2: x gap between rows / column width, ohm
TESLA_PER_COUNT = 1 / 7.7e3  # TLE493D-W2B6, full range (datasheet: 7.7 LSB/mT typ.)
KELVIN_PER_COUNT = 0.96  # its temperature: 0.24 K per 12-bit step (typ.), 10 bits sent
MAGNET_DRIFT = -1.2e-3  # ASSUMED: N52 magnets lose 0.12 % of their field per kelvin
ACCEL_PER_COUNT = 0.244e-3 * 9.80665  # LSM6DSO, +-8 g
_FIXED = 10 + 2 * ROWS * COLS + 8 * HALLS + 1
# V3.2's pad geometry (hardware/cad/fingertip_v3/full_params.py; a test keeps them equal), m
PITCH_X, PITCH_Z, Z0 = 1.15e-3, 1.50e-3, 10.45e-3
PAD_Y, ARC_Z, ARC_R, SKIN = -7.70e-3, 16.2e-3, 10.85e-3, 1.01e-3


def crc16(data: bytes) -> int:
    """CRC-16/CCITT as in tip_frame.h. In C: five fingers send 1500 frames a second."""
    return binascii.crc_hqx(data, 0xFFFF)


@dataclass
class TipFrame:
    seq: int
    t: float
    flags: int
    touch: np.ndarray  # (11, 8) column voltage / supply
    field: np.ndarray  # (4, 3) tesla, chip frame
    hall_status: np.ndarray  # (4,) 0 ok, 1 no answer, 2 parity, 3 old sample, 4 field too strong
    hall_temp: np.ndarray  # (4,) counts of KELVIN_PER_COUNT
    accel: np.ndarray  # (n, 3) m/s2

    @property
    def force_valid(self) -> bool:
        """The field belongs to the moment of the previous frame (each read starts the next measurement)."""
        return bool((self.hall_status == 0).all())


def encode(seq: int, t_us: int, touch, hall, status, accel, flags: int = 0, temp=(0,) * 4) -> bytes:
    """The tip's own format (raw integers); used by tests and simulated tips."""
    b = SYNC + struct.pack("<BBHI", VERSION, flags, seq & 0xFFFF, t_us & 0xFFFFFFFF)
    b += np.asarray(touch, "<u2").tobytes()
    for h, s, k in zip(np.asarray(hall), status, temp, strict=True):
        b += struct.pack("<hhhBB", *(int(v) for v in h), int(k) >> 2, int(s) | (int(k) & 3) << 6)
    a = np.asarray(accel, "<i2").reshape(-1, 3)
    b += bytes([len(a)]) + a.tobytes()
    return b + struct.pack("<H", crc16(b))


class FrameParser:
    """Feed bytes in any pieces, get whole valid frames out. Counts what was damaged or lost."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad = self.lost = 0
        self._seq: int | None = None

    def feed(self, data: bytes) -> list[TipFrame]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < _FIXED:
                return out
            n = self.buf[_FIXED - 1]
            size = _FIXED + 6 * n + 2
            if self.buf[2] != VERSION or n > MAX_IMU:
                self.bad += 1
                del self.buf[:2]
                continue
            if len(self.buf) < size:
                return out
            raw = bytes(self.buf[:size])
            if crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
                self.bad += 1
                del self.buf[:2]
                continue
            del self.buf[:size]
            out.append(self._decode(raw, n))

    def _decode(self, raw: bytes, n: int) -> TipFrame:
        _, flags, seq, t = struct.unpack_from("<BBHI", raw, 2)
        if self._seq is not None:
            self.lost += (seq - self._seq - 1) & 0xFFFF
        self._seq = seq
        touch = np.frombuffer(raw, "<u2", ROWS * COLS, 10).reshape(ROWS, COLS) / FULL_SCALE
        h = np.frombuffer(
            raw, np.dtype([("b", "<i2", 3), ("t", "u1"), ("s", "u1")]), HALLS, 10 + 2 * ROWS * COLS
        )
        a = np.frombuffer(raw, "<i2", 3 * n, _FIXED).reshape(-1, 3)
        return TipFrame(
            seq,
            t * 1e-6,
            flags,
            touch,
            h["b"] * TESLA_PER_COUNT,
            h["s"] & 0x0F,
            h["t"].astype(int) << 2 | h["s"] >> 6,
            a * ACCEL_PER_COUNT,
        )


@dataclass(frozen=True)
class Pad:
    """Where the 88 cells of one kind of tip sit."""

    name: str
    points: np.ndarray  # (11, 8, 3) m, on the skin over each cell
    normals: np.ndarray  # (11, 8, 3) outward
    area: (
        np.ndarray
    )  # (11, 8) m2, each cell's share of the pad, half of the bare gaps around it included
    r_gap: (
        float | np.ndarray
    )  # film resistance between neighbouring rows, one column wide: one value or (10, 1), ohm


def cell_points() -> tuple[np.ndarray, np.ndarray]:
    """V3.2: position (m) of each cell on the skin and the outward normal there: two arrays (11, 8, 3)."""
    x = (np.arange(COLS) + 0.5 - COLS / 2) * PITCH_X
    s = Z0 + (np.arange(ROWS) + 0.5) * PITCH_Z
    a = np.clip((s - ARC_Z) / ARC_R, 0, None)
    n = np.stack([0 * a, -np.cos(a), np.sin(a)], -1)
    p = (
        np.stack(
            [0 * a, PAD_Y + ARC_R * (1 - np.cos(a)), np.minimum(s, ARC_Z) + ARC_R * np.sin(a)], -1
        )
        + SKIN * n
    )
    p = np.repeat(p[:, None], COLS, 1)
    p[..., 0] = x
    return p, np.repeat(n[:, None], COLS, 1)


def _slim() -> Pad:
    d = json.loads(Path(__file__).with_name("pad_v35s.json").read_text(encoding="utf8"))
    return Pad(
        d["name"],
        np.array(d["points"]).reshape(ROWS, COLS, 3),
        np.array(d["normals"]).reshape(ROWS, COLS, 3),
        np.array(d["area"]),
        R_FILM * np.array(d["row_gap"])[:, None] / d["col_width"],
    )


PADS = {
    "v3.5s": _slim(),
    "v3.2": Pad("v3.2", *cell_points(), np.full((ROWS, COLS), PITCH_X * PITCH_Z), R_GAP),
}
PAD = PADS["v3.5s"]


def network(g: np.ndarray, r_col: float, r_row: float, r_gap: float | np.ndarray) -> np.ndarray:
    """Column voltages [driven row, column] of the whole circuit: cells, column resistors, row pins, and the film's
    leakage between neighbouring rows (r_gap = Pad.r_gap; 0 = film cut in strips)."""
    n, m = g.shape
    a = np.zeros((n + m, n + m))
    a[:n, n:], a[n:, :n] = -g, -g.T
    row = g.sum(1) + 1 / r_row
    if np.any(r_gap):
        c = np.maximum(g, 1e-9)
        leak = (1 / (r_gap + 0.5 / c[1:] + 0.5 / c[:-1])).sum(
            1
        )  # the film touches the rings only where it is pressed
        i = np.arange(n - 1)
        a[i, i + 1] = a[i + 1, i] = -leak
        row[1:] += leak
        row[:-1] += leak
    a[range(n), range(n)] = row
    a[range(n, n + m), range(n, n + m)] = g.sum(0) + 1 / r_col
    drive = np.zeros((n + m, n))
    drive[range(n), range(n)] = 1 / r_row
    return np.linalg.solve(a, drive)[n:].T


def conductance(
    v: np.ndarray,
    r_col: float = R_COLUMN,
    r_row: float = R_DRIVER,
    r_gap: float | np.ndarray = PAD.r_gap,
    passes: int = 8,
) -> np.ndarray:
    """Column voltages (row driven, column) -> conductance of each cell, siemens.

    With one row at the supply, all other rows at ground and a resistor on each column, the 11 readings of a column
    fix its 11 cells exactly: v_i = g_i / (sum g + 1/R). So pressed cells can't create ghosts elsewhere. The passes
    then compare with the full circuit and correct the sag of the row pins and the leakage through the film.
    """
    v = np.clip(np.asarray(v, float), 0, 1)
    total = np.clip(v.sum(0), 0, 0.98)
    g = v * (total / (1 - total) + 1) / r_col
    for _ in range(passes if r_row and g.any() else 0):
        g = np.clip(g + (v - network(g, r_col, r_row, r_gap)) * (g.sum(0) + 1 / r_col), 0, None)
    return g


@dataclass
class TouchMap:
    """Conductance -> pressure picture. Calibrate with an even pressure (an inflated balloon) at a few levels."""

    log_gain: np.ndarray = field(default_factory=lambda: np.zeros((ROWS, COLS)))
    power: float = 1.0
    zero: np.ndarray = field(default_factory=lambda: np.zeros((ROWS, COLS)))
    pad: Pad = PAD

    def fit(self, frames: list[np.ndarray], pressures: list[float]) -> None:
        g = np.log(
            np.maximum(
                np.array([conductance(f, r_gap=self.pad.r_gap) - self.zero for f in frames]), 1e-9
            )
        ).reshape(len(frames), -1)
        p = np.log(np.asarray(pressures))
        dp = p - p.mean()
        self.power = float((g.mean(1) * dp).sum() / (dp**2).sum())
        self.log_gain = (g.mean(0) - self.power * p.mean()).reshape(ROWS, COLS)

    def pressure(self, v: np.ndarray) -> np.ndarray:
        g = np.clip(conductance(v, r_gap=self.pad.r_gap) - self.zero, 0, None)
        return (g / np.exp(self.log_gain)) ** (1 / self.power)


@dataclass
class WrenchCalibration:
    """12 field changes -> 3 forces + 3 torques: linear + quadratic terms, ridge fit on known loads."""

    w: np.ndarray | None = None
    zero: np.ndarray = field(default_factory=lambda: np.zeros(12))
    scale: float = 0.01
    temp: np.ndarray | None = None  # chip temperatures (counts) when `zero` was taken

    @staticmethod
    def compensate(field: np.ndarray, temp, temp0, drift: float = MAGNET_DRIFT) -> np.ndarray:
        """Undo the warming of the magnets. They sit close to the chips, so the chips' own thermometers stand in for them.
        Without this a warmer tip looks exactly like a lighter press (about 0.1 N per kelvin, calculated).
        Give it `temp` averaged over a second or more: one count is 0.96 K, and heat is slow."""
        warmer = (np.mean(temp) - np.mean(temp0)) * KELVIN_PER_COUNT
        return np.asarray(field, float) / (1 + drift * warmer)

    def tare(self, fields: np.ndarray, temps=None) -> None:
        """Untouched tip: this is zero force from now on."""
        self.zero = np.asarray(fields, float).reshape(-1, 12).mean(0)
        self.temp = None if temps is None else np.asarray(temps, float).reshape(-1, HALLS).mean(0)

    def _x(self, b: np.ndarray) -> np.ndarray:
        d = (np.asarray(b, float).reshape(-1, 12) - self.zero) / self.scale
        i, j = np.triu_indices(12)
        return np.hstack([d, d[:, i] * d[:, j]])

    def fit(self, fields: np.ndarray, wrenches: np.ndarray, ridge: float = 1e-5) -> None:
        x, y = self._x(fields), np.asarray(wrenches, float)
        self.w = np.linalg.solve(x.T @ x + ridge * len(x) * np.eye(x.shape[1]), x.T @ y)

    def __call__(self, b: np.ndarray, temp=None) -> np.ndarray:
        if self.w is None:
            raise RuntimeError("calibrate first: fit() on known loads")
        if temp is not None and self.temp is not None:
            b = self.compensate(b, temp, self.temp)
        return (self._x(b) @ self.w).squeeze()


class AutoZero:
    """Takes slow drift (warming, silicone creep) out of the force while nothing touches the pad.

    Only when the grid is empty, the accelerometer is quiet and the force has stood still for a while. The grid can't see
    the sides and the nail, so a larger steady force is taken for a real push there and left alone.
    """

    def __init__(self, hold: int = 300, still: float = 0.05, limit: float = 0.3) -> None:
        self.hold, self.still, self.limit = hold, still, limit  # frames, N, N
        self.offset = np.zeros(6)
        self._n, self._mean = 0, np.zeros(6)

    def __call__(self, wrench: np.ndarray, touched: bool, shaking: bool = False) -> np.ndarray:
        out = np.asarray(wrench, float) - self.offset
        steady = np.linalg.norm(out[:3] - self._mean[:3]) < self.still if self._n else True
        if touched or shaking or not steady:
            self._n = 0
            return out
        self._n += 1
        self._mean += (out - self._mean) / min(self._n, self.hold)
        if self._n >= self.hold:
            if np.linalg.norm(self._mean[:3]) < self.limit:
                self.offset = self.offset + self._mean
                out = out - self._mean
            self._n, self._mean = 0, np.zeros(6)
        return out


@dataclass
class Touch:
    wrench: np.ndarray  # fx fy fz (N), tx ty tz (N m) about the shell centre
    pressure: np.ndarray  # (11, 8) Pa, scaled to the shell's force where that makes sense
    point: np.ndarray | None  # centre of pressure on the skin, m
    press: float  # force into the skin, N
    shear: float  # force along the skin, N
    scale: float  # shell force / picture force (drifts slowly; a jump = something is wrong)


def fuse(
    wrench: np.ndarray,
    pressure: np.ndarray,
    min_press: float = 0.2,
    min_cell: float = 0.03,
    pad: Pad = PAD,
) -> Touch:
    """Combine both sensors for ONE contact patch on the pad."""
    p = (
        np.where(pressure > min_cell * pressure.max(), pressure, 0)
        if pressure.max() > 0
        else pressure
    )
    if p.sum() <= 0:
        return Touch(wrench, pressure, None, 0.0, float(np.linalg.norm(wrench[:3])), 1.0)
    load = p * pad.area  # N per cell: the cells are not equally big
    n = (load[..., None] * pad.normals).sum((0, 1))
    n /= np.linalg.norm(n)
    f = np.asarray(wrench[:3], float)
    press = float(-f @ n)
    picture = float((load[..., None] * pad.normals).sum((0, 1)) @ n)
    scale = press / picture if press > min_press else 1.0
    point = (load[..., None] * pad.points).sum((0, 1)) / load.sum()
    return Touch(
        wrench, pressure * scale, point, press, float(np.linalg.norm(f + press * n)), scale
    )


class SlipWatch:
    """FIRST VERSION. Slip = vibration above the quiet level while something is held, or shear near the grip limit.

    The quiet level is learned before the touch: the bump of the touch itself (first `settle` frames, ~50 ms) is
    neither slip nor quiet. While shaking it follows slowly, so a noisier motor is not called slip for ever.
    """

    def __init__(self, friction: float = 0.6, factor: float = 4.0, settle: int = 15) -> None:
        self.friction, self.factor, self.settle = friction, factor, settle
        self.quiet: float | None = None
        self._held = 0

    def update(self, touch: Touch, accel: np.ndarray) -> bool:
        held = touch.press >= 0.2
        self._held = self._held + 1 if held else 0
        near = held and touch.shear > 0.9 * self.friction * touch.press
        if len(accel) < 4 or 0 < self._held <= self.settle:
            return near
        # difference = simple high-pass
        hf = float(np.sqrt((np.diff(accel, axis=0) ** 2).sum(1).mean()))
        shaking = held and self.quiet is not None and hf > self.factor * self.quiet
        rate = 0.001 if shaking else 0.02
        self.quiet = hf if self.quiet is None else (1 - rate) * self.quiet + rate * hf
        return near or shaking


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=2_000_000)
    ap.add_argument("--pad", choices=PADS, default=PAD.name, help="which tip")
    ap.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
    a = ap.parse_args()
    import serial

    with serial.Serial(a.port, a.baud, timeout=0.02) as s:
        s.write(b"X")  # it may still be streaming from last time
        time.sleep(0.05)
        s.reset_input_buffer()
        s.write(b"I")
        time.sleep(0.1)
        print(s.read(200).decode(errors="replace").strip() or "no answer to 'I'")
        s.reset_input_buffer()
        s.write(b"S")
        p, t0, last, n = FrameParser(), time.time(), 0.0, 0
        try:
            while not a.seconds or time.time() - t0 < a.seconds:
                for f in p.feed(s.read(4096)):
                    n += 1
                    if time.time() - last > 0.2:
                        last = time.time()
                        shades = " .:-=+*#%@"
                        g = np.sqrt(
                            np.clip(conductance(f.touch, r_gap=PADS[a.pad].r_gap) / 5e-4, 0, 1)
                        )
                        print(
                            "\n".join("".join(shades[int(9 * v)] * 2 for v in r) for r in g[::-1])
                        )
                        print(
                            "field mT",
                            np.round(f.field * 1e3, 1).tolist(),
                            "status",
                            f.hall_status.tolist(),
                        )
                        print(
                            f"{n / (time.time() - t0):.0f} frames/s, bad {p.bad}, lost {p.lost}\n"
                        )
        except KeyboardInterrupt:
            pass
        finally:
            s.write(b"X")


if __name__ == "__main__":
    main()
