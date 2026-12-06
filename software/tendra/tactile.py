"""Tactile sensing: read the MLX90393 fingertip chips streamed by the `tactile_bench` firmware.

    uv run python -m tendra.tactile --fake                 # no hardware: simulated taxels
    uv run python -m tendra.tactile --port COM5 --plot --log run1.npz

What is in here (top to bottom):
  * the binary frame format + CRC and a byte-stream parser (firmware/README.md, "Tactile bench")
  * TactileReader: a thread that reads a serial port (or any serial-like object), parses frames
    and keeps the newest ones in a ring buffer
  * FakeTactileDevice: a software stand-in for the ESP32 (like fake_esp32.py): it speaks the same
    bytes, so the parser and reader are tested end to end without hardware
  * Tare: the baseline (field with nothing touching) is subtracted; it can be re-zeroed on
    demand and follows slow drift
  * LinearCalibration: field -> force per taxel (a placeholder until we fit it on the bench)
  * SlipDetector: FIRST VERSION of a slip indicator
  * the command line tool

Units: SI. Magnetic field in **tesla** (the chips give microtesla, so values like 3e-5 T = 30 uT),
force in newtons, time in seconds. Field vectors are in the chip's own frame (x, y in the chip
plane, z normal to it); the chip faces the magnet above the skin, so z is the "press" axis.
"""

from __future__ import annotations

import argparse
import json
import struct
import threading
import time
from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Self

import numpy as np

# --------------------------------------------------------------------------------------------
# Frame format (keep in sync with firmware/src/tactile/tactile_frame.h)
# --------------------------------------------------------------------------------------------

SYNC = b"\xa5\x5a"
VERSION = 1
MAX_CHIPS = 32
HEADER_BYTES = 14
CHIP_BYTES = 9
CRC_BYTES = 2
NO_MUX = 0xFF
STATUS_FAIL = 0x80  # our flag: the I2C read failed (x/y/z are 0)
STATUS_ERROR = 0x10  # the chip's own ERROR bit

_HEADER = struct.Struct("<2sBBIIBB")  # sync, version, n, seq, t_us, cfg0, cfg1
_CHIP = struct.Struct("<BBBhhh")  # mux_ch, addr, status, x, y, z

# MLX90393 sensitivity in microtesla per count, HALLCONF = 0xC. Same table as the firmware
# (datasheet rev 012 table 18). Rows = GAIN_SEL 0..7, columns = RES 0..3.
_SENS_XY_UT = np.array(
    [
        [0.751, 1.502, 3.004, 6.009],
        [0.601, 1.202, 2.403, 4.840],
        [0.451, 0.901, 1.803, 3.605],
        [0.376, 0.751, 1.502, 3.004],
        [0.300, 0.601, 1.202, 2.403],
        [0.250, 0.501, 1.001, 2.003],
        [0.200, 0.401, 0.801, 1.602],
        [0.150, 0.300, 0.601, 1.202],
    ]
)
_SENS_Z_UT = np.array(
    [
        [1.210, 2.420, 4.840, 9.680],
        [0.968, 1.936, 3.872, 7.744],
        [0.726, 1.452, 2.904, 5.808],
        [0.605, 1.210, 2.420, 4.840],
        [0.484, 0.968, 1.936, 3.872],
        [0.403, 0.807, 1.613, 3.227],
        [0.323, 0.645, 1.291, 2.581],
        [0.242, 0.484, 0.968, 1.936],
    ]
)

# The sensing fingertip (hardware/cad/fingertip/params.py, CHIP_ADDR): I2C address -> taxel name.
FINGERTIP_TAXELS = {
    0x0C: "pad_dist_r",
    0x0D: "pad_dist_l",
    0x0E: "pad_prox_r",
    0x0F: "pad_prox_l",
    0x10: "tip",
}


def sensitivity_tesla(gain: int, res: int) -> np.ndarray:
    """Tesla per count for (x, y, z) at this GAIN_SEL / RES. RES 2 and 3 are not supported
    (the chip then sends offset-binary data, which the firmware does not allow either)."""
    if not 0 <= gain <= 7 or res not in (0, 1):
        raise ValueError(f"unsupported gain/res: {gain}/{res} (gain 0-7, res 0-1)")
    xy, z = _SENS_XY_UT[gain, res], _SENS_Z_UT[gain, res]
    return np.array([xy, xy, z]) * 1e-6


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). crc16(b"123456789") == 0x29B1."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class ChipReading:
    """One chip in one frame: raw counts plus the status bits."""

    addr: int
    mux_ch: int
    status: int
    raw: tuple[int, int, int]

    @property
    def failed(self) -> bool:
        return bool(self.status & STATUS_FAIL)

    @property
    def chip_error(self) -> bool:
        return bool(self.status & STATUS_ERROR)

    @property
    def saturated(self) -> bool:
        """An axis at the end of the 16-bit range: the true field is larger than we can see."""
        return any(v >= 32767 or v <= -32768 for v in self.raw)


@dataclass(frozen=True)
class Frame:
    seq: int
    t_us: int  # device clock, wraps at 2**32 (the reader unwraps it)
    gain: int
    res: int
    osr: int
    filt: int
    chips: tuple[ChipReading, ...]

    def field_tesla(self) -> np.ndarray:
        """(n_chips, 3) magnetic field in tesla, raw (nothing subtracted). Failed chips: NaN."""
        scale = sensitivity_tesla(self.gain, self.res)
        out = np.array([c.raw for c in self.chips], dtype=float).reshape(-1, 3) * scale
        for i, c in enumerate(self.chips):
            if c.failed:
                out[i] = np.nan
        return out

    @property
    def keys(self) -> tuple[tuple[int, int], ...]:
        """(mux channel, address) of each chip, in frame order. Identifies a taxel."""
        return tuple((c.mux_ch, c.addr) for c in self.chips)


def encode_frame(frame: Frame) -> bytes:
    """Frame -> bytes (what the firmware sends). Used by the fake device and the tests."""
    if len(frame.chips) > MAX_CHIPS:
        raise ValueError("too many chips")
    cfg0 = (frame.gain << 4) | (frame.res & 3)
    cfg1 = (frame.filt << 2) | (frame.osr & 3)
    out = bytearray(
        _HEADER.pack(
            SYNC, VERSION, len(frame.chips), frame.seq, frame.t_us & 0xFFFFFFFF, cfg0, cfg1
        )
    )
    for c in frame.chips:
        out += _CHIP.pack(c.mux_ch, c.addr, c.status, *c.raw)
    out += struct.pack("<H", crc16(bytes(out[2:])))
    return bytes(out)


class FrameParser:
    """Turns a byte stream into frames. Tolerates garbage, partial frames and text lines.

    feed() returns the frames completed by the new bytes. Everything that is not part of a valid
    frame (the firmware's text replies, boot noise) is kept: complete lines are in `lines`.
    A frame with a bad CRC is dropped (counted in `crc_errors`) and the search resumes right after
    its sync bytes, so one corrupted frame never loses the next good one.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._text = bytearray()
        self.lines: deque[str] = deque(maxlen=1000)
        self.crc_errors = 0
        self.skipped_bytes = 0  # bytes that were not text and not a frame (binary garbage)

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        frames: list[Frame] = []
        buf = self._buf
        while True:
            i = buf.find(SYNC)
            if i < 0:
                keep = 1 if buf.endswith(SYNC[:1]) else 0  # a lone 0xA5 may be a split sync
                self._take_text(bytes(buf[: len(buf) - keep]))
                del buf[: len(buf) - keep]
                break
            if i:
                self._take_text(bytes(buf[:i]))
                del buf[:i]
            if len(buf) < HEADER_BYTES:
                break  # wait for more bytes
            n, version = buf[3], buf[2]
            if version != VERSION or n > MAX_CHIPS:  # false sync inside other data
                self.skipped_bytes += 1
                del buf[:1]
                continue
            total = HEADER_BYTES + CHIP_BYTES * n + CRC_BYTES
            if len(buf) < total:
                break
            body = bytes(buf[:total])
            (crc,) = struct.unpack_from("<H", body, total - CRC_BYTES)
            if crc16(body[2 : total - CRC_BYTES]) != crc:
                self.crc_errors += 1
                del buf[:2]  # skip the sync only, the real next frame may start inside
                continue
            frames.append(self._decode(body))
            del buf[:total]
        return frames

    def _take_text(self, data: bytes) -> None:
        for b in data:
            if b in (10, 13):
                if self._text:
                    self.lines.append(self._text.decode("ascii", "replace"))
                    self._text.clear()
            elif 32 <= b < 127 or b == 9:
                if len(self._text) < 400:
                    self._text.append(b)
            else:
                self.skipped_bytes += 1

    @staticmethod
    def _decode(body: bytes) -> Frame:
        _, _, n, seq, t_us, cfg0, cfg1 = _HEADER.unpack_from(body)
        chips = []
        for k in range(n):
            mux, addr, status, x, y, z = _CHIP.unpack_from(body, HEADER_BYTES + CHIP_BYTES * k)
            chips.append(ChipReading(addr, mux, status, (x, y, z)))
        return Frame(seq, t_us, cfg0 >> 4, cfg0 & 3, cfg1 & 3, cfg1 >> 2, tuple(chips))


# --------------------------------------------------------------------------------------------
# Reader thread
# --------------------------------------------------------------------------------------------


@dataclass
class ReaderStats:
    frames: int = 0
    dropped: int = 0  # frames missing in the sequence numbers
    crc_errors: int = 0
    rate_hz: float = 0.0  # frames per second over the last ~1 s of arrivals


class TactileReader:
    """Reads frames from the bench firmware (or a fake) in a background thread.

        with TactileReader(port="COM5") as r:
            r.start_stream(200)
            frame = r.latest()

    `connection` can be any serial-like object (read / write / in_waiting / close), e.g.
    FakeTactileDevice(). Frames go into a ring buffer (`buffer` frames); drain() returns the ones
    not yet taken, latest() the newest. Timestamps are unwrapped to seconds since the first frame.
    """

    def __init__(
        self, port: str | None = None, *, connection=None, baud: int = 921600, buffer: int = 8192
    ):
        if connection is None:
            import serial

            connection = serial.Serial(port, baud, timeout=0.05)
        self._conn = connection
        self._parser = FrameParser()
        self._frames: deque[tuple[float, Frame]] = deque(maxlen=buffer)
        self._new: deque[tuple[float, Frame]] = deque(maxlen=buffer)
        self._lock = threading.Lock()
        self._replies: deque[str] = deque()
        self._reply_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._last_seq: int | None = None
        self._t_prev_us = 0
        self._t_wraps = 0
        self._t0_us: int | None = None
        self._arrivals: deque[float] = deque(maxlen=512)
        self.stats = ReaderStats()

    # -- lifecycle ------------------------------------------------------------------------
    def start(self) -> TactileReader:
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="tactile-reader", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        close = getattr(self._conn, "close", None)
        if close:
            close()

    def __enter__(self) -> Self:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    # -- commands -------------------------------------------------------------------------
    def command(self, text: str, timeout: float = 2.0) -> list[str]:
        """Send one text command; return its reply lines ("OK ..." / "ERR ..." plus "# ..." lines).
        The reader thread must be running."""
        with self._lock:
            self._replies.clear()
            self._reply_event.clear()
        self._conn.write((text.strip() + "\n").encode("ascii"))
        deadline = time.monotonic() + timeout
        out: list[str] = []
        while time.monotonic() < deadline:
            self._reply_event.wait(0.02)
            with self._lock:
                while self._replies:
                    out.append(self._replies.popleft())
                self._reply_event.clear()
            if any(line.startswith(("OK", "ERR")) for line in out):
                time.sleep(0.03)  # let the "# chip ..." detail lines that follow arrive
                with self._lock:
                    out.extend(self._replies)
                    self._replies.clear()
                return out
        raise TimeoutError(f"no reply to {text!r}")

    def start_stream(self, hz: float = 100.0) -> None:
        self.command(f"start {hz:g}")

    def stop_stream(self) -> None:
        self.command("stop")

    # -- data -----------------------------------------------------------------------------
    def latest(self) -> tuple[float, Frame] | None:
        with self._lock:
            return self._frames[-1] if self._frames else None

    def drain(self) -> list[tuple[float, Frame]]:
        """Frames received since the last drain, oldest first, as (time in s, frame)."""
        with self._lock:
            out = list(self._new)
            self._new.clear()
        return out

    def recent(self, seconds: float) -> list[tuple[float, Frame]]:
        with self._lock:
            if not self._frames:
                return []
            t_end = self._frames[-1][0]
            return [tf for tf in self._frames if tf[0] >= t_end - seconds]

    # -- thread ---------------------------------------------------------------------------
    def _device_time(self, t_us: int) -> float:
        if t_us < self._t_prev_us - 2**31:  # the 32-bit microsecond counter wrapped
            self._t_wraps += 1
        self._t_prev_us = t_us
        full = t_us + self._t_wraps * 2**32
        if self._t0_us is None:
            self._t0_us = full
        return (full - self._t0_us) * 1e-6

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                n = getattr(self._conn, "in_waiting", 0)
                data = self._conn.read(max(1, n))
            except (OSError, ValueError):  # port unplugged or closed (serial.SerialException is an OSError)
                break
            if not data:
                continue
            frames = self._parser.feed(data)
            now = time.monotonic()
            with self._lock:
                for f in frames:
                    if self._last_seq is not None and f.seq > self._last_seq:
                        self.stats.dropped += f.seq - self._last_seq - 1
                    self._last_seq = f.seq
                    item = (self._device_time(f.t_us), f)
                    self._frames.append(item)
                    self._new.append(item)
                    self._arrivals.append(item[0])
                self.stats.frames += len(frames)
                self.stats.crc_errors = self._parser.crc_errors
                # rate from the device's own timestamps over the last ~512 frames (immune to
                # USB batching, which delivers many frames at one host time)
                if len(self._arrivals) > 1:
                    span = self._arrivals[-1] - self._arrivals[0]
                    if span > 0:
                        self.stats.rate_hz = (len(self._arrivals) - 1) / span
                while self._parser.lines:
                    self._replies.append(self._parser.lines.popleft())
                if self._replies:
                    self._reply_event.set()


# --------------------------------------------------------------------------------------------
# Simulated device (no hardware)
# --------------------------------------------------------------------------------------------


@dataclass
class PressEvent:
    """A scripted touch: force on the pad starting at `t` (device seconds) for `duration`."""

    t: float
    duration: float
    force_n: float = 2.0
    shear_n: tuple[float, float] = (0.0, 0.0)
    taxels: Sequence[int] = (0, 1, 2, 3)  # which chips feel it (index in the chip list)


class FakeTactileDevice:
    """A software stand-in for the `tactile_bench` firmware (like FakeEsp32).

    It looks like a serial port: `write()` takes text commands (info, scan, start <hz>, stop,
    set gain|res|osr|filt <n>, stats, mode ...), `read()` returns what the real board would send:
    text replies and binary frames. Frames are produced from the clock, so a test can use a
    fake clock. Simulated sensor: a constant rest field per chip, a press adds a field along z
    (the chip faces the magnet; field grows steeply as the skin is pressed down), shear adds x/y,
    plus Gaussian noise (default 0.5 uT RMS... about 3 counts at gain 0).

        reader = TactileReader(connection=FakeTactileDevice())
    """

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        *,
        addrs: Sequence[int] = tuple(FINGERTIP_TAXELS),
        events: Sequence[PressEvent] | None = None,
        noise_ut: float = 3.0,
        seed: int = 0,
        realtime_sleep: bool = True,
    ):
        self._clock = clock
        self.addrs = list(addrs)
        self.events = list(events) if events is not None else self._demo_events()
        self.noise_ut = noise_ut
        self._rng = np.random.default_rng(seed)
        self._sleep = realtime_sleep
        # rest field of each chip: the magnet above it, mostly +z, a few mT (varies per chip)
        self._rest = np.array(
            [[1.0e-4, -0.5e-4, 4.0e-3 + 0.3e-3 * i] for i in range(len(self.addrs))]
        )
        self.gain, self.res, self.osr, self.filt = 0, 0, 0, 2
        self.hz = 0.0
        self.streaming = False
        self.binary = True
        self._t_start = clock()
        self._next_k = 0
        self._out = bytearray()
        self._inbox = bytearray()
        self.closed = False

    @staticmethod
    def _demo_events() -> list[PressEvent]:
        """A press every 2 s: alternating a normal press and a press with shear."""
        ev = []
        for k in range(1000):
            ev.append(
                PressEvent(
                    t=1.0 + 2.0 * k,
                    duration=0.8,
                    force_n=1.0 + (k % 3),
                    shear_n=(0.4 * (k % 2), 0.0),
                )
            )
        return ev

    # -- the physics of the fake ------------------------------------------------------------
    def field_at(self, t: float) -> np.ndarray:
        """Noise-free field (n_chips, 3) in tesla at device time t."""
        f = self._rest.copy()
        for e in self.events:
            if e.t <= t <= e.t + e.duration:
                s = np.sin(np.pi * (t - e.t) / e.duration)  # smooth in, smooth out
                for i in e.taxels:
                    if i < len(f):
                        f[i, 2] += 2.5e-3 * e.force_n * s  # ~2.5 mT per newton (placeholder)
                        f[i, 0] += 1.0e-3 * e.shear_n[0] * s
                        f[i, 1] += 1.0e-3 * e.shear_n[1] * s
        return f

    def _make_frame(self, k: int) -> Frame:
        t = k / self.hz
        field = self.field_at(t) + self._rng.normal(0.0, self.noise_ut * 1e-6, (len(self.addrs), 3))
        counts = np.clip(
            np.round(field / sensitivity_tesla(self.gain, self.res)), -32768, 32767
        ).astype(int)
        chips = tuple(
            ChipReading(a, NO_MUX, 0, (int(c[0]), int(c[1]), int(c[2])))
            for a, c in zip(self.addrs, counts)
        )
        return Frame(k, int(t * 1e6), self.gain, self.res, self.osr, self.filt, chips)

    # -- serial-port-like interface ------------------------------------------------------------
    def _reply(self, *lines: str) -> None:
        for line in lines:
            self._out += (line + "\n").encode("ascii")

    def _handle(self, line: str) -> None:
        tok = line.split()
        if not tok:
            return
        cmd = tok[0]
        if cmd == "info":
            self._reply(
                f"OK tactile_bench fake chips={len(self.addrs)} gain={self.gain} res={self.res} "
                f"osr={self.osr} filt={self.filt} rate={self.hz:g} fmt={'bin' if self.binary else 'text'}"
            )
        elif cmd == "scan":
            self.streaming = False
            self._reply(
                f"OK found {len(self.addrs)}",
                *[f"# chip {i} addr=0x{a:02X}" for i, a in enumerate(self.addrs)],
            )
        elif cmd == "start":
            self.hz = float(tok[1]) if len(tok) > 1 else (self.hz or 100.0)
            self.hz = self.hz or 400.0
            self._t_start, self._next_k, self.streaming = self._clock(), 0, True
            self._reply(f"OK start {self.hz:.0f} Hz bin")
        elif cmd == "stop":
            self.streaming = False
            self._reply("OK")
        elif cmd == "stats":
            self._reply("OK frames=0 hz=0 overruns=0 max_scan_us=0")
        elif cmd == "mode":
            self._reply("OK")
        elif cmd == "set" and len(tok) > 2 and tok[1] in ("gain", "res", "osr", "filt"):
            setattr(self, tok[1], int(tok[2]))
            self._reply("OK")
        else:
            self._reply("ERR unknown command")

    def write(self, data: bytes) -> int:
        self._inbox += data
        while b"\n" in self._inbox:
            line, _, rest = bytes(self._inbox).partition(b"\n")
            self._inbox = bytearray(rest)
            self._handle(line.decode("ascii", "replace"))
        return len(data)

    def _produce(self) -> None:
        if self.streaming and self.hz > 0:
            due = int((self._clock() - self._t_start) * self.hz) + 1
            while self._next_k < due:
                self._out += encode_frame(self._make_frame(self._next_k))
                self._next_k += 1

    @property
    def in_waiting(self) -> int:
        self._produce()
        return len(self._out)

    def read(self, size: int = 1) -> bytes:
        self._produce()
        if not self._out and self._sleep:
            time.sleep(0.002)  # like a serial timeout: don't spin
            self._produce()
        data = bytes(self._out[:size])
        del self._out[:size]
        return data

    def close(self) -> None:
        self.closed = True


# --------------------------------------------------------------------------------------------
# Tare (baseline) and drift tracking
# --------------------------------------------------------------------------------------------


class Tare:
    """Keeps the baseline field of every taxel and subtracts it.

    Why: each magnet sits a little differently, so every chip has its own rest field (millitesla).
    Only the change from that rest field says anything about touch.

    * tare(frames) sets the baseline to the mean of some frames taken while the tip is free.
    * update(field, t) subtracts the baseline and, while the taxel is quiet (|signal| below
      `quiet_t`), lets the baseline follow slow drift (temperature, creep) with time constant
      `tau`. A real touch is far above `quiet_t`, so it never gets absorbed into the baseline.
    """

    def __init__(self, *, quiet_t: float = 20e-6, tau: float = 30.0):
        self.quiet_t = quiet_t
        self.tau = tau
        self.baseline: np.ndarray | None = None
        self._t_prev: float | None = None

    def tare(self, fields: Sequence[np.ndarray]) -> None:
        """Baseline = per-taxel mean of the given (n_chips, 3) fields (NaNs ignored)."""
        self.baseline = np.nanmean(np.stack(list(fields)), axis=0)
        self._t_prev = None

    def update(self, field: np.ndarray, t: float) -> np.ndarray:
        """Returns the signal (field - baseline), shape (n_chips, 3). The first call tares."""
        if self.baseline is None or self.baseline.shape != field.shape:
            self.baseline = np.nan_to_num(field.copy())
            self._t_prev = t
        dt = 0.0 if self._t_prev is None else max(0.0, t - self._t_prev)
        self._t_prev = t
        signal = field - self.baseline
        quiet = np.linalg.norm(np.nan_to_num(signal), axis=1) < self.quiet_t
        alpha = 1.0 - np.exp(-dt / self.tau) if self.tau > 0 else 0.0
        step = np.where(quiet[:, None], alpha * np.nan_to_num(signal), 0.0)
        self.baseline = self.baseline + step
        return field - self.baseline


# --------------------------------------------------------------------------------------------
# Calibration: field -> force (placeholder)
# --------------------------------------------------------------------------------------------


class LinearCalibration:
    """Maps a taxel's field change (tesla) to a force (newton) with a 3x3 matrix per taxel.

    PLACEHOLDER. The default is a made-up diagonal matrix (400 N/T = 0.4 N per mT, the sign of the
    normal axis flipped so a press is positive) so the pipeline runs; the numbers mean nothing.
    The real matrices come from a bench fit (press with a force gauge, least squares
    force = M @ signal) and are loaded with `from_json()`.
    Returned force components: (shear_x, shear_y, normal), normal positive = pressing in.
    """

    DEFAULT = np.diag([400.0, 400.0, 400.0])

    def __init__(
        self, matrices: dict[int, np.ndarray] | None = None, default: np.ndarray | None = None
    ):
        self.matrices = matrices or {}  # address -> (3, 3)
        self.default = self.DEFAULT if default is None else np.asarray(default, dtype=float)
        self.calibrated = bool(matrices)

    def forces(self, signal: np.ndarray, addrs: Sequence[int]) -> np.ndarray:
        """signal (n, 3) tesla -> forces (n, 3) newton."""
        out = np.empty_like(signal, dtype=float)
        for i, a in enumerate(addrs):
            out[i] = self.matrices.get(a, self.default) @ signal[i]
        return out

    @classmethod
    def from_json(cls, path: str | Path) -> LinearCalibration:
        """JSON: {"version": 1, "matrices": {"0x0C": [[..3..], [..3..], [..3..]], ...}}."""
        data = json.loads(Path(path).read_text())
        mats = {
            int(k, 0): np.array(v, dtype=float).reshape(3, 3) for k, v in data["matrices"].items()
        }
        return cls(mats)

    def to_json(self, path: str | Path) -> None:
        data = {
            "version": 1,
            "matrices": {f"0x{a:02X}": m.tolist() for a, m in self.matrices.items()},
        }
        Path(path).write_text(json.dumps(data, indent=2))


# --------------------------------------------------------------------------------------------
# Slip indicator (first version)
# --------------------------------------------------------------------------------------------


@dataclass
class SlipState:
    ratio: np.ndarray  # |shear| / normal per taxel (0 where there is no contact)
    hf_energy: np.ndarray  # high-pass energy of the force magnitude (N^2)
    slipping: np.ndarray  # bool per taxel
    any_slip: bool = False


class SlipDetector:
    """FIRST VERSION, untested on real objects. Flags a taxel when both hold:

    1. in contact (normal force above `min_normal_n`) and the shear/normal ratio is above
       `ratio_thresh` (a rough friction coefficient: shear beyond what friction can carry), and
    2. the high-frequency energy of the force magnitude is above `hf_thresh` (the vibration of
       stick-slip). The high-pass is a first-order filter with corner `hp_hz`.

    Thresholds are guesses; tune them on the bench. Real slip detection needs the calibrated
    force and the object/skin friction; treat the output as an indicator, not a measurement.
    """

    def __init__(
        self,
        *,
        min_normal_n: float = 0.2,
        ratio_thresh: float = 0.8,
        hp_hz: float = 20.0,
        hf_thresh: float = 1e-3,
        energy_tau: float = 0.05,
    ):
        self.min_normal_n = min_normal_n
        self.ratio_thresh = ratio_thresh
        self.hp_hz = hp_hz
        self.hf_thresh = hf_thresh
        self.energy_tau = energy_tau
        self._lp: np.ndarray | None = None  # low-passed magnitude (the slow part)
        self._energy: np.ndarray | None = None
        self._t_prev: float | None = None

    def update(self, forces: np.ndarray, t: float) -> SlipState:
        """forces (n, 3) = (shear_x, shear_y, normal) in newton at time t (s)."""
        shear = np.linalg.norm(forces[:, :2], axis=1)
        normal = forces[:, 2]
        mag = np.linalg.norm(forces, axis=1)
        contact = normal > self.min_normal_n
        ratio = np.where(contact, shear / np.maximum(normal, 1e-9), 0.0)
        if self._lp is None or self._lp.shape != mag.shape:
            self._lp, self._energy, self._t_prev = mag.copy(), np.zeros_like(mag), t
        dt = max(t - (self._t_prev if self._t_prev is not None else t), 0.0)
        self._t_prev = t
        a_lp = 1.0 - np.exp(-2 * np.pi * self.hp_hz * dt)  # low-pass step; high-pass = x - lowpass
        self._lp = self._lp + a_lp * (mag - self._lp)
        hp = mag - self._lp
        a_e = 1.0 - np.exp(-dt / self.energy_tau) if self.energy_tau > 0 else 1.0
        self._energy = self._energy + a_e * (hp**2 - self._energy)
        slipping = contact & (ratio > self.ratio_thresh) & (self._energy > self.hf_thresh)
        return SlipState(ratio, self._energy.copy(), slipping, bool(slipping.any()))


# --------------------------------------------------------------------------------------------
# Command line
# --------------------------------------------------------------------------------------------


def _save_log(path: Path, rows: list[tuple[float, Frame]]) -> None:
    """CSV (one line per frame: time, seq, then per chip x/y/z in uT) or NPZ (arrays)."""
    if not rows:
        print("nothing to log")
        return
    keys = rows[0][1].keys
    n = len(keys)
    t = np.array([r[0] for r in rows])
    seq = np.array([r[1].seq for r in rows])
    field = np.stack([r[1].field_tesla() for r in rows if len(r[1].chips) == n])
    if path.suffix == ".npz":
        np.savez(
            path,
            t_s=t,
            seq=seq,
            field_tesla=field,
            addrs=np.array([k[1] for k in keys]),
            gain=rows[0][1].gain,
            res=rows[0][1].res,
            filt=rows[0][1].filt,
            osr=rows[0][1].osr,
        )
    else:
        head = ["t_s", "seq"] + [f"0x{a:02X}_{ax}_uT" for _, a in keys for ax in "xyz"]
        with path.open("w") as fh:
            fh.write(",".join(head) + "\n")
            for ti, si, fi in zip(t, seq, field, strict=False):
                fh.write(f"{ti:.6f},{si}," + ",".join(f"{v * 1e6:.2f}" for v in fi.ravel()) + "\n")
    print(f"logged {len(rows)} frames to {path}")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m tendra.tactile", description=__doc__.split("\n")[0]
    )
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port of the tactile_bench board, e.g. COM5")
    src.add_argument("--fake", action="store_true", help="simulated taxels, no hardware")
    ap.add_argument(
        "--hz", type=float, default=100.0, help="requested sample rate (0 = as fast as possible)"
    )
    ap.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="stop after this long (0 = until Ctrl+C / plot closed)",
    )
    ap.add_argument("--gain", type=int, help="MLX90393 GAIN_SEL 0-7 (default: firmware's, 0)")
    ap.add_argument("--filt", type=int, help="MLX90393 DIG_FILT 0-7")
    ap.add_argument(
        "--plot", action="store_true", help="live matplotlib plot (taxels x 3 axes, uT)"
    )
    ap.add_argument("--log", type=Path, help="write the raw frames to .csv or .npz when done")
    ap.add_argument("--calibration", type=Path, help="JSON with per-taxel force matrices")
    ap.add_argument(
        "--tare-seconds",
        type=float,
        default=1.0,
        help="free-tip time at the start to set the baseline",
    )
    args = ap.parse_args(argv)

    conn = FakeTactileDevice() if args.fake else None
    reader = TactileReader(args.port, connection=conn).start()
    log: list[tuple[float, Frame]] = []
    try:
        print("info:", *reader.command("info"))
        for name, val in (("gain", args.gain), ("filt", args.filt)):
            if val is not None:
                reader.command(f"set {name} {val}")
        reader.start_stream(args.hz)
        calib = (
            LinearCalibration.from_json(args.calibration)
            if args.calibration
            else LinearCalibration()
        )
        tare, slip = Tare(), SlipDetector()
        plotter = _LivePlot() if args.plot else None
        t_begin, t_report, tared = time.monotonic(), time.monotonic(), False
        tare_buf: list[np.ndarray] = []
        print(f"keep the tip free for {args.tare_seconds:g} s (taring) ...")
        while args.seconds <= 0 or time.monotonic() - t_begin < args.seconds:
            time.sleep(0.02)
            for t, f in reader.drain():
                log.append((t, f))
                field = f.field_tesla()
                if not tared:
                    tare_buf.append(field)
                    if t >= args.tare_seconds:
                        tare.tare(tare_buf)
                        tared = True
                        print("tared. touch the sensor now.")
                    continue
                signal = tare.update(field, t)
                state = slip.update(
                    calib.forces(np.nan_to_num(signal), [c.addr for c in f.chips]), t
                )
                if plotter:
                    plotter.add(t, signal)
                if state.any_slip:
                    print(f"  slip? t={t:.2f}s taxels {np.flatnonzero(state.slipping).tolist()}")
            if plotter and not plotter.refresh():
                break
            if time.monotonic() - t_report >= 1.0:
                t_report = time.monotonic()
                s = reader.stats
                print(
                    f"{s.rate_hz:6.1f} Hz  frames={s.frames} dropped={s.dropped} crc_errors={s.crc_errors}"
                )
    except KeyboardInterrupt:
        pass
    finally:
        try:
            reader.stop_stream()
        except TimeoutError:
            pass
        reader.close()
        if args.log:
            _save_log(args.log, log)
    return 0


class _LivePlot:
    """Scrolling plot, one row per taxel, x/y/z in microtesla (baseline removed)."""

    WINDOW_S = 5.0

    def __init__(self) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.fig = None
        self.t: deque[float] = deque(maxlen=20000)
        self.y: deque[np.ndarray] = deque(maxlen=20000)
        self._last_draw = 0.0

    def add(self, t: float, signal: np.ndarray) -> None:
        self.t.append(t)
        self.y.append(signal * 1e6)

    def refresh(self) -> bool:
        """Redraw ~15 times a second. Returns False once the window is closed."""
        now = time.monotonic()
        if not self.t or now - self._last_draw < 1 / 15:
            return self.fig is None or self.plt.fignum_exists(self.fig.number)
        self._last_draw = now
        ys = np.stack(self.y)
        n = ys.shape[1]
        if self.fig is None:
            self.plt.ion()
            self.fig, self.axes = self.plt.subplots(
                n, 1, sharex=True, figsize=(9, 1.6 * n + 1), squeeze=False
            )
            self.lines = [
                [ax.plot([], [], lw=1, label=a)[0] for a in "xyz"] for ax in self.axes[:, 0]
            ]
            for ax in self.axes[:, 0]:
                ax.set_ylabel("uT")
            self.axes[0, 0].legend(loc="upper left", ncol=3)
            self.axes[-1, 0].set_xlabel("time (s)")
        t = np.array(self.t)
        for i in range(n):
            for j in range(3):
                self.lines[i][j].set_data(t, ys[:, i, j])
            self.axes[i, 0].relim()
            self.axes[i, 0].autoscale_view(scalex=False)
        self.axes[0, 0].set_xlim(max(0.0, t[-1] - self.WINDOW_S), max(t[-1], self.WINDOW_S))
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        self.plt.pause(0.001)
        return self.plt.fignum_exists(self.fig.number)


if __name__ == "__main__":
    raise SystemExit(main())
