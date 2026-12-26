"""Tests for tendra.tactile: frames, parser, fake device, tare, calibration, slip. No hardware."""

import json
import struct

import numpy as np
import pytest
from tendra import tactile as tc
from tendra.tactile import (
    NO_MUX,
    STATUS_FAIL,
    ChipReading,
    FakeTactileDevice,
    Frame,
    FrameParser,
    LinearCalibration,
    PressEvent,
    SlipDetector,
    TactileReader,
    Tare,
    crc16,
    encode_frame,
    sensitivity_tesla,
)

# The frame firmware/test/host/test_tactile_frame.cpp prints: seq 7, t 123456 us, cfg0 0, cfg1 8,
# chips (0x0C: 100, -200, 300) and (0x10: failed). Both sides must agree byte for byte.
GOLDEN_HEX = "a55a01020700000040e201000008ff0c00640038ff2c01ff1080000000000000bcea"


def make_frame(seq=0, n=3, base=0):
    chips = tuple(ChipReading(0x0C + i, NO_MUX, 0, (base + i, -base - i, 10 * i)) for i in range(n))
    return Frame(seq, 1000 * seq, 0, 0, 0, 2, chips)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_crc_check_value():
    assert crc16(b"123456789") == 0x29B1


def test_golden_frame_matches_firmware():
    chips = (ChipReading(0x0C, NO_MUX, 0, (100, -200, 300)), ChipReading(0x10, NO_MUX, STATUS_FAIL, (0, 0, 0)))
    frame = Frame(7, 123456, 0, 0, 0, 2, chips)
    assert encode_frame(frame).hex() == GOLDEN_HEX


def test_roundtrip_and_units():
    f = Frame(5, 42, 3, 1, 2, 4, (ChipReading(0x0D, 2, 0x04, (-1, 2, 32767)),))
    (g,) = FrameParser().feed(encode_frame(f))
    assert g == f
    assert g.chips[0].saturated
    # gain 3, res 1: 0.751 uT/LSB XY and 1.210 uT/LSB Z
    assert np.allclose(sensitivity_tesla(3, 1), [0.751e-6, 0.751e-6, 1.210e-6])
    assert np.allclose(g.field_tesla()[0], np.array([-1, 2, 32767]) * sensitivity_tesla(3, 1))


def test_failed_chip_is_nan():
    f = Frame(0, 0, 0, 0, 0, 2, (ChipReading(0x0C, NO_MUX, STATUS_FAIL, (0, 0, 0)),))
    assert np.isnan(f.field_tesla()).all()
    assert f.chips[0].failed


def test_bad_gain_res_rejected():
    with pytest.raises(ValueError):
        sensitivity_tesla(0, 2)
    with pytest.raises(ValueError):
        sensitivity_tesla(8, 0)


def test_parser_garbage_partial_and_text():
    frames = [make_frame(i, base=i) for i in range(4)]
    stream = b"\x00\xffgarbage\n\xa5" + encode_frame(frames[0]) + b"OK start\n" + encode_frame(frames[1])
    stream += b"\xa5\x5a\x09\x02" + encode_frame(frames[2]) + encode_frame(frames[3])  # false sync (bad version)
    p = FrameParser()
    got = []
    for i in range(0, len(stream), 7):  # arbitrary 7-byte chunks: frames get split everywhere
        got += p.feed(stream[i : i + 7])
    assert [f.seq for f in got] == [0, 1, 2, 3]
    assert "OK start" in p.lines
    assert p.crc_errors == 0


def test_parser_crc_error_resyncs():
    a, b = encode_frame(make_frame(1)), encode_frame(make_frame(2))
    bad = bytearray(a)
    bad[20] ^= 0xFF
    p = FrameParser()
    got = p.feed(bytes(bad) + b)
    assert [f.seq for f in got] == [2]
    assert p.crc_errors == 1


def test_parser_waits_for_partial_frame():
    data = encode_frame(make_frame(9))
    p = FrameParser()
    assert p.feed(data[:-1]) == []
    assert [f.seq for f in p.feed(data[-1:])] == [9]


def test_parser_split_sync_byte():
    data = encode_frame(make_frame(3))
    p = FrameParser()
    assert p.feed(b"text" + data[:1]) == []
    assert [f.seq for f in p.feed(data[1:])] == [3]


def test_fake_device_commands_and_frames():
    clock = Clock()
    dev = FakeTactileDevice(clock, realtime_sleep=False, events=[])
    dev.write(b"scan\n")
    text = dev.read(4096).decode()
    assert "OK found 5" in text and "addr=0x10" in text
    dev.write(b"set gain 2\nstart 100\n")
    dev.read(4096)
    clock.t = 0.5
    p = FrameParser()
    frames = p.feed(dev.read(100000))
    assert 49 <= len(frames) <= 52
    assert frames[0].gain == 2 and len(frames[0].chips) == 5
    first = frames[0].seq  # frame 0 was already sent at start
    assert [f.seq for f in frames] == list(range(first, first + len(frames)))
    dev.write(b"stop\nbogus\n")
    assert "ERR" in dev.read(4096).decode()


def test_fake_press_raises_z():
    dev = FakeTactileDevice(Clock(), events=[PressEvent(t=1.0, duration=1.0, force_n=2.0, taxels=(0,))], noise_ut=0)
    rest, pressed = dev.field_at(0.5), dev.field_at(1.5)
    assert pressed[0, 2] - rest[0, 2] > 4e-3
    assert np.allclose(pressed[1], rest[1])


def test_reader_with_fake_device():
    clock = Clock()
    dev = FakeTactileDevice(clock, events=[], realtime_sleep=True)
    with TactileReader(connection=dev) as r:
        reply = r.command("scan")
        assert reply[0] == "OK found 5"
        r.start_stream(200)
        clock.t = 1.0
        for _ in range(100):
            if r.stats.frames >= 200:
                break
            import time

            time.sleep(0.01)
        assert r.stats.frames >= 190
        assert r.stats.dropped == 0 and r.stats.crc_errors == 0
        t, f = r.latest()
        assert t > 0.9 and len(f.chips) == 5
        assert len(r.drain()) >= 190 and r.drain() == []


def test_time_unwrap():
    r = TactileReader(connection=FakeTactileDevice(Clock()))
    t1 = r._device_time(2**32 - 1000)
    t2 = r._device_time(500)
    assert t2 - t1 == pytest.approx(1500e-6)
    r.close()


def test_tare_subtracts_and_tracks_slow_drift():
    tare = Tare(quiet_t=20e-6, tau=10.0)
    rest = np.array([[1e-3, 2e-3, 3e-3]])
    tare.tare([rest, rest])
    assert np.allclose(tare.update(rest, 0.0), 0.0)
    # a touch (1 mT) is far above the quiet threshold: baseline must not follow it
    for k in range(1, 200):
        s = tare.update(rest + [[0, 0, 1e-3]], k * 0.01)
    assert s[0, 2] == pytest.approx(1e-3)
    # a slow drift of 10 uT (below the threshold) is absorbed within a few time constants
    drifted = rest + 10e-6
    for k in range(1, 3001):
        s = tare.update(drifted, 2.0 + k * 0.1)
    assert np.abs(s).max() < 1e-6


def test_tare_first_call_tares():
    tare = Tare()
    s = tare.update(np.array([[5e-3, 0, 0]]), 0.0)
    assert np.allclose(s, 0)


def test_calibration_json_roundtrip(tmp_path):
    m = np.arange(9.0).reshape(3, 3)
    cal = LinearCalibration({0x0C: m})
    path = tmp_path / "cal.json"
    cal.to_json(path)
    assert json.loads(path.read_text())["version"] == 1
    cal2 = LinearCalibration.from_json(path)
    sig = np.array([[1e-3, 0.0, 2e-3], [1e-3, 0.0, 0.0]])
    out = cal2.forces(sig, [0x0C, 0x0D])
    assert np.allclose(out[0], m @ sig[0])
    assert np.allclose(out[1], LinearCalibration.DEFAULT @ sig[1])  # unknown address: placeholder
    assert cal2.calibrated and not LinearCalibration().calibrated


def test_slip_needs_ratio_and_vibration():
    det = SlipDetector(min_normal_n=0.2, ratio_thresh=0.8, hf_thresh=1e-3)
    dt = 0.002
    # steady grip, shear low: never slips
    for k in range(500):
        st = det.update(np.array([[0.1, 0.0, 2.0]]), k * dt)
    assert not st.any_slip and st.ratio[0] == pytest.approx(0.05)
    # high shear ratio but perfectly steady: no vibration, no slip
    det = SlipDetector()
    for k in range(500):
        st = det.update(np.array([[1.8, 0.0, 2.0]]), k * dt)
    assert st.ratio[0] > 0.8 and not st.any_slip
    # high ratio plus a 150 Hz vibration of the shear: slip
    seen = False
    for k in range(500):
        shear = 1.8 + 0.5 * np.sin(2 * np.pi * 150 * k * dt)
        seen |= det.update(np.array([[shear, 0.0, 2.0]]), k * dt).any_slip
    assert seen
    # no contact: never
    det = SlipDetector()
    for k in range(500):
        st = det.update(np.array([[1.0 * (k % 2), 0.0, 0.05]]), k * dt)
    assert not st.any_slip


def test_cli_fake_logs_npz(tmp_path, capsys):
    out = tmp_path / "run.npz"
    rc = tc.main(["--fake", "--hz", "200", "--seconds", "1.5", "--tare-seconds", "0.3", "--log", str(out)])
    assert rc == 0
    d = np.load(out)
    assert d["field_tesla"].shape[1:] == (5, 3) and len(d["t_s"]) > 100
    assert struct.calcsize("<H") == 2
