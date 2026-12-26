"""Tests for tendra.fingertip (fingertip v3): frames, touch grid solver, calibration, fusion, and that the firmware,
the board and the PC software agree on pins and geometry. No hardware."""

import importlib.util
import json
import math
import re
from pathlib import Path

import numpy as np
import pytest
from tendra import fingertip as F

ROOT = Path(__file__).resolve().parents[2]
FLEX = ROOT / "hardware/electronics/fingertip_v3_flex"
SLIM = ROOT / "hardware/electronics/fingertip_slim_flex"
both_pads = pytest.mark.parametrize("pad", F.PADS.values(), ids=F.PADS)
FW = ROOT / "firmware/src/fingertip"
# printed by firmware/test/host/test_tip_frame.cpp: both sides must agree byte for byte
GOLDEN_HEX = (
    "a55b0202010270110100000001000200030004000500060007006400650066006700680069006a006b00c800c900ca00cb00cc00cd00ce"
    "00cf002c012d012e012f01300131013201330190019101920193019401950196019701f401f501f601f701f801f901fa01fb0158025902"
    "5a025b025c025d025e025f02bc02bd02be02bf02c002c102c202c302200321032203230324032503260327038403850386038703880389"
    "038a038b03e803e903ea03eb03ec03ed03ee03ef039cffc80000f849c09bffc90001f84a019affca0002f84a4299ffcb0003f84a830200"
    "000100020018fc19fc1afca1c9"
)


def frame(seq=1, **k):
    a = {
        "touch": np.zeros((11, 8)),
        "hall": np.zeros((4, 3)),
        "status": [0] * 4,
        "accel": np.zeros((2, 3)),
    }
    a |= k
    return F.encode(seq, 1000 * seq, a["touch"], a["hall"], a["status"], a["accel"])


def test_golden_frame_from_the_firmware():
    raw = bytes.fromhex(GOLDEN_HEX)
    touch = 100 * np.arange(11)[:, None] + np.arange(8)
    hall = [[-100 - k, 200 + k, -2048 + k] for k in range(4)]
    assert (
        F.encode(
            513,
            70000,
            touch,
            hall,
            range(4),
            [[0, 1, 2], [-1000, -999, -998]],
            flags=2,
            temp=range(295, 299),
        )
        == raw
    )
    f = F.FrameParser().feed(raw)[0]
    assert (f.seq, f.flags, f.t) == (513, 2, pytest.approx(0.07))
    np.testing.assert_allclose(f.touch * F.FULL_SCALE, touch)
    np.testing.assert_allclose(f.field / F.TESLA_PER_COUNT, hall)
    assert f.hall_status.tolist() == [0, 1, 2, 3] and not f.force_valid
    assert f.hall_temp.tolist() == [295, 296, 297, 298]


def test_parser_survives_pieces_noise_damage_and_loss():
    p = F.FrameParser()
    good = [frame(s) for s in range(6)]
    broken = bytearray(good[2])
    broken[50] ^= 1
    data = b"\x00\xa5junk" + good[0] + good[1] + bytes(broken) + b"\xa5\x5b\xa5" + good[3] + good[5]
    out = [f for i in range(0, len(data), 7) for f in p.feed(data[i : i + 7])]
    assert [f.seq for f in out] == [0, 1, 3, 5]
    assert p.bad >= 1 and p.lost == 2


@both_pads
def test_no_ghosts_and_exact_cells(pad):
    g = np.zeros((11, 8))
    g[2, 1], g[2, 5], g[7, 1] = (
        3e-4,
        1e-4,
        2e-4,
    )  # three corners of a rectangle: the 4th must stay empty
    v = F.network(g, F.R_COLUMN, F.R_DRIVER, pad.r_gap)
    np.testing.assert_allclose(F.conductance(v, r_gap=pad.r_gap), g, atol=2e-6)


@both_pads
def test_whole_pad_pressed_and_silent_pad(pad):
    g = np.full((11, 8), 2e-4)
    v = F.network(g, F.R_COLUMN, F.R_DRIVER, pad.r_gap)
    np.testing.assert_allclose(F.conductance(v, r_gap=pad.r_gap, passes=40), g, rtol=0.02)
    assert not F.conductance(np.zeros((11, 8))).any()
    assert np.isfinite(
        F.conductance(np.ones((11, 8)))
    ).all()  # shorted or nonsense input stays finite


@both_pads
def test_touch_map_recovers_pressure(pad):
    rng = np.random.default_rng(0)
    gain = 3e-6 * np.exp(rng.normal(0, 0.3, (11, 8)))
    volt = lambda p: F.network(gain * p**0.85, F.R_COLUMN, F.R_DRIVER, pad.r_gap)
    m = F.TouchMap(pad=pad)
    m.fit([volt(np.full((11, 8), q)) for q in (10.0, 30.0, 100.0)], [1e4, 3e4, 1e5])
    p = rng.uniform(10, 100, (11, 8))
    np.testing.assert_allclose(m.pressure(volt(p)), p * 1e3, rtol=0.05)


def test_wrench_calibration():
    rng = np.random.default_rng(1)
    a = rng.normal(0, 1e-3, (12, 6))
    w = rng.uniform(-10, 10, (300, 6))
    b = 0.05 + w @ a.T
    c = F.WrenchCalibration(zero=np.full(12, 0.05))
    with pytest.raises(RuntimeError):
        c(b[0])
    c.fit(b[:200], w[:200])
    np.testing.assert_allclose(c(b[200:]), w[200:], atol=0.1)


def test_fuse_scales_the_picture_to_the_true_force():
    pad = F.PADS["v3.2"]
    p = np.zeros((11, 8))
    p[1, 3:5] = 1e5  # on the flat part, normal = -y
    t = F.fuse(np.array([1.0, 5.0, 0, 0, 0, 0]), p, pad=pad)
    assert t.press == pytest.approx(5) and t.shear == pytest.approx(1)
    assert (t.pressure * pad.area).sum() == pytest.approx(5)
    assert t.point[0] == pytest.approx(0, abs=1e-9)
    assert t.point[2] == pytest.approx(F.Z0 + 1.5 * F.PITCH_Z)
    assert F.fuse(np.zeros(6), np.zeros((11, 8))).point is None


@both_pads
def test_every_cell_gives_its_own_place_and_direction(pad):
    for i, j in np.ndindex(11, 8):
        p = np.zeros((11, 8))
        p[i, j] = 1e5
        t = F.fuse(-3 * pad.normals[i, j], p, pad=pad)  # 3 N straight into that cell
        assert t.press == pytest.approx(3) and t.shear == pytest.approx(0, abs=1e-6)
        np.testing.assert_allclose(t.point, pad.points[i, j], atol=1e-9)
        assert t.pressure[i, j] * pad.area[i, j] == pytest.approx(3)


def test_even_pressure_gives_the_middle_of_the_pad():
    """The cells beside the slit are bigger; the point must be the middle of the area, not of the cells."""
    pad = F.PADS["v3.5s"]
    t = F.fuse(np.array([0, 5.0, 0, 0, 0, 0]), np.full((11, 8), 1e4), pad=pad)
    w = pad.area[..., None] / pad.area.sum()
    np.testing.assert_allclose(t.point, (w * pad.points).sum((0, 1)), atol=1e-9)
    assert abs(t.point[0]) < 1e-6
    # one big and one small cell, same pressure: the point lies nearer the big one
    p = np.zeros((11, 8))
    p[5, 2:4] = 1e4
    x = F.fuse(np.array([0, 5.0, 0, 0, 0, 0]), p, pad=pad).point[0]
    assert abs(x - pad.points[5, 3, 0]) < abs(x - pad.points[5, 2, 0])


def test_warm_magnets_are_not_a_push():
    c = F.WrenchCalibration()
    field = np.random.default_rng(3).normal(0, 0.05, 12)
    c.tare(np.tile(field, (5, 1)), np.full((5, 4), 70))
    warm = field * (1 + F.MAGNET_DRIFT * 10 * F.KELVIN_PER_COUNT)
    c.w = np.eye(12 + 78)[:, :6]
    assert np.abs(c(warm)).max() > 0.1
    np.testing.assert_allclose(c(warm, np.full(4, 80)), 0, atol=1e-9)


def test_auto_zero_takes_drift_but_not_a_push():
    z = F.AutoZero(hold=100)
    drift = lambda k: np.array([0, 2e-4 * k, 0, 0, 0, 0])
    out = [z(drift(k), touched=False) for k in range(3000)]  # 0.6 N in the end
    assert max(abs(o[1]) for o in out) < 0.05
    z = F.AutoZero(hold=100)
    push = np.array([1.0, 0, 0, 0, 0, 0])  # on the side: the grid does not see it
    assert all(z(push, touched=False)[0] == 1.0 for _ in range(1000))
    small = np.array([0, 0.2, 0, 0, 0, 0])
    assert all(z(small, touched=True)[1] == 0.2 for _ in range(1000))


def test_slip_right_after_the_touch_is_seen():
    rng = np.random.default_rng(4)
    p = np.zeros((11, 8))
    p[1, 3] = 1e5
    free = F.fuse(np.zeros(6), np.zeros((11, 8)))
    hold = F.fuse(np.array([1.0, 5.0, 0, 0, 0, 0]), p)
    s = F.SlipWatch()
    for _ in range(100):
        assert not s.update(free, rng.normal(0, 0.05, (6, 3)))
    assert not any(s.update(hold, rng.normal(0, 1.5, (6, 3))) for _ in range(10))  # the bump
    assert not any(s.update(hold, rng.normal(0, 0.05, (6, 3))) for _ in range(20))
    assert all(s.update(hold, rng.normal(0, 0.5, (6, 3))) for _ in range(20))


def test_slip_watch():
    rng = np.random.default_rng(2)
    p = np.zeros((11, 8))
    p[1, 3] = 1e5
    s = F.SlipWatch()
    hold = F.fuse(np.array([1.0, 5.0, 0, 0, 0, 0]), p)
    assert not any(s.update(hold, rng.normal(0, 0.05, (6, 3))) for _ in range(200))
    assert s.update(hold, rng.normal(0, 1.0, (6, 3)))
    assert s.update(F.fuse(np.array([3.5, 5.0, 0, 0, 0, 0]), p), np.zeros((0, 3)))


PIN_NAMES = {6: "A0", 7: "A1", 8: "A2", 9: "A3", 10: "A4", 11: "A5", 12: "A6", 13: "A7", 14: "B0", 15: "B1", 16: "A8", 17: "C6",
             20: "A13", 21: "A14", 22: "A15", 23: "B3", 24: "B4", 25: "B5", 26: "B6"}  # fmt: skip


@pytest.mark.parametrize("folder", [FLEX, SLIM], ids=["v3.2", "v3.5s"])
def test_firmware_pins_match_the_board(folder):
    d = json.loads((folder / "layout.json").read_text())
    mcu = next(p for p in d["parts"] if p["ref"] == "U5")["nets"]
    board = {net: PIN_NAMES[int(n)] for n, net in mcu.items() if re.fullmatch(r"[RC]\d+", net)}
    src = (FW / "tip_main.cpp").read_text(encoding="utf8")
    rows = re.search(r"kRow\[tip::kRows\] = \{(.*?)\};", src, re.DOTALL).group(1)
    assert [a + n for a, n in re.findall(r"\{GPIO(\w), (\d+)\}", rows)] == [
        board[f"R{i}"] for i in range(11)
    ]
    channel = {f"A{i}": i for i in range(8)} | {"B0": 8}
    cols = [channel[board[f"C{j}"]] for j in range(8)]
    assert cols == sorted(cols, reverse=True) and "ADC_CFGR1_SCANDIR" in src
    assert int(re.search(r"CHSELR = (0x\w+)", src).group(1), 16) == sum(1 << c for c in cols)
    assert 3 not in cols  # a pull-down on PA3 can hang ST's older bootloaders
    assert {mcu["18"], mcu["19"]} == {"TX", "RX"} and (mcu["27"], mcu["28"]) == ("SDA", "SCL")


def test_geometry_matches_the_cad_and_the_board():
    s = importlib.util.spec_from_file_location(
        "fp", ROOT / "hardware/cad/fingertip_v3/full_params.py"
    )
    P = importlib.util.module_from_spec(s)
    s.loader.exec_module(P)
    g = P.GRID
    assert (g["cols"], g["rows"]) == (F.COLS, F.ROWS)
    got = np.array([F.PITCH_X, F.PITCH_Z, F.Z0, F.PAD_Y, F.ARC_Z, F.ARC_R, F.SKIN]) * 1e3
    np.testing.assert_allclose(
        got, [g["px"], g["pz"], g["z0"], P.PAD_Y, P.ARC_Z, P.ARC_R, P.FLEX + P.FILM + P.SKIN_T]
    )
    pos, nrm = F.cell_points()
    d = P.FLEX + P.FILM + P.SKIN_T
    for i in range(F.ROWS):
        z, y, a = P.pad_curve(g["z0"] + (i + 0.5) * g["pz"])
        np.testing.assert_allclose(pos[i, 0, 1:] * 1e3, [y - d * math.cos(a), z + d * math.sin(a)])
    np.testing.assert_allclose(np.linalg.norm(nrm, axis=2), 1)
    pads = {p["num"]: p["at"] for p in json.loads((FLEX / "layout.json").read_text())["pads"]}
    np.testing.assert_allclose(pos[4, 6, 0] * 1e3, pads["4_6"][0], atol=1e-3)


def _to_mesh(p, tri):
    """Distance from point p to the nearest of the triangles, and that triangle's normal."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    n = np.cross(b - a, c - a)
    size = np.linalg.norm(n, axis=1)
    a, b, c, n = (q[size > 1e-9] for q in (a, b, c, n / np.maximum(size, 1e-12)[:, None]))
    h = ((p - a) * n).sum(1)
    foot = p - h[:, None] * n
    inside = np.all(
        [(np.cross(v - u, foot - u) * n).sum(1) >= -1e-9 for u, v in ((a, b), (b, c), (c, a))], 0
    )
    d = np.where(inside, abs(h), np.inf)
    for u, v in ((a, b), (b, c), (c, a)):
        k = np.clip(((p - u) * (v - u)).sum(1) / ((v - u) ** 2).sum(1), 0, 1)
        d = np.minimum(d, np.linalg.norm(p - u - k[:, None] * (v - u), axis=1))
    i = int(np.argmin(d))
    return d[i], n[i]


def test_slim_pad_matches_the_board_and_the_skin():
    """pad_v35s.json is made by hardware/cad/fingertip_slim/make_pad.py; run it again if this fails."""
    d = json.loads((SLIM / "layout.json").read_text())
    pad = F.PADS["v3.5s"]
    made = json.loads((ROOT / "software/tendra/pad_v35s.json").read_text())
    assert made["cells_mm"] == d["cells"]
    raw = (ROOT / "hardware/cad/fingertip_slim/out/sleeve.stl").read_bytes()
    tri = np.frombuffer(
        raw, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), offset=84
    )
    tri = tri["v"].astype(float)
    for p, n in zip(pad.points.reshape(-1, 3) * 1e3, pad.normals.reshape(-1, 3), strict=True):
        dist, face = _to_mesh(p, tri)
        assert dist < 0.01 and face @ n > np.cos(np.radians(8)), (p, dist, face @ n)
    # column 0 is on -x, row 0 at the joint, as on the board
    at = {p["num"]: p["at"] for p in d["pads"]}
    for i, j in np.ndindex(11, 8):
        x, y, _ = pad.points[i, j]
        assert np.sign(x) == np.sign(at[f"{i}_{j}"][0]) and y < 0
    assert (np.diff(pad.points[..., 2], axis=0) > 0).all()
    assert (np.diff(pad.points[..., 0], axis=1) > 0).all()
    assert pad.area.sum() * 1e6 == pytest.approx(144, abs=4)


@pytest.mark.parametrize("folder", [FLEX, SLIM], ids=["v3.2", "v3.5s"])
def test_no_bare_row_line_between_other_rows(folder):
    """The film lies on bare gold over the whole grid. A line of row 8 between rows 0 and 1 made touches there show up at
    row 8 too (board V3.4S). So on the grid, front copper of a row may only lie round its own cells."""
    d = json.loads((folder / "layout.json").read_text())
    at = {tuple(map(int, p["num"].split("_"))): np.array(p["at"]) for p in d["pads"]}
    low = min(p[1] for p in at.values()) - 0.72  # the opening starts here
    half = 0.81 if folder is FLEX else 0.85  # cell centre line to the outer corner of its ring
    spots = [(v["net"], v["at"]) for v in d["vias"]]
    for t in d["tracks"]:
        if t["layer"] == "F":
            for a, b in zip(np.array(t["pts"]), np.array(t["pts"][1:]), strict=False):
                spots += [(t["net"], a + (b - a) * k) for k in np.linspace(0, 1, 9)]
    seen = 0
    for net, q in spots:
        if re.fullmatch(r"R\d+", net) and abs(q[0]) < 4.6 and low < q[1]:
            row = np.array([at[int(net[1:]), j] for j in range(8)])
            k = np.clip(
                ((q - row[:-1]) * np.diff(row, axis=0)).sum(1) / (np.diff(row, axis=0) ** 2).sum(1),
                0,
                1,
            )
            away = np.linalg.norm(q - row[:-1] - k[:, None] * np.diff(row, axis=0), axis=1).min()
            assert away < half, (net, q, away)
            seen += 1
    assert seen > 300
