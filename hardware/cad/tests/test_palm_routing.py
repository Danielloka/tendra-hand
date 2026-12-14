"""Checks the sheath routing of the Tendra Hand palm (hardware/cad/palm/routing.py): every path is a valid
tube-bender path, PTFE bends stay above the minimum radius, no two tubes clash, every sheath ends right under
its finger's knuckle plate, the bundle fits the wrist window, and out/routes.json is up to date."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

PALM = Path(__file__).resolve().parents[1] / "palm"
sys.path.insert(0, str(PALM))
import params as P  # noqa: E402
import routing as R  # noqa: E402


@pytest.fixture(scope="module")
def routes():
    return R.route_all()


def test_all_32_strands_routed(routes):
    assert len(routes) == 32
    assert len({n.rsplit("_", 1)[0] for n in routes}) == 16  # 16 servo joints, flex + ext each
    assert all(b.ok for b in routes.values()), [n for n, b in routes.items() if not b.ok]


def test_ptfe_bend_radius(routes):
    for n, b in routes.items():
        if b.kind == "ptfe":
            assert min(b.r1, b.r2) >= P.R_MIN_PTFE - 1e-6, n
            assert max(b.a1, b.a2) <= np.pi / 2 + 1e-6, n  # never turns back upward


def test_no_tube_clashes(routes):
    clash = [(round(g, 2), a, b) for g, a, b, _ in R.clearances(routes) if g < P.TOUCH_OK]
    assert not clash, clash


def test_sheaths_end_under_their_knuckle_plate(routes):
    hx = P.PLATE_OPENING_HALF_X
    ear_front, ear_back = P.EAR_Y[0][1], P.EAR_Y[1][0]
    ys = [y for _, y in P.SOCKETS.values()]
    assert (min(ys) + max(ys)) / 2 == pytest.approx((ear_front + ear_back) / 2)  # holes centred between the ears
    for f in P.FINGERS:
        xf, _ = P.FINGER_ABD[f]
        for (j, side), (dx, y) in P.SOCKETS.items():
            b = routes[f"{f}_{j}_{side}"]
            assert np.allclose(b.p0, (xf + dx, y, P.socket_bottom_z(f))), b.name
            rs = (P.STRAND_HOLE + P.HOLE_ALLOW) / 2
            assert abs(dx) + rs <= hx and ear_front <= y - rs and y + rs <= ear_back, (
                f"{b.name}: strand hole outside the opening between the ears"
            )
            assert abs(dx) + P.TUBE_OD / 2 <= P.SEAT_W / 2 - P.WALL, (
                b.name
            )  # bore inside the post


def test_socket_is_a_stepped_hole_with_a_stop():
    """Owner's spec (2026-12-04): 2 mm bore for the 1 x 2 sheath, then a 1.1 mm hole: the shoulder stops the sheath
    and only the strand goes on. Bores keep a printable wall between them and sit inside the knuckle plate."""
    assert P.SHEATH_BORE == 2.0 and P.STRAND_HOLE == 1.1
    assert P.STRAND_HOLE + 0.5 <= P.SHEATH_BORE  # a real shoulder (>= 0.25 mm all round)
    bore = P.SHEATH_BORE + P.HOLE_ALLOW
    px, py = P.SOCKET_PITCH
    assert px - bore >= 0.7 - 1e-9 and py - bore >= 0.5 - 1e-9  # walls between neighbouring bores
    assert P.SOCKET_STOP_T >= 1.2 and P.PLATE_OPENING_DEPTH + P.SOCKET_STOP_T <= P.PLATE_T + 1e-9
    for f in P.FINGERS:
        pb, pt = P.plate_z(f)
        assert pb - 1e-9 <= P.socket_top_z(f) < pt  # the shoulder is part of the knuckle plate
        assert P.socket_top_z(f) - P.socket_bottom_z(f) == pytest.approx(P.SOCKET_DEPTH)


def test_wrist_screws_can_be_driven_from_the_open_back(routes):
    """Every wrist screw has a straight path for a 2.5 mm ball-end key (tilt <= 25 deg) from the screw head out
    through the open back (cover off), leaving below the knuckle posts, and clear of the fixed steel thumb
    guides. The PTFE sheaths are fitted after the palm is screwed on, so they don't count."""
    import math

    for dx, dy in P.FLANGE_BOLTS:
        tilt, az = P.BOLT_ACCESS.get((dx, dy), (0.0, 0.0))
        assert tilt <= 25.0
        d = R.bolt_access_dir(dx, dy)
        s_exit = R.key_length(dx, dy) - 2.0
        p0 = np.array((P.WRIST_X + dx, P.WRIST_Y + dy, P.Z_BASE + P.BASE_T + 2.0))
        assert (p0 + s_exit * d)[2] < 38.0, (dx, dy)  # leaves below the knuckle posts (lowest bottom ~ 39)
        for b in routes.values():
            if b.kind != "steel":
                continue
            v = R.tube_points(b) - p0
            sv = v @ d
            m = (sv > -3.0) & (sv < s_exit)
            if m.any():
                gap = (np.linalg.norm(v[m] - np.outer(sv[m], d), axis=1) - b.od / 2 - 1.6).min()
                assert gap >= 0.0, (dx, dy, b.name, round(float(gap), 2))


def test_bundle_fits_the_wrist_window(routes):
    wx, wy, _ = P.BUNDLE_WINDOW
    for n, b in routes.items():
        dx, dy = b.p1[0] - P.WRIST_X, b.p1[1] - P.WRIST_Y
        assert abs(dx) + P.TUBE_OD / 2 <= wx / 2 and abs(dy) + P.TUBE_OD / 2 <= wy / 2, n
    cells = {tuple(np.round(b.p1[:2], 3)) for b in routes.values()}
    assert len(cells) == 32  # one cell per strand


def test_finger_sheaths_clear_the_thumb_mount(routes):
    for n, b in routes.items():
        if b.kind == "ptfe":
            assert R.dist_to_mount(R.tube_points(b)).min() >= 0.0, n


def test_routes_json_is_up_to_date(routes):
    path = PALM / "out" / "routes.json"
    saved = json.loads(path.read_text())
    fresh = R.to_json(routes)
    assert [s["name"] for s in saved["strands"]] == [s["name"] for s in fresh["strands"]]
    for a, b in zip(saved["strands"], fresh["strands"]):
        assert np.allclose(a["start"], b["start"], atol=1e-3) and np.allclose(
            a["cell"], b["cell"], atol=1e-3
        ), a["name"]
        assert abs(a["length"] - b["length"]) < 1e-2, a["name"]


def test_rot_strands_come_in_from_the_back(routes):
    """The two cmc_rot strands leave the drum toward the back of the hand (+Y) and continue as PTFE."""
    for side, g in R.rot_geometry().items():
        top = g["c"] + P.ROT_IDLER["r"] * R.thumb_a1()
        assert (top - g["T"])[1] > 0.0, side  # drum -> idler runs toward the back
        assert routes[side].kind == "ptfe" and routes[side].ok, side


def test_other_tubes_clear_the_rot_idlers(routes):
    gaps = R.hardware_gap(routes)
    assert min(gaps.values()) >= 0.3, sorted(gaps.items(), key=lambda kv: kv[1])[:3]
