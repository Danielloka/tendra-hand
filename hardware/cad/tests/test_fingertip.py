"""Sensing fingertip rules (numpy only; the full CAD checks live in hardware/cad/fingertip/check_fingertip.py)."""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

TIP = Path(__file__).resolve().parents[1] / "fingertip"


def _load(name: str, file: str):
    # unique module names: the palm tests also import a module called "params"
    spec = importlib.util.spec_from_file_location(name, TIP / file)
    m = importlib.util.module_from_spec(spec)
    sys.modules[name] = m  # dataclasses look the module up here
    spec.loader.exec_module(m)
    return m


G = _load("fingertip_geom_test", "geom.py")
P = G.P


def test_stack_matches_params():
    # pad: skin cover + magnet + soft gap + chip + board, from the outer surface to the pocket floor
    want = P.MAG_COVER + P.MAG_T + P.SOFT_GAP + P.PAD_CHIP[2] + P.PAD_BOARD[2]
    assert G.STACK_DEPTH_PAD == pytest.approx(want)
    assert G.Y_FLOOR - P.Y_PAD_OUT == pytest.approx(want)


@pytest.mark.parametrize("t", G.taxels(), ids=lambda t: t.name)
def test_magnet_over_chip(t):
    # magnet centre on the chip's axis, at the designed gap above the chip top
    d = t.mag_in - t.chip_top
    assert np.linalg.norm(d - np.dot(d, t.normal) * t.normal) < 0.1
    assert np.dot(d, t.normal) == pytest.approx(P.SOFT_GAP, abs=1e-6)


def test_pad_taxels_fit_the_pitch():
    # neighbouring magnets (and their bosses) must not touch
    assert P.PAD_PITCH - P.MAG_D - 2 * P.BOSS_WALL >= 1.0


def test_polarity_matches_the_magnetics_study():
    # N out = +1: m(-3,10) +, m(+3,10) -, m(-3,16) -, m(+3,16) +, tip + (magnetics/RESULTS.md)
    want = {(-3, 10): 1, (3, 10): -1, (-3, 16): -1, (3, 16): 1}
    for t in G.taxels():
        if t.name == "tip":
            assert t.polarity == 1
        else:
            assert want[(round(t.centre_floor[0]), round(t.centre_floor[2]))] == t.polarity, t.name


def test_pad_stack_matches_the_electronics_and_magnetics_specs():
    assert P.Y_PAD_OUT == -9.0
    assert G.Y_CHIP_TOP == pytest.approx(-3.5)  # 1 cover + 1 magnet + 3.5 gap under the surface
    assert G.Y_FLOOR - G.Y_CHIP_TOP == pytest.approx(P.CHIP_TOP_ABOVE_FLOOR)
    assert P.CHIP_TOP_ABOVE_FLOOR >= 1.41  # flex stack: stiffener + adhesive + flex + solder + chip
    assert P.POCKET_DEPTH > P.CHIP_TOP_ABOVE_FLOOR


def test_tail_pocket_fits_the_tongue():
    # at z 5..7.6 the palm side of the core is only the reference tongue, x -2.5..+2.5
    assert P.SERVICE_POCKET["half_x"] <= 2.5 - P.MIN_WALL + 1e-9
    assert P.TAIL_SLOT[0] / 2 <= P.SERVICE_POCKET["half_x"]
    assert P.SERVICE_POCKET["z0"] >= P.Z_KEEP  # the hub below z 5 stays unchanged
    assert P.TAIL_PADS_Z[0] >= P.SERVICE_POCKET["z0"]


def test_wires_fit_the_channel():
    bundle = (1 + math.sqrt(2)) * P.WIRE_OD  # 4 round wires packed in a circle
    assert P.WIRE_N == 4
    assert P.WIRE_CH_D >= bundle


def test_board_clears_the_middle_phalanx():
    # at 90 deg flexion the middle phalanx sweeps everything palm-side below z 7.5
    assert P.Z_SKIN_START >= 7.5
    assert P.PAD_BOARD_Z0 >= P.Z_SKIN_START
    assert P.Z_KEEP <= 5.0  # reference hub below z 5 stays unchanged


def test_pad_board_ends_before_the_fold():
    assert G.PAD_BOARD_Z1 <= G.QB[1] - G.FOLD_TAN + 1e-6


def test_tip_face_holds_the_magnet():
    below, above = G.tip_face_flat()
    if P.SHAPE == "round":
        # no flat facet: the curved surface stays within 0.1 mm of the tip taxel's tangent plane over the
        # magnet boss on both sides (the silicone cover itself is measured by check_fingertip.py)
        assert min(below, above) >= G.R_MAG + P.BOSS_WALL
    else:
        assert below / 2 >= G.R_MAG + P.BOSS_WALL


def test_nail_edge_clear_of_the_tip_taxel():
    tip = [t for t in G.taxels() if t.name == "tip"][0]
    d = np.linalg.norm(G.NAIL_EDGE - tip.surface[1:])
    assert d >= 2.0  # the nail must not stiffen the skin over the tip taxel


def test_skin_and_shell_thickness():
    assert P.SHELL_T >= P.SKIN_MIN >= 0.8
    assert P.MAG_COVER >= P.SKIN_MIN


def test_wire_length_constant_over_the_dip_sweep():
    lengths = G.sweep_wire()
    assert max(lengths.values()) - min(lengths.values()) < 0.1
    # the rejected back exit would stretch the wires by several mm
    back = G.sweep_wire(G.wire_length_back_exit)
    assert max(back.values()) - min(back.values()) > 5


def test_sweep_covers_the_sim_dip_range():
    assert min(P.SWEEP_DEG) <= -5 and max(P.SWEEP_DEG) >= 95


def test_tube_fits_in_the_middle_bore():
    assert P.TUBE_OD < 2 * P.STUB_R + 0.2  # replaces the Ø3.96 pin stub
    assert P.TUBE_ID > P.WIRE_N**0.5 * P.WIRE_OD * 1.5  # 5 wires pass through
    assert math.isclose(abs(P.TUBE_SIDE), 1)


def test_cad_builds_and_parts_are_valid():
    cq = pytest.importorskip(
        "cadquery"
    )  # not in the project venv; run check_fingertip.py for the full checks
    assert cq
    F = _load("fingertip_cad_test", "fingertip.py")
    r = F.build(moulds=False, log=lambda *a: None)
    for name, s in r["parts"].items():
        assert s.isValid(), name
        assert s.Volume() > 0, name


def test_wire_tube_on_the_side_away_from_the_linkage():
    # V1's DIP linkage plates sit on -x, so the hollow pin goes on +x
    assert P.TUBE_SIDE == 1
    assert G.WIRE_EXIT[0] > 0 and P.WIRE_CH_X_AXIS > 0
    # the flexor-slot fill must stay inside the hub and clear of the Ø2 tendon anchor holes (y -5.47, z ±1.52)
    if P.FILL_TENDON_SLOT:
        assert P.TENDON_FILL_R <= math.hypot(5.47, 1.52) - 1.0 - 0.1


def test_caps_match_the_kicad_board():
    # hardware/electronics/fingertip_tt5/fab CPL (developed frame: x, u = z on the pad, along the tab on the tip)
    import csv

    cpl = TIP.parents[1] / "electronics" / "fingertip_tt5" / "fab" / "tt5_flex_cpl_jlcpcb.csv"
    if not cpl.exists():
        pytest.skip("no KiCad CPL file")
    rows = {r["Designator"]: r for r in csv.DictReader(cpl.open(encoding="utf-8"))}
    xy = {k: (float(r["Mid X"].rstrip("mm")), float(r["Mid Y"].rstrip("mm"))) for k, r in rows.items()}
    chip_ref = {"pad_dist_r": "U1", "pad_dist_l": "U2", "pad_prox_r": "U3", "pad_prox_l": "U4", "tip": "U5"}
    for ref, (taxel, dx, du, _axis) in P.CAPS.items():
        if taxel is None:
            assert xy[ref] == pytest.approx((dx, du), abs=0.01), ref
        else:
            u = xy[chip_ref[taxel]]
            assert (xy[ref][0] - u[0], xy[ref][1] - u[1]) == pytest.approx((dx, du), abs=0.01), ref


def test_neck_band_gives_the_flex_its_bend_radius():
    assert P.NECK_BAND[1] == pytest.approx(P.STIFFENER_T + P.STIFF_ADH_T)
    assert G.R_CORNER + P.NECK_BAND[1] == pytest.approx(P.FLEX_BEND_R)
    assert P.NECK_BAND[0] > P.FLEX_W
    assert P.NECK_GROOVE[1] == -P.NECK_BAND[1]  # alias read by the KiCad scripts
