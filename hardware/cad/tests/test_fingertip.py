"""Sensing fingertip rules (numpy only; the full CAD checks live in hardware/cad/fingertip/check_fingertip.py)."""

from __future__ import annotations

import importlib.util
import itertools
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

TIP = Path(__file__).resolve().parents[1] / "fingertip"


def _load(name: str, file: str, version: str = "tt5"):
    # unique module names: the palm tests also import a module called "params"; TENDRA_TIP picks the version
    old = os.environ.get("TENDRA_TIP")
    os.environ["TENDRA_TIP"] = version
    try:
        spec = importlib.util.spec_from_file_location(name, TIP / file)
        m = importlib.util.module_from_spec(spec)
        sys.modules[name] = m  # dataclasses look the module up here
        spec.loader.exec_module(m)
    finally:
        if old is None:
            os.environ.pop("TENDRA_TIP", None)
        else:
            os.environ["TENDRA_TIP"] = old
    return m


G = _load("fingertip_geom_test", "geom.py")
P = G.P
G2 = _load("fingertip_geom_v2_test", "geom.py", "v2")  # fingertip v2 (params.py section 10)
P2 = G2.P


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
    F = _load("fingertip_cad_test", "fingertip.py")  # TT5 (the v2 build: TENDRA_TIP=v2 check_fingertip.py)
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


# --------------------------------------------------------------------------------------------------
# fingertip v2 (8 x 8 sheet + magnets glued under it + MCU tab under the nail)
# --------------------------------------------------------------------------------------------------


def test_v2_is_separate_from_tt5():
    assert not P.V2 and P2.V2
    assert P.Y_PAD_OUT == -9.0 and P2.Y_PAD_OUT == pytest.approx(-9.36)


def test_v2_stack_keeps_the_magnets_and_the_boards():
    # cover over the magnet = sleeve + ground + dielectric + sheet + glue; the magnets' outer faces, the chips,
    # the pocket floor and the fold stay where they are in TT5 (all magnetics results hold)
    assert P2.MAG_COVER == pytest.approx(P2.SLEEVE_T + P2.GROUND_T + P2.DIELECTRIC_T + P2.SHEET_T + P2.SHEET_GLUE_T)
    assert G2.Y_MAG_OUT == pytest.approx(G.Y_MAG_OUT)
    assert G2.Y_FLOOR == pytest.approx(G.Y_FLOOR)
    assert np.allclose(G2.QB, G.QB)
    assert G2.STACK_DEPTH_PAD == pytest.approx(G.STACK_DEPTH_PAD + P2.MAG_COVER - P.MAG_COVER)
    assert P2.CORE_SKIN_T == pytest.approx(P2.SHEET_DEPTH)  # the soft cast's mould seals on the core


@pytest.mark.parametrize("i", range(5))
def test_v2_magnets_glued_under_the_sheet(i):
    t = G2.taxels()[i]
    name, m_in, axis = G2.magnets()[i]
    assert name == t.name
    out = m_in + P2.MAG_T * axis  # outer face centre: on the chip axis, MAG_COVER under the surface
    d = out - t.centre_floor
    assert np.linalg.norm(d - np.dot(d, t.normal) * t.normal) < 1e-3
    tilt = math.degrees(math.acos(min(1.0, float(np.dot(axis, t.normal)))))
    assert tilt < 8.0  # follows the sheet across the pad (fit check B: ~5-7 deg)
    # the rim's closest point to the chip top keeps the gap within 0.15 of SOFT_GAP
    rim_drop = P2.MAG_D / 2 * math.sin(math.radians(tilt))
    gap = float(np.dot(m_in - t.chip_top, t.normal)) - rim_drop
    assert gap == pytest.approx(P2.SOFT_GAP, abs=0.15)


def test_v2_comb_sheet_layout():
    f = G2.comb_fingers()
    assert len(f) == P2.SHEET_N == 8
    for (a0, a1), (b0, _) in itertools.pairwise(f):
        assert a1 < b0  # open slits
        assert a1 - a0 <= P2.COMB_FINGER_W + 1e-6  # x span <= arc width (the sheet curves)
    assert P2.SHEET_Z[0] >= P.Z_SKIN_START and P2.SHEET_Z[0] < P2.SHEET_Z[1] < P2.SHEET_Z[2]
    # the plain base stays (nearly) on the straight, one-way curved pad: 16.3 strains 0.165 % (fit_v2, limit 0.3)
    assert P2.SHEET_Z[1] <= G2.Z_ARC0 + 0.6
    assert G2.sheet_x(P2.SHEET_HALF_ARC) < P2.HALF_W_OUT - P2.SHEET_DEPTH
    assert G2.S_TONGUE_END > G2.S_TIP_CHIP + G2.R_MAG  # the tongue carries the tip magnet


def test_v2_arms_bend_one_way():
    # the arms wrap the core at constant z inside the prism zone, where the surface is a cylinder
    assert P2.ARM_Z[1] + P2.ARM_CLR < G2.Z_ARC0
    assert P2.ARM_Z[0] - P2.ARM_CLR > P2.Z_SKIN_START
    assert P2.ARM_GROOVE >= P2.SHEET_T + P2.SHEET_GLUE_T


def test_v2_mcu_tab_and_nail_screws():
    tw = P2.MCU_TAB[0]
    assert P2.MCU_TAB_Y - G2.Y_FLOOR >= 2.5  # core between the tab and the pad pocket floor (fit check C)
    for name, (x, z, sx, sz, h) in P2.MCU_CHIPS.items():  # chips on the tab, under the boss's recess
        assert abs(x) + sx / 2 <= tw / 2 + 1e-9, name
        assert P2.MCU_TAB_Z0 <= z - sz / 2 and z + sz / 2 <= G2.MCU_TAB_Z1, name
        rx, rz0, rz1, rh = P2.NAIL_BOSS_RECESS
        assert abs(x) + sx / 2 <= rx and rz0 <= z - sz / 2 and z + sz / 2 <= rz1 and h < rh, name
    screws = G2.nail_screws()
    assert len(screws) == 2
    sc = P2.NAIL_SCREW
    for p, d in screws:
        assert np.allclose(d, [0, -1, 0]) and p[0] == 0
        tip_y = p[1] - sc["length"]
        assert tip_y - G2.Y_FLOOR == pytest.approx(P2.FLOOR_KEEP)  # stops above the pad pocket floor
        assert P2.MCU_TAB_Y - tip_y >= 1.9  # thread in the core under the tab
        # the hole sits in the tab, clear of its ends and of the chips
        edge = 0.3 - 1e-9  # copper keep-out round the hole
        assert P2.MCU_TAB_Z0 + edge <= p[2] - P2.MCU_SCREW_HOLE / 2 and p[2] + P2.MCU_SCREW_HOLE / 2 <= G2.MCU_TAB_Z1 - edge
        for x, z, sx, sz, _h in P2.MCU_CHIPS.values():
            assert abs(p[2] - z) >= sz / 2 + P2.MCU_SCREW_HOLE / 2 or abs(x) >= sx / 2 + P2.MCU_SCREW_HOLE / 2
        assert p[1] <= 7.5 - 0.5  # head counterbored below the nail's surface (back on the centre line y 7.5)
    assert G2.reg_pins() == []  # the boss locates the nail


def test_v2_keeps_the_tt5_service_pocket_and_wire_path():
    # v2 names must not shadow TT5's (a clash once moved the service pocket to z 9-20)
    assert np.allclose(G2.POCKET_Z, G.POCKET_Z) and np.allclose(G2.POCKET_Y, G.POCKET_Y)
    assert G.POCKET_Z[1] <= P.Z_SKIN_START + 0.5
    assert np.allclose(G2.WIRE_ENTRY, G.WIRE_ENTRY)


def test_v2_pocket_walls_and_load_bearing_boss():
    # owner 2026-12-16: the boss presses on the pocket's end walls (carries bending), and the sleeve's lip groove is
    # shallower beside the pocket so its side walls stay printable
    assert P2.NAIL_BOSS_CLR_Z == 0.0
    # the groove stays a groove (deeper than the lip's outer edge at 0.5) and shallower than elsewhere; at 1.1 it no
    # longer reaches under the nail (1.2) along the pocket: the lip joins the flange along the rest of the edge
    assert 0.5 < P2.LIP_DEPTH_AT_POCKET < P2.NAIL_T + P2.FLANGE_T
    # the wall tapers upward (round outer surface): check it over the whole lip band, up to the nail edge
    for y in np.linspace(G2.NAIL_EDGE_Y - P2.FLANGE_LIP, G2.NAIL_EDGE_Y, 6):
        assert G2.side_x(y, P2.LIP_DEPTH_AT_POCKET) - G2.MCU_POCKET_HALF_X >= P2.MIN_WALL


def test_v2_tt6_rev2_layout():
    # TT6_SPEC rev 2 (2026-12-17): numbers both reviewers agreed on
    z0, zs, z1 = P2.SHEET_Z
    assert z0 >= 7.95 and zs <= 16.3 + 1e-9  # clear of the core's pad ledge (7.85); root strain <= 0.3 %
    # base bands close: feed band 0.3 edge + 0.63 feeds + 0.3, 5 rows, bus band, 0.3 to the slits
    assert z0 + 1.23 + 5 * P2.SHEET_ROW_PITCH + 0.9 <= zs + 0.01
    assert zs + 3 * P2.SHEET_ROW_PITCH <= z1 + 0.01  # 3 finger rows
    assert P2.SHEET_N * P2.SHEET_PITCH / 2 + 1.0 <= P2.SHEET_HALF_ARC  # >= 1 mm margins for the exits / buses
    assert P2.TONGUE_W <= 2 * P2.COMB_FINGER_W + 0.2  # joins only the middle two fingers
    # arms: copper + 0.3 edges fit; inside the MCU pocket's z range and the prism zone
    assert P2.ARM_Z[1] - P2.ARM_Z[0] >= 2.85 and P2.ARM_Z_POS[1] - P2.ARM_Z_POS[0] >= 3.2 - 1e-9
    for a, b in (P2.ARM_Z, P2.ARM_Z_POS):
        assert G2.MCU_POCKET_Z[0] < a - P2.ARM_CLR and b + P2.ARM_CLR < min(G2.MCU_POCKET_Z[1], G2.Z_ARC0)
    assert P2.ARM_Z_SHEET[0] >= z0 and P2.ARM_Z_SHEET[1] < G2.Z_ARC0
    assert min(P2.ARM_LIP_R) >= 6 * P2.SHEET_T - 1e-9 and P2.ARM_LIP_R[0] >= 10 * P2.SHEET_T - 1e-9  # JLC bend rules
    # +x arm enters the pad section between the MLX chip rows (bodies z 8.5..11.5 and 14.5..17.5)
    half = P.PAD_PITCH / 2
    assert P2.PAD_GRID_Z - half + P.PAD_CHIP[1] / 2 <= P2.ARM_Z_POS[0] + 0.1 + 1e-9
    assert P2.ARM_Z_POS[1] <= P2.PAD_GRID_Z + half - P.PAD_CHIP[1] / 2 + 0.1 + 1e-9
    # IMU on the pad: clear of the MLX bodies (x +-1.5..4.5)
    x, z, sx, sz, _h = P2.IMU_ON_PAD
    assert abs(x) + sx / 2 <= half - P.PAD_CHIP[0] / 2 - 0.2
    # boss: passive pockets keep >= 0.6 round the screw holes and >= 0.4 to the boss ends
    r = P2.NAIL_SCREW["clear"] / 2
    for x0, x1, pz0, pz1 in P2.NAIL_BOSS_POCKETS:
        assert min(abs(x0), abs(x1)) - r >= 0.6 - 1e-9
        assert pz0 - G2.MCU_POCKET_Z[0] >= 0.4 and G2.MCU_POCKET_Z[1] - pz1 >= 0.4
    rx, rz0, rz1, _ = P2.NAIL_BOSS_RECESS
    for x, z, sx, sz, _h in P2.MCU_CHIPS.values():  # recess clears the MCU's land (5.8 across) by >= 0.15
        assert rz0 <= z - 2.9 - 0.15 + 1e-9 and z + 2.9 + 0.15 <= rz1 + 1e-9
    for zc in P2.NAIL_SCREW_Z:  # it opens at most 0.1 into the screw holes' bottoms (no knife edge, no weak ring)
        assert rz0 >= zc + r - 0.1 - 1e-9 or rz1 <= zc - r + 0.1 + 1e-9
    assert G2.MCU_POCKET_Z[0] >= 8.8  # pocket's joint end >= ~1.2 from the outside (8.05 left 0.47)
