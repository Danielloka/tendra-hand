"""Bench rig for the single-taxel and fingertip tests: every number you may want to change lives here.

Run (about 1 min):
    uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip/bench/bench.py

Frame used by all parts: origin = the MLX90393 chip centre, X along the board's long side, Y along the short
side, Z up, Z = 0 at the TOP surface of the breakout board. Units mm.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ---- read-only link to the fingertip model: the bench copies its stack numbers so both always agree ----------
_spec = importlib.util.spec_from_file_location("fingertip_params", HERE.parent / "params.py")
_fp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_fp)
FT_MAG_D = _fp.MAG_D  # 2.0
FT_MAG_T = _fp.MAG_T  # 1.0
FT_COVER = _fp.MAG_COVER  # 1.0
FT_GAP = _fp.SOFT_GAP  # 3.5
HOLE_ALLOW = _fp.HOLE_ALLOW  # 0.15, added to clearance holes

# ---- printing allowances -------------------------------------------------------------------------------------
CLR = 0.2  # sliding / locating fit, per side
PIN_CLR = 0.2  # pin vs hole, on the diameter
NUT_CLR = 0.25  # nut trap oversize across flats

# ---- Adafruit MLX90393 breakout, product 4022 (STEMMA QT / Qwiic version) -----------------------------------
# Source: Adafruit's open Eagle file https://github.com/adafruit/Adafruit-MLX90393-PCB (file "Adafruit MLX90393
# QT.brd", read 2026-12-06): board outline = polygon on layer 20 (25.4 x 17.78 mm = 1.0 x 0.7 in, corner radius
# 2.54), 4 plated mounting holes (package MOUNTINGHOLE_2.5_PLATED, drill 2.5, pad 3.2) at (2.54, 2.54),
# (22.86, 2.54), (2.54, 15.24), (22.86, 15.24), and the chip U1 (QFN16_3MM) with its origin at (12.573, 8.255).
# Two JST-SH (STEMMA QT) connectors sit at x = 2.67 and x = 22.73 on y = 8.89 (cable leaves along +-X).
# NOT in the file: the board thickness (1.6 mm assumed, standard) and the chip height (1.0 mm, like params.PAD_CHIP).
BOARD_L, BOARD_W, BOARD_T, BOARD_R = 25.4, 17.78, 1.6, 2.54
CHIP_IN_BOARD = (
    12.573,
    8.255,
)  # chip centre from the board's lower-left corner, top view (Eagle coordinates)
HOLES_IN_BOARD = ((2.54, 2.54), (22.86, 2.54), (2.54, 15.24), (22.86, 15.24))
HOLE_D = 2.5
CHIP_H = 1.0  # chip top above the board top
JST_Y = 8.89  # connector axis (board coords)
# Tallest part within +-7 mm of the chip is UNKNOWN (10 uF 0805 caps are up to ~1.25 mm). Measure it with calipers.
# The pucks stand on a flat foot over the chip and are relieved elsewhere by this much:
PART_RELIEF = 0.5
FOOT = (
    5.0  # puck foot (square) over the chip; chip is 3 x 3, nearest part edge ~0.8 mm from the chip
)

# board in the chip-origin frame
BOARD_X0 = -CHIP_IN_BOARD[0]
BOARD_Y0 = -CHIP_IN_BOARD[1]
BOARD_CX = BOARD_X0 + BOARD_L / 2  # board centre (0.127, 0.635)
BOARD_CY = BOARD_Y0 + BOARD_W / 2
HOLES = tuple((hx - CHIP_IN_BOARD[0], hy - CHIP_IN_BOARD[1]) for hx, hy in HOLES_IN_BOARD)

# ---- magnets and pucks ---------------------------------------------------------------------------------------
MAGNETS = {
    "D2": (2.0, 1.0),
    "D3": (3.0, 1.0),
}  # name: (diameter, thickness); N52 discs. Ø3 x 1.5: add "D3x15"
COVER = FT_COVER  # silicone over the magnet's outer face (1.0 like the fingertip)
GAPS = (2.5, 3.5, 4.5)  # soft gap: magnet inner face -> chip top
PUCK_W = 14.0  # square footprint
CHAMFER = 1.5  # corner chamfer = "N pole out" marker (on the +X +Y corner of the puck)
MAG_HOLE_CLR = 0.15  # template hole = magnet D + this (magnet drops in, sits on a drop of silicone)
MOULD_FLOOR = 2.0
MOULD_WALL = 4.0
CAV_PITCH = PUCK_W + MOULD_WALL
PLUG_CLR = 0.1  # lid plug / template boss per side inside the cavity
LID_T = 3.0  # lid plate thickness above the cavity rim
POUR_D, VENT_D = 3.0, 1.2

# ---- breakout holder -----------------------------------------------------------------------------------------
BASE_T = 4.0  # base plate under the board
BASE_PAD = 10.5  # base overhang past the board edge (screws and pins live here)
PIN_D = HOLE_D - PIN_CLR  # 2.3 locating pins in the board's 4 holes
PIN_H = BOARD_T + 0.8
LID_TOP = 4.5  # lid top above the board top
RELIEF_TOP = CHIP_H + 0.4  # lid underside over the board (parts are <= ~1.3 high)
BOARD_CLR = 1.0  # lid relief pocket = board outline + this per side
WIN_CLR = 0.4  # window = PUCK_W + this; datum corner (-X,-Y) is exactly PUCK_W/2 from the chip axes
WIN_DATUM = PUCK_W / 2
CABLE_SLOT = 10.0  # open notch in both X ends of the lid for the STEMMA QT plugs
SCREW_D = 3.0  # M3 clamp screws (2, far corners); nut traps in the base underside
SCREW_X, SCREW_Y = 17.5, 12.5  # relative to the board centre

# ---- press fixture (gantry that straddles the kitchen scale) ---------------------------------------------------
SCALE_SPAN = 160.0  # clear width between the two legs (your scale platform + 10 mm); MEASURE YOURS
SCALE_H = 20.0  # table to the scale's weighing surface; MEASURE YOURS
SCREW = "M4"  # "M4" (0.7 mm per turn) or "M3" (0.5 mm per turn)
SCREW_SPEC = {
    "M4": dict(d=4.0, pitch=0.7, af=7.0, nut_h=3.2),
    "M3": dict(d=3.0, pitch=0.5, af=5.5, nut_h=2.4),
}
KNOB_D, KNOB_H, KNOB_MARKS = 36.0, 14.0, 12
ROD_D = 8.0  # indenter shaft; guide bore = ROD_D + 0.4
ROD_BODY = 55.0  # head + shaft length, screw-mode rod
BAR_Z = 55.0  # underside of the crossbar above the scale surface
BOSS = (30.0, 30.0, 36.0)  # guide boss (x, y, z) on top of the crossbar
BAR_H, BAR_T = 20.0, 30.0  # crossbar section (z, y)
LEG_W = 16.0  # leg column x width
FOOT_X, FOOT_Y = 56.0, 70.0
FLAT_HEAD = 6.0  # flat indenter 6 x 6
BALL_HEAD_D = 10.0  # hemisphere indenter
HEAD_PIN_D = 4.0

# ---- stage for the shear and interference tests --------------------------------------------------------------
STAGE = (120.0, 84.0, 6.0)  # x, y, thickness
POCKET_DEPTH = 2.0
SLIDER = (24.0, 24.0, 4.0)  # slider plate (x, y, z)
SLIDER_PAD = 8.0  # contact pad under the slider (square), 1.5 high
SLIDER_PAD_H = 1.5
PULLEY_D = 18.0
PULLEY_X = -62.0  # axle x (2 mm beyond the stage edge so the string hangs free)
BRACKET_X = 22.0  # screw bracket inner face
BRACKET_T = 14.0

# ---- interference jig ----------------------------------------------------------------------------------------
DISTANCES = (2.0, 4.0, 8.0, 16.0)  # plate top above the puck surface (puck with gap 3.5, T = 5.5)
PUCK_T_REF = 5.5
PLATE_T = 3.0
CARRIER = (50.0, 70.0)  # x, y
POST_Y = 28.0
POST_PINX = 10.0
POST_PLAN = (30.0, 10.0)
