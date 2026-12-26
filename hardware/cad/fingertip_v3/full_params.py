"""Fingertip v3 FULL sensing tip: what differs from params.py (the force-only "wrench tip"). mm, same frame.

One flex does everything: touch grid on the pad -> U-bend at the open end -> Hall section inside the shell,
and -> arm up the +x side -> electronics tab under the nail cap -> 4-wire tail. All parts on its outward face.
"""

import importlib.util
import math
from pathlib import Path

_s = importlib.util.spec_from_file_location("_base", Path(__file__).with_name("params.py"))
_b = importlib.util.module_from_spec(_s)
_s.loader.exec_module(_b)
globals().update({k: v for k, v in vars(_b).items() if k.isupper()})

OUT_DIR = "out_full"
FLEX = 0.11
# pad face: flat across x, one line + one arc along z, so an unslit sheet lies on it (bends one way only)
PAD_Y, ARC_Z, ARC_R = -7.70, 16.2, 10.85  # = the back of the flex
GRID = dict(cols=8, rows=11, px=1.15, pz=1.50, z0=10.45)  # taxels; z0 = lower edge of row 1 (developed z = z up to ARC_Z)
SHEET = dict(half=5.0, z0=7.8, z1=27.35)  # flat pattern: half width, developed start and end
TAPE = 0.05  # double-sided tape under the sheet: the shell's pad face lies this much deeper, so the outside stays
FILM = 0.10  # pressure-sensitive film
SKIN_T = 0.80  # silicone over the grid (grid_study.py)

CAV_BOARD = (4.26, -6.60, -5.15, 17.2)
CAV_TOP = (2.4, 3.0, 3.3, Z_CAV)  # noqa: F821  lower than the wrench tip: the electronics sit above it
BOARD_FLOOR = CAV_BOARD[1]
BOARD = (8.12, 0.4 + 0.04 + FLEX, 17.0)  # FR4 stiffener + glue + flex
HALL_STIFF_Z = 8.0  # the stiffener starts here (the flex is full width from z 7.7)
# Hall chips: Infineon TLE493D-W2B6 A0..A3 in PG-TSOP6 (datasheet 1.2, figures 2, 3, 4, 10, 11). Long side along x.
CHIP = (3.0, 3.0, 1.1)  # LARGEST x (body), z (over the leads), height
CHIP_TOP = 1.05  # usual height of the top: 1.0 body + 0.05 stand-off
HALL_DEPTH = 0.65  # sensing point below the top (+-0.05)
HALL_OFF = (0.30, 0.015)  # sensing point from the body centre: toward pins 3/4, toward pins 1-3 (figure 4)
CHIP_X, CHIP_Z = 1.58, (11.33, 15.0)  # body centres
MAG_X = CHIP_X + HALL_OFF[0]  # pins 3/4 point outward on both sides
# U1..U4: x, z, turn on the board (0 = pins 1-3 toward the tip). Magnets sit over the sensing points
CHIPS_AT = tuple((sx * CHIP_X, z, 0 if sx > 0 else 180) for z in (CHIP_Z[1], CHIP_Z[0]) for sx in (1, -1))
HALLS = tuple((x + sg * HALL_OFF[0], z + sg * HALL_OFF[1]) for x, z, r in CHIPS_AT for sg in ((1 if r == 0 else -1),))
CHIP_GAP = 0.5  # tallest chip to bone: more than STOP, so the shell stops on its walls, never on a chip
RELIEF = (4.2, BOARD_FLOOR + BOARD[1] + SOLDER + CHIP[2] + CHIP_GAP, 9.4, 17.5)  # noqa: F821  flat recess in the bone over the chips: half width, y, z0, z1
MAG_Y = RELIEF[1]  # magnets flush with that recess (wrench.py: why this gap and size)
SMALL = tuple((sx * 3.44, z) for sx in (1, -1) for z in (9.0, 11.03, 14.7, 11.63, 15.3))  # 0402 parts beside the chips (all possible places)
BOSS = (2.55, -5.25, 8.1, 9.4)  # presses the joint-end pad on the stiffened board: half width, y, z0, z1
PADS = dict(PADS)  # noqa: F821
PADS["top_0"] = ((0, 2.9, 9.7), (2.5, 2.5), "y")
PADS["top_1"] = ((0, 2.9, 18.5), (2.5, 2.5), "y")
PADS["pad_joint"] = ((0, -5.65, 8.75), (5.0, 1.3), "y")  # wholly on the stiffener
PADS["axial"] = ((0, 2.2, 15.2), (3.0, 2.0), "z")
GROOVES = tuple(g if g[2] != 3.4 else (*g[:2], 2.5, *g[3:]) for g in GROOVES)  # noqa: F821
BASE = BASE | dict(hole_x=9.0)  # noqa: F821
SCREW = SCREW | dict(z=24.6, head_top=6.5)  # noqa: F821  M1.6 x 8 brass, through cap + nail half into the pad half

NAIL_Y = 4.5  # flat on the nail half; the tab lies here
TAB_FLEX = dict(half=3.35, z=(7.8, 22.8), stiff=0.2)
# Bodies with leads, along the footprint's own x and y: usual, biggest (datasheets), greatest height. Board and cap checks both use this
BODY = {"TSOP6": ((2.9, 2.8), (3.0, 2.9), 1.1), "QFN28": ((4.0, 4.0), (4.1, 4.1), 0.6), "LGA14": ((3.0, 2.5), (3.1, 2.6), 0.86), "RA4": ((1.0, 2.0), (1.1, 2.1), 0.55),
        "C0402": ((1.0, 0.5), (1.05, 0.55), 0.55), "R0402": ((1.0, 0.5), (1.05, 0.55), 0.4), "JST": ((6.0, 4.3), (6.2, 4.5), 2.95), "WIRES": ((3.6, 1.0), (3.7, 1.4), 0.6)}  # fmt: skip
TONGUE = dict(x=(-3.35, 1.6), z=7.35)  # the tab goes on to here, with the 4 wire pads; the tail starts below it and can be cut off
TAB_TOP = NAIL_Y + 0.2 + 0.05 + FLEX
ARM_Z = (7.8, 11.9)  # on the +x side (flex runs up to z 16.4 where it leaves the sheet)
BEND = dict(half=2.6, z=6.75)  # U-bend at the open end: half width, how far it sticks out
CAP = dict(roof=6.25, half=3.55, wall=0.6, z=(7.9, 27.3))
CAP_ROOM = 0.25  # above the parts in the cap's pockets: printed ceilings sag and keep scars
MOULD_PLAY = (0.10, 0.06)  # round the core's block; between the nail half's plug and the core. Printed moulds don't close at 0.04 / 0
TAIL_GROOVE = (6.3, 3.9)  # in the block's back: half width, floor y


CONN_SEAT = dict(half=4.65, z=(-13.15, -3.85), deep=0.5)  # holds the connector 2 mm nearer than the tail is long: the tail bows, carries no load
SKIRT_Y, SKIRT_Z = 3.4, 12.6  # the cap's skirt sits on the shell's shoulders (on +x only above the arm)
SQUEEZE = 0.15  # the sleeve's edge is this much too tall, so cap and skirt clamp it
PRELOAD = 0.12  # the sleeve is cast this much too low over the pad. Helps at its edges; mid-pad the rubber just bridges: about 0
BEAD = dict(z=(10.6, 11.6), deep=0.3)  # sleeve bead in a groove on the -x side


def pad_curve(s):
    """developed z -> (z, y, angle of the surface normal toward the tip) on the pad face."""
    if s <= ARC_Z:
        return s, PAD_Y, 0.0
    a = (s - ARC_Z) / ARC_R
    return ARC_Z + ARC_R * math.sin(a), PAD_Y + ARC_R * (1 - math.cos(a)), a
