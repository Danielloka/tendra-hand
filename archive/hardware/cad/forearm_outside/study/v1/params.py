"""Tendra Hand "spools outside" forearm (concept study, 2026-12-19): every number you may want to change lives here.

Owner's brief (2026-12-19, drawing IMG_0599): like 1X NEO, the **tendon tubes run on the outside of the forearm**,
each ends in a **stop** (2.1 tube bore -> 1.1 strand hole) right above its own spool, the **spool sits outside** the
body so a tendon is easy to thread, knot and tension, and a **screwed cover with a bearing** stiffens the spool. One
identical "module" per motor: spool + two stop blocks + tube starts. Swapping a broken tendon after it is built must
be easy. Owner's answers (2026-12-19): 4 spools per face in one column, spools on all 4 faces, one cover per face,
keep the ratchet spool.

Concept
-------
Four identical **levels**, each with 4 HLS3606M in a pinwheel round a 20 x 20 cable channel; every shaft points out
through one face (S0 = +X, the others turned 90 deg about the forearm axis). The case tops sit 8.6 mm under the face,
the horn and hub in a pocket, so the spool's two grooves and its ratchet are outside the body. Each strand runs
bare from its drum, slightly outward, into a **stop block** right above the spool; its tube leaves the block at
BETA from the forearm axis and runs **straight** past the modules above (tubes of lower modules further out, all
parallel). Above the stack the 32 tubes fan in to the wrist comb, round the wrist's actuator modules.
The **face cover** (one per face) carries the 4 MR128ZZ tip bearings and closes everything.

Frame
-----
Wrist frame like `../wrist/wrist_params.py` (origin = wrist centre W, +Z toward the fingers, -Y = palm side,
+X = thumb side). Level-local frame: the same axes, z = 0 in the plane of the level's 4 shaft axes. S0 (shaft +X):
case x 1.4..29, y 10..33, z -6..6; shaft at y SHAFT_Y near the case's inner end (the cable grommet end).
"(verify)" = from a drawing, not measured.
"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

_FA = Path(__file__).resolve().parents[1] / "forearm" / "params.py"
_spec = importlib.util.spec_from_file_location("tendra_forearm_params_outside", _FA)
FA = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(FA)
WP = FA.WP
PALM = FA.PALM
W = FA.W

HLS = FA.HLS
CASE_L, CASE_W, CASE_H = (
    HLS["L"],
    HLS["W"],
    HLS["H"],
)  # 23 (across, y), 12 (along the forearm, z), 27.5 (x)
SHAFT_TO_END = HLS["shaft_to_short_end"]  # 5.71
TAB_OUT = (HLS["tab_span"] - HLS["L"]) / 2  # 4.5
TAB_BELOW_TOP = (-FA.HLS_TAB_Z[1], -FA.HLS_TAB_Z[0])  # 5.5 .. 7.0 under the case top
TAB_HOLE_PITCH = HLS["tab_hole_pitch"]  # 28
TAB_HOLE_Z = HLS["tab_hole_y"]  # +-3.25 (verify)

Z = FA.Z  # spool stack above the case top
SPOOL_R = FA.SPOOL_R  # 5
CUP_R, FLANGE_R = FA.CUP_R, FA.FLANGE_R  # 10.5, 8.5
HORN_R = FA.HORN["d"] / 2  # 9
BOSS_Z = FA.BOSS_Z  # bearing boss (above the case top): 20.9 .. 25.7
BEAR_POCKET_D, BOSS_D = FA.BEAR_POCKET_D, FA.BOSS_D
TIP_BEARING = FA.TIP_BEARING  # MR128ZZ
SHOULDER_HOLE_D = FA.SHOULDER_HOLE_D
TUBE_OD = FA.TUBE_OD  # 2.0
STOP_SHOULDER = 1.5
SHEATH_GRIP = FA.SHEATH_GRIP  # 6

# -----------------------------------------------------------------------------------------------------
# 1. A level (S0 numbers; the other three servos are turned)
# -----------------------------------------------------------------------------------------------------
CH = 10.0  # cable channel half width (20 x 20, 16 flat 5 x 2 cables; every grommet points into it)
CASE_Y = (CH, CH + CASE_L)  # 10 .. 33
CASE_TOP_X = 29.0  # case x 1.5 .. 29
SHAFT_Y = CASE_Y[0] + SHAFT_TO_END  # 15.71: the spool column on the face
TAB_X = (CASE_TOP_X - TAB_BELOW_TOP[1], CASE_TOP_X - TAB_BELOW_TOP[0])  # 22 .. 23.5
G = {
    "A": CASE_TOP_X + FA.FLEX_GROOVE_Z,
    "B": CASE_TOP_X + FA.EXT_GROOVE_Z,
}  # groove planes 39.1 / 45.8
# A = hub strand (+y side of the drum), B = tensioner strand (-y side): pulling A turns the spool +x, B -x, the
# same ratchet sense as the current bay (all 16 slots are rotations of S0: one spool part).
SIDE = {"A": +1, "B": -1}
SKIN = (36.0, 37.6)  # face wall of the level (x); the neighbour's tab ends at 37.5
POCKET_R = FLANGE_R + 1.0  # hub / flange pocket in the skin
WINDOW = (
    CASE_Y[0] - TAB_OUT - 0.25,
    CASE_W / 2 + 0.5,
)  # servo window: y from 5.25 to the corner, z +-6.5
# (the servo, tabs included, slides out through it after its 4 tab screws are out)
FLOOR_Z = (-12.5, -10.0)  # each level's floor (the next level's floor closes it from above)
PITCH = 25.0
N_LEVELS = 4
PAD_X = (14.0, TAB_X[0])  # pads under the tabs (M2 x 8 tab screws, 7 deep)

# -----------------------------------------------------------------------------------------------------
# 2. The module: strand -> stop block -> tube (face coordinates: dy across the face from the spool axis, z)
# -----------------------------------------------------------------------------------------------------
ALPHA = None  # strand angle from the forearm axis (outward); set by layout.module_search() -> MODULE below
R_TUBE = 15.0  # PTFE bend radius
BLOCK_W = 4.6  # stop block cross-section (square round the bore)
STOP_GAP_TO_CUP = 0.5  # block surface <-> ratchet cup (r 10.5)
TUBE_GAP = 0.6  # tube surface <-> tube surface (2.6 centre pitch min)

# -----------------------------------------------------------------------------------------------------
# 3. Outside: corner posts, face covers (carry the tip bearings)
# -----------------------------------------------------------------------------------------------------
COVER_IN = CASE_TOP_X + BOSS_Z[1]  # 54.7: the boss sits on the cover's inner face
COVER_T = 2.4
HALF = COVER_IN + COVER_T  # 57.1: half the section
CORNER_R = 8.0
POST0 = 39.6  # corner post from here out (the outermost A tube reaches 38.8)
ROD = 47.1  # M3 stacking rod through each post (x = y = +-ROD)
ROD_HOLE = 3.4
COVER_SCREW_U = 43.0  # cover screws into the posts at y = +-43 (S0 cover), z = 0 of levels 0 and 3
PILLAR = {"dy": 4.0, "neck_z": (11.0, 14.0), "head_z": (9.0, 16.0), "head_x": (47.9, COVER_IN)}
# pillar between two spools of a face (dy 0): the cover screws onto it (M2 x 8)
TOP_PLATE_T = 4.0
STACK_DROP = 30.0  # stack this much below the wrist modules' floor (-130): a longer fan (2026-12-19: at 0 the fan
# could not keep its tubes apart: gap 1.5, R 4, tubes into a module; at 30: gap 2.0, R 10+). The modules stand on two
# hollow stands on the top plate.
STAND_T = 2.4  # stand walls
SCREW = "M2 x 8 self-tapping (PT), as in the current bay"


def summary() -> dict:
    return {
        "shaft_y": round(SHAFT_Y, 2),
        "grooves_x": {k: round(v, 2) for k, v in G.items()},
        "section_mm": round(2 * HALF, 1),
        "body_mm": round(2 * SKIN[1], 1),
        "pitch": PITCH,
    }


if __name__ == "__main__":
    import json

    print(json.dumps(summary(), indent=1))
    print(math.degrees(0))
