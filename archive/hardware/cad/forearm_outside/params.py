"""Tendra Hand "spools outside" forearm, version 2 "slim" (concept study, 2026-12-19): every number lives here.

Owner's brief (2026-12-19, drawing IMG_0599): like 1X NEO, the **tendon tubes run on the outside of the forearm**,
each ends in a **stop** (2.1 tube bore -> 1.1 strand hole) right above its own spool, the **spool sits outside** the
body so a tendon is easy to thread, knot and tension, and a **screwed cover with a bearing** stiffens the spool. One
identical module per motor; tendon swap after the build must be easy. Version 1 (4 servos per level in a pinwheel,
spools on all 4 faces, 114 mm square) is kept in `study/v1/`. Owner (2026-12-19): "make it slimmer, closer to the
current one".

Concept (version 2)
-------------------
As in the current bay (`../forearm/`), every servo case lies **across the middle** (case x -13.75..13.75, its long
side along y, its width along the forearm), so a spool starts only 13.75 mm from the axis. Each **sub-level**
(pitch 12.5) holds two servos side by side: one with its shaft to +x (its case at +y), one turned 180 deg (shaft -x,
case at -y); the next sub-level is mirrored. So each spool face (+x, -x) carries **two columns of 4 spools**
(y = +-SHAFT_Y, pitch 25, the columns 12.5 apart in z). Every spool has the same module as version 1: strand ->
stop block right above it -> straight tube. Where the inner tubes of the two columns cross they lie in different
layers (hub strands at x 23.85, tensioner strands at 30.55).
The servo tabs screw onto a **spine** in the middle and two **beams** at the outer case ends; the cables leave the
grommets (shaft end = outer end) into the **side channels** and run down to the bottom.

Frames
------
Design frame ("local"): the spool faces are +-X, z along the forearm, z = 0 at sub-level 0's shaft plane is NOT used:
every z is in the wrist frame (mm). The whole forearm is then turned 90 deg about z into the wrist frame (local +x ->
wrist +y), so the spool faces are the **palm (-Y) and back (+Y)** sides and the wrist's lead-screw modules (at +-X)
sit beside the narrow sides: the tubes start clear of them.
S0 = the +x servo of sub-level 0: case x -13.75..13.75, y CASE_Y, z +-6; shaft at y SHAFT_Y.
"(verify)" = from a drawing, not measured.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

_FA = Path(__file__).resolve().parents[1] / "forearm" / "params.py"
_spec = importlib.util.spec_from_file_location("tendra_forearm_params_outside", _FA)
FA = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(FA)
WP = FA.WP
PALM = FA.PALM
W = FA.W

HLS = FA.HLS
CASE_L, CASE_W, CASE_H = HLS["L"], HLS["W"], HLS["H"]  # 23 (y), 12 (z), 27.5 (x)
SHAFT_TO_END = HLS["shaft_to_short_end"]  # 5.71
TAB_OUT = (HLS["tab_span"] - HLS["L"]) / 2  # 4.5
TAB_BELOW_TOP = (-FA.HLS_TAB_Z[1], -FA.HLS_TAB_Z[0])  # 5.5 .. 7.0 under the case top
TAB_HOLE_PITCH = HLS["tab_hole_pitch"]  # 28
TAB_HOLE_Z = HLS["tab_hole_y"]  # +-3.25 (verify)
CABLE = FA.CABLE

Z = FA.Z
SPOOL_R = FA.SPOOL_R  # 5
CUP_R, FLANGE_R = FA.CUP_R, FA.FLANGE_R  # 10.5, 8.5
HORN_R = FA.HORN["d"] / 2  # 9
BOSS_Z = FA.BOSS_Z  # 20.9 .. 25.7 above the case top
BEAR_POCKET_D, BOSS_D = FA.BEAR_POCKET_D, FA.BOSS_D
TIP_BEARING = FA.TIP_BEARING  # MR128ZZ
SHOULDER_HOLE_D = FA.SHOULDER_HOLE_D
TUBE_OD = FA.TUBE_OD  # 2.0
STOP_SHOULDER = 1.5
SHEATH_GRIP = FA.SHEATH_GRIP  # 6

# -----------------------------------------------------------------------------------------------------
# 1. servos (local frame, S0)
# -----------------------------------------------------------------------------------------------------
CASE_TOP_X = CASE_H / 2  # 13.75: cases centred on the axis
CASE_Y = (2.5, 2.5 + CASE_L)  # 2.5 .. 25.5: the inner tab (to -2.0) stays 0.5 off the other case
SHAFT_Y = (
    CASE_Y[1] - SHAFT_TO_END
)  # 19.79: shaft near the OUTER end, so the two columns are 39.6 apart
TAB_X = (CASE_TOP_X - TAB_BELOW_TOP[1], CASE_TOP_X - TAB_BELOW_TOP[0])  # 6.75 .. 8.25
G = {
    "A": CASE_TOP_X + FA.FLEX_GROOVE_Z,
    "B": CASE_TOP_X + FA.EXT_GROOVE_Z,
}  # groove planes 23.85 / 30.55
SIDE = {
    "A": +1,
    "B": -1,
}  # hub strand A on the +dy side of its spool, tensioner strand B on -dy (ratchet sense of
# the current bay; every slot is S0 turned about z or about its own shaft: one spool part)
SUB_PITCH = 12.5  # servos alternate sides every 12.5 (case width 12 + 0.5)
N_SUB = 8
PITCH = 2 * SUB_PITCH  # 25: spool pitch in one column

# -----------------------------------------------------------------------------------------------------
# 2. frame
# -----------------------------------------------------------------------------------------------------
SPINE = (
    6.75,
    2.5,
)  # half x, half y: the inner tabs of both servos of a sub-level screw onto its two faces
BEAM_Y = (CASE_Y[1], CASE_Y[1] + TAB_OUT + 1.5)  # 25.5 .. 31.5: outer tabs + 1.5 (2.6 mm over the tab pilots)
BEAM_CORE_X = (
    4.0  # beam core |x| <= 4 (the grommets sit at |x| >= 4.75); a pad to 6.75 under each tab
)
SKIN = (
    20.2,
    22.6,
)  # face wall (x): above the horn disc (19.55), under the hub strands' tubes (22.85)
POCKET_R = FLANGE_R + 1.0  # hub / flange pocket in the face wall
SIDE_Y = (44.6, 47.0)  # side walls (y): outside the outermost tube (centre 43.3 + r 1); servo cables inside;
# 2.4 thick since 2026-12-20 (countersunk M2 heads need it; the tubes leave no room inside)
PILOT, M2_HOLE = 1.8, 2.6  # 2.4 printed too small for M2 (test print, log 2026-12-15)
TAB_PILOT = 5.0  # servo tab screws are M2 x 6: 4.5 in the plastic
SCREW = "M2 x 8 pan-head self-tapping (PT), plain holes, no countersinks (owner 2026-12-20)"
CSK = {"head_d": 4.0, "head_k": 1.6, "clear_d": M2_HOLE, "pilot_d": 1.8}  # M2 pan head (DIN 7985 size); name kept
BLOCK_HALF = 3.44  # square stop block (owner 2026-12-20): half-width round the tilted bore, 1.2 wall at the ends

# -----------------------------------------------------------------------------------------------------
# 3. the module (face coordinates: dy across the face from the spool axis, z along the forearm)
# -----------------------------------------------------------------------------------------------------
R_TUBE = 15.0
BLOCK_W = 4.6
STOP_GAP_TO_CUP = 0.5
TUBE_GAP = 0.6
PILLAR = {
    "dy": 4.0,
    "neck_z": (11.0, 14.0),
    "head_z": (9.0, 16.0),
}  # between two spools of a column (dy 0)

# -----------------------------------------------------------------------------------------------------
# 4. outside
# -----------------------------------------------------------------------------------------------------
COVER_IN = CASE_TOP_X + BOSS_Z[1]  # 34.45: the bearing sits half in its boss, half in the cover (2026-12-23)
COVER_T = FA.COVER_T  # 2.5
COVER_CLR = 0.15  # cover edges <-> comb plate and bottom cap: they take the bearings' pull, not the screws
FACE_CLR = 0.2  # face wall <-> side walls
HALF_X = COVER_IN + COVER_T  # 36.95 (local x = palm-back in the wrist frame)
HALF_Y = SIDE_Y[1]  # 47.0 (local y = thumb-little)
CORNER_R = 6.0
TOP_PLATE_T = 4.0
STACK_DROP = 30.0  # stack below the wrist modules (on hollow stands): the fan gets R >= 20 (20 mm: R 11, a tube presses a module)
STAND_T = 2.4


def summary() -> dict:
    return {
        "section_local_mm": (round(2 * HALF_X, 1), round(2 * HALF_Y, 1)),
        "shaft_y": round(SHAFT_Y, 2),
        "grooves_x": {k: round(v, 2) for k, v in G.items()},
    }


if __name__ == "__main__":
    import json

    print(json.dumps(summary(), indent=1))
