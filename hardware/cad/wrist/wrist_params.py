"""Tendra Hand wrist (2026-12-03): every number you may want to change lives here.

Frame
-----
All geometry in this folder is built in the **wrist frame**: the V1 world frame (mm) shifted so that the origin
is the wrist centre W (where the two cardan axes cross). Axes are the V1 world axes:
    +Z toward the fingers, -Y = palm side (flexion bends the fingers toward -Y), +X = thumb side.
`wrist.py` adds W when it writes the STEP/STL files, so the outputs sit in the V1 world frame like the palm.

Cable drive (owner, 2026-12-11)
-------------------------------
The two wrist servos sit in the hand-servo bay (servos 17 and 18) with a spool each. Each servo drives one
DIAGONAL cable pair: servo R pulls the front-right strand and lets out the back-left one, servo L the front-left
and back-right. Both the same way = flexion, opposite = deviation, so both servos work on both motions (like the
old 2-RSS crank drive, without gears, cranks or rods). The strands end on small forks on the palm's flex lugs and
run in PTFE sheaths from stops in the forearm top down to the bay.

Joints (owner, 2026-12-03)
--------------------------
forearm -> wrist_dev (about the forearm's Y axis, OUTER, lugs at +-Y) -> ring -> wrist_flex (about the ring's
X axis, INNER, lugs at +-X) -> palm.     R_palm = Ry(dev) @ Rx(flex)
flex + = fingers toward the palm (-Y), dev + = fingers toward the thumb (+X).

Bought parts: the source of every catalogue number is written next to it. "(verify)" = from a drawing or a
seller page, not measured; check with calipers before printing the part that holds it.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

# -----------------------------------------------------------------------------------------------------
# 0. The palm interface: read from the palm's own params (never copy those numbers by hand)
# -----------------------------------------------------------------------------------------------------
_PALM_PARAMS = Path(__file__).resolve().parents[1] / "palm" / "params.py"
_spec = importlib.util.spec_from_file_location("tendra_palm_params", _PALM_PARAMS)
PALM = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(PALM)

W = (PALM.WRIST_X, PALM.WRIST_Y, PALM.WRIST_Z)  # wrist centre in the V1 world frame
PALM_BASE_DZ = PALM.Z_BASE - PALM.WRIST_Z  # palm base face above W (15)
FLANGE_BOLTS = [tuple(b) for b in PALM.FLANGE_BOLTS]  # 4 x M3, (dx, dy) from W
BUNDLE_WINDOW = PALM.BUNDLE_WINDOW  # (x, y, corner r) opening in the palm base
CLAMP_TOP_DZ = PALM.CLAMP_TOP_DZ  # sheath clamp top face above W (13)
CELL_PITCH = PALM.CELL_PITCH  # 2.6 mm, 6 x 6 grid
TUBE_OD = PALM.TUBE_OD  # PTFE 1 x 2
GUIDE_OD = PALM.GUIDE_OD  # 18G steel hypotube of the 6 thumb axial strands (ends in the clamp)
R_MIN_PTFE = PALM.R_MIN_PTFE  # 15 mm: inside the working envelope (tendons loaded)
R_MIN_PTFE_STOP = 12.0  # at the hard-stop corners (only unpowered, no tendon load; PTFE 1 x 2 kinks far tighter)
HEEL_ZONES = PALM.HEEL_ZONES  # what the palm leaves free around the wrist
PALM_FACE_DY = PALM.PALM_FACE_Y - PALM.WRIST_Y  # palm-side surface, from W (-13.75)
PALM_BACK_DY = PALM.BACK_Y - PALM.WRIST_Y  # back of the hand, from W (+13.75)
PALM_HEEL_HALF_X = 29.0  # palm heel half width at the base face (palm OUTLINE_XZ: W_x +- 29)

# -----------------------------------------------------------------------------------------------------
# 1. Range of motion (owner)
# -----------------------------------------------------------------------------------------------------
FLEX_RANGE = (-50.0, 50.0)  # deg, software range
DEV_RANGE = (-30.0, 20.0)  # deg (- = ulnar, toward the little finger)
FLEX_STOP = (-52.0, 52.0)  # hard stops
DEV_STOP = (-32.0, 22.0)
POSE_GRID_FLEX = (-52.0, -25.0, 0.0, 25.0, 52.0)  # interference check grid (deg)
POSE_GRID_DEV = (-32.0, 0.0, 22.0)
# Working envelope (owner-approved cable drive, 2026-12-11): like a human wrist, full flexion and full deviation are
# not used together. The firmware keeps (flex, dev) inside the superellipse |f/F|^p + |d/D|^p <= 1 (F, D = the hard
# stop on that side); the hard stops stay rectangular. Corners at 2^(-1/p) of each stop: (+-41.3, -25.4 / +17.5).
# The printed parts clear each other over the full rectangle; the strands (which only carry load while the servos
# hold the wrist) are checked inside the envelope.
ENVELOPE_P = 3.0

# -----------------------------------------------------------------------------------------------------
# 2. Print and fit rules
# -----------------------------------------------------------------------------------------------------
CLEAR_SLIDE = 0.25  # radial/side clearance of a sliding fit
CLEAR_MOVE = 1.0  # minimum gap between parts that move against each other
PRESS = -0.1  # press fit (bore = nominal - 0.1)
INSERT_M3 = (4.0, 5.7)  # heat-set insert hole M3 x 5.7 (bore, depth); e.g. Ruthex RX-M3x5.7
INSERT_M4 = (5.6, 4.0)  # short M4 heat-set insert (bore, depth), e.g. M4 x 4 x 5.6
INSERT_M2_5 = (3.6, 4.0)
M3_CLEAR, M3_HEAD = 3.4, 6.0  # ISO 4762 M3 clearance hole, head counterbore
M2_5_CLEAR = 2.9
M2_CLEAR = 2.4
WALL = 2.4  # printed wall (6 perimeters at 0.4)

# -----------------------------------------------------------------------------------------------------
# 3. Bought parts. Servo: Feetech HLS3606M (owner, 2026-12-07: every servo of the hand and the wrist; Feetech sponsors them).
# All its numbers live in ../forearm/params.py (read here, never copied): HLS dict (case 23 x 12 x 27.5, tabs,
# spline 25T / 4.95), HORN (alu horn dia 18, 8 x M2 on PCD 12), stall 0.588 N m, rated 0.147 N m, 111 rpm.
# The forearm params read THIS file too (W, PALM, interface numbers), so the two files import each other: the
# nested copy that the forearm params load from here skips the forearm (FA = None) and only needs sections 0-2
# and the interface numbers of section 8, which never depend on FA.
# -----------------------------------------------------------------------------------------------------
_FOREARM_PARAMS = Path(__file__).resolve().parents[1] / "forearm" / "params.py"
_GUARD = "_tendra_wrist_params_loading_forearm"
if getattr(sys, _GUARD, False):
    FA = None  # nested load (forearm params -> wrist params): no HLS numbers needed there
else:
    setattr(sys, _GUARD, True)
    try:
        _spec_fa = importlib.util.spec_from_file_location(
            "tendra_forearm_params_w", _FOREARM_PARAMS
        )
        FA = importlib.util.module_from_spec(_spec_fa)
        _spec_fa.loader.exec_module(FA)
    finally:
        delattr(sys, _GUARD)

SERVO_NAME = "Feetech HLS3606M"
SERVO_TRAVEL = (
    2 * 7 * 360.0
)  # deg: the HLS multi-turn window is +-7 turns (spec); the counts are lost at power-off
SERVO_TORQUE_LIMIT = 0.55  # fraction of stall set in the servo (firmware): keeps the 0.4 mm line at safety factor ~2
if FA is not None:
    HLS = FA.HLS
    HORN = FA.HORN
    TAU_STALL = FA.HLS_STALL_NM  # 0.588 N m at 6 V
    TAU_RATED = FA.HLS_RATED_NM  # 0.147 N m: Feetech life-test load, used as the continuous torque
    SERVO_SPEED = FA.HLS_NO_LOAD_RPM * 6.0  # deg/s at the output, no load (111 rpm)
    HORN_Z0, HORN_DISC_TOP, HORN_HUB_TOP = (
        FA.HORN_Z0,
        FA.HORN_DISC_TOP,
        FA.HORN_HUB_TOP,
    )  # servo frame (z)
    HLS_TAB_Z = FA.HLS_TAB_Z  # (-7.0, -5.5): tab underside / top in the servo frame
    HLS_X0, HLS_X1, HLS_TAB_X, HLS_HOLE_X = FA.HLS_X0, FA.HLS_X1, FA.HLS_TAB_X, FA.HLS_HOLE_X

# Ball bearings (deep groove, ZZ): d x D x B, static load C0 (SKF/NSK tables)
# Owner (2026-12-13): use only bearings the hand already uses: MR84ZZ (4 x 8 x 3, the owner has them) for the
# cardan and the tackle pulleys, MR63ZZ (the thumb's cmc_rot idler) for the crossings. Axles are M4 / M3 screws,
# small pins 2 mm aluminium (the forearm's turning-rod stock); no dowels, no shims.
BRG = (4.0, 8.0, 3.0)  # MR84ZZ d x D x B: 4 cardan bearings (in the ring) + 4 tackle pulleys
C0_BRG = 250.0  # N, static load (estimate for MR84ZZ; check the seller's sheet)
BRG_RACE_R = 2.6  # inner-race land radius: printed spacers touch the inner race only, inside this
# Axles are headless set screws (ISO 4026, thread-formed or in inserts), flush with the outer faces: nothing sticks
# out of the lugs, forks or rails (owner: as slim as possible). Lock them with medium threadlocker.

# -----------------------------------------------------------------------------------------------------
# 4. Cardan (hollow, crossing axes at W). The MR84ZZ bearings sit in the LUGS (palm flex lugs, forearm dev lugs),
#    pressed in from the inner face onto a 2 mm shoulder. Each axle is an M4 x 8 set screw in a short M4 insert in
#    the ring, driven in from outside through the lug's key hole and the bearing. A printed 0.45 mm spacer on the
#    ring's outer face touches only the inner race (no shim washers) and locates the ring between the lugs.
#    Sizes: the ring opening holds the free sheath bundle at every pose (kinematics.bundle_summary, +0.7) and, in y,
#    the palm clamp pocket swinging about X (r <= 12.6, kinematics check). The ring is low (z -6..2.5): the palm
#    passes over it at the flex stops.
# -----------------------------------------------------------------------------------------------------
PIN_D = 4.0  # the M4 axle screws
CARDAN_SCREW_L = 8.0  # 4.5 in the ring's insert + gap 0.5 + bearing 3
RING_IN = (14.4, 13.6)  # inner half sizes x, y
RING_IN_R = 2.0
RING_WALL = 4.5
RING_OUT = (RING_IN[0] + RING_WALL, RING_IN[1] + RING_WALL)  # 18.9, 18.1
RING_Z = (-4.5, 2.5)  # ring body (ring frame)
RING_BOSS_R = 8.5  # round boss around each pin (holds the press fit and the 2 mm stop pin at r 6.5)
DEV_BOSS_TOP = 4.5  # the dev bosses are cut flat here (the palm heel passes over them)
LUG_GAP = 0.5  # axial gap ring <-> lug (bridged by the ring's printed spacer on the bearing's inner race)
LUG_T = 5.0  # 3 mm bearing seat from the inner face + 2 mm shoulder (4.4 key hole)
PALM_LUG_X = (RING_OUT[0] + LUG_GAP, RING_OUT[0] + LUG_GAP + LUG_T)  # 19.4 .. 24.4
FORE_LUG_Y = (RING_OUT[1] + LUG_GAP, RING_OUT[1] + LUG_GAP + LUG_T)  # 18.6 .. 23.6
FORE_LUG_HALF_X = 8.0
FORE_LUG_TOP = 6.0  # flat top above the pin (1.5 mm over the bearing)
LUG_R = 9.0  # palm lug: round end around the pin (bearing r 4.5 + stop slot r 6.5 +- 1.15 + 1.35)

# Hard stops: a 2 mm aluminium pin pressed into the ring's outer face runs in an arc slot in the lug's inner face;
# the slot ends are the stops (metal pin on a 2 mm deep printed shoulder, both sides share the load).
STOP_PIN_D = 2.0  # 2 mm aluminium pin cut to 6: 3.5 in the ring, 0.5 gap, 2 in the slot
STOP_PIN_R = 6.5  # pin radius from the joint axis (outside the bearing seat r 4)
STOP_SLOT_DEPTH = 2.0
STOP_PIN_PROUD = LUG_GAP + STOP_SLOT_DEPTH - 0.3

# -----------------------------------------------------------------------------------------------------
# 5. Palm flange (palm side, bolts to the palm base) and sheath clamp
#    The flange = the clamp pocket in the middle + two narrow bridges (|y| <= BRIDGE_HALF_Y) over the ring's
#    flex bosses to the two palm lugs; the palm bolts sit on the lug tops.
# -----------------------------------------------------------------------------------------------------
FLANGE_Z = (9.5, PALM_BASE_DZ)  # bridge / lug-top plate z0..z1 (z1 = palm base face)
BRIDGE_HALF_Y = 3.0
KEEPOUT_MARGIN = 1.0  # parts are cut by the swept volume of their neighbour + this
SWEEP_STEP = 4.0  # deg between copies of a swept keep-out
CLAMP_Z = (5.0, CLAMP_TOP_DZ)  # sheath clamp (palm frame): tubes leave it downward at z = 5
CLAMP_SQUEEZE = 0.1  # each tube is pinched by this much
CLAMP_GROOVE_W = 2.05
CLAMP_BACK = 0.7  # plate material behind a groove (plate = 2.6 thick: 1.9 groove + 0.7)
CLAMP_END_T = (1.5, 1.5)  # extra first plate back (-y) / lid (+y)
CLAMP_END_X = 1.2  # plate material outside the outer grooves
CLAMP_PRESS = 0.2  # the stack is pressed into its pocket (y): that squeezes the tubes (print a test stack)
POCKET_WALL = 1.2
POCKET_FLOOR = 1.5  # under the clamp, with a 2.3 hole per tube
GUIDE_SOCKET = 3.0  # the 6 thumb steel guides end 3 mm deep in the clamp top (1.4 mm step bore)
GUIDE_BORE = 1.4

# -----------------------------------------------------------------------------------------------------
# 6. Cable drive (owner, 2026-12-11; 2:1 tackle chosen by the owner the same day). At each palm corner a polished
#    pulley (an MR84ZZ on an M4 screw, along X; owner 2026-12-13, was a polished 3 mm dowel) sits in a fork on the
#    palm flex lug. The strand comes up from the servo
#    (LIVE leg: PTFE sheath, then bare over two bearings to its stop in the forearm top, section 6c), wraps half
#    round the pulley and goes back down to a DEAD END beside the stop (a screw adjuster under it). So the pulley feels twice the strand tension
#    (2:1, minus the bearing's friction) at half the speed. Both legs swing about the pulley with flexion and
#    slide a little along its race with deviation (no flanges to ride on). Live-leg stop = the top of
#    crossing idler 1 (section 6c).
#    Loops: servo R = (+x,-y) & (-x,+y), servo L = (-x,-y) & (+x,+y) (first strand = the one that flexes the wrist
#    when the servo pulls it).
# -----------------------------------------------------------------------------------------------------
FORK_SPACER = 0.3  # printed spacer on each cheek face, on the pulley's inner race only
FORK_GAP = BRG[2] + 2 * FORK_SPACER  # 3.6: pulley + spacers. With deviation the strand leaves the pulley up to
# ~32 deg sideways (palm frame) and touches the cheek edge (as at the thumb's MR63 idlers)
FORK_FAN_DEG = 62.0  # the slot opens in a fan below the pulley (legs swing up to +-48 deg front/back, palm frame)
FORK_FLARE_DEG = 42.0  # and the cheek faces flare sideways below the washers
ANCHOR_X = 26.5  # the fork's middle (26.5 since the MR84 pulley, 2026-12-13: legs 8.4 apart): far enough out that no strand crosses the ring inside the envelope
# (kinematics.ring_clearance; found with STOP_IN / DEAD_IN / ENVELOPE_P by a search, 2026-12-11)
FORK_CHEEK_OUT = 2.4  # outer cheek: the headless M4 axle is flush with it
PALM_LUG_OUT_X = ANCHOR_X + FORK_GAP / 2 + FORK_CHEEK_OUT  # 30.7: top plate and fork
ANCHOR_Y = 15.0  # flex lever arm
ANCHOR_Z = 0.0  # just above the wrist centre: the loop lengths change least (kinematics.cable_summary)
ANCHOR_PIN_D = BRG[1]  # the pulley's outer diameter (the strand wraps it; line bend D/d = 20)
ANCHOR_SCREW_L = 8.0  # M4 x 8 set screw, thread-formed into both cheeks (3.4 holes), flush with the outer cheek
TACKLE_EFF = 0.96  # 180 deg over a ball bearing: the dead leg carries this share of the live leg's tension
FORK_BOSS_R = 4.0  # round end of the fork arm around the pulley axle (the arm comes down from the lug top plate)
FORK_SLOT_TOP = BRG[1] / 2 + 0.8  # 4.8: the gap is cut up to here (the strand wraps over the pulley top, z 4.2)
STOP_IN = (4.5, 1.5)  # the live-leg stops sit this much closer to the middle (x, y) than the anchors
DEAD_IN = (0.5, 8.5)  # the same for the dead ends
STOP_TOP_Z = -50.0  # stop height (forearm frame): idler 1's contact point and the dead-end blocks' top face
# (2026-12-13, owner: as short as possible: -70 -> -62 -> -50; live legs tilt <= 12 deg, 8.6 across the track)
LEG_DY = (ANCHOR_PIN_D + 0.4) / 2  # 4.2: the two legs leave the pulley this far either side of its centre (y)
# live leg on the inner side (|y| = ANCHOR_Y - LEG_DY), dead end on the outer side (except LIVE_OUTER, 6c)
STOP_HOLE = 1.2  # strand holes (dead ends; under idler 2 into the sheath)
STOP_BELL = (3.0, 1.0)  # mouth countersink on the dead-end holes (dia, depth): the strand tilts up to ~6 deg there
SHEATH_BORE_W = 2.1  # wrist sheath bore (slide fit; the tube end sits on the shoulder under idler 2)
WRIST_SPOOL_R = 3.5  # strand centre radius on the wrist servos' spools (hand spools: 5)
WRIST_STRAND_D = 0.40  # same 0.4 mm UHMWPE line as the hand
LOOPS = {"R": ((1, -1), (-1, 1)), "L": ((-1, -1), (1, 1))}  # servo -> (pull-to-flex strand, its antagonist)
SHEATH_MU = 0.15  # PTFE on UHMWPE (estimate), for the friction loss in the sheath bends
SHEATH_WRAP_DEG = 70.0  # total bend of a wrist sheath on its way to the bay (estimate until the bay routes it)

# Torque targets (cloud-claude/2026-11-04-v1-wrist/02 section 3): 1 kg power grasp or 0.5 kg at the tips plus the
# tube spring = 1.3 N m continuous, 2.5 N m peak, in the everyday range (WORK_RANGE). Continuous = the HLS rated
# torque, peak = the firmware torque limit; sheath and tackle friction included. Toward the stops the strands'
# lever shrinks (cos law), so over the full range only a floor is required (the numbers are in the README).
WORK_RANGE = ((-30.0, 30.0), (-15.0, 10.0))  # (flex, dev) deg
TARGET_FLEX_CONT, TARGET_FLEX_PEAK = 1.3, 2.5
TARGET_DEV_CONT, TARGET_DEV_PEAK = 1.0, 2.0
FULL_RANGE_FLOOR = 0.6  # N m continuous, flex and dev, anywhere up to the hard stops

# 6b. Angle at power-up: no wrist angle sensors for now (owner, 2026-12-13; the MT6701 + magnet pair was removed).
# The HLS keeps only its single-turn angle at power-off and a spool turns ~2 turns over the range, so the firmware
# must home the wrist: start with it straight (q = 0, as for the hand) and set both servos' multi-turn count there.

# 6c. Crossing (owner, 2026-12-11). Each servo pulls two diagonally opposite corners, but both its strands leave
#    the servo on one side of the arm, so every strand crosses to its servo's side below its stop, as bare line over
#    two MR63ZZ bearings in the frame's plinth: idler 1 right under the stop turns it horizontal, a straight track
#    runs beside the sheath bundle, idler 2 turns it down into its sheath. Both wrist servos sit on the bay's +x side
#    (servo R in column A, servo L in column B, a new lowest level). With the 2:1 tackle either leg of a corner can be
#    the live one (the loop length counts both), which keeps the two +x side tracks apart (x 22 and x 26).
LIVE_OUTER = {(1, 1)}  # corners whose OUTER leg goes to the servo (the others: the inner leg)
CROSS_EXIT = {  # corner -> (x, y) where its sheath leaves downward (servo R: first two, servo L: last two)
    (-1, 1): (15.0, 20.0),  # back-left -> diagonal track along the back
    (1, -1): (22.0, -0.5),  # front-right -> along x 22 (short: the axles reach the +x wall past the x 26 track)
    (1, 1): (26.0, 2.2),  # back-right (outer leg) -> along x 26 (2026-12-13: shortened, was to y -5)
    (-1, -1): (15.0, -20.0),  # front-left -> diagonal track along the front
}
IDLER = (3.0, 6.0, 2.5)  # MR63ZZ d x D x B, on an M3 x 6 set screw across the rail (flush both sides)
IDLER_WRAP_R = IDLER[1] / 2 + WRIST_STRAND_D / 2  # 3.2
#    Idler 1 IS the live stop: the strand meets it at (stop x, y, STOP_TOP_Z) on its far side, so the fixed point the
#    loop maths uses stays put (a tilt in the track plane only rolls the contact, 2nd order in length). Its pocket is
#    open at the top (drop the bearing in, screw the M3 axle in across the rail) and 2.4 mm longer than the bearing each
#    way along the track, room for the strand's +-10 deg tilt.
IDLER_EFF = 0.98  # per 90 deg wrap over a ball bearing
IDLER_SCREW_L = 6.0  # M3 x 6 set screw, thread-formed into both rail walls (2.5 holes; the rail is 6.4 wide)
# Assembly access (2026-12-13): each idler's axle hole continues as a 3.4 mm access hole along the axle to the
# outside of the frame, on the side given here (+1 = +n, n = track direction turned +90 deg): the set screw goes in
# and is driven home through it with a 1.5 mm key. The paths miss every other idler, track, strand hole and screw
# (checked with shapely: 0.3..11.2 mm to the wall).
IDLER_ACCESS = {(1, -1): -1, (-1, 1): 1, (-1, -1): -1, (1, 1): 1}
ACCESS_HOLE = 3.4
Z_IDLER1 = STOP_TOP_Z  # -70
Z_TRACK = Z_IDLER1 - IDLER_WRAP_R  # -53.2: the strand leaves idler 1 at its bottom
Z_IDLER2 = Z_TRACK - IDLER_WRAP_R  # -56.4: and goes over idler 2's top, then down into its sheath
SHEATH_SHOULDER_Z = Z_IDLER2 - IDLER[1] / 2 - 0.6  # -80: the sheath end sits under this shoulder
TRACK_SLOT = (1.6, 2.4)  # strand channel (width, height)
RAIL_HALF = 3.2  # rail: a straight bar +-3.2 across the track (pocket 1.55 + 1.65 wall)
RAIL_END = 3.0  # and 3 mm past the stop and the exit
RAIL_TOP = Z_IDLER1 + IDLER[0] / 2 + 1.0  # -47.5: wall over the pin holes
POCKET_CLEAR = (0.6, 1.2)  # idler pocket clearance (across the track: per side 0.3; along it: per end)
#    Dead ends (owner: no ratchet on the wrist spools, set the tension here): the dead leg drops into an open-top
#    slot, turns 90 deg under a 2 mm aluminium pin (y-ward, away from the centre; pushed in across the slot after the
#    strand is laid in, from outside the side wall, or for DEAD_PIN_INWARD corners from the box's open middle), runs
#    through the printed slider (strand hole at the pin's run-off height zc) and is knotted in a pocket on its wall
#    side (a stopper knot that cannot pull back through the 0.9 hole). An M2 x 10 from outside the
#    back wall / the frame's low front band runs 3.5 mm above the strand through a hex nut dropped into a slot from
#    the slider's top and pulls the slider toward the wall (4.4-5.8 mm travel). The pocket stops it turning.
DEAD_ROD = (2.0, Z_IDLER1 - 3.0)  # rod diameter, centre z
DEAD_SLIDER = (5.2, 4.0, 8.9)  # slider (x, y, z) size: 5.2 wide to hold the 4 mm hex nut with 0.5 walls; top 1.8
# over the strand
DEAD_SLIDER_Z0 = -7.1  # slider bottom below the strand height zc (screw at -4.1, nut corners 2.3 + 0.1 + 0.6 floor)
DEAD_SCREW_DZ = -4.1  # screw axis BELOW the strand (2026-12-13: above it, the left sliders' screws sat in the path
# of the stop idlers' axle access holes); the nut goes into a slot open on the slider's inner x side
DEAD_STRAND_HOLE = 0.9  # through the slider, along y: thread the strand through from the rod side
DEAD_KNOT = (2.6, 2.0)  # knot pocket on the wall side (dia, depth): a triple-overhand stopper knot (~1.8 mm in 0.4
# line) sits in it, so it is never squeezed against the wall and cannot pull back through the 0.9 hole
M2_NUT = (4.0, 1.6)  # across flats, thickness; slot + 0.2 each way, 0.6 in from the slider's wall face
DEAD_SCREW = (2.0, 10.0, 3.8, 1.6)  # M2 x 10 pan head: d, length under the head, head d, head height
DEAD_TRAVEL = 6.0
DEAD_PIN_INWARD = {(1, 1)}  # its pin would pass the x 26 track's idler 1 on the way to the side wall
DEAD_SLOT_W = 1.2  # open-top strand slot from the drop point to the slider pocket
DEAD_PIN_L = 5.0  # 2 mm aluminium turning pin, cut to 5
FRONT_BAND_TOP = STOP_TOP_Z + 6.0  # -44: the frame's own front wall runs up to here; the front cover starts above it

# -----------------------------------------------------------------------------------------------------
# 7. Sheath bundle across the wrist
# -----------------------------------------------------------------------------------------------------
Z_COMB = -64.0  # forearm comb top face (forearm frame): free span from the palm clamp (z 5) down to here
# (2026-12-13: -84 -> -76 -> -64. Inside the working envelope the tubes bend >= R 19.5 (rule R_MIN_PTFE 15); only at
# the rectangle's hard-stop corners, reached unpowered and without tendon load, R 12.1 (rule R_MIN_PTFE_STOP 12))
COMB_T = 4.0
COMB_HOLE = 2.3  # sliding fit for the 2.0 tubes (length changes go down into the lower forearm)
TUBE_SLACK = 7.0  # cut each sheath at its q = 0 path + this (V2 rule)
TUBE_EI = 368.0  # N mm^2, PTFE 1 x 2 (V1 wrist study 02 (d))

# -----------------------------------------------------------------------------------------------------
# 8. Forearm top (frame: top deck with the dev lugs, side walls, the strand stop blocks and the comb as its bottom
#    plate; a front cover). The palm lugs with their forks swing down to z ~ -25 at the extreme poses, so the top
#    deck sits below them (pockets are cut by their swept volume). The comb plate is the frame bottom and the
#    interface to the hand-servo bay below. The hand-servo bay (../forearm/) reads FRAME_Z_BOTTOM, INTERFACE_T,
#    INTERFACE_OPEN, INTERFACE_BOLTS, SHELL_Y, SHELL_HALF_X, WRIST_SHEATHS: keep them plain numbers (they must
#    exist in the nested copy, see section 3).
# -----------------------------------------------------------------------------------------------------
TOP_DECK_Z = (-30.5, -26.5)
SHELL_HALF_X = 29.5  # outer half width (the dead ends sit at x +-26)
SHELL_Y = (-24.0, 24.0)  # frame front face (the front cover goes outside it) / back outer face
SHELL_T = 2.4
SHELL_TOP_Z = TOP_DECK_Z[1]
FRAME_Z_BOTTOM = Z_COMB - COMB_T  # -68: the comb plate is the frame's bottom
INTERFACE_T = COMB_T
INTERFACE_OPEN = (12.5, 6.5, 2.0)  # the bay transition's top opening under the comb holes (half x, half y, r)
WRIST_SHEATHS = list(CROSS_EXIT.values())  # (x, y) where the 4 wrist sheaths leave the frame bottom (section 6c)
INTERFACE_BOLTS = [(sx * 23.0, sy * 20.0) for sx in (-1, 1) for sy in (-1, 1)]  # 4 x M3 inserts from below
# Sheath fan below the comb: kept free down to the bay (half width at z, linear between the points)
FUNNEL = ((Z_COMB - COMB_T, 12.5), (Z_COMB - 34.0, 16.0), (Z_COMB - 54.0, 27.0))  # (z, half width)
FUNNEL_MARGIN = 1.0
COVER_SCREW = "M3 x 8 ISO 7380 into M3 x 5.7 inserts"
