"""Tendra Hand wrist (2026-12-03): every number you may want to change lives here.

Frame
-----
All geometry in this folder is built in the **wrist frame**: the V1 world frame (mm) shifted so that the origin
is the wrist centre W (where the two cardan axes cross). Axes are the V1 world axes:
    +Z toward the fingers, -Y = palm side (flexion bends the fingers toward -Y), +X = thumb side.
`wrist.py` adds W when it writes the STEP/STL files, so the outputs sit in the V1 world frame like the palm.

Drive (owner, 2026-12-13: slim like 1X)
---------------------------------------
Two lead-screw actuators stand in the sides of the forearm right under the joint (an HLS3606M turning a T8 lead
screw each, servos 17 and 18). Each nut pushes or pulls a rod up to a U-joint on the palm's front corner: both the
same way = flexion, opposite = deviation. Section 6. (2026-12-11..13 the wrist had a 2:1 cable tackle; git tag
wrist-tray-deck-v1.)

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
    HLS_TAB_HOLE_Y = FA.HLS["tab_hole_y"]  # the 2 holes per tab sit +-3.25 across the case width

# Ball bearings (deep groove, ZZ): d x D x B, static load C0 (SKF/NSK tables)
# Owner (2026-12-13): use only bearings the hand already uses: MR84ZZ (4 x 8 x 3, the owner has them) for the
# cardan, MR128ZZ (the spools' tip bearing) at the lead screws' feet. Axles are M4 / M3 screws,
# small pins 2 mm aluminium (the forearm's turning-rod stock); no dowels, no shims.
BRG = (4.0, 8.0, 3.0)  # MR84ZZ d x D x B: the 4 cardan bearings (in the lugs)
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
# 6. Drive: two lead-screw push rods (owner 2026-12-13: "slim like 1X"; replaces the 2:1 cable tackle, which needed
#    a 41.5 mm box of pulleys, idlers and dead ends under the joint). Each wrist servo turns a T8 lead screw that
#    stands upright in a side of the forearm right under the joint; the screw's nut rides in a printed carriage, and a
#    rod goes from a ball link on the carriage's front up to a U-joint on the palm's front corner (palm side, -y).
#    Both nuts up or down together = flexion, opposite = deviation. A lead screw is a gearbox in one part (lead 8 mm
#    per turn: ~60 N of push from the HLS rated torque), so the joint needs no pulleys, gears or cranks.
#    The servos lie in the gap between the front and back sheets of the tube fan (below z ~ -102 the fan has split),
#    each case pointing inward, so the modules fit inside the forearm's section (owner 2026-12-13: "corners under the
#    wrist"). Their old bay level (slots AW / BW) is gone.
# -----------------------------------------------------------------------------------------------------
ROD_P = (31.5, -14.0, 0.0)  # palm frame: centre of the U-joint (pin 1, along palm X) at the right front corner
# (x mirrored for the left rod), on a boss out of the palm lug's outer face. Searched 2026-12-13 with the lug as an
# obstacle: with deviation the palm swings sideways over the ball, so the rod leans inward up to ~44 deg and passes
# under the lug's bearing boss (R 9 round the flex axis) at full extension; x 31.5 keeps the rod head 1.0 mm clear
# of it at every pose up to the hard stops (x 27 hit it by 3.5 mm). y 14 is the flex lever. The price: at the far
# corners of the hard-stop rectangle the flex lever shrinks (continuous 0.36 N m there; everyday range unaffected).
SCREW_XY = (25.5, 0.0)  # lead-screw axis (right module; x mirrored): the horn and the nut flange clear the fan tubes
ROD_B_DY = -18.5  # ball centre y on the carriage front (the ball link's cup clears the module's front wall)
ROD_BALL_Z = (-70.5, -18.5)  # (1.5 up on 2026-12-15: the collar moved 2.5 up with the real horn) ball centre z at the carriage's lowest / highest (module stack, 6b): the rod length is
# chosen so that the balls' travel over the hard-stop rectangle (51.6 mm, both sides) sits in the middle of this
ROD_D = 3.0  # M3 threaded rod (steel); the length between the U-joint and the ball is set by turning it in the head
U_PIN1 = "M3 x 12 socket head screw: thread-formed ~7 mm into the spacer boss and the lug, its plain shank is the axle"
U_PIN2_D = 2.0  # 2 mm aluminium pin (the hand's turning-rod stock) across the rod head and the block, cut to 9
U_PIN2_DZ = 4.5  # pin 2 lies this far below pin 1 in the cross block (the two pins can't cross in one point); the
# rod runs from pin 2 to the ball (kinematics models it exactly)
U_BLOCK = {"x": (29.4, 33.9), "half_w": 2.5, "top": 3.5, "below_pin2": 2.5}  # printed cross block (palm frame x;
# across pin 2 +-half_w; from `top` above pin 1 down to `below_pin2` under pin 2)
U_HEAD = {"cheek_t": 1.6, "gap": 0.2, "half_x": 2.0, "boss_r": 2.75, "boss_l": 9.0}  # rod head: a clevis on pin 2
U_EAR_R = 5.5  # boss round pin 1 on the palm lug's outer face (thread-formed M3, 5 mm deep)
BALL_LINK = {"ball_d": 4.8, "cup_d": 7.5, "cup_l": 12.0, "stud": "M3", "spec": "M3 RC ball link (4.8 mm ball), stud M3 x 5"}
BALL_MAX_DEG = 25.0  # usable cone of the ball link (typical RC part; the rod tilts <= 13 deg here)

SCREW = {"d": 8.0, "lead": 8.0, "core_d": 6.5, "spec": "T8 lead screw, lead 8 mm (4-start, 2 mm pitch), stainless, cut to length"}
NUT = {"body_d": 10.2, "flange_d": 22.0, "flange_t": 3.5, "l": 15.0, "pcd": 16.0, "hole_d": 3.5,
       "spec": "T8 brass flange nut for lead 8 (body 10.2, flange 22 x 3.5, 4 x 3.5 holes on PCD 16)"}  # fmt: skip
SCREW_ETA = 0.55  # lead-screw efficiency: brass on steel, greased, lead 8 (helix 20 deg, mu 0.15-0.2 gives 0.6-0.67),
# minus the thrust bearing and collar: a conservative estimate. Not self-locking: the HLS gearbox holds the pose.
MR128 = (8.0, 12.0, 3.5)  # thrust/radial bearing at the screw's foot: MR128ZZ, already in the hand (spool tip bearings)
SERVO_TORQUE_LIMIT = 0.6  # fraction of stall set in the wrist servos (firmware): ~150 N on a rod, flex ~2.8 N m peak

# 6b. Module stack (wrist frame z, right module; everything mirrors in x). The servo's shaft points up (+z), its case
#     lies along x pointing inward (long end toward the middle) at y = 0, inside the fan's split.
SERVO_TOP_Z = -102.0  # case top (output face): the fan's lowest tube above the case is at ~ -100.4
# on the horn disc top, up to the bearing. Owner measured 2026-12-15: the disc top is 5.8 above the case top (the
# horn's collar is under the disc), not 3.3: coupler, bearing, collar and screw moved 2.5 up.
_DISC_TOP = HORN_DISC_TOP if FA is not None else 5.8
COUPLER_Z = (SERVO_TOP_Z + _DISC_TOP, SERVO_TOP_Z + _DISC_TOP + 8.1)  # 8.1 tall (8.7 until the head pocket went 2.6 -> 2.0)
BEARING_Z = (COUPLER_Z[1] + 0.3, COUPLER_Z[1] + 0.3 + MR128[2])  # MR128ZZ in the module's bearing plate
COLLAR_Z = (BEARING_Z[1] + 0.2, BEARING_Z[1] + 3.2)  # printed collar with an M3 set screw (takes the push)
CARRIAGE = {"h": 12.0, "plate_t": 4.0, "half_x": 11.0, "half_y": 11.8, "body_r": 7.6}
# carriage: a plate under the nut flange (top) + a sleeve round the nut body below it; guided between the module's
# front and back walls (+-0.2), the rod's ball stud screwed into the plate's front face
MODULE_WALL = 2.4
MODULE_TOP_Z = -13.0  # the channel ends here (the carriage's highest top, nut flange included, is ~ -15)

# Torque targets (cloud-claude/2026-11-04-v1-wrist/02 section 3): 1 kg power grasp or 0.5 kg at the tips plus the
# tube spring. Continuous = the HLS rated torque, peak = the firmware torque limit, screw efficiency included.
WORK_RANGE = ((-30.0, 30.0), (-15.0, 10.0))  # (flex, dev) deg
TARGET_FLEX_CONT, TARGET_FLEX_PEAK = 1.0, 2.5
TARGET_DEV_CONT, TARGET_DEV_PEAK = 1.0, 2.0
FULL_RANGE_FLOOR = 0.35  # N m continuous, flex and dev, anywhere up to the hard stops (the flex lever shrinks at the
# far corners, where the rod must clear the lug; ~1.4 N m peak there, still more than the hand needs to move)

# 6c. Angle at power-up: no wrist angle sensors (owner, 2026-12-13). The HLS keeps only its single-turn angle at
# power-off and a screw turns ~5 turns over the range, so the firmware homes the wrist straight (q = 0, as for the
# hand) and sets both servos' multi-turn count there (the HLS multi-turn window is +-7 turns).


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
# 8. Forearm top (one print: the comb plate as its bottom, front and back walls up to two pads that carry the dev
#    lugs; its sides are open for the two actuator modules, which close them). The hand-servo bay (../forearm/) reads
#    FRAME_Z_BOTTOM, INTERFACE_T, INTERFACE_OPEN, INTERFACE_BOLTS, SHELL_Y, SHELL_HALF_X, SHELL_T, MODULE_CUT: keep
#    them plain numbers (they must exist in the nested copy, see section 3).
# -----------------------------------------------------------------------------------------------------
TOP_DECK_Z = (-30.5, -26.5)  # the lug pads (the dev lugs' feet bolt on from below)
SHELL_T = 2.4
SHELL_HALF_X = 39.4  # outer half width = the actuator modules' outer faces (the bay's side covers: 38.95)
SHELL_Y = (-25.4, 24.0)  # front outer face (room for the rods' ball links in front of the modules) / back outer face
FRAME_Z_BOTTOM = Z_COMB - COMB_T  # -68: the comb plate is the frame's bottom
INTERFACE_T = COMB_T
INTERFACE_OPEN = (12.5, 6.5, 2.0)  # the bay transition's top opening under the comb holes (half x, half y, r)
INTERFACE_BOLTS = [(sx * 9.5, sy * 19.5) for sx in (-1, 1) for sy in (-1, 1)]  # 4 x M3 inserts from below
# The actuator module's footprint (right side; x mirrored), which the forearm top and the bay transition leave open:
# (x0, x1, y0, y1, z0, z1) in the wrist frame. The module is 0.3 smaller each way.
MODULE_CUT = (14.0, SHELL_HALF_X + 1.0, -15.0, 15.0, -131.0, -12.0)
# Sheath fan below the comb: kept free down to the bay (half width at z, linear between the points)
FUNNEL = ((Z_COMB - COMB_T, 12.5), (Z_COMB - 34.0, 16.0), (Z_COMB - 54.0, 27.0))  # (z, half width)
FUNNEL_MARGIN = 1.0
