"""Tendra Hand wrist (2026-12-03): every number you may want to change lives here.

Frame
-----
All geometry in this folder is built in the **wrist frame**: the V1 world frame (mm) shifted so that the origin
is the wrist centre W (where the two cardan axes cross). Axes are the V1 world axes:
    +Z toward the fingers, -Y = palm side (flexion bends the fingers toward -Y), +X = thumb side.
`wrist.py` adds W when it writes the STEP/STL files, so the outputs sit in the V1 world frame like the palm.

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
R_MIN_PTFE = PALM.R_MIN_PTFE  # 15 mm
HEEL = PALM.HEEL  # what the palm leaves free around the wrist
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

# -----------------------------------------------------------------------------------------------------
# 2. Print and fit rules
# -----------------------------------------------------------------------------------------------------
CLEAR_SLIDE = 0.25  # radial/side clearance of a sliding fit
CLEAR_MOVE = 1.0  # minimum gap between parts that move against each other
PRESS = -0.1  # press fit (bore = nominal - 0.1)
INSERT_M3 = (4.0, 5.7)  # heat-set insert hole M3 x 5.7 (bore, depth); e.g. Ruthex RX-M3x5.7
INSERT_M2_5 = (3.6, 4.0)
M3_CLEAR, M3_HEAD = 3.4, 6.0  # ISO 4762 M3 clearance hole, head counterbore
M2_5_CLEAR = 2.9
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
SERVO_TORQUE_LIMIT = (
    0.5  # fraction of stall set in the servo (firmware): protects gears, bearings, crank, rods
)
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

# Gear train (one per side): two spur stages, total GEAR_RATIO = 64/12 * 48/15 = 17.07.
#   stage 1 (m 0.5): horn pinion 12 T (custom, bolted to the HLS horn) -> 64 T on the idler shaft
#   stage 2 (m 0.8): 15 T on the idler shaft -> 48 T on the crank
# The idler turns 3.2 x the crank, i.e. < 360 deg over the whole crank range (~104 deg -> ~332 deg): a magnet on
# the idler shaft end + an AS5600 / MT6701 board give the crank angle ABSOLUTELY at power-up (section 6b).
# Lewis bending check in kinematics.lewis_stress (no load sharing, no dynamic factor: conservative for slow gears).
G1_MODULE, G1_PINION_T, G1_GEAR_T = 0.5, 12, 64
G1_FACE = 5.0  # 64 T gear face; the pinion is 6 wide (0.5 overhang per side)
G1_PINION_FACE = 6.0
G2_MODULE, G2_PINION_T, G2_GEAR_T = 0.8, 15, 48
G2_FACE = 6.0
GEAR_RATIO = (G1_GEAR_T / G1_PINION_T) * (G2_GEAR_T / G2_PINION_T)  # 17.07
GEAR_EFF = 0.97**2  # two greased spur meshes (~97 % each)
G1_CENTRE = G1_MODULE * (G1_PINION_T + G1_GEAR_T) / 2  # 19.0
G2_CENTRE = G2_MODULE * (G2_PINION_T + G2_GEAR_T) / 2  # 25.2
IDLER_PER_CRANK = G2_GEAR_T / G2_PINION_T  # 3.2: idler (sensor) turns per crank turn
# Catalogue / custom parts (one set per side):
#   horn pinion: CUSTOM steel C45 (or brass CuZn39Pb3 with the 50 % torque limit), m0.5 12 T with profile shift
#     +0.3 (12 T would be undercut), face 6, on a dia 17 x 3 flange: 4 x dia 2.2 countersunk on PCD 12 (M2 x 5
#     DIN 7991 into 4 of the horn's 8 M2 threads), underside recess dia 7.1 x 2.6 centres it on the horn hub. No
#     catalogue gear fits the HLS micro spline (25 T / 4.95) or the horn's PCD 12, so it is a turned + hobbed
#     (or wire-EDM) part; the -0.3 profile shift goes on the 64 T so the centre distance stays 19.0.
#   64 T m0.5, face 5, S45C, bore 5 + set screw (e.g. MISUMI GEAKB0.5-64-5-B-5 (verify)) on the idler shaft
#   15 T m0.8, face 6, S45C, bore 5 + set screw (e.g. MISUMI GEAKB0.8-15-6-B-5 (verify)) on the idler shaft
#   48 T m0.8, face 6, S45C, bore 16 H7 + 3 x M3 on PCD 22 (e.g. MISUMI GEAKB0.8-48-6 configured (verify))
#   idler shaft: dia 5 h6 x 30, two flats for the set screws (e.g. MISUMI PSFJ5-30 + flats (verify)) +
#     Loctite 638 on both gear bores (a set screw alone is marginal at stall)
GEAR_FACE = G2_FACE  # crank gear face (x 16.3..22.3, unchanged)
GEAR_BOLT_PCD = 22.0
GEAR_BORE = 16.0  # sits on the printed crank hub

# Ball bearings (ISO 15 / standard deep-groove, ZZ shielded): d x D x B, static load C0 (SKF/NSK tables)
BRG_624 = (4.0, 13.0, 5.0)  # C0 ~ 0.48 kN  (cardan pivots)
BRG_625 = (5.0, 16.0, 5.0)  # C0 ~ 0.67 kN  (not used)
BRG_MR105 = (5.0, 10.0, 4.0)  # C0 ~ 0.20 kN  (crank hubs, 2 per crank)
BRG_684 = (4.0, 9.0, 4.0)  # C0 ~ 0.29 kN  (gimbal swivels: 2 per swivel)
BRG_685 = (5.0, 11.0, 5.0)  # C0 ~ 0.28 kN (verify)  (idler shaft: drive plate + side wall)
C0_624, C0_625, C0_684 = 480.0, 670.0, 290.0  # N

# Rod ends: Aurora AM-M3T (Timken), male M3x0.5, PTFE lined, steel: bore 3.000, ball 7.93 x 6.00 wide,
# head D 12.50 x 4.75, base-to-centre 27.0, thread 15.0, ultimate radial static 4344 N, misalignment
# 13 deg clevis / 25 deg shoulder-bolt mounted (cad.timken.com, AM-M3T). 4 needed.
ROD_END = {"bore": 3.0, "ball_d": 7.93, "ball_w": 6.0, "head_d": 12.5, "head_w": 4.75, "A": 27.0, "thread_l": 15.0,
           "neck_d": 6.0, "ult_N": 4344.0, "mis_clevis": 13.0, "mis_shoulder": 25.0}  # fmt: skip
# Rod body: M3 female-female steel hex standoff, 5.5 mm across flats (any standoff length 30..60 in 5 mm steps)
# + 2 x M3 jam nuts (ISO 4035). The rod ends screw in >= 6 mm; the length is set with the jam nuts.
ROD_AF = 5.5
JAM_NUT = (5.5, 1.8)  # across flats, thickness (ISO 4035 M3)
ROD_END_MIN_ENGAGE = 6.0

# Pins (ISO 8734 hardened dowels, m6)
PIN_CARDAN = (4.0, 20.0)  # d x l, 4 pcs (2 flex, 2 dev)
PIN_CRANK = (5.0, 28.0)  # crank axles, 2 pcs (ISO 8734 5 x 28)
PIN_SWIVEL = (4.0, 16.0)  # gimbal swivel stub, 2 pcs
PIN_ROD_END = (3.0, 16.0)  # through the palm rod end, 2 pcs
SCREW_CRANK_PIN = (
    "M3 x 16 ISO 4762 + 2 washers + M3 nyloc"  # crank-end rod end, shoulder-bolt style
)

# -----------------------------------------------------------------------------------------------------
# 4. Cardan (hollow, crossing axes at W). The bearings sit in the ring walls themselves.
# -----------------------------------------------------------------------------------------------------
PIN_D = PIN_CARDAN[0]
RING_H = 8.0  # ring height along Z (ring frame), z -4..4
RING_IN = (
    11.0,
    19.0,
)  # inner half sizes x, y. y: the palm heel stays inside r 18 of the flex axis (palm HEEL)
RING_IN_R = 2.0
X_BEARING = (11.0, 16.0)  # ring side wall = 624 seat for the flex pin (x0..x1)
Y_BEARING = (19.0, 24.0)  # ring end wall = 624 seat for the dev pin
BOSS_R = 8.5  # bearing bosses around the pins (13 OD + 2 x 2)
LUG_GAP = 0.5  # axial gap ring <-> lug (a 4 x 8 x 0.5 shim washer fills it)
LUG_T = 5.0
PALM_LUG_X = (
    X_BEARING[1] + LUG_GAP,
    X_BEARING[1] + LUG_GAP + LUG_T,
)  # palm flex lugs (pins pressed in)
FORE_LUG_Y = (
    Y_BEARING[1] + LUG_GAP,
    Y_BEARING[1] + LUG_GAP + 8.0,
)  # forearm dev lug columns, 8 thick (they stand 36 tall)
FORE_LUG_HALF_X = 8.0
LUG_R = 6.0  # rounded lug end around the pin
CARDAN_PIN_L = 10.0  # 4 x 10 dowel: 5 in the lug (press) + 0.5 gap + 4.5 in the bearing

# Hard stops: a 2 mm steel dowel pressed into the ring's outer face runs in an arc slot in the lug's inner
# face; the slot ends are the stops (metal pin on a 2 mm deep printed shoulder, both sides share the load).
STOP_PIN_D = 2.0  # ISO 8734 2 x 6 dowel: 3.5 in the ring, 0.5 gap, 2 in the slot
STOP_PIN_R = 8.5  # pin radius from the joint axis (outside the 624 seat, inside the 10.5 boss)
STOP_SLOT_DEPTH = 2.0
STOP_PIN_PROUD = LUG_GAP + STOP_SLOT_DEPTH - 0.3

# -----------------------------------------------------------------------------------------------------
# 5. Palm flange (palm side, bolts to the palm base) and sheath clamp
# -----------------------------------------------------------------------------------------------------
FLANGE_Z = (10.0, PALM_BASE_DZ)  # plate z0..z1 (z1 = palm base face)
FLANGE_HALF = (21.0, 13.0)  # plate half x, y before the ring keep-out cut
FLANGE_CORNER_R = 3.0
KEEPOUT_MARGIN = 1.0  # parts are cut by the swept volume of their neighbour + this
SWEEP_STEP = 4.0  # deg between copies of a swept keep-out
CLAMP_Z = (5.0, CLAMP_TOP_DZ)  # sheath clamp (palm frame): tubes leave it downward at z = 5
CLAMP_SQUEEZE = 0.1  # each tube is pinched by this much
CLAMP_GROOVE_W = 2.05
CLAMP_BACK = 0.7  # plate material behind a groove (plate = 2.6 thick: 1.9 groove + 0.7)
CLAMP_END_T = (2.7, 2.0)  # extra first plate back (-y) / lid (+y)
CLAMP_HALF_X = 11.6  # stack half width; 2 x M2.5 screws along Y at x = +-CLAMP_SCREW_X
CLAMP_SCREW_X = 9.6
CLAMP_LIP = (
    12.0,
    13.0,
    1.5,
)  # z0, z1, overhang: the stack's top lip sits on a ledge in the flange pocket
GUIDE_SOCKET = 3.0  # the 6 thumb steel guides end 3 mm deep in the clamp top (1.4 mm step bore)
GUIDE_BORE = 1.4

# -----------------------------------------------------------------------------------------------------
# 6. Drive (2-RSS: 2 x HLS3606M, two-stage spur train 17.07:1, crank, rod, gimbal on the palm).
#    The crank/rod/gimbal geometry (DRIVE) is unchanged from 2026-12-03 (`kinematics.py --optimise`); the servo
#    and gear-train layout (2026-12-07) comes from a grid search over the idler and servo positions
#    (README "Drive choice"). Right side shown; the left side is the mirror in x EXCEPT its own servo/idler
#    position (IDLER_PSI, SERVO_THETA, SERVO_ALPHA have one value per side: the two servos must not collide).
# -----------------------------------------------------------------------------------------------------
# x stack (right side, |x| for the left):
#   drive plate 11.0..15.2 (crank dowel pressed, idler 685ZZ, servo slot + tab pads 15.2..16.2)
#   crank gear 48 T + idler pinion 15 T 16.3..22.3 | crank arm 22.6..28.0 | rod end 29.5..34.25
#   servo case -4.3..23.2 (shaft along +X), horn disc 24.5..26.5, horn-pinion flange 26.5..29.5, teeth 29.5..35.5
#   idler gear 64 T 30.0..35.0 | side wall 37.4..39.8 (crank dowel, idler MR105ZZ)
# The 64 T and the servo horn sit in front of the crank (y < 0), where the crank arm and rod ends never go.
SERVO_TOP_X = (
    23.2  # servo case top face (output side), right servo; the case runs to x = 23.2 - 27.5 = -4.3
)
GEAR_X = (16.3, 22.3)  # 48 T crank gear face (and the 15 T idler pinion)
CRANK_ARM_X = (
    22.6,
    28.0,
)  # arm plate (its hub is the gear shoulder), M3 x 4 heat-set insert at the crank pin
G1_X = (30.0, 35.0)  # 64 T idler gear (stage 1); the horn pinion's teeth run 29.5..35.5
DRIVE_PLATE_X = (
    11.0,
    15.2,
)  # crank dowel, idler bearing, servo slot; tab pads up to the tab underside
IDLER_BOSS_X = (11.0, 16.1)  # 685ZZ seat 11.1..16.1 (the boss stays 0.2 short of the idler pinion)
IDLER_SHAFT_X = (
    9.8,
    39.8,
)  # dia 5 x 30 (sticks out 1.2 inboard for the sensor magnet, flush outside)
IDLER_OUT_BRG_X = (
    35.8,
    39.8,
)  # MR105ZZ in the side-wall boss (boss face 36.0, the race stands 0.2 proud)
WASHER_T = 0.5
CRANK_SPACER_T = (
    1.5  # M3 spacer (3.2 x 6 x 1.5) between arm and rod end: the housing tilts up to ~10 deg
)
CRANK_ROD_X = (
    CRANK_ARM_X[1] + CRANK_SPACER_T + 4.75 / 2
)  # rod-end centre: outboard of the arm, clear of the gear
# (rod end 29.5..34.25, washer 0.5, M3 x 12 ISO 7380 button head 34.75..36.4 into the arm insert)
CRANK_SCREW_HEAD_X = (CRANK_ROD_X + 4.75 / 2 + WASHER_T, CRANK_ROD_X + 4.75 / 2 + WASHER_T + 1.65)
CRANK_HUB_R = 13.0  # arm hub = gear shoulder (3 x M3 x 8 thread-forming on PCD 22)
CRANK_SPIGOT = (GEAR_X[0] + 0.3, CRANK_ARM_X[0])  # spigot in the gear's 16 mm bore
BRG_CRANK = (5.0, 10.0, 4.0)  # MR105ZZ: one in the spigot, one in the arm hub (7 mm apart)
CRANK_ARM_W = 12.0
BULKHEAD_X = DRIVE_PLATE_X  # fixed 5 mm crank axle: pressed into the drive plate and the side wall
CRANK_PIN_X = (11.5, 39.5)  # ISO 8734 5 x 28: drive plate 11.5..15.2, side wall 37.4..39.8

# Servo and idler positions in the (y, z) plane, per side (right, left). Angles in deg from +Y toward +Z.
#   idler axle   I = A + G2_CENTRE * (cos psi, sin psi)          (A = crank axle)
#   servo shaft  S = I + G1_CENTRE * (cos theta, sin theta)
#   servo case: its long end (+X of the HLS servo frame) points along alpha (90 = up, 270 = down)
IDLER_PSI = (165.0, 207.0)
SERVO_THETA = (256.0, 104.0)
SERVO_ALPHA = (270.0, 90.0)
# Each servo slides in from the front (front cover off) through a slot in its drive plate that is open toward
# -Y, its tabs land on two pads and 4 x M2 x 6 ISO 7380 screw into M2 heat-set inserts (short arm of a 1.5 key).
SERVO_SLOT_CLEAR = 0.3
TAB_SCREW = "M2 x 6 ISO 7380 into M2 x 3 heat-set inserts (Ruthex RX-M2x3, hole 3.2)"
INSERT_M2 = (3.2, 3.0)

# 6b. Absolute crank angle at power-up (the HLS multi-turn count is lost at power-off). The idler turns
# IDLER_PER_CRANK = 3.2 x the crank, so over the whole crank range (~104 deg) it turns ~332 deg < 360: a diametric
# magnet on the idler shaft's inboard end + a magnetic angle sensor on the drive plate read the crank angle
# absolutely. At boot the firmware reads both sensors, computes each crank angle, and sets the servo's multi-turn
# position to match (no motion needed). Sensor: MT6701 (QFN, 14 bit, I2C/SSI) or AS5600 (SOIC-8, 12 bit, I2C
# address fixed 0x36: use two I2C buses, or AS5600L) on a small board (9 x 14 x 1.0) held by 2 printed posts.
MAGNET = (
    6.0,
    2.0,
)  # dia x thickness, diametric N35 (AS5600 kit magnet is 6 x 2.5 (verify)); glued on the shaft end
SENSOR_GAP = 1.0  # magnet face -> chip face (AS5600 / MT6701: 0.5..3)
SENSOR_CHIP_T = (
    0.9  # MT6701 QFN-16 3 x 3 x 0.9 (AS5600 SOIC-8: 1.45 -> the board sits 0.55 further in)
)
SENSOR_PCB_T = 1.0
SENSOR_PCB_YZ = (
    -1.6,
    7.4,
    -7.0,
    7.0,
)  # board outline around the chip (dy0, dy1, dz0, dz1), both sides

DRIVE = {  # kinematics.optimise(seed 2, pop 200, gens 25), 2026-12-03
    "B": (
        29.88,
        12.58,
        3.78,
    ),  # rod-end centre on the palm (palm frame), right side (left = mirror x)
    "xA": CRANK_ROD_X,  # crank-end rod-end centre plane
    "yA": (2.96, -1.60),  # crank axle y (right, left)
    "zA": (-69.98, -67.35),  # (right, left)
    "r": 29.05,  # crank radius (axle -> crank-end rod-end centre)
    "phi0": 9.57,  # crank angle at the mid pose (deg, from +Y toward +Z)
}
Q_MID = (0.0, -5.0)  # (flex, dev) where the rod length is defined (middle of the ranges)

# Torque targets (cloud-claude/2026-11-04-v1-wrist/02 section 3): 1 kg power grasp or 0.5 kg at the tips
# plus the tube spring = 1.3 N m continuous; 2.5 N m peak. Deviation carries less; we ask >= 1.0 continuous /
# 2.0 peak so it is not oversized like V2 (4-5 x).
TARGET_FLEX_CONT, TARGET_FLEX_PEAK = 1.3, 2.5
TARGET_DEV_CONT, TARGET_DEV_PEAK = 1.0, 2.0
MIN_TRANSMISSION_DEG = 30.0

# Gimbal (palm side, one per rod): a printed fork ("swivel") turns about the palm's X axis through B on a 4 mm
# stub pin (pressed into the fork, running in one 684ZZ in the flange ear, outboard); the palm rod end sits
# between the fork cheeks, its ball clamped by an M3 screw along the fork pin axis k = X_palm x rod.
SWIVEL_CHEEK_T = 2.5
SWIVEL_CHEEK_GAP = 0.5  # washer between the rod-end ball and the cheek
SWIVEL_X = (-4.5, 10.5)  # cheek extent along palm X (local), bridge from 7 to 10.5 (holds the stub)
SWIVEL_W = (-4.5, 4.5)  # cheek extent along w = X x k (the rod leaves toward +w)
SWIVEL_EAR_X = (11.0, 15.0)  # flange ear (684ZZ seat) along X from B
SWIVEL_EAR_R = 7.0
SWIVEL_ENVELOPE_R = 7.5  # swivel + rod-end head, radius around B (for clearance checks)
RING_CORNER_X = 14.3  # ring outer x where |y| > RING_CORNER_Y (clears the palm heel at flex +-52)
RING_CORNER_Y = 11.5

# -----------------------------------------------------------------------------------------------------
# 7. Sheath bundle across the wrist
# -----------------------------------------------------------------------------------------------------
Z_COMB = (
    -76.0
)  # forearm comb top face (forearm frame): free span from the palm clamp (z 5) down to here
COMB_T = 4.0
COMB_HOLE = 2.3  # sliding fit for the 2.0 tubes (length changes go down into the lower forearm)
TUBE_SLACK = 7.0  # cut each sheath at its q = 0 path + this (V2 rule)
TUBE_EI = 368.0  # N mm^2, PTFE 1 x 2 (V1 wrist study 02 (d))

# -----------------------------------------------------------------------------------------------------
# 8. Forearm top (frame with the dev lug columns, drive plates, comb and interface plate; front cover)
#    The free sheath bundle sweeps +-19 in y and -12..+14 in x down to z -32 (kinematics.bundle_summary), and the
#    palm gimbals reach down to z -25: so nothing of the forearm stands above TOP_DECK_Z except the two dev lug
#    columns (|x| <= 8, |y| >= 24.5). Both servo trains sit in front of the crank axles (y < -4) below the deck.
#    Below the comb the 32 sheaths fan out (FUNNEL) and leave through INTERFACE_OPEN into the hand-servo bay.
#    The hand-servo bay (../forearm/) reads FRAME_Z_BOTTOM, INTERFACE_T, INTERFACE_OPEN, INTERFACE_BOLTS, SHELL_Y,
#    SHELL_HALF_X: keep them plain numbers (they must exist in the nested copy, see section 3).
# -----------------------------------------------------------------------------------------------------
TOP_DECK_Z = (-36.0, -32.0)  # top deck of the frame: bundle opening, rod slots, lug columns
TOP_OPEN = (15.5, 20.5, 4.0)  # bundle opening in the top deck (half x, half y, r)
SHELL_HALF_X = (
    CRANK_SCREW_HEAD_X[1] + 1.0 + 2.4
)  # outer half width (crank screw head + 1 gap + 2.4 wall)
SHELL_Y = (
    -41.6,
    43.0,
)  # frame front face (the 64 T gears come to -40.6) / back outer face (crank sweep)
SHELL_T = 2.4
SHELL_TOP_Z = TOP_DECK_Z[1]
UPPER_SERVO_TOP = TOP_DECK_Z[0] - 1.0  # highest allowed servo / tab / gear top
BACK_INNER_Y = SHELL_Y[1] - SHELL_T
FRONT_INNER_Y = SHELL_Y[
    0
]  # the front is the removable cover (outside SHELL_Y[0]); nothing else in front
FRAME_Z_BOTTOM = (
    -110.0
)  # bottom face of the interface plate (lowest part: right servo tab z -103.7, 1.3 gap, plate 5)
INTERFACE_T = 5.0
# Sheath fan below the comb (team lead, 2026-12-07): the 32 sheaths spread from the comb (6 x 6 cells, +-6.5) to
# the hand-servo bay (~72 x 73) with gentle bends (R >= 50), so the space below the comb must stay a free, widening
# funnel: half width (both x and y) at z, linear between these points. Nothing of the drive comes inside it.
FUNNEL = ((Z_COMB - COMB_T, 8.0), (-106.0, 14.0), (-126.0, 27.0))  # (z, half width)
FUNNEL_MARGIN = 1.0  # the frame is cut back this much outside the funnel
INTERFACE_OPEN = (
    18.0,
    18.0,
    3.0,
)  # bundle opening in the interface plate (half x, half y, r) >= funnel at FRAME_Z_BOTTOM (16.6) + 1
INTERFACE_BOLTS = [
    (sx * 28.0, y) for sx in (-1, 1) for y in (-25.0, 36.0)
]  # 4 x M3 inserts from below
COLUMN_HALF = (
    13.5  # below the comb nothing of the drive comes within |y| < this (the sheaths' column)
)
COVER_SCREW = "M3 x 8 ISO 7380 into M3 x 5.7 inserts"
