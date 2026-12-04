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
# 3. Bought parts (catalogue data)
# -----------------------------------------------------------------------------------------------------
# Feetech STS3215, 12 V version (ST-3215-C047 / C018). Sources: Feetech product spec ST-3215-C044 (A/0,
# 2025-04-15, drawing "9 外观尺寸": body 45.23 x 24.73, 29 high at the gear end, spline 3.4 proud, rear hub
# 4.1, 25T/OD5.9 spline, M3x6 horn screw, 55 g); 12 V torque from Waveshare ST3215 page and DFRobot SER0062:
# stall 30 kg.cm, rated 10 kg.cm, 0.222 s/60 deg (45 rpm), stall 2.7 A @ 12 V.
STS3215 = {
    "L": 45.23,  # length (along the case)
    "W": 24.73,  # width
    "H": 29.0,  # case height at the gear end (back face -> output face)
    "shaft_from_gear_end": 10.15,  # shaft axis -> gear end of the case (= 45.23/2 - 12.5)
    "motor_top_raise": 2.5,  # the motor half of the top face stands 2.5 proud of the output face (drawing)
    "motor_top_l": 5.7,  # ... from 5.7 mm behind the shaft to the motor end
    "spline_h": 3.4,
    "spline_d": 5.9,
    "hub_back_d": 6.0,  # rear idler hub (drawing: dia 6 x 4.1)
    "hub_back_h": 4.1,
    "back_bump": (
        17.6,
        30.0,
        3.3,
    ),  # cable boss under the back face: from/to (behind the shaft), height
    # 4 self-tapping mounting holes in the BACK face (PA3.0 x 5, drawing): (l behind the shaft, w)
    "back_holes": [(-8.3, -10.3), (-8.3, 10.3), (-32.8, -10.3), (-32.8, 10.3)],  # (verify)
    "back_hole_screw": "PA3.0 x 8 self-tapping (or 2.5 x 8 plastite)",
    "mass_g": 55.0,
}
TAU_STALL = 30.0 * 9.80665 / 100  # 2.94 N m at 12 V
TAU_RATED = 10.0 * 9.80665 / 100  # 0.98 N m: Feetech "rated load", used as the continuous torque
SERVO_SPEED = 60.0 / 0.222  # deg/s at 12 V, no load
SERVO_TRAVEL = 300.0  # deg of servo travel we allow (the STS3215 turns 360 deg, 4096 steps)

# Spur stage (one per side). goBILDA 2305 series brass servo gears: MOD 0.8, 20 deg PA, 25T spline,
# 12/15/20/24/30/40 T (gobilda.com, "2305 Series Brass, MOD 0.8, Servo Gear (25 Tooth Spline, 20 Tooth)",
# 2305-0025-0020). Driven gear: steel MOD 0.8 spur gear, 50 T, face 6, S45C (e.g. MISUMI GEAKB0.8-50-6
# configured with a 16 H7 bore and 3 x M3 tapped holes on PCD 22; any m0.8 50T steel gear re-bored works).
GEAR_MODULE = 0.8
PINION_T = 20
GEAR_T = 50
GEAR_FACE = 6.0  # face width (both gears; goBILDA face width (verify))
GEAR_RATIO = GEAR_T / PINION_T  # 2.5 (2:1 gave only 1.13 N m continuous flexion)
GEAR_CENTRE = GEAR_MODULE * (PINION_T + GEAR_T) / 2  # 28.0 mm
GEAR_BOLT_PCD = 22.0
GEAR_BORE = 16.0  # sits on the printed crank hub

# Ball bearings (ISO 15 / standard deep-groove, ZZ shielded): d x D x B, static load C0 (SKF/NSK tables)
BRG_624 = (4.0, 13.0, 5.0)  # C0 ~ 0.48 kN  (cardan pivots)
BRG_625 = (5.0, 16.0, 5.0)  # C0 ~ 0.67 kN  (not used)
BRG_MR105 = (5.0, 10.0, 4.0)  # C0 ~ 0.20 kN  (crank hubs, 2 per crank)
BRG_684 = (4.0, 9.0, 4.0)  # C0 ~ 0.29 kN  (gimbal swivels: 2 per swivel)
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
RING_IN = (11.0, 19.0)  # inner half sizes x, y. y: the palm heel stays inside r 18 of the flex axis (palm HEEL)
RING_IN_R = 2.0
X_BEARING = (11.0, 16.0)  # ring side wall = 624 seat for the flex pin (x0..x1)
Y_BEARING = (19.0, 24.0)  # ring end wall = 624 seat for the dev pin
BOSS_R = 8.5  # bearing bosses around the pins (13 OD + 2 x 2)
LUG_GAP = 0.5  # axial gap ring <-> lug (a 4 x 8 x 0.5 shim washer fills it)
LUG_T = 5.0
PALM_LUG_X = (X_BEARING[1] + LUG_GAP, X_BEARING[1] + LUG_GAP + LUG_T)  # palm flex lugs (pins pressed in)
FORE_LUG_Y = (Y_BEARING[1] + LUG_GAP, Y_BEARING[1] + LUG_GAP + 8.0)  # forearm dev lug columns, 8 thick (they stand 36 tall)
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
CLAMP_LIP = (12.0, 13.0, 1.5)  # z0, z1, overhang: the stack's top lip sits on a ledge in the flange pocket
GUIDE_SOCKET = 3.0  # the 6 thumb steel guides end 3 mm deep in the clamp top (1.4 mm step bore)
GUIDE_BORE = 1.4

# -----------------------------------------------------------------------------------------------------
# 6. Drive (2-RSS: 2 x STS3215, spur stage 2.5:1, crank, rod, gimbal on the palm). Right side; left = mirror x.
#    Numbers from `kinematics.py --optimise` (2026-12-03); the README explains the choice.
# -----------------------------------------------------------------------------------------------------
# Crank stack along x (right side; left = mirror). The two servos sit at about the same height, shafts along X:
# the right one behind the bundle (y >= SERVO_Y_MIN), the left one in front of it (y <= -SERVO_Y_MIN); each pinion
# sits PINION_BETA below the horizontal from its gear, toward its servo.
SERVO_FACE_X = 15.5  # servo output face (right servo shaft along +X); its back face is at -(29 - 15.5)
SERVO_PLATE_T = 2.4  # servo back-plate (frame) thickness: |x| 13.5..15.9
SERVO_Y_MIN = 10.0
PINION_BETA = 30.0  # deg
PINION_X = (15.8, 21.8)  # pinion on the spline (M3 x 8 horn screw)
GEAR_X = (16.3, 22.3)  # 50 T gear face
CRANK_ARM_X = (22.6, 28.0)  # arm plate (its hub is the gear shoulder), M3 x 4 heat-set insert at the crank pin
WASHER_T = 0.5
CRANK_SPACER_T = 1.5  # M3 spacer (3.2 x 6 x 1.5) between arm and rod end: the housing tilts up to ~10 deg
CRANK_ROD_X = CRANK_ARM_X[1] + CRANK_SPACER_T + 4.75 / 2  # rod-end centre: outboard of the arm, clear of the gear
# (rod end 29.5..34.25, washer 0.5, M3 x 12 ISO 7380 button head 34.75..36.4 into the arm insert)
CRANK_SCREW_HEAD_X = (CRANK_ROD_X + 4.75 / 2 + WASHER_T, CRANK_ROD_X + 4.75 / 2 + WASHER_T + 1.65)
CRANK_HUB_R = 13.0  # arm hub = gear shoulder (3 x M3 x 8 thread-forming on PCD 22)
CRANK_SPIGOT = (GEAR_X[0] + 0.3, CRANK_ARM_X[0])  # spigot in the gear's 16 mm bore
BRG_CRANK = (5.0, 10.0, 4.0)  # MR105ZZ: one in the spigot, one in the arm hub (7 mm apart)
CRANK_ARM_W = 12.0
BULKHEAD_X = (11.5, 15.0)  # fixed 5 mm axle: pressed into the bulkhead and the side wall
CRANK_PIN_X = (11.5, 39.5)  # ISO 8734 5 x 28: bulkhead 11.5..15, side wall 37.4..39.8

DRIVE = {  # kinematics.optimise(seed 2, pop 200, gens 25), 2026-12-03
    "B": (29.88, 12.58, 3.78),  # rod-end centre on the palm (palm frame), right side (left = mirror x)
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
Z_COMB = -76.0  # forearm comb top face (forearm frame): free span from the palm clamp (z 5) down to here
COMB_T = 4.0
COMB_HOLE = 2.3  # sliding fit for the 2.0 tubes (length changes go down into the lower forearm)
TUBE_SLACK = 7.0  # cut each sheath at its q = 0 path + this (V2 rule)
TUBE_EI = 368.0  # N mm^2, PTFE 1 x 2 (V1 wrist study 02 (d))

# -----------------------------------------------------------------------------------------------------
# 8. Forearm top (frame with the dev lug columns, comb and interface plate; front cover)
#    The free sheath bundle sweeps +-19 in y and -12..+14 in x down to z -32 (kinematics.bundle_summary), and the
#    palm gimbals reach down to z -25: so nothing of the forearm stands above TOP_DECK_Z except the two dev lug
#    columns (|x| <= 8, |y| >= 24.5), and the servos stay below the deck, behind / in front of the bundle.
# -----------------------------------------------------------------------------------------------------
TOP_DECK_Z = (-36.0, -32.0)  # top deck of the frame: bundle opening, rod slots, lug columns
TOP_OPEN = (15.5, 20.5, 4.0)  # bundle opening in the top deck (half x, half y, r)
SHELL_HALF_X = CRANK_SCREW_HEAD_X[1] + 1.0 + 2.4  # outer half width (crank screw head + 1 gap + 2.4 wall)
SHELL_Y = (-42.0, 43.0)  # front / back outer faces (front: front servo; back: crank sweep)
SHELL_T = 2.4
SHELL_TOP_Z = TOP_DECK_Z[1]
UPPER_SERVO_TOP = TOP_DECK_Z[0] - 1.0  # highest allowed servo top (both servos)
BACK_INNER_Y = SHELL_Y[1] - SHELL_T
FRONT_INNER_Y = SHELL_Y[0] + SHELL_T
FRAME_Z_BOTTOM = -125.5  # bottom face of the interface plate (lowest servo z -119.06 - 1 - INTERFACE_T 5, rounded)
INTERFACE_T = 5.0
INTERFACE_OPEN = (11.0, 11.0, 3.0)  # the bundle goes on down through this
INTERFACE_BOLTS = [(sx * 28.0, y) for sx in (-1, 1) for y in (-25.0, 36.0)]  # 4 x M3 inserts from below
COVER_SCREW = "M3 x 8 ISO 7380 into M3 x 5.7 inserts"
