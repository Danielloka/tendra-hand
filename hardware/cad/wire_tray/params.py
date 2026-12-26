"""Wire tray at a finger hinge, and the bending rig that tests it (mm). Why: hardware/electronics/hand_wiring/README.md.

Frame: origin on the joint axis, x = toward the back of the finger, y = toward the fingertip, z = out of the finger's side.
z = 0 is the parent bone's cheek. Bending the joint by q turns the child (lid) by +q about z, so the tip moves toward -x.
"""

# --- the tray itself: the same numbers belong on the real finger ---
R_IN, R_OUT = 6.6, 7.2  # wire space, outside
FLOOR, WIRE, GAP, LID = 0.3, 0.9, 0.1, 0.6
Z_FLOOR, Z_WALL = FLOOR, FLOOR + WIRE
Z_LID = Z_WALL + GAP  # underside of the lid; Z_LID + LID = 1.9 on the finger
CHILD = (1.5, 6.22)  # where the wires leave the moving clamp, heading -y
PARENT, PARENT_DEG = (-2.0, -6.08), -120.0  # where they enter the fixed clamp, and their heading there
FREE = 14.5  # mm of wire between the two (13.8 to 15.6 works)
GROOVE = 0.75  # wide: 4 wires of 0.33 as 2 x 2; WIRE deep
RIB, RIB_W = 0.3, 0.55  # on each clamp plate, into the groove: leaves 0.6 for a bundle 0.66 high, so it is really held
EDGE = 1.0  # rounded groove mouths, in the bending plane
Q = (-5.0, 95.0)

# --- the rig only ---
RIG_GAP = 0.2  # instead of GAP: a printed bridge is not accurate to 0.1. The wires are 0.33, so none can slip in
PED = 6.0  # the tray stands on a pedestal, room for the arm's clamp screw under it
PLATE = 4.0
ARM_R, ARM_W = 20.0, 9.0
CLAMP_T = 2.0
SCREW2, PILOT2, TAP_DEPTH = 2.3, 1.7, 7.0  # M2 self-tapping, as in the forearm
L_FIXED, L_ARM, L_CENTRE = 8.0, 6.0, 6.0  # screw lengths; 8 in the arm hits the bridge, 8 in the centre bottoms out
BRG_ID, BRG_OD, BRG_W = 8.0, 12.0, 3.5  # MR128ZZ, the hand's own bearing
BRG_FIT = 0.10
HUB = 7.95
POSTS = ((16.0, 8.0), (-29.0, 10.0))  # centre x, width in x
POST_Y = 12.0
Z_BEAM, BEAM = 5.0, 4.0
# Micro servo (SG90 / MG90S size). MEASURE yours: they differ
SERVO_L, SERVO_W = 23.2, 12.6
SERVO_AXIS = 6.1  # shaft to the near end of the body
SERVO_HOLES = 27.8
TAB_TO_HORN = 11.0  # from the tabs' shaft side to the middle of the horn's arm
HORN_W, HORN_LEN = 6.2, 20.0
M3, M3_HEAD, M3_NUT = 3.4, 6.2, 6.5  # nut: across corners 6.35 + play
