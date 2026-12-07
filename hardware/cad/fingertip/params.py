"""Tendra Hand sensing fingertip (2026-12-05): every number you may want to change lives here.

Frame (the "fingertip frame", see README.md): origin = DIP axis centre, X = DIP axis (finger width),
-Y = palm / pad side, +Y = back (nail) side, +Z = toward the tip. Flexion (+ angle) turns the tip toward -Y.
The reference STEPs are in world coordinates of the Fusion design "Tendra Finger"; REF_SHIFT moves them here.

How the fingertip works (README.md has the full story):
- CORE (printed PETG) = the old distal phalanx, unchanged below z = Z_KEEP except one wire channel and the brass
  conduit, cut down on the pad and the tip for two small sensor boards.
- 5 taxels: 4 on the pad (2 x 2, MLX90393) + 1 on the tip (TMAG5273), each under a magnet in the silicone skin.
- SKIN CAP (silicone, two casts): a 1 mm Dragon Skin 20 shell with magnet bosses, filled with Ecoflex 00-30.
- NAIL (printed): clamps the skin's back flange with 2 screws and gives a hard edge at the tip.

Change a number, then run (2-4 min):
    uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip/fingertip.py
and the checks:
    uv run --no-project --with cadquery --with numpy python hardware/cad/fingertip/check_fingertip.py
"""

from __future__ import annotations

from pathlib import Path

HERE = Path(__file__).resolve().parent

# =====================================================================================================
# 1. Reference parts and the joint (measured 2026-12-05 on ref/*.step)
# =====================================================================================================
REF_DISTAL = HERE / "ref" / "tendra_finger_distal.step"
REF_MIDDLE = HERE / "ref" / "tendra_finger_middle.step"
REF_SHIFT = (8.53, -19.02, -140.98)  # world -> fingertip frame
Z_KEEP = 5.0  # below this the core is the reference part (knuckle hub, stubs, tendon anchors) except the wire path
ORIG_HALF_W = 6.5  # reference distal block half width (x)
ORIG_PAD_Y = -7.5  # reference pad face
ORIG_BACK_Y = 8.5  # reference back face
ORIG_BEVEL = ((8.5, 13.5), (5.2, 21.0))  # reference back bevel (y, z) start -> end
# DIP stubs: the reference distal has two solid stubs (not bores) on the axis that run in the middle phalanx's
# 8.1 mm bores (bearing seats, e.g. MR84 4 x 8 x 3). The middle's outer cheeks (|x| 5.5..6.5) are closed.
STUB_R = 1.98
STUB_X = (2.5, 5.5)  # |x| range of each stub
TONGUE_HALF_W = 2.5  # the distal's tongue between the middle's cheeks
MIDDLE_HALF_W = 6.5
MIDDLE_CHEEK_OUTER_X = 6.5
# Measured joint stops of the reference pair: it hyperextends to 0 deg and flexes to 90 deg (interference
# starts at -0.5 and +91 deg). The sim (tendra_hand_v1.xml) allows -5..95 deg; we sweep that and judge new
# parts inside the mechanical range.
DIP_STOPS_DEG = (0.0, 90.0)
SWEEP_DEG = tuple(range(-5, 96, 5))
TOUCH_VOL = (
    0.01  # mm3: below this an intersection is surface contact (the reference hub touches its hood)
)

# =====================================================================================================
# 2. Printing allowances
# =====================================================================================================
HOLE_ALLOW = 0.15  # added to clearance holes (FDM holes print ~0.1-0.2 small); 0 for resin
POCKET_CLR = 0.15  # board pocket clearance per side
MIN_WALL = 1.2  # min printed wall (3 perimeters with a 0.4 nozzle)

# =====================================================================================================
# 3. Magnets and the skin stack (outside -> in): cover, magnet, soft gap, chip, board
# =====================================================================================================
# Numbers from the magnetics study (research/experiments/2026-12-05-fingertip-sensor/magnetics/RESULTS.md)
MAG_D = 2.0  # N52 disc, axially magnetised, all 5 taxels (3.0 x 1.0 also possible: change these two)
MAG_T = 1.0
MAG_COVER = (
    1.0  # shell material over the magnet's outer face (= SHELL_T: the magnet sits in the shell)
)
SOFT_GAP = 3.5  # magnet inner face -> chip top, soft layer (what compresses). 3.5 keeps the chip out of
# saturation with ~1.8 mm usable travel (magnet must stay >= ~1.7 mm from the chip top)
BOSS_WALL = 0.6  # shell boss wall around each magnet (boss height = MAG_T)
SHELL_T = 1.0  # outer shell (cast 1, Dragon Skin 20)
SHELL_MATERIAL = "Dragon Skin 20"
# Soft layer: Ecoflex 00-30 is too soft for 5 N within ~1.8 mm travel (it hits the stop at ~1.8 N).
# Baseline Dragon Skin 10; Ecoflex 00-50 is the softer option. The bench force-travel test decides.
SOFT_MATERIAL = "Dragon Skin 10"
SOFT_MATERIAL_OPTIONS = ("Dragon Skin 10", "Ecoflex 00-50")
SKIN_MIN = 0.8  # minimum skin thickness anywhere

# Polarity: +1 = north pole facing OUT (toward the skin surface), -1 = south out. Checkerboard on the pad.
# The tip magnet sits on the centre line, equidistant from the two distal pad magnets (one N, one S), so it can
# only be opposite to one of them; +1 makes it opposite to the distal-left one (open question in README).
POLARITY = {
    "pad_prox_l": +1,  # x -3, proximal row
    "pad_prox_r": -1,  # x +3
    "pad_dist_l": -1,
    "pad_dist_r": +1,
    "tip": +1,
}
POLARITY_MARK_D = 0.9  # a dimple beside each N-out pocket (dot = N out)
POLARITY_MARK_H = 0.4

# =====================================================================================================
# 4. Outer shape (the finished fingertip)
# =====================================================================================================
# SHAPE "round" (owner 2026-12-06: "round like a normal finger, grip all round, no flat pad"):
#   cross-section = a gently curved pad (superellipse, exponent N_PAD) blending at the equator into round sides
#   and a round back (N_BACK = 2: ellipse); side view = the pad line runs into ONE arc that passes through the
#   tip taxel's surface point with exactly the tip taxel's tilt (so the tip chip, the board and the fold are
#   unchanged) and ends at the apex; a smaller arc closes the nail side; front view = a half circle.
#   N_PAD 3.5 keeps >= 0.9 mm of silicone over each Ø2 magnet's outer rim (check_fingertip measures it; 3.0
#   left 0.75 < SKIN_MIN) while the sides are round; a full ellipse (2) would leave 0.5 mm there.
# SHAPE "box": the 2026-12-05 shape (side profile extruded across, side edges rounded R_SIDE_EDGE).
SHAPE = "round"
Y_EQUATOR = -2.3  # widest line of the cross-section: at the board (the board edges need the full width)
N_PAD = 3.5
N_BACK = 2.0
Y_BACK_ROUND = 7.5  # back (nail) surface on the centre line; the box shape used 9.5 (16.6 thick instead of 18.5)
R_FRONT = 7.5  # front-view round of the tip (= half width: a full half circle)
GROW_SIDE = 1.0  # outer = reference grown by this on the sides and back
GROW_BACK = 1.0
Y_PAD_OUT = -9.0  # outer pad surface (reference -7.5 grown by 1.5)
HALF_W_OUT = ORIG_HALF_W + GROW_SIDE
Y_BACK_OUT = ORIG_BACK_Y + GROW_BACK
R_SIDE_EDGE = 2.0  # rounding of the long side edges (all four)
R_PAD_TIP = 3.5  # profile rounds (YZ): pad -> tip face
R_TIP_TOP = 3.0  # tip face -> top
R_TOP_BACK = 3.0  # top -> back bevel (4.0 no longer fits next to the tip-top round)
R_BEVEL_BACK = 3.0  # bevel -> back flat
TIP_FACE_MARGIN = 0.8  # flat tip face kept beyond the tip magnet's edge before a round starts
Z_LOW = 2.0  # the outer profile is closed down here (everything below the skin is cut off anyway)

# Skin cap extent: it starts at this height on the pad and sides (one plane, so the mould needs no draft there).
# Derived from the joint: at 90 deg flexion the middle phalanx's cheeks (|x| 2.5..6.5) sweep every palm-side point
# below z = -ORIG_PAD_Y = 7.5; 0.1 margin.
Z_SKIN_START = 7.6
END_WALL_T = 1.0  # shell wall closing the soft layer at the skin's lower edge

# =====================================================================================================
# 5. Pad electronics (pad board "TT-4", 4 x MLX90393)
# =====================================================================================================
PAD_CHIP = (3.0, 3.0, 1.0)  # MLX90393 QFN-16 envelope (x, z, height)
# Board build-up (electronics/PCB_SPEC.md section 4). "flex": FR4 stiffener 0.20 + adhesive 0.05 + 2-layer flex
# 0.11 + solder 0.05 under the chip = chip top 1.41 above the pocket floor, rounded up to 1.45.
# "rigid" fallback: two 0.6 mm FR4 boards + wires = 0.6 + 0.05 solder + chip = 1.65.
BOARD_OPTION = "flex"
CHIP_TOP_ABOVE_FLOOR = {"flex": 1.45, "rigid": 1.65}[BOARD_OPTION]
POCKET_DEPTH = CHIP_TOP_ABOVE_FLOOR + 0.05  # 1.5 for flex: 0.05 air over the chip tops
BOARD_T = CHIP_TOP_ABOVE_FLOOR - PAD_CHIP[2]  # modelled board envelope under the chip (0.45 flex / 0.65 rigid)
PAD_PITCH = 6.0
PAD_GRID_Z = 13.0  # grid centre: chips at z 10 and 16 (PCB_SPEC / magnetics Table 10)
PAD_BOARD_Z0 = 8.0  # proximal edge (>= 7.5 + 0.3 so the board clears the middle at 90 deg)
PAD_BOARD = (
    12.0,
    10.0,
    BOARD_T,
)  # (x, z length, thickness): z 8..18. PCB_SPEC says z 7..19 (12 x 12), but below z 8 the middle phalanx
# sweeps the palm side at full flexion, and every mm past the chips lengthens the tip: 0.5 mm margin at both ends
CAP_0402 = (1.0, 0.5, 0.5)  # 0402 cap envelope (long axis, short axis, h)
# Caps as placed on the KiCad flex (hardware/electronics/fingertip_tt5, tt5_layout.py CAP_VARIANTS / fab CPL):
# ref: (taxel it decouples, dx, du from that chip's centre, long axis "x" or "u"); u = along the board (= z on
# the pad, along the tab on the tip). C6 (1 uF bulk) is absolute (x, z) on the pad.
CAPS = {
    "C1": ("pad_dist_r", -0.22, -2.5, "x"),
    "C2": ("pad_dist_l", -0.23, -2.5, "x"),
    "C3": ("pad_prox_r", 0.23, 2.5, "x"),
    "C4": ("pad_prox_l", 0.22, 2.5, "x"),
    "C5": ("tip", 0.23, 2.5, "x"),
    "C6": (None, -0.20, 15.90, "u"),
}
# Chip addresses / positions (PCB_SPEC section 5): U1..U4 on the pad, U5 = tip (MLX90393-012)
CHIP_ADDR = {"pad_dist_r": 0x0C, "pad_dist_l": 0x0D, "pad_prox_r": 0x0E, "pad_prox_l": 0x0F, "tip": 0x10}
BOARD_SCREW = dict(  # one non-magnetic screw (brass or nylon M1.6 x 4, ISO 1580 low pan head) at the grid centre
    d=1.6, head_d=3.0, head_h=1.0, length=3.0, board_hole=1.8, pilot=1.3
)

# =====================================================================================================
# 6. Tip electronics (1 x MLX90393-012 on a tip tab folded off the pad section)
# =====================================================================================================
TIP_TILT_DEG = 30.0  # tip taxel normal, tilted from +Z toward -Y (the palm)
TIP_CHIP = PAD_CHIP  # MLX90393 -012 (address 0x10), same QFN 3 x 3 x 1. TMAG5273 fallback: (2.9, 2.8, 1.1)
TIP_BOARD = (6.0, 6.0, BOARD_T)  # tip tab 6 x 6 (x, along the board, thickness) on a flat 30 deg facet
TIP_CHIP_FROM_EDGE = 2.1  # chip centre from the tab's fold-side edge: at 1.8 the U5 pads sat exactly on the tip
# stiffener's edge (KiCad board). Centring it (3.0) would push the tip surface further out.
TIP_CUT_CLR = 0.15  # core clearance past the tip board's far edge
STEP_BLUNT = 1.2  # the core's step wall past the tip board stops this far below the nail edge

# Flex neck between the pad board and the tip board: it wraps the core's rounded pad/tip corner.
FLEX_BEND_R = 2.0  # inner bend radius of the flex = radius of the raised neck band (PCB_SPEC: >= 2.0)
FLEX_T = 0.11  # JLCPCB 2-layer flex, finished thickness INCLUDING coverlay
FLEX_W = 4.0
FLEX_STRAIGHT = 0.4  # flat flex between a stiffened section and the bend
# Neck: a flat RAISED band on the core under the neck, at stiffener height, from the pad stiffener's edge round
# the corner to the tip stiffener's edge, so the flex runs flush off both stiffeners into the bend (a groove
# made it kink ~23 deg at each stiffener edge). The core's floor corner is concentric: R_CORNER = FLEX_BEND_R
# - NECK_BAND_H.
STIFFENER_T = 0.20  # FR4 stiffener under the chip areas
STIFF_ADH_T = 0.05  # stiffener adhesive
NECK_BAND = (4.4, STIFFENER_T + STIFF_ADH_T)  # (width, height above the pocket / tip floor)
# Alias for hardware/electronics/fingertip_tt5/tt5_geometry.py: a NEGATIVE groove depth = the raised band
NECK_GROOVE = (NECK_BAND[0], -NECK_BAND[1])

# =====================================================================================================
# 7. Wires across the DIP: through a brass tube that replaces one pin stub (on the joint axis)
# =====================================================================================================
WIRE_N = 4  # 3V3, GND, SDA, SCL (INT not wired; chips are polled)
WIRE_OD = 0.5  # 36 AWG silicone insulated
WIRE_CH_D = 1.5  # channel from the service pocket to the axis (4 x 0.5 bundle ~1.21; + HOLE_ALLOW)
# Flex tail: from the pad section's proximal edge straight down (in the floor plane) into the core, to 4 solder
# pads in a service pocket. The core at z 5..7.6 on the palm side is only the 5 mm tongue (x -2.5..+2.5), so the
# PCB_SPEC tail (3 wide, 4 pads in a row) would leave 0.5-0.9 mm walls: here the tail is 2 wide with the 4 pads in
# a 2 x 2 grid (0.5 x 1.0 pads, 0.75 pitch across, 1.2 along), at z 5.4..7.6.
TAIL_W = 2.0
TAIL_T = 0.36  # stiffener 0.2 + adhesive 0.05 + flex 0.11 under the pads
TAIL_PADS_Z = (5.4, 7.6)
TAIL_SLOT = (TAIL_W + 0.2, 0.4)  # (x width, y depth) slot in the core for the tail
SERVICE_POCKET = dict(  # room for the 4 solder joints and the wires' turn, in front (palm side) of the tail
    half_x=1.25, y_front=1.4, z0=5.0
)
WIRE_CH_X_FLOOR = 0.0  # channel x at the floor (centre of the tongue: thickest walls in the neck) ...
TUBE_SIDE = +1  # +x: the 4 fingers' DIP linkage plates and bar sit on -x. Owner 2026-12-06: fingers = linkage,
# thumb = tendon (thumb version later: TUBE_SIDE = -1, FILL_TENDON_SLOT = False)
WIRE_CH_X_AXIS = 1.3 * TUBE_SIDE  # ... and where it meets the axis (inside the turn cavity)
# The reference distal has a flexor-tendon slot in the +x half of the tongue (x 0.3..2.4) that passes ~0.3 mm from
# the DIP axis. V1's DIP is driven by the rigid linkage, so that slot is unused: fill it within this radius of the
# axis so the tube and the wire channel get solid walls. For a tendon-driven DIP (V0) set TUBE_SIDE = -1 and
# FILL_TENDON_SLOT = False.
FILL_TENDON_SLOT = TUBE_SIDE > 0
TENDON_FILL_R = 4.5  # stays clear of the tendon anchor holes (r 4.7 and up)
WIRE_CH_ENTRY_DZ = 0.0  # unused since the tail + service pocket (the channel starts at the pocket floor)
TUBE_OD = 4.0  # brass tube 4.0 / 3.1, runs in the -x bearing like the old stub did
TUBE_ID = 3.1
TUBE_INNER_X = 1.3  # |x| of the tube end inside the tongue (1.2 mm press + CA glue)
TUBE_OUTER_X = (
    6.8  # |x| of the outer end: 0.3 past the middle's cheek (needs a 4.1 hole in that cheek)
)
TUBE_BORE_FIT = 0.0  # tube bore in the core = TUBE_OD + this (0: FDM prints ~0.1 small = press fit; add CA glue)
TURN_CAVITY = (3.1, 0.7)  # (diameter, |x| inner end): wires turn from the channel into the tube

# =====================================================================================================
# 8. Nail plate and skin flange
# =====================================================================================================
NAIL_T = 1.2
FLANGE_T = 0.9  # skin flange under the nail (modelled compressed; the mould casts it FLANGE_SQUEEZE thicker)
FLANGE_SQUEEZE = 0.15
# |x| where the side flange bands start (core boss between them carries the nail). Round shape: 2.6, because
# the round back falls away to the sides, so under the nail (y > the nail edge) the flange band only exists
# closer to the middle; the registration pins (base |x| 3.8) sit in it, the nail screw heads (r 1.9) clear it.
FLANGE_SIDE_IN = 2.6 if SHAPE == "round" else 4.5
FLANGE_W_TIP = 2.0  # flange band behind the nail's distal edge
# Round shape: the flange follows the curved back 1.2-2.1 mm deep, the shell beside the nail is 0-1 mm, so they
# would not touch. The shell is NAIL_T + FLANGE_T thick over this band just below the nail edge, joining the
# flange to the shell (one cast) and stiffening the edge the nail clamps.
FLANGE_LIP = 1.0 if SHAPE == "round" else 0.0
# Nail screws: 2 x M2 countersunk self-tapping (ISO 7050 ST2.2 or M2 machine screw cut into a pilot), A2 stainless
# or brass. Points (z on the back surface, x); direction = into the core along the local surface normal.
NAIL_SCREW = dict(d=2.0, clear=2.2, head_d=3.8, csk_deg=90.0, pilot=1.6, length=5.0)
NAIL_SCREW_Z = (10.0, 16.5)  # the 2nd stays below the flange band behind the nail's distal edge (z ~19..23.5)
# Flange registration: 2 printed pins on the core through holes in the flange into blind holes in the nail
REG_PIN_D = 1.6
REG_PIN_X = 5.5
REG_PIN_Z = 11.0
REG_PIN_INTO_NAIL = 0.8

# =====================================================================================================
# 9. Moulds
# =====================================================================================================
MOULD_WALL = 5.0  # block wall around the cavity
# The outer mould parts at y = the nail's distal edge (geom.NAIL_EDGE_Y): the seam hides under the nail edge,
# runs along the sides, and never crosses the pad or the tip taxel.
MOULD_PIN_D = 3.0  # alignment pins (on the pad half) and holes (+HOLE_ALLOW, on the back half)
MOULD_PIN_H = 3.0
MOULD_BOLT_D = 3.4  # 4 x M3 clamp bolts through both halves
HANDLE_LEN = 10.0  # insert / dummy-core handle below the block
POUR_D = 3.0  # cast 1 fill port (syringe) and cast 2 pour channel
VENT_D = 1.2
DUMMY_POUR_D = 2.5
DUMMY_POUR_X = -1.8  # pour exit beside the tip chip and clear of cap C5 (at x 0 it cut the cap loose)
