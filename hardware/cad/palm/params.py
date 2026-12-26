"""Tendra Hand palm (2026-12-03): every number you may want to change lives here.

Frame: the world frame of the Fusion design "Tendra Hand V1" (mm, all joints at 0), so the palm fits the
V1 fingers and the sim without any transform:
    +Z toward the fingers, -Y = palm side (flexion bends toward -Y), +X = thumb side. Right hand.

How the palm works (see README.md):
- Each of the 32 tendon strands runs in its own PTFE sheath (1 x 2 mm) from the forearm, through the hollow
  wrist, into the palm, and ends in a stepped socket right under its finger (the knuckle plate).
- The 8 thumb strands leave the thumb mount along its axis and reach the wrist bundle through bent steel
  guide tubes (no room for a PTFE bend there, the same finding as the V2 study).
- The palm is a chassis (palm wall, side walls, knuckle bar, wrist base, thenar tower) with a screwed-on
  dorsal cover, so the sheaths can be fitted and replaced.

Change a number, then run `uv run --no-project --with cadquery --with numpy --with shapely python
hardware/cad/palm/palm.py`. It re-routes the sheaths, checks them and writes the STEP/STL files to
`hardware/cad/palm/out/`.
"""

from __future__ import annotations

import math

# =====================================================================================================
# 1. Fingers (fixed by the V1 fingers; from hardware/robot_description/v1_export/hand_v1.json)
# =====================================================================================================
# This palm is built around these points. On the real hand (Fusion "Tendra Hand - full hand") the finger pivots sit
# 2.0 mm lower, centred in the notches, and the palm has a thumb recess that this script does not cut.
# mcp_abd pivot (x, z) of each finger; the pivot axis runs along Y. y of the ears is shared (below).
FINGER_ABD = {
    "index": (-8.5306, 59.9764),
    "middle": (-27.5306, 63.9764),
    "ring": (-46.5306, 60.9764),
    "little": (-65.5306, 52.9764),
}
MIDDLE_MCP_FLEX_Z = (
    82.9764  # middle finger MCP flexion axis height (the "knuckle" the palm length is measured to)
)
FINGERS = ("index", "middle", "ring", "little")

# Knuckle seat (measured on the V1 palm, palm.f3d, 2026-12-03). Relative to each finger's abd pivot.
SEAT_W = 15.0  # post width along X
EAR_Y = (
    (12.5, 15.45),
    (22.55, 25.5),
)  # the two ears (palm side, back side); the finger base sits between
PLATE_TOP_BELOW_ABD = 8.5  # knuckle plate top face (the "square hole" plate)
PLATE_T = 3.0  # knuckle plate thickness
EAR_TOP_ABOVE_ABD = 4.46  # prong tips
NOTCH_R = 4.05  # pin notch radius (the finger base's hub drops into it)
NOTCH_DZ = -2.02  # notch centre relative to the abd pivot height
NOTCH_SLOT_HALF = 3.8  # straight part of the notch, up to NOTCH_FLARE_Z
NOTCH_FLARE_Z = 1.34  # above the abd pivot; from here the notch flares out to the prong tips
PRONG_TIP_X = 6.0  # prong tip at +-6 mm from the post centre
OUTER_CHAMFER_Z = (
    0.0  # outer post edge turns in toward the prong tip from this height (rel. abd pivot)
)

# =====================================================================================================
# 2. Tendon sheaths and sockets
# =====================================================================================================
TUBE_OD = 2.0  # PTFE 1 x 2 mm (PEEK 1 x 2 fits the same bores; see the V2 review on tube creep)
TUBE_ID = 1.0
TUBE_BORE = 2.25  # bore for a single tube (comb ribs)
# Socket under each finger (owner, 2026-12-04): one stepped hole per sheath. A 2.0 bore takes the sheath, a flat
# shoulder stops it, and a 1.1 hole lets only the bare strand through. The sheath end presses on the shoulder
# with the strand tension (up to ~45 N), so the shoulder is a full ring: 2.0 / 1.1 -> 2.2 mm2, ~20 MPa.
SHEATH_BORE = 2.0  # nominal sheath bore (= tube OD)
STRAND_HOLE = 1.1  # nominal strand hole through the stop shoulder
HOLE_ALLOW = 0.1  # added to both when cut: FDM holes print ~0.1 small (set 0 for resin / SLS prints)
SOCKET_DEPTH = 6.0  # sheath length inside its bore (bore opens at the post's bottom face)
SOCKET_STOP_T = 1.5  # the stop shoulder (with the 1.1 holes): the lower half of the knuckle plate
PLATE_OPENING_DEPTH = 1.5  # the slit / slot openings go this deep from the plate top, down to the shoulder
BORE_CHAMFER = 0.5  # 45 deg lead-in at the bore mouth, so a sheath finds its bore
SOCKET_PITCH = (2.8, 2.6)  # bore pitch (x, y) under the finger: walls 0.8 / 0.6 between the bores. Along y it
# stays the clamp pitch (2.6), so each finger's sheaths still run as a ribbon of parallel curves
R_MIN_PTFE = 15.0  # minimum sheath bend radius
TOUCH_OK = -0.5  # tube centre gap - radii >= this is accepted: static sheaths may touch and deflect <= 0.25 mm
R_MAX_PTFE = 80.0  # the router uses the largest radius that fits, up to this

# The six bores of a finger: 2 columns along X x 3 rows along Y, (dx, y) with dx from the finger's abd pivot.
# The two back rows (pip, mcp_flex) sit under the finger base's on-axis slit (x +-3.1, y 18.6..21.4), the front
# row (abd) under its abd slot (y 16.5..17.5). Verify against the finger base when the fingers are rebuilt.
SOCKET_Y0 = (EAR_Y[0][1] + EAR_Y[1][0]) / 2  # middle row, centred between the two ears (19.0; owner 2026-12-04)
_H = 0.5  # half pitch, as a fraction
SOCKETS = {  # (dx, y) in units of SOCKET_PITCH, converted below
    ("mcp_abd", "flex"): (-_H, -1.0),
    ("mcp_abd", "ext"): (_H, -1.0),
    ("pip", "flex"): (-_H, 0.0),
    ("mcp_flex", "flex"): (_H, 0.0),
    ("pip", "ext"): (-_H, 1.0),
    ("mcp_flex", "ext"): (_H, 1.0),
}
FINGER_JOINTS = ("pip", "mcp_flex", "mcp_abd")
PLATE_OPENING_HALF_X = 3.1  # one clean opening over all six strand holes, from ear to ear in y, 1.5 deep
# (PLATE_OPENING_DEPTH). Replaces the old slit + abd slot and the thin wall between them (owner, 2026-12-04).
KNUCKLE_BAR_DROP = 1.5  # the bar joining the posts stays this far below the lower neighbouring plate top

# =====================================================================================================
# 3. Wrist interface (palm side). The wrist itself follows cloud-claude/2026-11-09-v2-hand-cad report 03:
#    hollow cardan, flex +-50 deg, dev -30..+20 deg, 30 mm gap, 2 x STS3215 push rods.
# =====================================================================================================
WRIST_TO_MIDDLE_MCP = 95.0  # owner, 2026-12-03: human proportion (wrist centre -> middle knuckle)
WRIST_X = -27.5306  # under the middle finger (like the human capitate / 3rd metacarpal)
WRIST_Y = 26.25  # middle of the palm thickness
WRIST_Z = MIDDLE_MCP_FLEX_Z - WRIST_TO_MIDDLE_MCP  # -12.0
WRIST_HALF_GAP = 15.0  # palm base face is this far above the wrist centre (30 mm gap)
Z_BASE = WRIST_Z + WRIST_HALF_GAP  # palm base face (sits on the wrist's palm flange)
BASE_T = 4.0  # base plate thickness

FLANGE_BOLTS = [(-23.4, -8.0), (-23.4, 8.0), (23.4, -8.0), (23.4, 8.0)]  # (dx, dy) from the wrist centre:
# 4 x M3 x 8 from inside the palm into the inserts in the flange's two lug tops (cable wrist 2026-12-11: the lug
# tops sit outside the ring, x +-19.4..27.4; y +-8 keeps the thumb-side keys clear of the thumb's steel guides)
# Every screw is driven from the open back (cover off) with a 2.5 mm ball-end hex key. (tilt from +Z, azimuth
# from +Y toward +X) in deg, found by a search that keeps the key clear of the fitted sheaths (see README).
BOLT_ACCESS = {(-23.4, -8.0): (17.0, 0.0), (23.4, -8.0): (17.0, 0.0), (-23.4, 8.0): (0.0, 0.0), (23.4, 8.0): (0.0, 0.0)}
# Order: screw the empty palm on first, then fit the sheaths (some key paths pass where sheaths run later).
BOLT_HEAD_SEAT = (6.5, 3.5)  # free cylinder (d, height) above each screw for the head and the key
BOLT_KEY_D = 3.6  # free channel along the key (2.5 hex + play), cut wherever the chassis is in its way
BOLT_CLEAR_D = (
    3.4  # M3 clearance; the M3 x 8 screws go in from inside into heat-set inserts in the flange
)
BUNDLE_WINDOW = (24.0, 11.0, 2.0)  # (x, y, corner r) opening in the base for the 9 x 4 sheath bundle
CLAMP_TOP_DZ = 9.5  # sheath clamp top, above the wrist centre (13 before 2026-12-11: a lower clamp lets the
# cable wrist's ring sit closer, see ../wrist/wrist_params.py section 4)
CELL_PITCH = 2.6  # tube pitch in the clamp
# Clamp grid (owner, 2026-12-11: a flat bundle for a slimmer wrist; was 6 x 6): 9 cols along X x 4 rows along Y
# (row 0 = palm side), 36 cells, 32 used. A flat bundle sits closer to the flexion axis (the big motion) and lets
# the wrist's front/back pins move in. The four fingers take 2 x 3 blocks side by side on the palm-side rows,
# in their natural order (little at -X), as flat ribbons; the thumb takes the +X column and part of the back
# row (its steel guides come in from +X, two per row at most, like the old layout). Found by
# `routing.py --choose` (fingers) and `routing.py --thumb` (thumb cells, exhaustive).
GRID_NX, GRID_NY = 9, 4
FINGER_BLOCKS = {"L": (0, 0, "v"), "R": (2, 0, "v"), "M": (4, 0, "v"), "I": (6, 0, "v")}  # (col0, row0, shape)
THUMB_ASSIGN = {
    "thumb_cmc_flex_flex": (8, 2),
    "thumb_cmc_flex_ext": (8, 3),
    "thumb_mcp_flex_flex": (8, 1),
    "thumb_mcp_flex_ext": (8, 0),
    "thumb_ip_flex": (4, 3),
    "thumb_ip_ext": (6, 3),
    "thumb_cmc_rot_flex": (3, 3),
    "thumb_cmc_rot_ext": (2, 3),
}
THUMB_CELLS = [(8, r) for r in range(4)] + [(c, 3) for c in range(8)]  # candidates for the --thumb search
SOCKETS = {k: (dx * SOCKET_PITCH[0], SOCKET_Y0 + dy * SOCKET_PITCH[1]) for k, (dx, dy) in SOCKETS.items()}
RIBBON_DROP = {"little": 0.0, "ring": 0.0, "middle": 0.0, "index": 0.0}  # straight drop above the clamp (mm)
BLOCK_MAP = {"little": "L", "ring": "R", "middle": "M", "index": "I"}

# Heel keep-out (cable wrist, 2026-12-11): palm material near the wrist must stay out of the parts it swings past
# at flex +-52 deg: the ring's dev bars and bosses and the forearm's dev lugs.
# Each zone: in |dx| < x_half and dz < z_top, remove what lies between r_in and r_out from the flex axis, except
# a wedge of +-wedge_deg about +Z. Wrist coordinates (from the wrist centre). Numbers from ../wrist/wrist_params.py
# (ring opening y 13.6, ring bars to r 18.7 with their top at z 2.5, forearm lugs y 18.6..23.6 up to z 6, so
# r <= 24.4; 2026-12-13: the back lug's angle sensor was removed, r_out 29.5 -> 25.5).
HEEL_ZONES = [
    {"x_half": 9.5, "r_in": 13.1, "r_out": 25.5, "wedge_deg": 18.0, "z_top": 32.0},  # forearm dev lugs + dev bosses
    {"x_half": 19.9, "r_in": 13.1, "r_out": 19.6, "wedge_deg": 25.0, "z_top": 22.0},  # the ring's dev bars
]

# =====================================================================================================
# 4. Thumb (V2 concept thumb, cloud-claude/2026-11-09-v2-hand-cad/reports/02-thumb.md), placed relative to
#    the finger row: V2 frame -> V1 frame is a pure shift that puts V2's middle MCP on V1's middle MCP.
# =====================================================================================================
V2_TO_V1 = (
    -26.5306,
    21.0236,
    -13.0236,
)  # V1 middle mcp_flex (-26.53, 19.02, 82.98) - V2 (0, -2, 96)
THUMB_P_V2 = (
    39.78747841136044,
    -17.86472034404092,
    50.44443239641588,
)  # CMC centre (rot and flex axes cross)
THUMB_A1 = (0.409790220784811, -0.5649897087012979, 0.7161414692717903)  # cmc_rot axis (unit)
THUMB_A2 = (0.13188663981799037, -0.7401408021651166, -0.659391770655274)  # cmc_flex axis = base frame x
# Thumb base built into the palm (owner, 2026-12-03): the 2 bearings press straight into a bore in the palm's
# thenar block (no separate mount, flange or bolts). Levels are along a1 from the CMC centre P (negative = into
# the palm), the "base frame" is x = a2, z = a1 (as the V2 thumb's frame C).
BEARING = {"name": "6700ZZ", "id": 10.0, "od": 15.0, "w": 4.0}  # 2 back to back (2026-12-04: was 6701, 12 x 18)
BEAR_LEVELS = (-25.4, -17.2)  # lower bearing -25.4..-21.4, upper -21.2..-17.2 (0.2 gap)
BEAR_FIT = -0.05  # bore = od + this (light press; print a test ring first and tune)
BEAR_SHOULDER_R = 6.2  # below the bearings: carries the outer race (land r ~6.6), clear of the inner race (r 5.9)
SLEEVE_END = -26.6  # bottom of the base sleeve (PTFE neck eyelet Ø4 x 1.2 pressed into it)
FAN_R = 4.1  # strand fan cavity below the sleeve (the 6 axial strands converge to the neck here)
BLOCK_TOP = -12.9  # top face of the thenar block (just below the base's cheeks, which start at -12.6)
DRUM_FLANGE_R = 8.0  # rot drum flanges (strand on r 7, groove floor 6.82)
DRUM_CLEAR_R = 8.6  # free radius around the rot drum above the bearings
THENAR_HOUSING = {"r_flat": 10.5, "depth": 19.0, "chamfer": 2.0}  # octagon round the bearings (21 flat-to-flat),
# from BLOCK_TOP down along -a1
THENAR_TAIL = {"back": 16.5, "side": 10.5, "depth": 16.0}  # the tail behind it (along t) with the two idlers;
# octagon + tail are one prism (one outline, chamfered corners) extruded along the rotation axis
POST_FOOT = {"r_in": 9.0, "depth": 8.0}  # each stop post continues below BLOCK_TOP into the housing
# Rotation strands (cmc_rot): they leave the base's drum (r 7) on the BACK side, roll over one idler each
# inside the thenar block and go on as PTFE sheaths to the wrist like the fingers.
ROT_DRUM_R = 7.0  # strand centreline on the base's rot drum
ROT_LEVELS = {"flex": -16.0, "ext": -14.2}  # groove levels (flex on the -lat side: pulling it closes)
ROT_DIR_BETA = 20.0  # deg: departure direction = back direction b turned this far toward lat0 (ulnar)
ROT_IDLER = {"name": "MR63ZZ", "d": 10.5, "r": 3.25, "od": 6.0, "w": 2.5, "pocket_r": 3.75, "pocket_w": 3.1}
# MR63ZZ (3 x 6 x 2.5; strand on the outer race, radius 3 + 0.25), at distance d along the departure direction;
# the pocket walls (0.3 each side) keep the strand on the race. Was U623ZZ (3 x 12 x 4) until 2026-12-04.
ROT_IDLER_AXLE_D = 3.0  # steel dowel, pressed into the block on both sides of the idler
ROT_WRAP_DEG = 95.0  # turn on the idler (from the departure direction down toward the wrist)
ROT_SLOT = 2.0  # width of the free-strand slot from the drum to the idler
# Base stop: a lug on the base hits two posts that stand on the block top (posts as in the V2 thumb).
ROT_RANGE = (-31.0, 110.0)
LUG_REST_DEG = 159.635  # lug centre angle in the base frame at q = 0 (from x = a2 toward y)
LUG_HALF = 7.0  # deg
LUG_R = (10.0, 17.2)
LUG_LEVELS = (-12.4, -10.1)
POST_R = (15.6, 17.4)  # above the block only r >= 15.6: the cheeks sweep r 15.0
POST_MARGIN_DEG = 1.5  # the lug meets a post this far past each range limit
POST_TOP = -10.5
THENAR_FACET_X = -1.0  # on the thumb side of this x (the index post's radial face) the palm ends in one flat
# facet: the plane of the housing top (BLOCK_TOP), closed by a wall of WALL thickness. No slivers round the base.
BASE_SWEEP_R = 21.0  # no palm within this radius above BLOCK_TOP (base + thumb swing; posts excepted)
THUMB_EXITS_V2 = {
    "thumb_cmc_flex_flex": ((23.070697728682987, 3.8199609321940287, 25.452156758623957), None),
    "thumb_cmc_flex_ext": ((26.17978275596188, 2.2598368236201836, 22.44223930809531), None),
    "thumb_mcp_flex_flex": ((22.62780762708475, 1.9317148522633403, 24.215882072507355), None),
    "thumb_mcp_flex_ext": ((24.182350140724203, 1.1516527979764177, 22.710923347243032), None),
    "thumb_ip_flex": ((25.068130343920664, 4.928144957837796, 25.183472719476235), None),
    "thumb_ip_ext": ((26.62267285756012, 4.148082903550872, 23.67851399421191), None),
}  # None = along -a1
GUIDE_OD, GUIDE_ID = 1.27, 0.84  # 18G stainless hypotube (bare strand inside)
R_GUIDE = 5.0  # bend radius of the steel guide tubes
GUIDE_LEAD = 2.0  # straight guide length right after a thumb exit

# =====================================================================================================
# 5. Chassis
# =====================================================================================================
PALM_FACE_Y = 12.5  # palm-side surface (a 2 mm TPU pad goes on later)
BACK_Y = 38.5  # back of the hand (outer face of the dorsal cover)
KNUCKLE_BACK_Y = 25.5  # the back drops to the ear line under the knuckles
BACK_SLOPE_Z = (22.0, 40.0)  # the back slopes from BACK_Y (at z0) to KNUCKLE_BACK_Y (at z1)
WALL = 2.4  # chassis walls (6 perimeters at 0.4 mm)
COVER_T = 2.0  # dorsal cover
ULNAR_X = -74.5  # little-finger side edge (1.5 past the little post)
RADIAL_X = 12.0  # thumb-side edge above the thenar tower


def _knuckle_bar() -> list[tuple[float, float]]:
    """Outline points (x, z) across the gaps between neighbouring knuckle posts, from the index to the little:
    each gap is bridged flat, KNUCKLE_BAR_DROP below the lower of the two plate tops, so the posts read as one
    knuckle row and the finger bases still clear it when they abduct."""
    h = SEAT_W / 2
    tops = {f: FINGER_ABD[f][1] - PLATE_TOP_BELOW_ABD for f in FINGERS}
    pts = []
    for a, b in zip(FINGERS[:-1], FINGERS[1:]):
        z = min(tops[a], tops[b]) - KNUCKLE_BAR_DROP
        pts += [(FINGER_ABD[a][0] - h, z), (FINGER_ABD[b][0] + h, z)]
    return pts


# Palm outline seen from the palm side (x, z), counter-clockwise, without the knuckle posts and the thenar
# tower (they are added on top). Straight lines only, so it is easy to edit.
OUTLINE_XZ = [
    (WRIST_X - 29.0, Z_BASE),  # heel, ulnar corner (base width 58 mm, like a wrist)
    (WRIST_X + 29.0, Z_BASE),  # heel, radial corner
    (RADIAL_X, 30.0),
    (RADIAL_X, 44.0),
    (-1.03, 49.5),  # index post, radial edge
    *_knuckle_bar(),  # the bar that joins the four posts (flat tops in the gaps)
    (-73.03, 41.0),  # little post, ulnar edge
    (ULNAR_X, 39.5),
    (ULNAR_X, 22.0),
]
HEEL_CHAMFER = (
    5.0  # 45 deg chamfer on the heel's palm and back edges (clears the forearm at full flex)
)
COVER_SCREWS = [(-70.3, 28.0), (-56.0, 36.0), (8.2, 40.0), (-49.5, 9.8)]  # (x, z) M2 x 6 into bosses on the walls
# Second cover with room for the fingertip hub (hardware/electronics/hand_wiring): the flat back goes on to POD_Z1 over the
# board. The palm and its screws stay as they are; the screw at (-56, 36) gets a well in the pod's edge.
HUB_BOARD = ((-63.0, -23.0), (14.4, 32.4))  # x, z of a 40 x 18 board
HUB_BOARD_Y = 28.4  # nothing of the board below this (tubes reach y 27.5)
POD_CLEAR = 0.3
POD_CHAMFER = 1.2
POD_WELL_R = 2.3  # M2 head 3.8 + screwdriver
BOSS_D, BOSS_HOLE_D = 5.5, 1.7  # M2 self-tapping into PETG
GUIDE_RIBS_Z = [
    22.0
]  # flat ribs with one hole per sheath (keep the tubes on their paths); [] for none
RIB_T = 2.0
RIB_HOLE_CLEAR = 0.3

# =====================================================================================================
# Derived values (do not edit)
# =====================================================================================================


def v1(p):
    """V2-frame point -> V1 frame."""
    return tuple(a + b for a, b in zip(p, V2_TO_V1))


THUMB_P = v1(THUMB_P_V2)
SERVO_IDS = {
    "index_pip": 1,
    "index_mcp_flex": 2,
    "index_mcp_abd": 3,
    "thumb_ip": 4,
    "thumb_mcp_flex": 5,
    "thumb_cmc_flex": 6,
    "thumb_cmc_rot": 7,
    "middle_pip": 8,
    "middle_mcp_flex": 9,
    "middle_mcp_abd": 10,
    "ring_pip": 11,
    "ring_mcp_flex": 12,
    "ring_mcp_abd": 13,
    "little_pip": 14,
    "little_mcp_flex": 15,
    "little_mcp_abd": 16,
}


def plate_z(finger: str) -> tuple[float, float]:
    """(bottom, top) of a finger's knuckle plate."""
    top = FINGER_ABD[finger][1] - PLATE_TOP_BELOW_ABD
    return top - PLATE_T, top


def socket_top_z(finger: str) -> float:
    """Where the sheath end sits: the underside of the stop shoulder (inside the knuckle plate)."""
    return plate_z(finger)[1] - PLATE_OPENING_DEPTH - SOCKET_STOP_T


def socket_bottom_z(finger: str) -> float:
    return socket_top_z(finger) - SOCKET_DEPTH
