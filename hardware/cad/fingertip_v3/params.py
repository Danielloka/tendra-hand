"""Fingertip v3 prototype 1 ("wrench tip"): numbers. Frame: X = DIP axis, -Y = pad, +Z = tip (mm).

A stiff shell floats on small silicone pads round a printed bone. 4 Hall chips in the shell watch 4 magnets in the
bone. Outside shape = hardware/cad/fingertip v2, unchanged. Design notes: README.md.
"""

SKIN = 1.36  # sleeve 0.6 + ground 0.2 + dielectric 0.4 + 8x8 sheet 0.11 + glue 0.05 (kept free here, all round)
WALL = 1.2  # shell wall
WALL_MIN = 1.1  # checked
Z_SHELL = 7.7  # shell's open end
Z_CAV = 23.0  # cavity end; the tip beyond is solid (screw)
Y_SPLIT = 0.6  # pad half / nail half joint

# cavity = prismatic steps (parallel faces for the pads): (half width, y0, y1, z end)
CAV_BOARD = (3.3, -6.70, -5.15, 17.15)  # board pocket in the pad-side wall
CAV_MAIN = (4.5, -5.15, 0.6, 20.5)
CAV_FRONT = (4.4, -3.4, 0.6, Z_CAV)  # the pad curves up toward the tip
CAV_UPPER = (3.2, 0.6, 3.0, Z_CAV)
CAV_TOP = (2.0, 3.0, 4.2, Z_CAV)
STOP = 0.4  # free travel to the hard stop = gap bone to shell
PAD_T = 0.8  # squeezed thickness of a 1.0 mm silicone sheet (20 % preload)

# bone (gap STOP to the cavity; the pads sit 0.4 deep in pockets, which place them)
BONE_MAG_Y = -4.75  # face that carries the magnets: 0.7 from the chip tops
BONE_END = Z_CAV - STOP
FRONT_STEP_Z = 20.1

BOARD = (6.3, 0.6, 16.9)  # width, thickness, end z
BOARD_FLOOR = CAV_BOARD[1]
SOLDER = 0.05
CHIP = (1.13, 0.93, 0.6)  # TLI493D-W2BW: x, z, max height with balls
CHIP_X, CHIP_Z = 2.2, (10.4, 15.4)
MAG_X = 2.2 + 0.325  # over the Hall point, which sits off the package centre, toward balls C (datasheet Fig. 4)
MAGNET = (1.5, 0.5)  # N52 disc
MAG_HOLE = 1.6

Z_ROWS = (9.7, 18.5)
PADS = {  # name: (centre of the squeezed pad, size along the two in-plane axes, normal, how it is pressed)
    **{
        f"side_low_{'pn'[s < 0]}{i}": ((s * 4.1, -3.4, z), (2.5, 2.5), "x")
        for s in (1, -1)
        for i, z in enumerate(Z_ROWS)
    },
    **{
        f"side_up_{'pn'[s < 0]}{i}": ((s * 2.8, 1.4, z), (2.0, 2.5), "x") for s in (1, -1) for i, z in enumerate(Z_ROWS)
    },
    "top_0": ((0, 3.8, 9.7), (2.5, 2.5), "y"),
    "top_1": ((0, 3.8, 18.5), (2.5, 2.5), "y"),
    "pad_end": ((0, -4.75, 18.9), (5.0, 2.0), "y"),
    "pad_joint": ((0, -5.65, 8.5), (5.0, 1.5), "y"),  # presses on the board
    "end_p": ((2.0, -0.8, 22.6), (2.0, 2.0), "z"),
    "end_n": ((-2.0, -0.8, 22.6), (2.0, 2.0), "z"),
    "axial": ((0, 2.4, 15.2), (3.0, 2.2), "z"),  # against the rib: holds the shell on
}
# Rubber keeps its volume, so every pad has free sides: open grooves in the bone, 0.4 deep, >= PAD_ROOM round the pad.
PAD_ROOM = 0.4
GROOVES = (  # (x0, x1, y0, y1, z0, z1), mirrored in x where x0 > 0
    *[(3.7, 9, -9, -1.75, z - 1.65, z + 1.65) for z in Z_ROWS],
    *[(2.4, 9, 0.0, 9, z - 1.65, z + 1.65) for z in Z_ROWS],
    *[(-9, 9, 3.4, 9, z - 1.65, z + 1.65) for z in Z_ROWS],
    (-9, 9, -9, -4.35, 17.5, 21.0),
    (-9, 9, -2.2, 0.6, 22.2, 24),
)
# Rib in the nail half, dropped into a notch across the bone's back: the axial pad sits on its tip side
RIB = (12.6, 14.8, 1.2)  # z0, z1, lower y
NOTCH = (12.2, 15.2, 0.8)
AXIAL_GROOVE = (15.2, 15.6)  # the notch's tip-side wall is this much deeper round the pad
# Tabs on the nail half reach down inside the pad half's side walls and keep the halves in line
TAB = dict(x=(3.5, 4.4), y=-0.7, z=(12.6, 14.8))
TAB_NOTCH = (3.1, -1.1)  # bone cut back to this |x|, above this y, over the notch's z range
LEAD = (0.35, 0.6)  # lead-in chamfers at the cavity mouths: width, height
SCREW = dict(
    d=1.6, clear=1.9, pilot=1.3, head=3.2, z=25.2, depth=2.4, under=2.5
)  # M1.6 x 5 brass, countersunk, from the nail side
PIN = (1.4, 1.2, 2.7)  # locating pins: dia, height, |x| (z = screw z - 0.6)
THREAD = (8.2, 9.2, 0.45)  # groove for a wound Dyneema thread that ties the shell's open end: z0, z1, depth
TAIL = (5.5, 1.0, -17.0)  # board outside the shell: half width, from z, to z
PLUG = (3.0, 2.95, -17.5, -11.5)  # J1 with plug: half width, height over the board, z0, z1
PLUG_RELIEF = (5.0, 0.6, -7.0)  # pocket in the block over the plug: half width, up to y, up to z
BASE = dict(x=13.0, y=(-2.6, 9.0), z=(-18.0, 5.6), hole=3.4, hole_x=8.5, hole_z=(-13.0, 0.0))  # bench block
