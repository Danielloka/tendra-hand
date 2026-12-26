"""Wildcard forearm "Interlock": every number. Wrist frame (mm): origin = wrist centre, +Z to the fingers, -Y palm
side, +X thumb side. Add P.W for the V1 world frame.

Idea: 16 servos plug THROUGH one flat spine from both sides (shaft along X). A servo on side R has its spool at +x and
its case at -x; its neighbour column is turned round, so spools fill the space beside the neighbours' cases. The forearm
is then one case + a little deep in x instead of a case + two spools. Two mirrored halves: turn 180 deg about Z.
"""
import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent
_s = importlib.util.spec_from_file_location("tendra_fa_params_wild", HERE.parents[1] / "forearm" / "params.py")
FA = importlib.util.module_from_spec(_s)
_s.loader.exec_module(FA)
WP, W, Z = FA.WP, FA.W, FA.Z

LINE_D = 0.45          # 80 lb braid
E = 1.0                # case top sits this far behind the mid plane (R: x = -E); sets the strand planes
PITCH = 28.0           # = tab hole pitch: neighbouring tabs overlap and share one screw pair
SHINGLE = 1.5          # tab thickness: every second servo sits this much deeper, its hub plate is that much thicker
COL_A, COL_B = 9.2, 27.6   # |y| of the inner and outer columns (R at +A and -B, L at -A and +B)
Z_TOP = {"A": -132.0, "B": -132.0}  # top tab edge of each column
FLANGE_R = 7.0         # spool flanges trimmed from 8.5: the passing strands may run 1.5 mm closer (groove still 2.2 deep)
GAP_SPOOL = 0.6        # strand surface -> spool / case
STRAND_PITCH = 1.6     # centre to centre, strands in the same plane
PIN_R = 1.5            # 3 mm hardened dowel
PIN_GAP = 0.4          # free gap round a dowel
HALF_Y = 41.5          # outer half width
WALL = 2.0

# keep-outs of the wrist (right side, x mirrored): actuator module, and the wrist servo that lies inward under it
MOD = (14.3, 39.4, -14.7, 14.7, -130.7, -12.0)
WSERVO = (3.7, 31.2, -6.0, 6.0, -129.5, -102.0)
Z_COMB = WP.FRAME_Z_BOTTOM  # -68
Z_CROWN = -132.6       # the crown plate's turning height (just under the wrist modules)
Z_SAD = -99.5          # saddle plate above the wrist servos: second eyelet of the centre strands only
SAD_Y = 13.0
EYE_PITCH = 3.4        # alumina eyelets OD 3.0 in the crown plate, centre to centre
CROWN_ROOM = 5.0       # crown turning height above the top tab edges

TAB_UP = -FA.HLS_TAB_X[0]   # shaft -> tab end on the short side (up)
TAB_DN = FA.HLS_TAB_X[1]


def x_plane(t):
    """servo-frame height t -> |x| on the spool side."""
    return t - E


# columns: (name, s, y, z_top, levels). s = +1: R servo (spool at +x), -1: L servo
def cols44(a=None, b=None, za=None, zb=None, na=4, nb=4):
    a, b, za, zb = a or COL_A, b or COL_B, za or Z_TOP["A"], zb or Z_TOP["B"]
    return [("RA", 1, a, za, na), ("RB", 1, -b, zb, nb), ("LA", -1, -a, za, na), ("LB", -1, b, zb, nb)]


COLS = cols44()
MIR = {}  # servo name -> -1 for a mirrored ratchet (hub strand on the other side)


def servos():
    out = []
    for col, s, y, zt, n in COLS:
        for k in range(n):  # 0 = top
            nm = f"{col}{k}"
            out.append(dict(name=nm, s=s, col=col, k=k, y=y, z=zt - TAB_UP - k * PITCH, m=MIR.get(nm, 1), deep=SHINGLE * (k % 2)))
    return out


def turned(slots):
    """the same bay turned 180 deg about Z: side L becomes side R."""
    return [dict(q, s=-q["s"], y=-q["y"]) for q in slots]


JR10 = ["index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "middle_mcp_flex",
        "middle_mcp_abd", "middle_pip", "ring_mcp_flex"]
JL6 = ["little_pip", "little_mcp_flex", "little_mcp_abd", "ring_pip", "ring_mcp_abd", "thumb_cmc_rot"]


def cols_elbow(p=19.5, z=None):
    z = Z_CROWN - CROWN_ROOM if z is None else z
    """3 columns x 4 levels, then one level of 4 at the elbow (no strands from below, so its columns sit closer)."""
    ze = z - 4 * PITCH
    return [("RA", 1, p, z, 4), ("RB", 1, -p, z, 4), ("LC", -1, 0.0, z, 4),
            ("RE", 1, 8.6, ze, 1), ("RF", 1, -25.8, ze, 1), ("LE", -1, -8.6, ze, 1), ("LF", -1, 25.8, ze, 1)]
