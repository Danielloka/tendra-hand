"""Tendra Hand forearm (2026-12-07): every number you may want to change lives here.

Frame
-----
Like the wrist (`../wrist/wrist_params.py`): the **wrist frame** = the V1 world frame shifted so the origin is
the wrist centre W. +Z toward the fingers, -Y = palm side, +X = thumb side. `forearm.py` adds W when it writes
STEP/STL, so the outputs sit in the V1 world frame like the palm and the wrist.

Owner's choices (2026-12-07)
---------------------------
- **All servos are Feetech HLS3606M** (Feetech sponsors them): 16 for the hand + 2 for the wrist.
- **Spools face out** under side covers, so every spool can be re-tensioned without taking anything apart.
- **Spool radius 6.5 mm** (strand centre line); **5 mm since 2026-12-10** (owner: the newest spool design, more
  pull; same ratio as V1's 5 mm spool in the tendon router).
- Tensioner after the ORCA hand idea: a part on the servo (hub), a ratchet, and a part that turns (tensioner).
- 2026-12-10 (owner): the spool follows the newest (28BYJ-48 test) design: a **hat** on the tensioner over the post
  top, one screw through it (no washer), deeper anchor tunnels. The strands turn up over **2 mm aluminium rods**
  (they slide over them) instead of ball-bearing idlers (back to MR63ZZ idlers on 2026-12-14, owner). The bay is **ventilated** (bottom intake, 40 mm fan
  mount, exhaust vents high up) for airflow now and a fan later.
- Code CAD (CadQuery), then into a new Fusion design.

"(verify)" = from a drawing or a seller page, not measured: check with calipers before printing what holds it.
"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

# -----------------------------------------------------------------------------------------------------
# 0. Interfaces: read from the wrist and palm params (never copy their numbers)
# -----------------------------------------------------------------------------------------------------
_WRIST_PARAMS = Path(__file__).resolve().parents[1] / "wrist" / "wrist_params.py"
_spec = importlib.util.spec_from_file_location("tendra_wrist_params", _WRIST_PARAMS)
WP = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(WP)
PALM = WP.PALM

W = WP.W  # wrist centre in the V1 world frame
TUBE_OD = (
    PALM.TUBE_OD
)  # sheath 1 x 2 (PTFE, or PEEK 1 x 2: same bores, 7x stiffer; see the V2 review #1)
SHEATH_BORE = PALM.SHEATH_BORE if hasattr(PALM, "SHEATH_BORE") else 2.0
STRAND_HOLE = PALM.STRAND_HOLE  # 1.1
HOLE_ALLOW = PALM.HOLE_ALLOW  # +0.1 on printed holes (FDM)
R_MIN_SHEATH = PALM.R_MIN_PTFE  # 15
CELL_PITCH = PALM.CELL_PITCH  # 2.6 between sheath centres
STRAND_D = 0.40  # UHMWPE braid (0.36-0.4 mm, 80 lb); ORCA uses 0.4 mm braided line

# -----------------------------------------------------------------------------------------------------
# 1. Feetech HLS3606M (servo frame: origin on the shaft axis in the case top face, +Z out of the shaft,
#    +X along the case toward its long end, Y across the 12 mm width)
#    Source: Feetech product specification HLS3606M-C001 (A/0, 2024-04-22), "9 外观尺寸" drawing and tables.
# -----------------------------------------------------------------------------------------------------
HLS = {
    "L": 23.0,  # case length (drawing 23)
    "W": 12.0,  # case width (drawing 12)
    "H": 27.5,  # case bottom -> case top (output face) (drawing 27.5)
    "shaft_to_short_end": 5.71,  # shaft axis -> the near end of the case (drawing 5.71)
    "tab_span": 32.0,  # tab tip to tab tip (drawing 32)
    "tab_hole_pitch": 28.0,  # hole to hole along X (19.79 + 8.21)
    "tab_hole_d": 2.5,  # 4 x dia 2.5 (drawing)
    "tab_hole_y": 3.25,  # hole offset across the width (2 holes per tab) (verify: not dimensioned)
    "tab_corner_r": 2.0,  # 4-R2 (drawing)
    "tab_z": (20.5, 22.0),  # tab underside / top above the case bottom (drawing 20.5 / 22)
    "boss_d": 8.0,  # round boss round the shaft on the case top (verify: from the drawing outline)
    "boss_h": 1.0,  # case top -> spline root (31.9 - 27.5 - 3.4)
    "spline_d": 4.95,  # 25T / OD 4.95 (drawing)
    "spline_h": 3.4,  # (drawing 3.4)
    "screw": "M2.3 x 5",  # stock horn screw (spec 6-13)
    "mass_g": 20.6,
}
# Servo cable (owner, measured 2026-12-15): it leaves a rubber grommet on the SHAFT end of the case (the short end,
# which points to the middle of the bay), near the case bottom. Grommet 6 wide (across the case), 4 tall (along the
# shaft), sticks out 4; its lower edge 5 above the case bottom. Then a flat 3-wire cable 5 x 2, 150 long, and a plug
# into an SCS-Y4-2012 bus splitter (3 ports: in, servo, out; ~25 x 25 x 10).
CABLE = {
    "grommet_w": 6.0,
    "grommet_h": 4.0,
    "grommet_out": 4.0,
    "grommet_z0": 5.0,  # case bottom -> grommet lower edge
    "flat": (5.0, 2.0),
    "len": 150.0,  # grommet -> plug
    "splitter": "SCS-Y4-2012 (3 ports, ~25 x 25 x 10)",
}
HLS_HALF_W = HLS["W"] / 2
HLS_X0 = -HLS["shaft_to_short_end"]  # case x range in the servo frame
HLS_X1 = HLS["L"] - HLS["shaft_to_short_end"]  # 17.29
HLS_TAB_X = (HLS_X0 - (HLS["tab_span"] - HLS["L"]) / 2, HLS_X1 + (HLS["tab_span"] - HLS["L"]) / 2)
HLS_HOLE_X = (HLS_X0 - 2.5, HLS_X1 + 2.5)  # -8.21 / 19.79 (drawing)
HLS_TAB_Z = (
    HLS["tab_z"][0] - HLS["H"],
    HLS["tab_z"][1] - HLS["H"],
)  # -7.0 .. -5.5 in the servo frame

# Electrical / torque (spec tables 5 and 6, at 6 V)
HLS_STALL_NM = 6.0 * 9.80665 / 100  # 0.588 N m
HLS_RATED_NM = 1.5 * 9.80665 / 100  # 0.147 N m (life test load: >100 000 cycles)
HLS_NO_LOAD_RPM = 111.0
HLS_STALL_A, HLS_RATED_A = 1.3, 0.35
HLS_KT = 4.5 * 9.80665 / 100  # 0.441 N m / A
HLS_RANGE_DEG = (
    360.0  # single-turn absolute (4096 steps); multi-turn mode +-7 turns, not kept at power-off
)

# Aluminium horn (spec "10 配件"): disc dia 18 x 2, hub dia 7 x 4.5 total, 8 x M2 threaded on PCD 12 at 45 deg
HORN = {"d": 18.0, "disc_t": 2.0, "hub_d": 7.0, "h": 4.5, "pcd": 12.0, "holes": 8, "thread": "M2"}
# Owner, measured 2026-12-15: the hub (collar, dia 7) is UNDER the disc, the disc on top; case top -> disc top 5.8.
# (Until 2026-12-15 the model had the disc at the bottom and the hub sticking up, disc top 3.3: everything on the
# spool side now sits 2.5 further out.)
HORN_Z0 = (
    HLS["boss_h"] + 0.3
)  # horn underside (collar bottom) above the case top (seated on the spline)
HORN_DISC_Z0 = HORN_Z0 + HORN["h"] - HORN["disc_t"]  # 3.8: disc underside (collar top)
HORN_DISC_TOP = HORN_Z0 + HORN["h"]  # 5.8 (measured): flat top face, the spool hub sits on it
HORN_HUB_TOP = HORN_DISC_TOP  # the horn's top face (the stock screw's head sits on it)

# -----------------------------------------------------------------------------------------------------
# 2. Tensioner spool (ORCA-style, adapted): hub on the horn + ratchet + tensioner
#    z values in the servo frame (above the case top).
# -----------------------------------------------------------------------------------------------------
SPOOL_R = 5.0  # strand centre-line radius (owner 2026-12-10; was 6.5)
GROOVE_R = SPOOL_R - STRAND_D / 2  # groove floor 4.8
GROOVE_W = 1.6  # 4 strand widths: ~1.3 turns needed (anchor turn + 12 mm of travel)
FLANGE_R = 8.5  # kept from the 6.5 spool: a 3.7 mm deep groove, and the cup overhangs it by only 2 mm (prints)
CUP_R = 10.5  # ratchet cup outer radius. The ratchet stays this big: the HLS stalls at ~10x the 28BYJ-48's torque
TEETH_N = 30
TEETH_TIP_R = 8.2  # internal teeth (cup): tip (innermost)
TEETH_ROOT_R = 9.0
PAWLS = (
    3  # flexure pawls on the tensioner, staggered by 1/3 tooth -> 4 deg steps (0.35 mm of strand)
)
PAWL_T = 1.2  # pawl arm thickness
POST_R = 2.3  # hub post (the tensioner turns on it; the lock screw goes into its top)
# Spool screws (owner 2026-12-14: use Feetech's own horn screw, no long M2.3): the horn goes on the shaft with the
# servo's stock M2.3 x 5, as Feetech intends; the hub sits over it, keyed on its 4 pins and held down by the side
# cover's tip bearing (0.5 lift at most, the pins reach 3 into the hub); one M2 x 8 self-tapping through the hat's
# roof into the post top locks the tensioner (snug = locked by friction, a quarter turn looser = it can be ratcheted).
LOCK_PILOT_D = 1.8  # M2 self-tapping pilot in the post top (owner 2026-12-15: 1.6 printed too small; same as spool_ratchet_v0)
LOCK_CLEAR_D = 2.6  # M2 clearance through the hat's roof (owner 2026-12-15: 2.4 printed too tight)
LOCK_SCREW_L = 8.0
HORN_SCREW = (4.0, 1.6, 5.0)  # stock M2.3 x 5 pan head on the horn hub: head dia, height, length (verify on the servo)
PIN = {
    "d": 2.0,
    "len": 6.0,
    "in_horn": 2.5,  # through the 2 mm disc, 0.5 out below it (3.8 free above the case)
    "up": 3.5,
    "spec": "M2 x 6 set screw (ISO 4026, steel) in a horn hole",
}
LOCK_SCREW = "M2 x 8 self-tapping (pan head) through the tensioner's hat into the hub post; the horn keeps its stock M2.3 x 5"
CLEAR_TURN = 0.2  # radial and axial running clearance tensioner <-> hub
PLATE_T = 4.0  # hub plate: the 4 pin holes (4.0 deep, through to the strand groove, owner 2026-12-26) and the horn screw recess
# 2026-12-26 (owner: deeper pin holes, but the forearm is printed and must not grow): the plate was 3.5; its extra 0.5
# comes out of the web between the hub's groove and the ratchet cup, so everything from the cup outward stays.
HUB_FLANGE1_T = 0.3  # the hub groove's outer flange, on top of it the cup floor (0.8): a 1.1 web (was 1.6)
FLANGE_T = 0.8
CUP_FLOOR_T = 0.8
CUP_DEPTH = 2.5  # cup inside height: the pawl layer + clearances
# Tensioner drive (owner 2026-12-22: tension with the side cover ON). KEY_N slots in the hat's rim, reached through the
# cover's hole by a hollow key (`parts.tension_key`); a screwdriver goes down the key's bore to the lock screw. They
# replace the 12 mm hex (2 mm per side of the forearm).
KEY_N = 4
KEY_SLOT_W = 2.0
KEY_SLOT_H = 1.8  # slot depth from the hat's top; the roof keeps 1 mm above it
KEY_LUG_CLR = 0.20  # lug smaller than its slot, per side (0.15 until 2026-12-26: printed slots come out narrower)
# Hat (from the newest spool, 2026-12-10): on top of the outer flange, over the top HAT_GRIP of the post. Its roof rests on the
# post top; the centre screw goes through it. Screw snug = hub clamped to the horn and the tensioner locked by
# friction; a quarter turn looser = the tensioner can be ratcheted (the hub stays keyed on its 4 pins).
HAT_D = 7.95  # the journal in the tip bearing (slide fit in its 8 mm bore; sand it if tight)
HAT_GRIP = 0.7  # how far the post reaches up into the hat
HAT_ROOF = 0.8
# Tip support (owner, 2026-12-11): the spool is held at both ends. The hat runs in a ball bearing that sits in a
# boss on the inside of the side cover; it slides over the hat when the cover goes on (the hats locate the cover).
# Without it the strands bend the servo's output shaft as a cantilever (extensor 14.3 mm out: ~1.3 N m at the
# capped stall force). The strands pull across the shaft, i.e. in the cover's own plane, where it is stiff.
TIP_BEARING = {"d": 8.0, "D": 12.0, "B": 3.5, "spec": "MR128ZZ (8 x 12 x 3.5), 16 per hand"}
TIP_GAP = 0.5  # outer flange -> the bearing and its boss (the spool turns, the cover does not)
HAT_LEAD = 0.3  # hat above the bearing (chamfered lead-in, so the cover slides on)
HEAD_RECESS_D = 4.4  # the lock screw's head sinks into the hat (M2 pan head <= 4.0)
BEAR_POCKET_D = 12.05  # bearing seat in the cover boss: light press in FDM (print the test boss first)
BOSS_D = 16.0  # boss around the bearing (2 mm wall)
SHOULDER_HOLE_D = 10.2  # the cover's shoulder holds the outer race only; the hat top shows through
SERVO_BEARING_Z = -2.0  # where the HLS output shaft's own bearing takes load (estimate: inside the case, verify)
# OLD strand anchor (2026-12-22, off the spool since 2026-12-26; the tooth-spool concept still uses it):
# an open keyhole in the groove floor. The knot drops into a pocket, the strand into
# a narrow slit that runs out to the groove floor; nothing is threaded, and the spool stays in one piece. It replaced
# the closed tunnel (2026-12-10). The dead turns wound over the pocket hold the knot in and carry most of the pull.
KNOT_L = 2.0  # pocket along the strand (a double overhand / figure-8 knot in 0.4 mm braid is ~1.4)
KNOT_DEPTH = 1.6  # pocket depth below the groove floor (its width is the groove's 1.6)
SLIT_W = 0.55  # strand slit: 0.52 mm of shoulder on each side holds the knot
# Strand anchor (owner 2026-12-26: "a hole that goes through, and a knot on the other side"), in both grooves: a straight tunnel through the core. Thread the strand in at the pull side, knot it at the other end.
TUNNEL_D = 1.0  # was 0.8 until later on 2026-12-26 (owner: a little bigger, easier to thread and knot)
TUNNEL_BRIDGE = 0.7  # material over the tunnel (was 0.9; at the surface the skin broke, 2026-12-10); keeps 0.6 to the tensioner bore
TUNNEL_KNOT_D = 1.7  # knot pocket width at the far end, open outward (was 1.5; 0.05 into each flange)
TUNNEL_KNOT_S = 1.45  # the pocket's shoulder, along the tunnel from its middle: a 1.4 knot ends flush with the groove
DEAD_TURNS = 3.0  # turns that always stay on the groove
MU_STRAND = 0.10  # UHMWPE on plastic, low estimate (worst case for the knot)
HEAD = (4.0, 1.6)  # M2 pan head dia, height (lock screw)


def _stack() -> dict:
    z = {}
    z["hub0"] = HORN_DISC_TOP
    z["hub1"] = z["hub0"] + PLATE_T
    z["flex_groove"] = (z["hub1"], z["hub1"] + GROOVE_W)
    z["flange1"] = (z["flex_groove"][1], z["flex_groove"][1] + HUB_FLANGE1_T)
    z["cup_floor"] = (z["flange1"][1], z["flange1"][1] + CUP_FLOOR_T)
    z["cup_top"] = z["cup_floor"][1] + CUP_DEPTH
    z["pawl"] = (z["cup_floor"][1] + CLEAR_TURN, z["cup_top"] - CLEAR_TURN)
    z["t_flange0"] = (z["cup_top"] + CLEAR_TURN, z["cup_top"] + CLEAR_TURN + FLANGE_T)
    z["ext_groove"] = (z["t_flange0"][1], z["t_flange0"][1] + GROOVE_W)
    z["t_flange1"] = (z["ext_groove"][1], z["ext_groove"][1] + FLANGE_T)
    hat0 = z["t_flange1"][1]
    z["post_top"] = hat0 + HAT_GRIP
    z["roof"] = (z["post_top"], z["post_top"] + HAT_ROOF)  # the hat's roof rests on the post top
    z["head"] = (z["roof"][1], z["roof"][1] + HEAD[1])  # sunk in the hat
    z["bearing"] = (hat0 + TIP_GAP, hat0 + TIP_GAP + TIP_BEARING["B"])
    z["hat"] = (hat0, z["bearing"][1] + HAT_LEAD)
    assert z["head"][1] < z["hat"][1] - 0.5, z  # the head stays below the hat top
    return z


Z = _stack()  # spool stack in the servo frame (mm above the case top)
SPOOL_TOP = Z["hat"][1]  # 22.7 above the case top (hat top; 24.7 with the hex)
FLEX_GROOVE_Z = 10.1  # the hub strand's lane in the PRINTED forearm (tubes, idlers). The groove's middle is 10.6 since
# 2026-12-26: the strand still runs straight into the 1.6 groove, 0.1 clear of the inner flange
assert Z["flex_groove"][0] + STRAND_D / 2 + 0.1 <= FLEX_GROOVE_Z + 1e-9 <= Z["flex_groove"][1] - STRAND_D / 2, Z
EXT_GROOVE_Z = sum(Z["ext_groove"]) / 2  # 14.3 (tensioner: extensor strand)

# -----------------------------------------------------------------------------------------------------
# 3. Servo bay layout ("two interleaved columns", 2026-12-07)
#    16 servos in two columns (A at +Y, B at -Y) of 4 levels x 2 sides. In each column, left servos (shaft -> -X,
#    spool on the little-finger side) and right servos (shaft -> +X, thumb side) alternate every 12.5 mm, so their
#    cases overlap across the middle: the bay is one case height + two spools wide. The spools sit near the
#    middle (shafts at y = +-SHAFT_Y) and the cases point outward. Column A's strands run to the channel at +Y,
#    column B's to -Y; each strand turns 90 deg up over an MR63ZZ idler into its own sheath. Every strand
#    has its own column (x) and row (y): no strand crosses or touches another.
#    (An earlier single-column version of 8 levels made the forearm ~370 mm long from the wrist centre.)
# -----------------------------------------------------------------------------------------------------
CASE_HALF = HLS["H"] / 2  # cases centred on x = 0: case bottom at +-13.75, case top at -+13.75
PITCH_SAME_SIDE = 25.0  # spool pitch on one side (spool dia 21 + 4); servos alternate every 12.5
LEVELS = 4  # servos per side per column
SHAFT_Y = 15.5  # |y| of the shafts. 11.5 until 2026-12-15 (spools 2 mm apart); owner 2026-12-15: columns 4 mm
# further apart each, for a cable slab between them (the servo cables leave the cases' inner ends, see CABLE)
COLUMNS = {"A": +1, "B": -1}  # column -> its side in y (= its channel direction)
# Turning idlers (owner 2026-12-14: MR63ZZ ball bearings again, the same bearing as the thumb's cmc_rot idlers; from
# 2026-12-10 to 12-14 they were fixed 2 mm aluminium rods the strand slid over, ~1.27x friction). One idler per strand
# in its lane slot, on a 3 mm steel dowel through every wall of the ladder (pushed in from outside, side cover off).
IDLER = {"d": 3.0, "D": 6.0, "B": 2.5, "spec": "MR63ZZ (3 x 6 x 2.5) on a 3 mm steel dowel, 6 mm long"}
IDLER_R = IDLER["D"] / 2  # the strand runs on the outer race
WRAP_R = IDLER_R + STRAND_D / 2  # strand centre line around the idler
DOWEL_L = 6.0  # across the 2.8 slot and 1.6 into the wall on each side
IDLER_EFF = 0.98  # ball-bearing idler, 90 deg wrap (as in the wrist); the rods lost ~27 %
SLOT_W = IDLER["B"] + 2 * 0.15  # lane slot: the idler + 0.15 each side (0.3 until 2026-12-22: an idler pushed to one
# side left 0.6, and a slack 0.4 strand could drop beside it; now at most 0.3)
ROW0 = SHAFT_Y + CUP_R + 0.3 + IDLER["d"] / 2 + WRAP_R  # 27.0: first sheath row |y| (top level). Since the spool
# shrank to r 5 the idlers under a spool sit near the shaft's height, so the dowel (r 1.5) must clear the ratchet
# cup (r 10.5) by 0.3; the old 26.5 (idler vs flange) let 4 dowels touch the cup (check_bay, 2026-12-14)
ROW_PITCH = CELL_PITCH  # 2.6 between rows (one row per level, lower levels further out)
IDLER_DROP = 4.5  # the two top slots whose tensioner strand leaves at the bottom (AL3, BR3): their outer idler sits this
# much lower, else the ratchet cup hits it when the spool is pulled off (2026-12-22). The strand slopes ~20 deg there.
STOP_GAP = 0.6  # idler top -> sheath stop shoulder
SHEATH_GRIP = 6.0  # how deep each PTFE tube sits in its shelf's bore (owner 2026-12-11: longer holders; was 1.5).
# Like the palm's 6 mm sockets. The top level's shelves stop at the lane plate (shorter there, but the tube then
# goes on through the lane plate's hole).
STOP_T = 1.5 + SHEATH_GRIP  # stop shelf: 1.5 shoulder + the bore

# Servo rails ("spine"): beams the servo tabs screw onto: one in the middle (inner tabs of both columns) and one
# at each outer end
SCREW_TAB = "M2 x 8 self-tapping (PT/plastite), 4 per servo"
BEAM_CLEAR = 0.4  # gap case <-> beam
WALL = 2.4
COVER_T = 2.5  # side cover (2.0 until 2026-12-22)
COVER_OUT = 0.5  # hat top -> the cover's OUTER face: the bearing sits half in the cover, half in its boss
BOSS_Z = (Z["bearing"][0], SPOOL_TOP + COVER_OUT - COVER_T)  # the cover boss reaches in from the cover to here


# Wrist servos 17/18: since 2026-12-13 (owner: slim wrist) they drive lead screws in two modules right under the wrist
# (../wrist/, section 6), no longer spools in this bay; their bay level (slots AW / BW, 2026-12-11..13) is gone.


def servo_frames():
    """(name, side, column, level, origin, ex, ez) of the 16 hand servos in the bay frame
    (bay z = 0 at the lowest left spools). Frame: origin on the shaft axis in the case top face; ez = shaft
    direction; ex = case length direction (the long end points outward, away from the middle)."""
    out = []
    for col, sy in COLUMNS.items():
        for k in range(LEVELS):
            for side, sx, dz in (("L", -1, 0.0), ("R", +1, PITCH_SAME_SIDE / 2)):
                z = k * PITCH_SAME_SIDE + dz
                origin = (sx * CASE_HALF, sy * SHAFT_Y, z)
                ez = (sx, 0.0, 0.0)
                ex = (0.0, float(sy), 0.0)
                out.append((f"{col}{side}{k}", side, col, k, origin, ex, ez))
    return out


def row_y(level: int) -> float:
    """|y| of the sheath row of a level (top level innermost, so lower sheaths pass outside upper idlers)."""
    return ROW0 + ROW_PITCH * (LEVELS - 1 - level)


ROW_MAX = row_y(0)  # the outermost row (the lowest level)
CHANNEL_OUT = ROW_MAX + TUBE_OD / 2 + 1.0  # inner face of the front/back cover
BAY_HALF_X = CASE_HALF + SPOOL_TOP + COVER_OUT - COVER_T  # inner face of the side covers
CASE_OUT_Y = SHAFT_Y + HLS_X1  # outer end of the cases
TAB_OUT_Y = SHAFT_Y + HLS_TAB_X[1]
BAY_HALF_Y = max(CHANNEL_OUT, TAB_OUT_Y + 0.5)

# strand columns |x| (same for every level): flexor on the hub groove, extensor on the tensioner groove
COL_FLEX = CASE_HALF + FLEX_GROOVE_Z
COL_EXT = CASE_HALF + EXT_GROOVE_Z

# -----------------------------------------------------------------------------------------------------
# 4. Loads (for the checks and the README)
# -----------------------------------------------------------------------------------------------------
STRAND_STALL_N = HLS_STALL_NM / (SPOOL_R / 1000)  # 90 N
STRAND_RATED_N = HLS_RATED_NM / (SPOOL_R / 1000)  # 23 N
PAWL_FORCE_STALL = HLS_STALL_NM / (
    (TEETH_TIP_R + TEETH_ROOT_R) / 2 / 1000
)  # one pawl carries it (staggered)
# Tip support: the spool is a beam on two supports (the servo's own bearing at SERVO_BEARING_Z and the tip bearing).
_SPAN = sum(Z["bearing"]) / 2 - SERVO_BEARING_Z
TIP_SHARE_EXT = (EXT_GROOVE_Z - SERVO_BEARING_Z) / _SPAN  # share of the extensor's pull that the tip bearing takes
TIP_SHARE_FLEX = (FLEX_GROOVE_Z - SERVO_BEARING_Z) / _SPAN
SHAFT_MOMENT_NO_TIP_NM = STRAND_STALL_N * EXT_GROOVE_Z / 1000  # cantilever moment at the case top, full stall
IDLER_LOAD_STALL = math.sqrt(2) * STRAND_STALL_N  # 90 deg wrap: resultant on the idler (MR63ZZ C0 ~ 180 N)
# dowel bending: simply supported over the slot (+ 0.5 into each wall), central load
# Knot: the pull left after DEAD_TURNS of friction (capstan), on the two shoulders beside the slit
KNOT_LOAD_STALL = STRAND_STALL_N * math.exp(-MU_STRAND * 2 * math.pi * DEAD_TURNS)
KNOT_STRESS_STALL = KNOT_LOAD_STALL / (math.pi / 4 * (1.4**2 - TUNNEL_D**2))  # MPa, on the tunnel's shoulder
DOWEL_STRESS_STALL = IDLER_LOAD_STALL * (SLOT_W + 1.0) / 4 / (math.pi * IDLER["d"] ** 3 / 32)  # MPa


def summary() -> dict:
    return {
        "bay_half_x": round(BAY_HALF_X, 2),
        "bay_half_y": round(BAY_HALF_Y, 2),
        "columns_x": (round(COL_FLEX, 2), round(COL_EXT, 2)),
        "rows_y": [round(row_y(k), 2) for k in range(LEVELS)],
        "strand_stall_N": round(STRAND_STALL_N, 1),
        "strand_rated_N": round(STRAND_RATED_N, 1),
        "pawl_force_stall_N": round(PAWL_FORCE_STALL, 1),
        "idler_load_stall_N": round(IDLER_LOAD_STALL, 1),
        "dowel_bending_stress_stall_MPa": round(DOWEL_STRESS_STALL, 0),
        "knot_load_stall_N": round(KNOT_LOAD_STALL, 1),
        "knot_shoulder_stress_stall_MPa": round(KNOT_STRESS_STALL, 1),
        "idler_friction_factor": round(1 / IDLER_EFF, 3),
        "ratchet_step_deg": 360 / TEETH_N / PAWLS,
        "tip_bearing_share_ext": round(TIP_SHARE_EXT, 2),
        "tip_bearing_share_flex": round(TIP_SHARE_FLEX, 2),
        "tip_bearing_load_stall_N": round(TIP_SHARE_EXT * STRAND_STALL_N, 1),
        "shaft_moment_without_tip_stall_Nm": round(SHAFT_MOMENT_NO_TIP_NM, 2),
        "ratchet_step_strand_mm": round(math.radians(360 / TEETH_N / PAWLS) * SPOOL_R, 3),
    }


if __name__ == "__main__":
    import json

    print(json.dumps(summary(), indent=1))
