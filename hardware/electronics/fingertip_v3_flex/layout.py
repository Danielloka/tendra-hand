"""Layout of the full fingertip flex (v3): geometry, nets, drawn tracks and the auto-routed tab -> layout.json. ~4 min.

  uv run --no-project --with numpy --with numba --with matplotlib --with shapely python hardware/electronics/fingertip_v3_flex/layout.py

One 2-layer flex, all parts on the outward (top) face. Flat pattern, mm: u to the right, s up.
  sheet:  u = finger x, s = developed z (touch grid, on the pad)
  hall:   u = finger x, s = HALL_S - z (folded 180 deg round the shell's open end; chips then face the bone)
  arm:    round the +x side;  tab: u = TAB_U + (3.35 - x), s = z (under the nail cap);  tail: down from the tab

TENDRA_BOARD=slim: the same circuit for the 13 mm tip (hardware/cad/fingertip_slim). Only the folds move: its slim.py works out
where (out/board.json). Files go to ../fingertip_slim_flex/. The tab, and so its routing problem, stays the same.
"""

import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
_s = importlib.util.spec_from_file_location("full_params", HERE.parents[1] / "cad/fingertip_v3/full_params.py")
P = importlib.util.module_from_spec(_s)
_s.loader.exec_module(P)
SLIM = os.environ.get("TENDRA_BOARD") == "slim"
HALL_S, TAB_U, SHIFT = 12.6, 18.9, 0.0  # fold: outer straight to z 7.6, half circle of 2.6 mm, inner straight from z 7.6
if SLIM:
    HERE = HERE.parent / "fingertip_slim_flex"
    HERE.mkdir(exist_ok=True)
    B = json.loads((HERE.parents[1] / "cad/fingertip_slim/out/board.json").read_text())
    HALL_S, TAB_U, SHIFT = round(B["hall_s"] - B["shift"], 3), B["tab_u"], B["shift"]  # the sheet and the Hall section lie SHIFT lower than the strip
    P.GRID, P.SHEET = P.GRID | dict(z0=round(P.GRID["z0"] - SHIFT, 3)), P.SHEET | dict(z0=round(P.SHEET["z0"] - SHIFT, 3), z1=round(B["s1"] - SHIFT, 3))
DH = HALL_S - 12.6  # the Hall section's own move
Z_BASE = P.SHEET["z0"]  # lower edge of the sheet
G = P.GRID
NR, NC, PX, PZ, S0 = G["rows"], G["cols"], G["px"], G["pz"], G["z0"]
U0 = -NC * PX / 2
VIA, DRILL, W, CLR = 0.35, 0.15, 0.10, 0.10
EDGE = 0.30  # copper to board edge, everywhere
OPEN = 0.15  # foreign copper to a coverlay opening
TAB_W, TAB_S = 6.7, P.TAB_FLEX["z"]
TC = TAB_U + TAB_W / 2
TAIL_HALF, CONN = 1.6, dict(half=4.5, s=(-15.0, -6.0))
TONGUE = -P.TONGUE["x"][1], -P.TONGUE["x"][0], P.TONGUE["z"]  # below the tab: 4 wire pads, stiffened. Below it the tail, which can be cut off
CUT = 7.2  # cut line (silkscreen)
WIRE_U, WIRE_S = 1.2, 8.0  # wire pads 0.6 x 1.0, 1.0 apart, z 7.5-8.5; off centre, to leave the lines from the arm a way in
tracks, vias, pads, shapes = [], [], [], []


def tr(net, layer, pts, w=W):
    tracks.append(dict(net=net, layer=layer, pts=[[round(a, 4), round(b, 4)] for a, b in pts], w=w))


def via(net, u, s):
    vias.append(dict(net=net, at=[round(u, 4), round(s, 4)]))


def row(i):
    return S0 + i * PZ


# --- touch grid. Row = ladder of guard rings (top). Column = dots inside the rings, joined on the bottom.
RING, GAP_R, GAP_D = 0.12, 0.25, 0.12  # ring width, gap between rows, gap ring to dot
if SLIM:
    import slimgrid
else:
    DOT = (PX - 0.15 - 2 * GAP_D, PZ - GAP_R - 2 * RING - 2 * GAP_D)
    for i in range(NR):
        lo, hi = row(i) + GAP_R / 2 + RING / 2, row(i) + PZ - GAP_R / 2 - RING / 2
        a, b = U0 + 0.015, -U0 - 0.015
        tr(f"R{i}", "F", [(a, lo), (b, lo), (b, hi), (a, hi), (a, lo)], RING)
        for k in range(1, NC):
            tr(f"R{i}", "F", [(U0 + k * PX, lo), (U0 + k * PX, hi)], 0.15)
        for j in range(NC):
            c = (U0 + (j + 0.5) * PX, row(i) + PZ / 2)
            pads.append(dict(ref="GRID", num=f"{i}_{j}", net=f"C{j}", at=[round(c[0], 4), round(c[1], 4)], size=[round(DOT[0], 3), round(DOT[1], 3)], r=0.25))
            via(f"C{j}", *c)
LANE = 0.25  # pitch of the lines in the arm
TURN = B["turn"] if SLIM else 5.0  # no line turns before this: the bend round the sheet's edge ends here
ARM_IN, ARM_OUT = TURN + 1.6, TAB_U
top = ["+3V3", "SCL", "SDA", *[f"R{NR - 1 - k}" for k in range(7)], "R0", "R1", "R2", "R3"]  # bottom -> top in the arm
bot = ["GND", *[f"C{j}" for j in range(NC)]]
LANES = {n: ("F", 8.25 + LANE * k) for k, n in enumerate(top)} | {n: ("B", 8.25 + LANE * k + (0.1 if k else 0)) for k, n in enumerate(bot)}


def to_arm(net, layer, pts, w=W):
    """Continue a drawn line to its lane in the arm with one 45 degree step, then along the arm to the tab."""
    u, s = pts[-1]
    t = LANES[net][1]
    d = abs(t - s)
    u2 = ARM_IN - 0.1 * (top.index(net) if layer == "F" else bot.index(net))  # staggered: keeps the gap in the slope
    if SLIM and net == "GND":  # wide, and the lowest: turns a little later than its neighbour
        u2 += 0.05
    end = ARM_OUT if w == W else ARM_OUT - 0.5  # the router counts on thin lines where the lanes enter the tab
    tr(net, layer, [*pts, (u2, s), (u2 + d, t), (end, t)] if d > 1e-6 else [*pts, (end, t)], w)
    if end < ARM_OUT:
        tr(net, layer, [(end, t), (ARM_OUT, t)])


if SLIM:
    slimgrid.draw(sys.modules[__name__])
# returns of the 7 tip rows: via in the ring's corner, down between the columns on the bottom, up again under row 0
for k in range(1, 1 if SLIM else 8):
    i, b, sv = NR - k, U0 + k * PX, S0 - 0.30  # leftmost return = top row
    via(f"R{i}", b, row(i) + 0.30)
    tr(f"R{i}", "B", [(b, row(i) + 0.30), (b, sv)])
    via(f"R{i}", b, sv)
    h = sv if k == 7 else sv - 0.35 - 0.2 * (6 - k)
    to_arm(f"R{i}", "F", [(b, sv), (b, h), (4.9, h)] if k < 7 else [(b, sv), (4.9, sv)])
for i in range(4):
    c = slimgrid.exit_(i) if SLIM else row(i) + PZ / 2
    d = LANES[f"R{i}"][1]
    tr(f"R{i}", "F", [(-U0, c), (TURN, c), (TURN + abs(c - d), d), (ARM_OUT, d)])
    if SLIM:  # twice as wide round the side bend: they are bare up to its start, where strain collects
        tr(f"R{i}", "F", [(4.65, c), (TURN - 0.1, c)], 0.2)
for j in range(NC):
    c, h = slimgrid.col(j) if SLIM else U0 + (j + 0.5) * PX, S0 - 0.60 - 0.2 * (NC - 1 - j)
    if SLIM:
        tr(f"C{j}", "B", [(c, slimgrid.cen(0)), (c, h)], 0.10)
    else:
        tr(f"C{j}", "B", [(c, row(NR - 1) + PZ / 2), (c, h)], 0.10)
    to_arm(f"C{j}", "B", [(c, h), (4.9, h)])
# --- Hall section nets through the U-bend (top layer only in the bend)
SH = 5.0 + DH - (0.35 if SLIM else 0)  # s where the bend ends
SB = Z_BASE - 7.8  # the sheet's own move
to_arm("+3V3", "F", [(1.8, SH), (1.8, 8.17 + SB), (4.9, 8.17 + SB)], 0.13)
to_arm("SCL", "F", [(0.6, SH), (0.6, 8.40 + SB), (4.9, 8.40 + SB)])
to_arm("SDA", "F", [(-0.6, SH), (-0.6, 8.60 + SB), (4.9, 8.60 + SB)])
via("GND", -1.8, 8.05 + SB)
to_arm("GND", "B", [(-1.8, 8.05 + SB), (-1.65, 8.2 + SB), (4.9, 8.2 + SB)], 0.2)

# Hall section. 4 x TLE493D-W2B6 (TSOP6), long side along x. Pin 1 SCL, 2 GND, 3 GND, 4 VDD, 5 GND, 6 SDA.
# Chip turned 0: pins 1-3 along the lower edge (small s), left to right; 180 on the -x side: pins 3/4 always outward.
# Each chip's vias sit under its body. Buses on the back, along s: SDA (inner), SCL, 3V3 (outer).
HX, OUT = P.CHIP_X, 0.95
SDA_X, SCL_X, VDD_X, SMALL_X = HX - OUT, HX - 0.5, HX + OUT, P.SMALL[0][0]
parts = []


def hs(z):
    return HALL_S - z


S_SDA, S_SCL, S_VDD = 4.25 + DH, 3.78 + DH, 3.40 + DH  # cross links between the bend and the chips (they pass under the joint pad)
S_LO, S_HI = hs(P.CHIP_Z[1]), hs(P.CHIP_Z[0])
tr("SDA", "F", [(-SDA_X, SH), (-SDA_X, S_SDA)] if abs(SDA_X - 0.6) < 1e-6 else [(-0.6, SH), (-0.6, S_SDA + 0.1), (-SDA_X, S_SDA)], 0.13)
via("SDA", -SDA_X, S_SDA)
tr("SCL", "F", [(0.6, SH), (0.6, S_SCL)], 0.13)
tr("SCL", "F", [(-SCL_X, S_SCL), (SCL_X, S_SCL)], 0.13)
tr("+3V3", "F", [(1.8, SH), (1.8, S_VDD)], 0.2)
tr("+3V3", "F", [(-SMALL_X, S_VDD), (SMALL_X, S_VDD)], 0.15)
tr("GND", "F", [(-1.8, 8.05 + SB), (-1.8, 3.82 + DH)], 0.25)
via("GND", -1.8, 3.82 + DH)
for g in (1, -1):
    # own via of this column's 3V3 bus. +x: reached through pin 4 of the upper chip
    lo, hi = S_LO + g * 0.4, S_HI + g * 0.4
    tr("SDA", "B", [(g * SDA_X, S_SDA), (g * SDA_X, lo)], 0.13)
    via("SCL", g * SCL_X, S_SCL)
    tr("SCL", "B", [(g * SCL_X, S_SCL), (g * SCL_X, S_LO - g * 0.4)], 0.13)
    if g > 0:
        tr("+3V3", "F", [(VDD_X, S_VDD), (VDD_X, S_HI + 1.325)], 0.2)
    else:
        via("+3V3", -VDD_X, S_VDD)
    tr("+3V3", "B", [(g * VDD_X, hi if g > 0 else S_VDD), (g * VDD_X, lo)], 0.2)
tr("SDA", "B", [(-SDA_X, S_SDA), (SDA_X, S_SDA)], 0.13)
n = 0
for x, z, rot in P.CHIPS_AT:
    n += 1
    g, y = 1 if rot == 0 else -1, hs(z)
    q = lambda a, b: (x + g * a, y + g * b)  # noqa: B023, E731  chip frame -> board
    parts.append(dict(ref=f"U{n}", fp="TSOP6", at=[round(x, 3), round(y, 3)], rot=rot, value=f"TLE493DW2B6A{n - 1}HTSA1",
                      nets={"1": "SCL", "2": "GND", "3": "GND", "4": "+3V3", "5": "GND", "6": "SDA"}))  # fmt: skip
    tr("SCL", "F", [q(-OUT, -1.325), q(-OUT, -0.8), q(-0.5, -0.4)], 0.13)
    via("SCL", *q(-0.5, -0.4))
    tr("SDA", "F", [q(-OUT, 1.325), q(-OUT, 0.4)], 0.13)
    via("SDA", *q(-OUT, 0.4))
    tr("+3V3", "F", [q(OUT, 1.325), q(OUT, 0.4)], 0.2)
    via("+3V3", *q(OUT, 0.4))
    tr("GND", "F", [q(0, 1.325), q(0, -1.325), q(OUT, -1.325)], 0.2)
    via("GND", *q(0.22, 0))
    # 100 nF beside the body, between pins 4 (3V3) and 3 (GND)
    cs = y + g * 0.3
    parts.append(dict(ref=f"C{n}", fp="C0402", at=[round(g * SMALL_X, 3), round(cs, 3)], rot=270 if g > 0 else 90, value="100nF 0402 X7R", nets={"1": "+3V3", "2": "GND"}))
    tr("+3V3", "F", [q(OUT, 1.325), q(SMALL_X - HX - 0.35, 1.325), (g * SMALL_X, cs + g * 0.48)], 0.2)
    tr("GND", "F", [(g * SMALL_X, cs - g * 0.48), (g * SMALL_X, y - g * 1.0), q(OUT, -1.325)], 0.2)
# I2C pull-ups at the joint end, outside the joint pad: pad 1 = signal (up), pad 2 = 3V3
SR = 3.65 + DH
for ref, net, g, s0 in (("R1", "SCL", 1, S_SCL), ("R2", "SDA", -1, S_SDA)):
    parts.append(dict(ref=ref, fp="R0402", at=[g * SMALL_X, SR], rot=270, value="1.5k 0402 1%", nets={"1": net, "2": "+3V3"}))
    tr(net, "B", [(g * (SCL_X if g > 0 else SDA_X), s0), (g * 2.55, s0)], 0.13)
    via(net, g * 2.55, s0)
    tr(net, "F", [(g * 2.55, s0), (g * (2.55 + abs(SR + 0.48 - s0)), SR + 0.48), (g * SMALL_X, SR + 0.48)], 0.13)


def outline():
    """Flat outline with every corner rounded (0.4): inner corners of a flex tear if they are sharp."""
    from shapely.geometry import Polygon

    h, z1, a0, a1 = P.SHEET["half"], P.SHEET["z1"], P.ARM_Z[0], P.ARM_Z[1]
    z0, b, e, c = P.SHEET["z0"], P.BEND["half"], hs(P.BOARD[2]), CONN
    w, tl, tr_, tz = P.BOARD[0] / 2, *TONGUE
    top = hs(P.Z_SHELL)  # the Hall section is full width up to the shell's open end
    assert a0 == TAB_S[0]
    climb = [(TURN + 2.0, z0), (TURN + 2.0 + a0 - z0, a0)] if SLIM else []
    st = (slimgrid.exit_(3) if SLIM else row(3) + PZ / 2) + 0.4  # the strip's root is as wide as the lines it takes over
    p = [(-h, z1), (-h, z0), (-b, z0), (-b, top), (-w, top), (-w, e), (w, e), (w, top), (b, top), (b, z0), *climb,
         (TC + tl, a0), (TC - TAIL_HALF, c["s"][1] + 2), (TC - c["half"], c["s"][1]), (TC - c["half"], c["s"][0]), (TC + c["half"], c["s"][0]),
         (TC + c["half"], c["s"][1]), (TC + TAIL_HALF, c["s"][1] + 2), (TC + TAIL_HALF, tz - 2.6), (TC + tr_, tz - 0.85), (TAB_U + TAB_W, TAB_S[1]),
         (TAB_U, TAB_S[1]), (TAB_U, a1), *([(TURN + 0.2 + st - a1, a1), (TURN + 0.2, st), (h, st)] if SLIM else [(9.4, a1), (h, a1 + 4.4)]), (h, z1)]  # fmt: skip
    q = Polygon(p).buffer(-0.3).buffer(0.6).buffer(-0.3)
    if SLIM:
        q = slimgrid.shape(q, h, st)
    assert q.geom_type == "Polygon" and not q.interiors
    return [[round(x, 4), round(y, 4)] for x, y in q.exterior.coords[:-1]]


# --- tab: parts
UP = 0.2  # everything above the lines is this much higher than in the first layout: room for the wire pads
MCU_U, MCU_S, IMU_S = 0.1, 13.60 + UP, 20.42 + UP
R3_AT = (1.7, 9.5)  # series resistor in TX, right above its wire pad
ROW_ORDER = [3, 2, 1, 0, 4, 5, 6, 7, 8, 9, 10]  # row on each pin of ROWP: highest lane in the arm = first pin met
pin = {3: "+3V3", 4: "GND", 1: "INT_IMU", 2: "NC2", 5: "NRST", 18: "TX", 19: "RX", 27: "SDA", 28: "SCL"}
# column j on pin COLP[j] (ADC inputs 8-4, 2-0). Never a pull-down on PA3 (pin 9): older ROM bootloaders then hang
COLP, ROWP = [14, 13, 12, 11, 10, 8, 7, 6], [9, 15, 16, 17, 20, 21, 22, 23, 24, 25, 26]


def part(ref, fp, u, s, rot, value, nets):
    parts.append(dict(ref=ref, fp=fp, at=[round(TC + u, 3), s], rot=rot, value=value, nets=nets))


# --- grid router (PathFinder: all nets routed again and again, shared cells get dearer until nobody shares)
RES = 0.05
RU, RS = (TAB_U - 0.1, TAB_U + TAB_W), (TAB_S[0] - 0.6, TAB_S[1])
NU, NS = round((RU[1] - RU[0]) / RES) + 1, round((RS[1] - RS[0]) / RES) + 1

if __name__ == "__main__":
    import tabroute

    t0 = time.time()
    kw = dict(a.split("=") for a in sys.argv[1:])
    kw = {k: v if k == "out" else float(v) if k in ("via_cost", "growth", "limit", "hard", "hardv", "soft") else int(v) for k, v in kw.items()}
    out = tabroute.run(sys.modules["__main__"], **kw)
    print(f"layout {time.time() - t0:.0f} s", kw, out)
