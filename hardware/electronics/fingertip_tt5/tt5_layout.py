"""TT5 flex layout: every part position, track, via and outline point, in the developed frame (x, u), mm.

Pure Python (no KiCad import), so it can be read, plotted and tested anywhere. gen_tt5.py turns it into the
KiCad board. Frames: see tt5_geometry.py. Layer roles:
- F.Cu (component side, faces the skin): chip pads, short escapes, the 3V3 net (a ring round every chip,
  joined by links), the 0402 caps, GND pour.
- B.Cu (stiffener side, faces the core): the SDA and SCL trees (they also run under the chips), GND pour,
  GND vias from every chip's exposed pad.
- Neck (bend zone): F = 3V3; B = SDA, SCL, GND, side by side, never on top of each other; no vias.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import tt5_geometry as G
from tt5_libs import QFN_PAD_C, QFN_PAD_OUT

# ------------------------------------------------------------------------------------------------
# rules (JLCPCB 2-layer flex, conservative) and widths
# ------------------------------------------------------------------------------------------------
CLEARANCE = 0.10
TRACK_MIN = 0.10
W_SIG = 0.15
W_PWR = 0.20
W_NECK_PWR = 0.25
W_NECK = 0.20
W_STUB = 0.20
VIA_D, VIA_DRILL = 0.55, 0.30
ZONE_CLEARANCE = 0.15
ZONE_MIN_W = 0.15
SCREW_KEEPOUT_R = 1.65  # F copper keep-out round the M1.6 head (head r 1.5)

NETS = ("GND", "+3V3", "SDA", "SCL")

# ------------------------------------------------------------------------------------------------
# chips
# ------------------------------------------------------------------------------------------------
TIP_U = G.U_TIP_CHIP


@dataclass
class Chip:
    ref: str
    name: str  # params.py taxel name
    addr: int
    x: float
    u: float
    rot: int  # 0 or 180 (pins 5-8 face the nearest board edge)
    a1: int
    a0: int
    cap_variant: str  # "A": pad1 over pin 15, pad2 + via toward local +x; "B": mirrored
    cap_ref: str
    part: str
    sda_via: bool = True
    scl_via: bool = True

    def g(self, lx: float, ly: float) -> tuple[float, float]:
        """Footprint-local (KiCad, y down) -> developed (x, u)."""
        if self.rot == 0:
            dx, dy = lx, ly
        elif self.rot == 180:
            dx, dy = -lx, -ly
        else:
            raise ValueError(self.rot)
        return (self.x + dx, self.u - dy)


def _addr_pins(addr: int) -> tuple[int, int]:
    return (addr >> 1) & 1, addr & 1


def make_chips() -> list[Chip]:
    a = G.P.CHIP_ADDR
    pc = G.PAD_CHIPS
    spec = [  # ref, taxel, rot, cap variant, part, cap ref
        ("U1", "pad_dist_r", 180, "B", "MLX90393SLW-ABA-011-RE", "C1"),
        ("U2", "pad_dist_l", 180, "A", "MLX90393SLW-ABA-011-RE", "C2"),
        ("U3", "pad_prox_r", 0, "A", "MLX90393SLW-ABA-011-RE", "C3"),
        ("U4", "pad_prox_l", 0, "B", "MLX90393SLW-ABA-011-RE", "C4"),
    ]
    chips = []
    for ref, name, rot, cv, part, cref in spec:
        addr = a[name]
        if not 0x0C <= addr <= 0x0F:
            raise ValueError(
                f"{name}: pad chips are MLX90393-011 (0x0C-0x0F), params says {addr:#x}"
            )
        a1, a0 = _addr_pins(addr - 0x0C)
        x, z = pc[name]
        chips.append(Chip(ref, name, addr, x, z, rot, a1, a0, cv, cref, part))
    if a["tip"] != 0x10:
        raise ValueError("tip chip is MLX90393-012 with A1 = A0 = 0 (0x10)")
    chips.append(Chip("U5", "tip", 0x10, 0.0, TIP_U, 0, 0, 0, "A", "C5", "MLX90393ELW-ABA-012-RE"))
    # U3's SCL joins the F trunk directly
    for c in chips:
        if c.ref == "U3":
            c.scl_via = False
    return chips


CHIPS = make_chips()
BY_REF = {c.ref: c for c in CHIPS}

# Footprint-local template (KiCad axes, y down; QFN pin 1 top left, pins 5-8 along the bottom)
R_RING = 1.95  # 3V3 ring offset from the chip centre (pad toes at 1.70)
Y_CORNER_ESC = 1.45  # corner escape line of pins 5 and 8
L_SDA_VIA = (-2.10, 1.30)
L_SCL_VIA = (-2.05, 0.30)
CAP_Y = -2.50
CAP_PITCH = 0.48  # 0402 pad offset
CAP_VARIANTS = {  # (cap centre x, relative rotation, GND via x); pad1 = 3V3
    "A": (0.23, 0, 1.40),
    "B": (0.22, 180, -0.95),
}


def qfn_pad(n: int) -> tuple[float, float]:
    k = (n - 1) % 4
    off = -0.75 + 0.5 * k
    if n <= 4:
        return (-QFN_PAD_C, off)
    if n <= 8:
        return (off, QFN_PAD_C)
    if n <= 12:
        return (QFN_PAD_C, -off)
    return (-off, -QFN_PAD_C)


def chip_pin_nets(c: Chip) -> dict[str, str]:
    """Pad number -> net ('' = no connection)."""
    nets = {
        "1": "",  # INT: polled, not used
        "2": "+3V3",  # MS/CS high = I2C
        "3": "SCL",
        "4": "GND",  # N/C to ground (datasheet section 7)
        "5": "SDA",
        "6": "",  # MISO floating in I2C mode
        "7": "",  # INT/TRIG not used
        "8": "+3V3",  # VDD_IO
        "9": "GND",
        "10": "GND",
        "11": "+3V3" if c.a1 else "GND",
        "12": "+3V3" if c.a0 else "GND",
        "13": "GND",
        "14": "GND",
        "15": "+3V3",
        "16": "GND",
        "17": "GND",  # exposed pad
    }
    return nets


# ------------------------------------------------------------------------------------------------
# board items
# ------------------------------------------------------------------------------------------------
@dataclass
class Track:
    layer: str  # "F" or "B"
    net: str
    width: float
    pts: list  # [(x, u), ...]


@dataclass
class Via:
    net: str
    x: float
    u: float


@dataclass
class Part:
    ref: str
    fp: str  # lib:footprint
    x: float
    u: float
    rot: float
    value: str
    pads: dict = field(default_factory=dict)  # pad -> net
    lcsc: str = ""
    mpn: str = ""


tracks: list[Track] = []
vias: list[Via] = []
parts: list[Part] = []


def T(layer, net, width, *pts):
    tracks.append(Track(layer, net, width, list(pts)))


def V(net, x, u):
    vias.append(Via(net, x, u))


def chip_items(c: Chip) -> None:
    g = c.g
    nets = chip_pin_nets(c)
    parts.append(
        Part(
            c.ref,
            "tt5:MLX90393_QFN-16-1EP_3x3mm_P0.5mm_EP1.675mm",
            c.x,
            c.u,
            c.rot,
            c.part,
            nets,
            lcsc={"MLX90393SLW-ABA-011-RE": "C2649492", "MLX90393ELW-ABA-012-RE": "C3716135"}[
                c.part
            ],
            mpn=c.part,
        )
    )
    # GND stubs to the exposed pad
    for n, net in nets.items():
        if net == "GND" and n != "17":
            px, py = qfn_pad(int(n))
            # straight inward along the pad axis
            if abs(px) > abs(py):
                ix, iy = (math.copysign(0.45, px), py)
            else:
                ix, iy = (px, math.copysign(0.45, py))
            T("F", "GND", W_STUB, g(px, py), g(ix, iy))
    V("GND", *g(0.0, 0.0))  # exposed-pad via to the B.Cu GND pour
    # 3V3 ring: pin 8 corner escape -> right side -> top -> left side -> pin 2
    r = R_RING
    p8 = qfn_pad(8)
    p2 = qfn_pad(2)
    T(
        "F",
        "+3V3",
        W_PWR,
        g(*p8),
        g(p8[0], Y_CORNER_ESC),
        g(r, Y_CORNER_ESC),
        g(r, -r),
        g(-r, -r),
        g(-r, p2[1]),
        g(*p2),
    )
    p15 = qfn_pad(15)
    T("F", "+3V3", W_PWR, g(*p15), g(p15[0], -r))
    for n in ("11", "12"):
        if nets[n] == "+3V3":
            px, py = qfn_pad(int(n))
            T("F", "+3V3", W_PWR, g(px, py), g(r, py))
    # SCL escape
    p3 = qfn_pad(3)
    if c.scl_via:
        T("F", "SCL", W_SIG, g(*p3), g(-QFN_PAD_OUT - 0.05, p3[1]), g(*L_SCL_VIA))
        V("SCL", *g(*L_SCL_VIA))
    # SDA corner escape
    p5 = qfn_pad(5)
    if c.sda_via:
        T(
            "F",
            "SDA",
            W_SIG,
            g(*p5),
            g(p5[0], Y_CORNER_ESC),
            g(L_SDA_VIA[0] + 0.30, Y_CORNER_ESC),
            g(*L_SDA_VIA),
        )
        V("SDA", *g(*L_SDA_VIA))
    # decoupling cap
    cx, crot, vx = CAP_VARIANTS[c.cap_variant]
    p1x = cx - CAP_PITCH if crot == 0 else cx + CAP_PITCH
    p2x = cx + CAP_PITCH if crot == 0 else cx - CAP_PITCH
    cg = g(cx, CAP_Y)
    parts.append(
        Part(
            c.cap_ref,
            "tt5:C_0402_1005Metric",
            cg[0],
            cg[1],
            (c.rot + crot) % 360,
            "100nF",
            {"1": "+3V3", "2": "GND"},
            lcsc="C1525",
            mpn="CL05B104KO5NNNC",
        )
    )
    T("F", "+3V3", W_PWR, g(p1x, CAP_Y), g(p1x, -r))
    T("F", "GND", W_PWR, g(p2x, CAP_Y), g(vx, CAP_Y))
    V("GND", *g(vx, CAP_Y))


for _c in CHIPS:
    chip_items(_c)

U1, U2, U3, U4, U5 = (BY_REF[k] for k in ("U1", "U2", "U3", "U4", "U5"))


def ring_pt(c: Chip, lx, ly):
    return c.g(lx, ly)


# ------------------------------------------------------------------------------------------------
# tail pads (2 x 2): TL = GND, TR = SCL (F.Cu); BL = 3V3, BR = SDA (via in pad -> B.Cu)
# ------------------------------------------------------------------------------------------------
TAIL_ROW_TOP = (
    G.TAIL_U0 + G.COPPER_EDGE + 0.45 + 1.10
)  # pad centres: bottom row 0.3 + 0.45 off the tail end
TAIL_ROW_BOT = G.TAIL_U0 + G.COPPER_EDGE + 0.45
TAIL_X = 0.375
TAIL_CENTRE = (0.0, (TAIL_ROW_TOP + TAIL_ROW_BOT) / 2)
TAIL_NETS = {"1": "GND", "2": "SCL", "3": "+3V3", "4": "SDA"}
parts.append(
    Part("J1", "tt5:TT5_TailPads_2x2", TAIL_CENTRE[0], TAIL_CENTRE[1], 0, "TAIL", dict(TAIL_NETS))
)
TL, TR = (-TAIL_X, TAIL_ROW_TOP), (TAIL_X, TAIL_ROW_TOP)
BL, BR = (-TAIL_X, TAIL_ROW_BOT), (TAIL_X, TAIL_ROW_BOT)
V("+3V3", *BL)
V("SDA", *BR)

# bulk cap (1 uF) in the upper centre, between U2's and U1's rings (above the screw keep-out)
C6_POS = (-0.20, 15.90)
parts.append(
    Part("C6", "tt5:C_0402_1005Metric", *C6_POS, 90, "1uF", {"1": "+3V3", "2": "GND"}, "C52923", "CL05A105KA5NQNC")
)

# screw hole
parts.append(
    Part("H1", "tt5:TT5_Hole_M1.6", SCREW_X := G.SCREW[0], SCREW_U := G.SCREW[1], 0, "M1.6", {})
)

# ------------------------------------------------------------------------------------------------
# global routing
# ------------------------------------------------------------------------------------------------
R = R_RING
# --- F.Cu 3V3 tree
V_T3 = (-0.45, 8.65)
V("+3V3", *V_T3)
T("B", "+3V3", W_PWR, BL, (-0.45, BL[1] + 0.5), V_T3)
T("F", "+3V3", W_PWR, V_T3, U4.g(R, Y_CORNER_ESC))  # into U4's ring corner
# bottom bar U4 ring (right side) <-> U3 ring (left side), below the screw keep-out
U_BAR = 11.10
T("F", "+3V3", W_PWR, (U4.x + R, U_BAR), (U3.x - R, U_BAR))
# left link U4 ring top-left corner -> U2 ring corner; right link U3 -> U1
T("F", "+3V3", W_PWR, U4.g(-R, -R), (U4.x - R, U2.u - R))
T("F", "+3V3", W_PWR, U3.g(R, -R), (U3.x + R, U1.u - R))
# neck 3V3: from U1's pin-8 escape line to U5's pin-8 escape line
X_NECK_3V3 = 1.40
T(
    "F",
    "+3V3",
    W_NECK_PWR,
    (X_NECK_3V3, U1.g(0, Y_CORNER_ESC)[1]),
    (X_NECK_3V3, U5.g(0, Y_CORNER_ESC)[1]),
)
# bulk cap C6: pad 1 (lower u) to U1's ring, pad 2 to the GND stitching via V_G2
T("F", "+3V3", W_PWR, (C6_POS[0], C6_POS[1] - CAP_PITCH), (C6_POS[0], 15.55), (U1.x - R, 15.55))

# --- F.Cu tail GND and SCL trunk
V_G1 = (-0.40, 9.80)
V("GND", *V_G1)
T("F", "GND", W_SIG, TL, (TL[0], TL[1] + 0.60), (0.025, TL[1] + 1.00), (0.025, 9.40), V_G1)
V_SCLX = (0.25, 10.50)
V("SCL", *V_SCLX)
U3_P3 = U3.g(*qfn_pad(3))
T(
    "F",
    "SCL",
    W_SIG,
    TR,
    (TR[0], TR[1] + 0.60),
    (0.30, TR[1] + 0.75),
    (0.30, U3_P3[1]),
    (0.30, 10.20),
    V_SCLX,
)
T("F", "SCL", W_SIG, (0.30, U3_P3[1]), U3_P3)

# --- B.Cu SDA tree
U_SDA_LOW = 9.15  # left branch under U4
U_SDA_LOW_R = 8.45  # right branch under U3
X_COL = 5.55  # outer columns
U_SDA_TOP = 17.60  # top-left lane under U2's distal pins
sda_u3 = U3.g(*L_SDA_VIA)
sda_u4 = U4.g(*L_SDA_VIA)
sda_u1 = U1.g(*L_SDA_VIA)
sda_u2 = U2.g(*L_SDA_VIA)
sda_u5 = U5.g(*L_SDA_VIA)
T("B", "SDA", W_SIG, BR, (BR[0], U_SDA_LOW))
T("B", "SDA", W_SIG, (BR[0], U_SDA_LOW_R), (sda_u3[0] - 0.30, sda_u3[1]), sda_u3)
T(
    "B",
    "SDA",
    W_SIG,
    sda_u3,
    (sda_u3[0] + 0.40, U_SDA_LOW_R),
    (X_COL, U_SDA_LOW_R),
    (X_COL, sda_u1[1] - 0.30),
    sda_u1,
)
T(
    "B",
    "SDA",
    W_SIG,
    (BR[0], U_SDA_LOW),
    (-X_COL, U_SDA_LOW),
    (-X_COL, U_SDA_TOP),
    (sda_u2[0] - 0.30, U_SDA_TOP),
    sda_u2,
)
T("B", "SDA", W_SIG, (sda_u4[0], U_SDA_LOW), sda_u4)
X_NECK_SDA = sda_u2[0]  # -0.90
T(
    "B",
    "SDA",
    W_NECK,
    sda_u2,
    (X_NECK_SDA, G.U_TIP_BOARD0 + 0.20),
    (sda_u5[0] + 0.30, sda_u5[1]),
    sda_u5,
)

# --- B.Cu SCL tree
X_NECK_SCL = -0.30
X_SCL_UP = -1.35
U_SCL_LEFT = 13.00
X_SCL_DOWN = -4.60
U_SCL_RIGHT = 16.75
scl_u4 = U4.g(*L_SCL_VIA)
scl_u2 = U2.g(*L_SCL_VIA)
scl_u1 = U1.g(*L_SCL_VIA)
scl_u5 = U5.g(*L_SCL_VIA)
T("B", "SCL", W_SIG, V_SCLX, (X_SCL_UP, 11.60), (X_SCL_UP, U_SCL_LEFT), (X_SCL_UP, 15.60), scl_u2)
T("B", "SCL", W_SIG, (X_SCL_UP, U_SCL_LEFT), (X_SCL_DOWN, U_SCL_LEFT), (X_SCL_DOWN, 10.30), scl_u4)
T("B", "SCL", W_SIG, scl_u2, (X_NECK_SCL, U_SCL_RIGHT))
T("B", "SCL", W_SIG, (X_NECK_SCL, U_SCL_RIGHT), (scl_u1[0] - 0.50, U_SCL_RIGHT), scl_u1)
T(
    "B",
    "SCL",
    W_NECK,
    (X_NECK_SCL, U_SCL_RIGHT),
    (X_NECK_SCL, G.U_TIP_BOARD0 + 0.95),
    (scl_u5[0] + 0.30, scl_u5[1]),
    scl_u5,
)

# --- B.Cu GND in the neck, F/B stitching
X_NECK_GND = 0.40
V_G2 = (X_NECK_GND, 17.30)
V("GND", *V_G2)
T("B", "GND", W_NECK, V_G2, (X_NECK_GND, G.U_TIP_BOARD0 + 0.60))
T("F", "GND", W_PWR, (C6_POS[0], C6_POS[1] + CAP_PITCH), (X_NECK_GND, 16.90), V_G2)
V_G5 = (0.55, 14.95)
V("GND", *V_G5)


def _seg_dist(p, a, b) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def chamfer_round_screw(margin: float = 0.05) -> None:
    """Cut the F.Cu corners (the inner ring corners of U1..U4) that poke into the screw-head keep-out."""
    centre = (SCREW_X, SCREW_U)
    for t in tracks:
        if t.layer != "F":
            continue
        need = SCREW_KEEPOUT_R + t.width / 2 + margin
        pts = list(t.pts)
        out = [pts[0]]
        for i in range(1, len(pts) - 1):
            p = pts[i]
            if math.dist(p, centre) >= need:
                out.append(p)
                continue
            a_prev, a_next = pts[i - 1], pts[i + 1]
            for k in range(1, 200):
                a = 0.02 * k
                q0 = tuple(p[j] + (a_prev[j] - p[j]) * a / math.dist(p, a_prev) for j in (0, 1))
                q1 = tuple(p[j] + (a_next[j] - p[j]) * a / math.dist(p, a_next) for j in (0, 1))
                if _seg_dist(centre, q0, q1) >= need:
                    break
            out += [q0, q1]
        out.append(pts[-1])
        t.pts = out
        for a, b in zip(out, out[1:]):
            if _seg_dist(centre, a, b) < need - 1e-9:
                raise ValueError(f"{t.net} track crosses the screw keep-out at {a}->{b}")


chamfer_round_screw()


def outline() -> list[tuple]:
    """Board outline as a closed list of (x, u, r): corner points with their round radius (r < 0 = inside
    corner, a fillet that adds material; r > 0 = outside corner)."""
    a = G
    return [
        (-a.TAIL_HALF_W, a.TAIL_U0, a.CORNER_R),
        (a.TAIL_HALF_W, a.TAIL_U0, a.CORNER_R),
        (a.TAIL_HALF_W, a.PAD_Z0, -a.FILLET_TAIL),
        (a.PAD_HALF_W, a.PAD_Z0, a.CORNER_R),
        (a.PAD_HALF_W, a.PAD_Z1, a.CORNER_R),
        (a.NECK_HALF_W, a.PAD_Z1, -a.FILLET_NECK),
        (a.NECK_HALF_W, a.U_TIP_BOARD0, -a.FILLET_NECK),
        (a.TIP_HALF_W, a.U_TIP_BOARD0, a.CORNER_R),
        (a.TIP_HALF_W, a.U_TIP_BOARD1, a.CORNER_R),
        (-a.TIP_HALF_W, a.U_TIP_BOARD1, a.CORNER_R),
        (-a.TIP_HALF_W, a.U_TIP_BOARD0, a.CORNER_R),
        (-a.NECK_HALF_W, a.U_TIP_BOARD0, -a.FILLET_NECK),
        (-a.NECK_HALF_W, a.PAD_Z1, -a.FILLET_NECK),
        (-a.PAD_HALF_W, a.PAD_Z1, a.CORNER_R),
        (-a.PAD_HALF_W, a.PAD_Z0, a.CORNER_R),
        (-a.TAIL_HALF_W, a.PAD_Z0, -a.FILLET_TAIL),
    ]


def outline_segments() -> list[tuple]:
    """('line', p0, p1) and ('arc', p0, mid, p1) in (x, u), with all corners rounded (axis-aligned corners)."""
    pts = outline()
    n = len(pts)
    corners = []
    for i in range(n):
        x, u, r = pts[i]
        px, pu, _ = pts[i - 1]
        nx, nu, _ = pts[(i + 1) % n]
        rr = abs(r)
        din = _unit(x - px, u - pu)
        dout = _unit(nx - x, nu - u)
        a = (x - din[0] * rr, u - din[1] * rr)
        b = (x + dout[0] * rr, u + dout[1] * rr)
        # arc centre: from a, perpendicular toward the inside of the turn
        c = (a[0] + dout[0] * rr, a[1] + dout[1] * rr)
        m = (c[0] + (x - c[0]) * 0, c[1])  # placeholder, computed below
        v = (x - c[0], u - c[1])
        lv = math.hypot(*v)
        m = (c[0] + v[0] / lv * rr, c[1] + v[1] / lv * rr)
        corners.append((a, m, b))
    segs = []
    for i in range(n):
        a, m, b = corners[i]
        segs.append(("arc", a, m, b))
        segs.append(("line", b, corners[(i + 1) % n][0]))
    return segs


def _unit(dx, du):
    L = math.hypot(dx, du)
    return (dx / L, du / L)


def stiffeners() -> list[list[tuple]]:
    """FR4 stiffener outlines (x, u), inset 0.1 from the board edge (stiffener on the B side)."""
    i = 0.10
    a = G
    pad = [
        (-a.TAIL_HALF_W + i, a.TAIL_U0 + i),
        (a.TAIL_HALF_W - i, a.TAIL_U0 + i),
        (a.TAIL_HALF_W - i, a.PAD_Z0 + i),
        (a.PAD_HALF_W - i, a.PAD_Z0 + i),
        (a.PAD_HALF_W - i, a.STIFF_PAD_Z1),
        (-a.PAD_HALF_W + i, a.STIFF_PAD_Z1),
        (-a.PAD_HALF_W + i, a.PAD_Z0 + i),
        (-a.TAIL_HALF_W + i, a.PAD_Z0 + i),
    ]
    tip = [
        (-a.TIP_HALF_W + i, a.U_TIP_STIFF0),
        (a.TIP_HALF_W - i, a.U_TIP_STIFF0),
        (a.TIP_HALF_W - i, a.U_TIP_BOARD1 - i),
        (-a.TIP_HALF_W + i, a.U_TIP_BOARD1 - i),
    ]
    return [pad, tip]


STIFF_HOLE_D = 2.2  # stiffener clearance round the screw


def summary() -> dict:
    return dict(
        flat_size=(2 * G.PAD_HALF_W, G.U_TIP_BOARD1 - G.TAIL_U0),
        n_tracks=len(tracks),
        n_vias=len(vias),
        parts=[p.ref for p in parts],
    )


if __name__ == "__main__":
    print(summary())
    for c in CHIPS:
        print(c.ref, c.name, hex(c.addr), (c.x, round(c.u, 3)), c.rot, "A1A0", c.a1, c.a0)
