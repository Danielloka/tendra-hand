"""TT6 MCU tab: parts, nets and a 2-layer grid router, in the fingertip frame (x, z), mm. Pure Python + numpy.

The tab is the stiffened flex section under the nail (TT6_SPEC rev 2, research/experiments/2026-12-15-dense-tactile-
tip/electronics/TT6_SPEC.md): 8 x 10.3 at z 9.0..19.3, components facing +y (out, toward the nail). It is drawn here
as its own small board with short stubs of the two arms, so its pin escape and routing can be checked by KiCad's DRC
before the whole flex is drawn (reviewers' request).

Board view: the tab is seen from its component side (+y), so KiCad X = 100 - x (fingertip +x on the LEFT), Y = 100 - z.
(This is also how the tab lies in the developed flex: the -x arm wraps round the -x side onto the back.)

Rules (JLCPCB 2-layer flex, 18 um Cu: 3.5/3.5 mil; extreme via 0.10/0.30 for 2 layers, extra cost): tracks 0.10 wide,
0.10 apart; vias 0.30 / 0.10; copper >= 0.30 from the outline, >= 0.25 from the NPTH screw holes (JLC: >= 0.20).
Rx (CapTIvate receive) copper never runs over or under Tx copper on the other layer (TT6_SPEC 1.5).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

# ------------------------------------------------------------------------------------------------
# geometry (TT6_SPEC rev 2, hardware/cad/fingertip/params.py)
# ------------------------------------------------------------------------------------------------
TAB_X = 4.0  # half width
TAB_Z = (9.0, 19.3)
ARM_NEG_Z = (9.5, 13.9)  # -x arm (CAP lines) where it meets the tab's -x edge
ARM_POS_Z = (11.4, 14.6)  # +x arm (digital, power)
STUB = 1.5  # arm stub drawn past the tab edge
HOLES = ((0.0, 10.2), (0.0, 18.1))
HOLE_D = 1.8
MCU = (0.0, 14.15)
TP_X = 3.2  # SBW test pads, in the +x corridor above the lanes

W = 0.10  # track width
CLR = 0.10  # clearance
VIA_D, VIA_DRILL = 0.30, 0.10
EDGE = 0.30  # copper to outline
HOLE_CLR = 0.25  # copper to NPTH
EP = 2.5  # exposed-pad copper (TI land 3.45; shrunk so the boxed-in pins can escape inward, reviewer B1)

# TI RHB0032E example board layout: 32 pads 0.25 x 0.6 on a 4.8 x 4.8 centre square, pitch 0.5
QFN_C, QFN_W, QFN_L, QFN_P = 2.4, 0.25, 0.6, 0.5

G = 0.05  # router grid
X0, Z0 = -TAB_X - STUB, TAB_Z[0]
NX = int(round(2 * (TAB_X + STUB) / G)) + 1
NZ = int(round((TAB_Z[1] - TAB_Z[0]) / G)) + 1


def ij(x: float, z: float) -> tuple[int, int]:
    return int(round((x - X0) / G)), int(round((z - Z0) / G))


def xz(i: int, j: int) -> tuple[float, float]:
    return round(X0 + i * G, 4), round(Z0 + j * G, 4)


# ------------------------------------------------------------------------------------------------
# MCU pins (MSP430FR2676 RHB, TT6_SPEC 1.1) and CapTIvate roles
# ------------------------------------------------------------------------------------------------
# Footprint frame (KiCad, y down, seen from the top): pin 1 top-left, counter-clockwise. On the board (X = -x),
# rotation 0 puts pin 1 at the fingertip's +x distal corner, pins 1-8 down the +x side, 9-16 along the proximal
# edge (+x -> -x), 17-24 up the -x side, 25-32 along the distal edge (-x -> +x).


def qfn_local(n: int) -> tuple[float, float, bool]:
    """(lx, ly, horizontal) of pad n in the footprint frame."""
    k = (n - 1) % 8
    off = -1.75 + 0.5 * k
    if n <= 8:
        return (-QFN_C, off, True)
    if n <= 16:
        return (off, QFN_C, False)
    if n <= 24:
        return (QFN_C, -off, True)
    return (-off, -QFN_C, False)


def qfn_pad(n: int) -> tuple[float, float, float, float]:
    """Pad n as (x0, x1, z0, z1) in the fingertip frame (footprint rotation 0 on the board)."""
    lx, ly, horiz = qfn_local(n)
    x, z = MCU[0] - lx, MCU[1] - ly
    hx, hz = (QFN_L / 2, QFN_W / 2) if horiz else (QFN_W / 2, QFN_L / 2)
    return (x - hx, x + hx, z - hz, z + hz)


# Roles, chosen so Rx and Tx never cross (projected on either layer) on the way to the -x arm:
#  - Rx 21, 23-26 go down the -x side on F, Rx 17-19 drop through ring vias and run straight out on B.
#  - Tx 14-16 fan out downward on F; Tx 12, 13, 27, 28 (boxed in by the screw holes) and 22 go through ring vias and
#    cross under the chip on B (under the GND exposed pad), out under the proximal Tx pads.
# Rx per block: CAP0 0, CAP1 3, CAP2 3, CAP3 2, so 3 x 8 = 24 scan slots per frame (TT6_SPEC rev 2 had 2 per block,
# 16 slots; PLAN: 16 x ~0.1 ms, so ~2.4 ms now, still well above the 200 Hz gate).
CAP = {12: "0.0", 13: "0.1", 14: "0.2", 15: "0.3", 16: "1.0", 17: "1.1", 18: "1.2", 19: "1.3",
       21: "2.0", 22: "2.1", 23: "2.2", 24: "2.3", 25: "3.0", 26: "3.1", 27: "3.2", 28: "3.3"}  # fmt: skip
RX_PINS = (17, 18, 19, 21, 23, 24, 25, 26)  # 21 (not 22) is Rx: its lane then passes no Tx pad toe
TX_PINS = (12, 13, 14, 15, 16, 22, 27, 28)

PIN_NET = {
    1: "RST", 2: "TEST", 3: "TXD", 4: "RXD", 5: "SDI", 6: "SPC", 7: "CS", 8: "SDO", 9: "SDA", 10: "SCL",
    20: "VREG", 31: "GND", 32: "+3V3", 33: "GND",
}  # fmt: skip
for _p in RX_PINS:
    PIN_NET[_p] = f"RX_CAP{CAP[_p]}"
for _p in TX_PINS:
    PIN_NET[_p] = f"TX_CAP{CAP[_p]}"
NC_PINS = (
    11,
    29,
    30,
)  # P2.2 (IMU INT1 dropped: the FIFO is polled), P2.0, P2.1 (spare, driven low)


def net_class(net: str) -> str:
    return "rx" if net.startswith("RX_") else "tx" if net.startswith("TX_") else "other"


# ------------------------------------------------------------------------------------------------
# parts
# ------------------------------------------------------------------------------------------------
@dataclass
class Pad:
    net: str
    rect: tuple[float, float, float, float]  # x0, x1, z0, z1
    layer: str = "F"


@dataclass
class Part:
    ref: str
    fp: str
    value: str
    x: float
    z: float
    rot: int  # KiCad orientation on the board (0 / 90)
    pads: dict[str, Pad] = field(default_factory=dict)
    lcsc: str = ""
    mpn: str = ""


# small-part land patterns (pad size, pad centre offset along the part): JLC-friendly, compact for the tab pockets
LANDS = {
    "0201": ((0.30, 0.30), 0.25),
    "0402": ((0.50, 0.55), 0.50),
    "0603": ((0.50, 0.70), 0.70),  # tight, so C2 keeps >= 0.15 from the nail-boss pocket walls
}


def passive(ref, size, value, x, z, along, nets, lcsc="", mpn="") -> Part:
    (pl, pw), off = LANDS[size]
    p = Part(ref, f"tt6:R_C_{size}_TT6", value, x, z, 0 if along == "x" else 90, lcsc=lcsc, mpn=mpn)
    for k, sgn in (("1", -1), ("2", 1)):
        if along == "x":  # footprint pad 1 at local -off -> board X - off -> fingertip x + off
            cx, cz = x - sgn * off, z
            rect = (cx - pl / 2, cx + pl / 2, cz - pw / 2, cz + pw / 2)
        else:  # rot 90: local (-off, 0) -> board (0, +off) -> fingertip z - off
            cx, cz = x, z + sgn * off
            rect = (cx - pw / 2, cx + pw / 2, cz - pl / 2, cz + pl / 2)
        p.pads[k] = Pad(nets[int(k) - 1], rect)
    return p


def make_parts() -> list[Part]:
    u = Part("U1", "tt6:MSP430FR2676_RHB_VQFN-32_EP2.5", "MSP430FR2676TRHBR", *MCU, 0,
             lcsc="C1338261", mpn="MSP430FR2676TRHBR")  # fmt: skip
    for n in range(1, 33):
        u.pads[str(n)] = Pad(PIN_NET.get(n, f"NC{n}"), qfn_pad(n))
    h = EP / 2
    u.pads["33"] = Pad("GND", (MCU[0] - h, MCU[0] + h, MCU[1] - h, MCU[1] + h))
    parts = [u]
    # distal +x pocket (x 1.5..3.75, z 17.2..19.0): DVCC 10 uF + 100 nF, RST pull-up and cap
    parts.append(passive("C2", "0603", "10uF", 2.6, 18.4, "x", ("+3V3", "GND")))
    parts.append(passive("C3", "0201", "100nF", 1.8, 17.55, "z", ("+3V3", "GND")))
    parts.append(passive("C4", "0201", "1nF", 2.4, 17.55, "z", ("RST", "GND")))
    parts.append(passive("R1", "0201", "47k", 3.05, 17.55, "z", ("RST", "+3V3")))
    # distal -x pocket (x -3.75..-1.5): VREG 1 uF
    parts.append(passive("C1", "0402", "1uF", -2.6, 18.3, "x", ("GND", "VREG")))
    # SBW test pads (pogo pins, 1.0 pitch), reached with the nail off; updates go over the UART BSL
    for ref, net, z in (("TP1", "TEST", 15.45), ("TP2", "RST", 16.45)):
        tp = Part(ref, "tt6:TestPoint_Pad_D0.6", net, TP_X, z, 0)
        tp.pads["1"] = Pad(net, (TP_X - 0.3, TP_X + 0.3, z - 0.3, z + 0.3))
        parts.append(tp)
    return parts


# ------------------------------------------------------------------------------------------------
# arm stubs: fixed straight lines from the tab edge to the stub's end (the "terminals" of the tab)
# ------------------------------------------------------------------------------------------------
@dataclass
class Line:
    net: str
    layer: str
    pts: list[tuple[float, float]]
    width: float = W


# arm slots: net -> (layer, z) where its line meets the tab edge. Planned so nothing crosses (see the roles above).
NEG_SLOTS = {  # -x arm: Rx group (F 5 + B 3, nothing stacked), GND guard both layers, Tx group (F 3 + B 5)
    26: ("F", 13.55), 25: ("F", 13.35), 24: ("F", 13.15), 23: ("F", 12.95), 21: ("F", 12.75),
    19: ("B", 12.55), 18: ("B", 12.35), 17: ("B", 12.15),
    16: ("F", 11.45), 15: ("F", 11.25), 14: ("F", 11.05),
    22: ("B", 11.45), 27: ("B", 11.25), 28: ("B", 11.05), 13: ("B", 10.85), 12: ("B", 10.65),
}  # fmt: skip
NEG_GND_Z, NEG_GND_W = 11.85, 0.30
# +x arm, one layer (F; its bend at the notch lip is R 0.66, single layer only), in the pins' order round the chip.
# 10 lines: SBW (RST, TEST) stays on the tab as test pads (12 lines don't fit the corridor beside the pin column).
POS_ORDER = ("GND", "SCL", "SDA", "SDO", "CS", "SPC", "SDI", "RXD", "TXD", "+3V3")
POS_Z0 = 12.05


def planned_lines() -> list[Line]:
    """Drawn, not routed: the corridors beside the pin columns, as nested L-shapes (lanes 0.2 apart, 0.1 from the
    pads' ends, the outer lane 0.3 from the tab edge). Each starts inside its pad and ends where its stub starts."""
    xi = TAB_X - 0.05
    out = []
    # -x side, Rx 21, 23-26 (lanes 2.85 .. 3.65), each landing in its NEG_SLOTS row
    for pin, lane in ((21, 2.85), (23, 3.05), (24, 3.25)):
        z0, z1 = MCU[1] - qfn_local(pin)[1], NEG_SLOTS[pin][1]
        out.append(Line(PIN_NET[pin], "F", [(-2.6, z0), (-lane, z0), (-lane, z1), (-xi, z1)]))
    for pin, lane, zt in ((25, 3.45, 16.9), (26, 3.65, 17.1)):
        x0, z1 = MCU[0] - qfn_local(pin)[0], NEG_SLOTS[pin][1]
        out.append(Line(PIN_NET[pin], "F", [(x0, 16.6), (x0, zt), (-lane, zt), (-lane, z1), (-xi, z1)]))
    # +x side: pins 3-8 to their POS_ORDER rows (pin 8 rises, 7 goes straight, 6-3 drop) and the 3V3 lane
    row = {n: POS_Z0 + 0.2 * k for k, n in enumerate(POS_ORDER)}
    for pin, lane in ((8, 2.85), (6, 2.85), (5, 3.05), (4, 3.25), (3, 3.45)):
        z0, z1 = MCU[1] - qfn_local(pin)[1], row[PIN_NET[pin]]
        out.append(Line(PIN_NET[pin], "F", [(2.6, z0), (lane, z0), (lane, z1), (xi, z1)]))
    out.append(Line("CS", "F", [(2.6, row["CS"]), (xi, row["CS"])]))
    out.append(Line("+3V3", "F", [(3.45, 18.4), (3.65, 18.2), (3.65, row["+3V3"]), (xi, row["+3V3"])]))
    return out


def arm_lines() -> list[Line]:
    out = []
    xe, xi = -TAB_X - STUB + EDGE + W / 2, -TAB_X + 0.05  # stub end (copper 0.3 from its cut edge), tab edge
    for pin, (lay, z) in NEG_SLOTS.items():
        out.append(Line(PIN_NET[pin], lay, [(xi, z), (xe, z)]))
    xg = -TAB_X - STUB + EDGE + NEG_GND_W / 2
    for lay in ("F", "B"):
        out.append(Line("GND", lay, [(xi, NEG_GND_Z), (xg, NEG_GND_Z)], NEG_GND_W))
    xe, xi = TAB_X + STUB - EDGE - W / 2, TAB_X - 0.05
    for k, net in enumerate(POS_ORDER):
        out.append(Line(net, "F", [(xi, POS_Z0 + 0.2 * k), (xe, POS_Z0 + 0.2 * k)]))
    return out


WIDE = {"VREG": 0.25, "GND@c1": 0.25}  # VREG and its return (reviewer S4: ~80 mOhm at 0.1)
ROUTE_ORDER = (
    [PIN_NET[p] for p in (17, 18, 19)]
    + ["VREG", "GND@c1", "GND@neg"]
    + [PIN_NET[p] for p in (22, 16, 15, 14, 27, 28, 13, 12)]
    + ["SDA", "SCL", "TEST", "RST", "+3V3", "GND"]
)


def outline() -> list[tuple[float, float]]:
    """Tab + both arm stubs, counter-clockwise in (x, z)."""
    a0, a1 = ARM_NEG_Z
    b0, b1 = ARM_POS_Z
    xs = TAB_X + STUB
    return [
        (-TAB_X, TAB_Z[0]), (TAB_X, TAB_Z[0]), (TAB_X, b0), (xs, b0), (xs, b1), (TAB_X, b1), (TAB_X, TAB_Z[1]),
        (-TAB_X, TAB_Z[1]), (-TAB_X, a1), (-xs, a1), (-xs, a0), (-TAB_X, a0),
    ]  # fmt: skip


# ------------------------------------------------------------------------------------------------
# router
# ------------------------------------------------------------------------------------------------
LAYERS = ("F", "B")
GX, GZ = np.meshgrid(X0 + np.arange(NX) * G, Z0 + np.arange(NZ) * G, indexing="ij")


def _dist_to_outline() -> np.ndarray:
    poly = outline()
    d = np.full(GX.shape, np.inf)
    inside = np.zeros(GX.shape, bool)
    for (x0, z0), (x1, z1) in zip(poly, poly[1:] + poly[:1]):
        dx, dz = x1 - x0, z1 - z0
        t = np.clip(((GX - x0) * dx + (GZ - z0) * dz) / (dx * dx + dz * dz), 0, 1)
        d = np.minimum(d, np.hypot(GX - x0 - t * dx, GZ - z0 - t * dz))
        cross = ((z0 <= GZ) & (GZ < z1)) | ((z1 <= GZ) & (GZ < z0))
        xint = x0 + (GZ - z0) * dx / np.where(dz == 0, 1, dz)
        inside ^= cross & (GX < xint)
    return np.where(inside, d, -d)


D_EDGE = _dist_to_outline()
D_HOLE = np.min([np.hypot(GX - hx, GZ - hz) - HOLE_D / 2 for hx, hz in HOLES], axis=0)
EPS = 1e-6
HUG = 0.4
RING = (np.abs(GX - MCU[0]) < QFN_C - QFN_L / 2) & (np.abs(GZ - MCU[1]) < QFN_C - QFN_L / 2)  # inside the pad ring
D_CHIP = np.hypot(np.maximum(np.abs(GX - MCU[0]) - 2.7, 0), np.maximum(np.abs(GZ - MCU[1]) - 2.7, 0))
VIA_PAD_GAP = 0.25  # via copper to any other net's pad: 0.2 coverlay web + 0.05 mask expansion (review 2)
MARGIN = 0.02  # router-only extra clearance to pads, holes and edges: a diagonal grid step can cut a corner
TRK_OK0 = (D_EDGE >= EDGE + W / 2 + MARGIN - EPS) & (D_HOLE >= HOLE_CLR + W / 2 + MARGIN - EPS)
VIA_OK0 = (
    (D_EDGE >= EDGE + VIA_D / 2 + 0.05)
    & (D_HOLE >= HOLE_CLR + VIA_D / 2)
    & (np.abs(GX) <= TAB_X - 0.5)
)
# Vias near the MCU (reviewer S1, coverlay at 0.5 pitch): in the ring only on its centre line (1.675 +- 0.05 from the
# chip centre: >= 0.2 of coverlay to the EP and to the pad openings), under the EP only fully inside it.
CHEB = np.maximum(np.abs(GX - MCU[0]), np.abs(GZ - MCU[1]))
RING_MID = (EP / 2 + QFN_C - QFN_L / 2) / 2  # 1.675
VIA_OK0 &= (CHEB > QFN_C - QFN_L / 2) | (np.abs(CHEB - RING_MID) <= 0.05 + EPS) | (CHEB <= EP / 2 - VIA_D / 2 - 0.05 + EPS)


def _offsets(r: float) -> list[tuple[int, int]]:
    n = int(math.ceil(r / G))
    return [
        (a, b) for a in range(-n, n + 1) for b in range(-n, n + 1) if math.hypot(a, b) * G < r - EPS
    ]


_OFF: dict[float, list] = {}


def dilate(mask: np.ndarray, r: float) -> np.ndarray:
    """Cells closer than r to a True cell."""
    if r not in _OFF:
        _OFF[r] = _offsets(r)
    out = np.zeros_like(mask)
    for a, b in _OFF[r]:
        sa = slice(max(a, 0), NX + min(a, 0))
        da = slice(max(-a, 0), NX + min(-a, 0))
        sb = slice(max(b, 0), NZ + min(b, 0))
        db = slice(max(-b, 0), NZ + min(-b, 0))
        out[da, db] |= mask[sa, sb]
    return out


def rect_dist(rect) -> np.ndarray:
    x0, x1, z0, z1 = rect
    dx = np.maximum(np.maximum(x0 - GX, GX - x1), 0)
    dz = np.maximum(np.maximum(z0 - GZ, GZ - z1), 0)
    return np.hypot(dx, dz)


class Board:
    def __init__(self, parts: list[Part], lines: list[Line]):
        self.parts, self.lines = parts, lines
        self.nets = sorted(
            {p.net for pt in parts for p in pt.pads.values()} | {ln.net for ln in lines}
        )
        self.nid = {n: k for k, n in enumerate(self.nets)}
        # exact distance fields per pad (pads are few): for each layer, the nearest pad distance of every other net
        self.pads = [(pt.ref, num, p) for pt in parts for num, p in pt.pads.items()]
        self.cl = {L: np.full((NX, NZ), -1, np.int32) for L in LAYERS}  # track centreline owner
        self.via = np.full((NX, NZ), -1, np.int32)
        self.tracks: list[Line] = []
        self.vias: list[tuple[float, float, str]] = []
        for ln in lines:
            self._stamp_line(ln)
            self.tracks.append(ln)

    # -- copper bookkeeping
    def _stamp_line(self, ln: Line) -> None:
        n = self.nid[ln.net]
        mask = np.zeros((NX, NZ), bool)
        for (x0, z0), (x1, z1) in zip(ln.pts, ln.pts[1:]):
            steps = max(1, int(round(math.hypot(x1 - x0, z1 - z0) / (G / 2))))
            for t in np.linspace(0, 1, steps + 1):
                mask[ij(x0 + t * (x1 - x0), z0 + t * (z1 - z0))] = True
        if ln.width > W + EPS:  # a wide track: stamp its copper as a band of W-wide centrelines
            band = dilate(mask, (ln.width - W) / 2 + G)  # rounded up to the grid (conservative)
            self.cl[ln.layer][band & (self.cl[ln.layer] < 0)] = n
        self.cl[ln.layer][mask] = n

    def masks(self, net: str, width: float = W) -> tuple[dict, np.ndarray]:
        """Where a track centre (per layer) of a `width` track and a via centre of `net` may go."""
        half = width / 2
        trk_ok0 = (D_EDGE >= EDGE + half + MARGIN - EPS) & (D_HOLE >= HOLE_CLR + half + MARGIN - EPS)
        n = self.nid[net]
        cls = net_class(net)
        trk = {}
        pad_d = {L: np.full((NX, NZ), np.inf) for L in LAYERS}
        own_pad = {L: np.zeros((NX, NZ), bool) for L in LAYERS}
        own_d = {L: np.full((NX, NZ), np.inf) for L in LAYERS}
        via_pad_d = np.full((NX, NZ), np.inf)  # vias keep clear of every pad (no via in pad) but the GND exposed pad
        for ref, num, p in self.pads:
            d = rect_dist(p.rect)
            if p.net == net:
                own_pad[p.layer] |= d <= EPS
                if p.layer == "F" and not (ref == "U1" and num == "33"):
                    own_d[p.layer] = np.minimum(own_d[p.layer], d)
            else:
                pad_d[p.layer] = np.minimum(pad_d[p.layer], d)
            if not (ref == "U1" and num == "33" and net == "GND"):
                via_pad_d = np.minimum(via_pad_d, d)
        via_foreign_d = np.minimum(pad_d["F"], pad_d["B"])
        foreign_via = (self.via >= 0) & (self.via != n)
        for L in LAYERS:
            other = "B" if L == "F" else "F"
            foreign = (self.cl[L] >= 0) & (self.cl[L] != n)
            m = trk_ok0 & (pad_d[L] >= CLR + half + MARGIN - EPS)
            m &= ~dilate(foreign, half + CLR + W / 2)  # foreign copper is stamped as W-wide centrelines
            m &= ~dilate(foreign_via, VIA_D / 2 + CLR + half)
            # Rx never over / under Tx (overlap within a track width on the other layer)
            if cls in ("rx", "tx"):
                bad = "tx" if cls == "rx" else "rx"
                opp = np.isin(
                    self.cl[other], [self.nid[x] for x in self.nets if net_class(x) == bad]
                )
                opp_pad = np.zeros((NX, NZ), bool)
                for _ref, _num, p in self.pads:
                    if p.layer == other and net_class(p.net) == bad:
                        opp_pad |= rect_dist(p.rect) < W / 2 + 0.05
                m &= ~dilate(opp, W + 0.05) & ~opp_pad
            m &= np.abs(GX) <= TAB_X - 0.05 + EPS  # the stubs hold only their fixed lines
            if cls in ("rx", "tx") and L == "F":  # CAP lines don't run round the ring on F: only to a via by the pad
                m &= ~RING | (own_d[L] <= 0.5)
            trk[L] = m | (own_pad[L] & trk_ok0)
        v = VIA_OK0 & ~dilate(foreign_via, VIA_D + CLR)
        for L in LAYERS:
            foreign = (self.cl[L] >= 0) & (self.cl[L] != n)
            v &= pad_d[L] >= CLR + VIA_D / 2 + MARGIN - EPS
            v &= via_pad_d >= CLR + VIA_D / 2 + MARGIN - EPS
            v &= via_foreign_d >= VIA_PAD_GAP + VIA_D / 2 - EPS
            v &= ~dilate(foreign, VIA_D / 2 + CLR + W / 2)
            v &= ~own_pad[L] | (net == "GND")  # via in pad: only in the exposed pad
        if net != "GND":  # a ring via sits right inside its own pin, in line with it (one per pin position)
            align = np.zeros((NX, NZ), bool)
            for ref, num, p in self.pads:
                if ref == "U1" and num != "33" and p.net == net:
                    cx, cz = (p.rect[0] + p.rect[1]) / 2, (p.rect[2] + p.rect[3]) / 2
                    horiz = p.rect[1] - p.rect[0] > p.rect[3] - p.rect[2]
                    along = np.abs(GZ - cz) if horiz else np.abs(GX - cx)
                    align |= (along <= 0.05 + EPS) & (own_d["F"] <= 0.5)
            v &= ~(np.abs(CHEB - RING_MID) <= 0.05 + EPS) | align
        if cls in ("rx", "tx"):  # the via's copper is on both layers
            v &= trk["F"] & trk["B"]
        # soft costs: stay near the chip (routes taken first keep to the inside), keep away from the other class
        cost = {}
        for L in LAYERS:
            c = 1.0 + HUG * D_CHIP
            if cls in ("rx", "tx"):
                bad = "tx" if cls == "rx" else "rx"
                ids = [self.nid[x] for x in self.nets if net_class(x) == bad]
                other = "B" if L == "F" else "F"
                c = c + 2.0 * dilate(np.isin(self.cl[L], ids), 0.36) + 1.0 * dilate(np.isin(self.cl[other], ids), 0.26)
            if L == "B" and net != "GND":  # crossing the via ring is fine, running along it blocks the pins' vias
                c = c + 5.0 * (np.abs(CHEB - RING_MID) <= 0.45)
            cost[L] = c
        self._cost = cost
        return trk, v

    def route(
        self,
        net: str,
        src: list[tuple[str, int, int]],
        dst: list[tuple[str, int, int]],
        via_cost=14.0,
        width: float = W,
    ):
        self._w = width
        trk, vok = self.masks(net, width)
        dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        goal = {(L, i, j) for L, i, j in dst}
        gi = np.array([[i, j] for _, i, j in dst])

        def h(i, j):
            return float(np.min(np.hypot(gi[:, 0] - i, gi[:, 1] - j)))

        start = [(L, i, j) for L, i, j in src if trk[L][i, j]]
        if not start:
            return None
        pq, came, cost = [], {}, {}
        for s in start:
            cost[(s, -1)] = 0.0
            heapq.heappush(pq, (h(s[1], s[2]), 0.0, s, -1))
        best = None
        while pq:
            f, c, s, d = heapq.heappop(pq)
            if c > cost.get((s, d), np.inf) + EPS:
                continue
            if s in goal:
                best = (s, d)
                break
            L, i, j = s
            for k, (a, b) in enumerate(dirs):
                ni, nj = i + a, j + b
                if not (0 <= ni < NX and 0 <= nj < NZ) or not trk[L][ni, nj]:
                    continue
                if a and b and not (trk[L][i + a, j] or trk[L][i, j + b]):
                    continue
                step = (math.sqrt(2) if a and b else 1.0) * self._cost[L][ni, nj]
                turn = 0.0 if d in (-1, k) else 0.6
                nc = c + step + turn
                ns = (L, ni, nj)
                if nc < cost.get((ns, k), np.inf) - EPS:
                    cost[(ns, k)] = nc
                    came[(ns, k)] = (s, d)
                    heapq.heappush(pq, (nc + h(ni, nj), nc, ns, k))
            if vok[i, j]:
                ns = ("B" if L == "F" else "F", i, j)
                if trk[ns[0]][i, j]:
                    nc = c + via_cost
                    if nc < cost.get((ns, -1), np.inf) - EPS:
                        cost[(ns, -1)] = nc
                        came[(ns, -1)] = (s, d)
                        heapq.heappush(pq, (nc + h(i, j), nc, ns, -1))
        if best is None:
            return None
        path = [best]
        while path[-1] in came:
            path.append(came[path[-1]])
        return [s for s, _ in reversed(path)]

    def commit(self, net: str, path) -> None:
        n = self.nid[net]
        seg: list = []
        for k, (L, i, j) in enumerate(path):
            if seg and seg[-1][0] != L:  # via
                _, pi, pj = seg[-1]
                self.vias.append((*xz(pi, pj), net))
                self.via[pi, pj] = n
                self._flush(net, seg)
                seg = [(L, i, j)]
                continue
            seg.append((L, i, j))
        self._flush(net, seg)

    def _flush(self, net: str, seg) -> None:
        if len(seg) < 2:
            if seg:
                L, i, j = seg[0]
                self.cl[L][i, j] = self.nid[net]
            return
        L = seg[0][0]
        pts = [xz(i, j) for _, i, j in seg]
        simp = [pts[0]]  # drop collinear points
        for k in range(1, len(pts) - 1):
            (ax, az), (bx, bz), (cx, cz) = simp[-1], pts[k], pts[k + 1]
            if abs((bx - ax) * (cz - az) - (bz - az) * (cx - ax)) > 1e-9:
                simp.append(pts[k])
        simp.append(pts[-1])
        ln = Line(net, L, simp, getattr(self, "_w", W))
        self._stamp_line(ln)
        self.tracks.append(ln)

    def net_cells(self, net: str) -> list[tuple[str, int, int]]:
        n = self.nid[net]
        out = [(L, int(i), int(j)) for L in LAYERS for i, j in zip(*np.nonzero(self.cl[L] == n))]
        return out

    def pad_cells(self, p: Pad) -> list[tuple[str, int, int]]:
        x0, x1, z0, z1 = p.rect
        i0, j0 = ij(x0, z0)
        i1, j1 = ij(x1, z1)
        out = []
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                x, z = xz(i, j)
                if x0 - EPS <= x <= x1 + EPS and z0 - EPS <= z <= z1 + EPS:
                    out.append((p.layer, i, j))
        return out


def route_all(order: list[str] | None = None, log=print) -> Board:
    parts = make_parts()
    b = Board(parts, arm_lines() + planned_lines())
    terms: dict[str, list] = {}
    for _ref, _num, p in b.pads:
        if not p.net.startswith("NC"):
            terms.setdefault(p.net, []).append(("pad", p))
    for ln in b.lines:
        terms.setdefault(ln.net, []).append(("line", ln))
    if order is None:
        order = ROUTE_ORDER
    failed = []
    trees: dict[str, set] = {}
    for entry in order:
        entry_name = entry
        net, _, part = entry.partition("@")
        items = terms[net]
        if part == "c1":  # GND: the VREG capacitor's return to the exposed pad
            items = [it for it in items if it[0] == "pad" and (it[1].rect == b.parts[0].pads["33"].rect
                     or any(it[1] is pd for pt in b.parts if pt.ref == "C1" for pd in pt.pads.values()))]  # fmt: skip
        if part == "neg":  # GND: only the exposed pad and the -x arm's guard lines
            items = [it for it in items if (it[0] == "pad" and it[1].rect == b.parts[0].pads["33"].rect)
                     or (it[0] == "line" and it[1].pts[0][0] < 0)]  # fmt: skip

        # grow a tree: start from the first terminal, connect the others one by one to everything routed so far
        def cells(it):  # every cell of a terminal (a pad's area, a line's whole centreline)
            kind, obj = it
            if kind == "pad":
                return b.pad_cells(obj)
            out = []
            for (x0, z0), (x1, z1) in zip(obj.pts, obj.pts[1:]):
                n = max(1, int(round(math.hypot(x1 - x0, z1 - z0) / G)))
                out += [(obj.layer, *ij(x0 + t * (x1 - x0), z0 + t * (z1 - z0))) for t in np.linspace(0, 1, n + 1)]
            return out

        def entry(it):  # where a route may join a terminal: a line only at its inner end
            return cells(it) if it[0] == "pad" else [(it[1].layer, *ij(*it[1].pts[0]))]

        tree = trees.setdefault(net, set(cells(items[0])))
        pending = list(items)
        while pending:  # passes: an item that can't reach the tree yet may once another item has joined it
            left = []
            for it in pending:
                if set(cells(it)) & tree:  # touches what is already joined (a drawn line starts in its pad)
                    tree |= set(cells(it))
                    continue
                path = b.route(net, entry(it), list(tree), width=WIDE.get(entry_name, W))
                if path is None:
                    left.append(it)
                    continue
                b.commit(net, path)
                tree |= set(path) | set(cells(it))
            if len(left) == len(pending):
                break
            pending = left
        for it in pending:
            failed.append((net, it[1].rect if it[0] == "pad" else it[1].pts[0]))
            log(f"  FAILED {net} -> {failed[-1][1]}")
    b.failed = failed
    return b


if __name__ == "__main__":
    import time

    t = time.time()
    bd = route_all()
    print(
        f"routed in {time.time() - t:.0f} s: {len(bd.tracks)} tracks, {len(bd.vias)} vias, {len(bd.failed)} failed"
    )
