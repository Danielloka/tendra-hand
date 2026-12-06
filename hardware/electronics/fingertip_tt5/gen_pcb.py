"""Build tt5_flex.kicad_pcb from tt5_layout.py. Run with KiCad's Python (it has the pcbnew module):

    "C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen_pcb.py

(make.sh runs everything in order.) The board is fully regenerated each time; do not hand-edit it, change
tt5_layout.py / tt5_geometry.py / params.py instead.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pcbnew as pn

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import tt5_geometry as G  # noqa: E402
import tt5_layout as L  # noqa: E402
from tt5_libs import MLX_PINS, sym_uuid  # noqa: E402

LIBS = {"tt5": HERE / "lib" / "tt5.pretty"}

X0, Y0 = 100.0, 100.0  # KiCad position of the developed-frame origin (x = 0, u = 0)
PCB = HERE / "tt5_flex.kicad_pcb"


def lset(*layers) -> pn.LSET:
    s = pn.LSET()
    for layer in layers:
        s.AddLayer(layer)
    return s


def mm(v: float) -> int:
    return pn.FromMM(v)


def P(x: float, u: float) -> pn.VECTOR2I:
    return pn.VECTOR2I(mm(X0 + x), mm(Y0 - u))


def build() -> pn.BOARD:
    b = pn.CreateEmptyBoard()
    b.SetCopperLayerCount(2)
    b.SetLayerName(pn.User_1, "Fold")
    b.SetLayerName(pn.User_2, "Stiffener")
    en = b.GetEnabledLayers()
    en.AddLayer(pn.User_1)
    en.AddLayer(pn.User_2)
    b.SetEnabledLayers(en)
    ds = b.GetDesignSettings()
    ds.m_MinClearance = mm(L.CLEARANCE)
    ds.m_TrackMinWidth = mm(L.TRACK_MIN)
    ds.m_ViasMinSize = mm(L.VIA_D)
    ds.m_MinThroughDrill = mm(L.VIA_DRILL)
    ds.m_ViasMinAnnularWidth = mm(0.125)
    ds.m_CopperEdgeClearance = mm(G.COPPER_EDGE)
    ds.m_HoleClearance = mm(0.20)
    ds.m_HoleToHoleMin = mm(0.25)
    ds.m_SolderMaskMinWidth = mm(0.0)
    ds.m_SolderMaskExpansion = mm(0.05)
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(mm(L.CLEARANCE))
    nc.SetTrackWidth(mm(L.W_SIG))
    nc.SetViaDiameter(mm(L.VIA_D))
    nc.SetViaDrill(mm(L.VIA_DRILL))
    ds.SetAuxOrigin(P(0, 0))
    ds.SetGridOrigin(P(0, 0))

    nets = {}

    def net(name: str) -> pn.NETINFO_ITEM:
        # local schematic labels give "/SDA", "/SCL"; power symbols give "+3V3", "GND"
        full = "/" + name if name in ("SDA", "SCL") else name
        if name not in nets:
            n = pn.NETINFO_ITEM(b, full)
            b.Add(n)
            nets[name] = n
        return nets[name]

    for name in L.NETS:
        net(name)
    pin_names = {num: pname for num, pname, *_ in MLX_PINS}

    # outline
    for seg in L.outline_segments():
        if seg[0] == "line":
            s = pn.PCB_SHAPE(b, pn.SHAPE_T_SEGMENT)
            s.SetStart(P(*seg[1]))
            s.SetEnd(P(*seg[2]))
        else:
            s = pn.PCB_SHAPE(b, pn.SHAPE_T_ARC)
            s.SetArcGeometry(P(*seg[1]), P(*seg[2]), P(*seg[3]))
        s.SetLayer(pn.Edge_Cuts)
        s.SetWidth(mm(0.05))
        b.Add(s)

    # footprints
    for part in L.parts:
        lib, name = part.fp.split(":")
        fp = pn.FootprintLoad(str(LIBS[lib]), name)
        if fp is None:
            raise RuntimeError(part.fp)
        fp.SetFPID(pn.LIB_ID(lib, name))
        fp.SetReference(part.ref)
        fp.SetValue(part.value)
        fp.SetPosition(P(part.x, part.u))
        fp.SetOrientationDegrees(part.rot)
        fp.SetPath(pn.KIID_PATH("/" + sym_uuid(part.ref)))
        if part.lcsc:
            fp.SetField("LCSC", part.lcsc)
        if part.mpn:
            fp.SetField("MPN", part.mpn)
        if part.ref in L.BY_REF:
            chip = L.BY_REF[part.ref]
            fp.SetField("Address", f"0x{chip.addr:02X}")
            fp.SetField("Taxel", chip.name)
        for pad in fp.Pads():
            num = pad.GetNumber()
            netname = part.pads.get(num, "")
            if netname:
                pad.SetNet(net(netname))
            elif part.ref.startswith("U") and num in pin_names:
                # same name KiCad's netlister gives an unconnected symbol pin
                pname = pin_names[num].replace("/", "{slash}")
                pad.SetNet(net(f"unconnected-({part.ref}-{pname}-Pad{num})"))
        for f in fp.GetFields():
            if f.GetName() in ("LCSC", "MPN", "Address", "Taxel"):
                f.SetLayer(pn.F_Fab)
                f.SetVisible(False)
        ref = fp.Reference()
        ref.SetLayer(pn.F_Fab)
        # no silkscreen on this flex: the pads fill the board and coverlay carries no useful marking
        for item in list(fp.GraphicalItems()):
            if item.GetLayer() in (pn.F_SilkS, pn.B_SilkS):
                fp.Remove(item)
        b.Add(fp)

    # tracks and vias
    lay = {"F": pn.F_Cu, "B": pn.B_Cu}
    for t in L.tracks:
        for p0, p1 in zip(t.pts, t.pts[1:]):
            if math.dist(p0, p1) < 1e-6:
                continue
            tr = pn.PCB_TRACK(b)
            tr.SetStart(P(*p0))
            tr.SetEnd(P(*p1))
            tr.SetWidth(mm(t.width))
            tr.SetLayer(lay[t.layer])
            tr.SetNet(net(t.net))
            b.Add(tr)
    for v in L.vias:
        via = pn.PCB_VIA(b)
        via.SetPosition(P(v.x, v.u))
        via.SetDrill(mm(L.VIA_DRILL))
        via.SetWidth(mm(L.VIA_D))
        via.SetNet(net(v.net))
        b.Add(via)

    # zones: GND pour on both layers over the whole board, minus the bend zone
    outline_poly = [(x, u) for (x, u, _r) in L.outline()]
    for layer in (pn.F_Cu, pn.B_Cu):
        z = pn.ZONE(b)
        z.SetLayer(layer)
        z.SetNet(nets["GND"])
        z.SetLocalClearance(mm(L.ZONE_CLEARANCE))
        z.SetMinThickness(mm(L.ZONE_MIN_W))
        z.SetPadConnection(pn.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.2))
        z.SetThermalReliefSpokeWidth(mm(0.2))
        z.SetIslandRemovalMode(pn.ISLAND_REMOVAL_MODE_ALWAYS)
        ol = z.Outline()
        ol.NewOutline()
        for x, u in outline_poly:
            ol.Append(mm(X0 + x), mm(Y0 - u))
        z.SetAssignedPriority(0)
        b.Add(z)

    def rule_area(pts, layers, tracks=False, vias=True, pours=True, pads=False, name=""):
        z = pn.ZONE(b)
        z.SetIsRuleArea(True)
        z.SetLayerSet(layers)
        z.SetDoNotAllowTracks(tracks)
        z.SetDoNotAllowVias(vias)
        z.SetDoNotAllowZoneFills(pours)
        z.SetDoNotAllowPads(pads)
        z.SetDoNotAllowFootprints(False)
        if name:
            z.SetZoneName(name)
        ol = z.Outline()
        ol.NewOutline()
        for x, u in pts:
            ol.Append(mm(X0 + x), mm(Y0 - u))
        b.Add(z)

    both = lset(pn.F_Cu, pn.B_Cu)
    # bend zone: no vias, no pours (tracks allowed, straight across the fold)
    rule_area(
        [(-4, G.U_BEND0), (4, G.U_BEND0), (4, G.U_BEND1), (-4, G.U_BEND1)],
        both,
        name="bend_zone",
    )
    # screw head: no copper at all on F.Cu
    circ = [
        (L.SCREW_X + L.SCREW_KEEPOUT_R * math.cos(a), L.SCREW_U + L.SCREW_KEEPOUT_R * math.sin(a))
        for a in [2 * math.pi * k / 48 for k in range(48)]
    ]
    rule_area(
        circ, lset(pn.F_Cu), tracks=True, vias=True, pours=True, pads=False, name="screw_head"
    )

    # fold lines and notes (User.1 "Fold")
    def line(layer, p0, p1, w=0.05):
        s = pn.PCB_SHAPE(b, pn.SHAPE_T_SEGMENT)
        s.SetStart(P(*p0))
        s.SetEnd(P(*p1))
        s.SetLayer(layer)
        s.SetWidth(mm(w))
        b.Add(s)

    def text(layer, s_, x, u, size=0.4, rot=0):
        t = pn.PCB_TEXT(b)
        t.SetText(s_)
        t.SetPosition(P(x, u))
        t.SetLayer(layer)
        t.SetTextSize(pn.VECTOR2I(mm(size), mm(size)))
        t.SetTextThickness(mm(size * 0.12))
        t.SetTextAngleDegrees(rot)
        b.Add(t)

    for u, lab in (
        (G.U_ARC0, "BEND START"),
        (G.U_FOLD, f"FOLD {math.degrees(G.TURN):.0f} deg, chips outside"),
        (G.U_ARC1, "BEND END"),
    ):
        line(pn.User_1, (-2.6, u), (2.6, u), 0.05 if lab != "BEND START" else 0.03)
        text(pn.User_1, lab, 2.8 + 2.0, u, 0.3)
    for u in (G.U_BEND0, G.U_BEND1):
        line(pn.User_1, (-3.2, u), (3.2, u), 0.02)
    text(pn.User_1, "stiffener edge", -5.0, G.U_BEND0 - 0.25, 0.25)
    text(pn.User_1, "stiffener edge", -5.0, G.U_BEND1 + 0.25, 0.25)

    # stiffener outlines (User.2) as closed polygons, filled
    # the pad stiffener has a 2.2 mm hole round the screw (a real hole in the filled polygon)
    for k, poly in enumerate(L.stiffeners()):
        ps = pn.SHAPE_POLY_SET()
        ps.NewOutline()
        for x, u in poly:
            ps.Append(mm(X0 + x), mm(Y0 - u))
        if k == 0:
            hole = pn.SHAPE_POLY_SET()
            hole.NewOutline()
            r = L.STIFF_HOLE_D / 2
            for a in range(64):
                t = 2 * math.pi * a / 64
                hole.Append(
                    mm(X0 + L.SCREW_X + r * math.cos(t)), mm(Y0 - L.SCREW_U - r * math.sin(t))
                )
            ps.BooleanSubtract(hole)
            ps.Fracture()
        s = pn.PCB_SHAPE(b, pn.SHAPE_T_POLY)
        s.SetPolyShape(ps)
        s.SetLayer(pn.User_2)
        s.SetFilled(True)
        s.SetWidth(mm(0.0))
        b.Add(s)
    text(pn.User_2, "FR4 0.2 stiffener, back side (B), x2 pieces", 0, G.TAIL_U0 - 0.8, 0.35)

    # labels on F.Fab for the owner (not on copper/silk)
    text(pn.F_Fab, "TT5 flex  (x,u) origin = DIP axis", 0, G.TAIL_U0 - 1.4, 0.35)
    for net, (x, u) in zip(("GND", "SCL", "3V3", "SDA"), (L.TL, L.TR, L.BL, L.BR)):
        text(pn.F_Fab, net, x + (-1.6 if x < 0 else 1.6), u, 0.3)

    filler = pn.ZONE_FILLER(b)
    filler.Fill(b.Zones())
    return b


if __name__ == "__main__":
    board = build()
    pn.SaveBoard(str(PCB), board)
    print("wrote", PCB)
