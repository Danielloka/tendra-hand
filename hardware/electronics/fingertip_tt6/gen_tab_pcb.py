"""Build tt6_tab.kicad_pcb (the MCU tab alone, with arm stubs) from tt6_tab.py and run KiCad's DRC on it.

    "C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen_tab_pcb.py

Board view = the tab seen from its component side: KiCad X = 100 - x, Y = 100 - z (fingertip frame, mm).
Fully regenerated each run; change tt6_tab.py, never the board.
"""

from __future__ import annotations

import json
import math
import re
import subprocess
import sys
from pathlib import Path

import pcbnew as pn

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import tt6_libs  # noqa: E402
import tt6_tab as T  # noqa: E402

PCB = HERE / "tt6_tab.kicad_pcb"
PRO = HERE / "tt6_tab.kicad_pro"
DRU = HERE / "tt6_tab.kicad_dru"
REPORTS = HERE / "reports"
CLI = Path(sys.executable).with_name("kicad-cli.exe")

RULES = {  # JLCPCB 2-layer flex, 18 um copper (jlcpcb.com/capabilities/flex-pcb-capabilities, read 2026-12-17)
    "min_clearance": T.CLR,
    "min_track_width": T.W,
    "min_via_diameter": T.VIA_D,  # "extreme" 2-layer via 0.10 / 0.30 (extra cost)
    "min_through_hole_diameter": T.VIA_DRILL,
    "min_via_annular_width": 0.10,
    "min_copper_edge_clearance": T.EDGE,
    "min_hole_clearance": 0.20,  # copper to any drilled hole (JLC NPTH-to-copper >= 0.20); screws: DRU below
    "min_hole_to_hole": 0.25,
    "min_connection": 0.0,
    "min_resolved_spokes": 1,
    "min_silk_clearance": 0.0,
    "min_text_height": 0.8,
    "min_text_thickness": 0.08,
    "min_microvia_diameter": 0.2,
    "min_microvia_drill": 0.1,
    "solder_mask_to_copper_clearance": 0.0,
    "use_height_for_length_calcs": True,
}


def write_project() -> None:
    nc = {
        "name": "Default", "clearance": T.CLR, "track_width": T.W, "via_diameter": T.VIA_D,
        "via_drill": T.VIA_DRILL, "microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_gap": 0.1,
        "diff_pair_via_gap": 0.25, "diff_pair_width": 0.1, "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)",
        "schematic_color": "rgba(0, 0, 0, 0.000)", "wire_width": 6, "bus_width": 12, "priority": 2147483647,
    }  # fmt: skip
    pro = {
        "board": {
            "design_settings": {
                "defaults": {}, "diff_pair_dimensions": [], "drc_exclusions": [], "meta": {"version": 2},
                "rule_severities": {}, "rules": RULES, "track_widths": [0.0, T.W, 0.3],
                "via_dimensions": [{"diameter": 0.0, "drill": 0.0}, {"diameter": T.VIA_D, "drill": T.VIA_DRILL}],
                "zones_allow_external_fillets": False,
            },
            "layer_presets": [], "viewports": [],
        },
        "boards": [], "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": PRO.name, "version": 3},
        "net_settings": {"classes": [nc], "meta": {"version": 4}, "net_colors": None,
                         "netclass_assignments": None, "netclass_patterns": []},
        "pcbnew": {"last_paths": {}, "page_layout_descr_file": ""},
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []}, "sheets": [], "text_variables": {},
    }  # fmt: skip
    PRO.write_text(json.dumps(pro, indent=2) + "\n", encoding="utf8")
    DRU.write_text(
        "(version 1)\n"
        '(rule "nail screw holes: copper keeps 0.25 from the brass M1.6"\n'
        "  (condition \"A.Type == 'Pad' && A.Pad_Type == 'NPTH, mechanical' && A.Parent.Reference == 'H*'\")\n"
        f"  (constraint hole_clearance (min {T.HOLE_CLR}mm)))\n"
        '(rule "vias keep clear of other nets\' pads: 0.2 coverlay web + 0.05 mask expansion"\n'
        "  (condition \"A.Type == 'Via' && B.Type == 'Pad'\")\n"
        f"  (constraint clearance (min {T.VIA_PAD_GAP}mm)))\n",
        encoding="utf8",
    )


def mm(v: float) -> int:
    return pn.FromMM(v)


def P(x: float, z: float) -> pn.VECTOR2I:
    return pn.VECTOR2I(mm(100.0 - x), mm(100.0 - z))


def build(bd: T.Board) -> pn.BOARD:
    b = pn.CreateEmptyBoard()
    b.SetCopperLayerCount(2)
    ds = b.GetDesignSettings()
    ds.m_MinClearance = mm(T.CLR)
    ds.m_TrackMinWidth = mm(T.W)
    ds.m_ViasMinSize = mm(T.VIA_D)
    ds.m_MinThroughDrill = mm(T.VIA_DRILL)
    ds.m_ViasMinAnnularWidth = mm(0.10)
    ds.m_CopperEdgeClearance = mm(T.EDGE)
    ds.m_HoleClearance = mm(0.20)
    ds.m_SolderMaskExpansion = mm(0.05)
    nets: dict[str, pn.NETINFO_ITEM] = {}

    def net(name: str) -> pn.NETINFO_ITEM:
        if name not in nets:
            nets[name] = pn.NETINFO_ITEM(b, name)
            b.Add(nets[name])
        return nets[name]

    poly = T.outline()
    for p0, p1 in zip(poly, poly[1:] + poly[:1]):
        s = pn.PCB_SHAPE(b, pn.SHAPE_T_SEGMENT)
        s.SetStart(P(*p0))
        s.SetEnd(P(*p1))
        s.SetLayer(pn.Edge_Cuts)
        s.SetWidth(mm(0.05))
        b.Add(s)

    lib = str(tt6_libs.LIB)
    mismatch = []
    for part in bd.parts:
        name = part.fp.split(":")[1]
        fp = pn.FootprintLoad(lib, name)
        if fp is None:
            raise RuntimeError(part.fp)
        fp.SetFPID(pn.LIB_ID("tt6", name))
        fp.SetReference(part.ref)
        fp.SetValue(part.value)
        fp.SetPosition(P(part.x, part.z))
        fp.SetOrientationDegrees(part.rot)
        for pad in fp.Pads():
            num = pad.GetNumber()
            if not num:
                continue
            mp = part.pads[num]
            pad.SetNet(net(mp.net))
            # the router's pad must be exactly where KiCad puts it
            c = pad.GetPosition()
            x, z = 100.0 - pn.ToMM(c.x), 100.0 - pn.ToMM(c.y)
            bb = pad.GetBoundingBox()
            bx0, bx1 = sorted((100.0 - pn.ToMM(bb.GetLeft()), 100.0 - pn.ToMM(bb.GetRight())))
            bz0, bz1 = sorted((100.0 - pn.ToMM(bb.GetTop()), 100.0 - pn.ToMM(bb.GetBottom())))
            x0, x1, z0, z1 = mp.rect
            if max(abs(x - (x0 + x1) / 2), abs(z - (z0 + z1) / 2), abs(bx1 - bx0 - (x1 - x0)),
                   abs(bz1 - bz0 - (z1 - z0))) > 0.002:  # fmt: skip
                mismatch.append((part.ref, num, (round(x, 3), round(z, 3)), mp.rect))
        b.Add(fp)
    for x, z in T.HOLES:
        fp = pn.FootprintLoad(lib, "TT6_Hole_M1.6")
        fp.SetReference(
            f"H{len([f for f in b.GetFootprints() if f.GetReference().startswith('H')]) + 1}"
        )
        fp.SetPosition(P(x, z))
        b.Add(fp)
    if mismatch:
        raise SystemExit(f"router pads differ from KiCad pads: {mismatch[:6]}")

    lay = {"F": pn.F_Cu, "B": pn.B_Cu}
    for t in bd.tracks:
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
    for x, z, n in bd.vias:
        v = pn.PCB_VIA(b)
        v.SetPosition(P(x, z))
        v.SetDrill(mm(T.VIA_DRILL))
        v.SetWidth(mm(T.VIA_D))
        v.SetNet(net(n))
        b.Add(v)
    return b


def drc() -> tuple[int, int, str]:
    REPORTS.mkdir(exist_ok=True)
    rpt = REPORTS / "tab_drc.rpt"
    subprocess.run([str(CLI), "pcb", "drc", "--severity-all", "-o", str(rpt), str(PCB)], check=False,
                   capture_output=True)  # fmt: skip
    text = rpt.read_text(encoding="utf8")
    n = int(re.search(r"Found (\d+) DRC violations", text).group(1))
    u = int(re.search(r"Found (\d+) unconnected", text).group(1))
    return n, u, text


if __name__ == "__main__":
    tt6_libs.write()
    write_project()
    bd = T.route_all()
    if bd.failed:
        raise SystemExit(f"{len(bd.failed)} nets failed to route")
    board = build(bd)
    pn.SaveBoard(str(PCB), board)
    n, u, text = drc()
    print(
        f"wrote {PCB.name}: {len(bd.tracks)} tracks, {len(bd.vias)} vias; DRC {n} violations, {u} unconnected"
    )
    if n or u:
        print(text[:4000])
