"""Generate the v3 wrench board (4 x TLI493D-W2BW + Qwiic plug), run DRC, write fab files. ~20 s.

  "C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen_board.py

Rigid 0.6 mm FR4, 2 layers, all parts on top (facing the bone's magnets). Positions come from
hardware/cad/fingertip_v3/params.py. Board view = from the parts' side: KiCad X = 100 - x, Y = 100 - z.
"""

import csv
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("tip_params", HERE.parents[1] / "cad/fingertip_v3/params.py")
P = importlib.util.module_from_spec(spec)
spec.loader.exec_module(P)
BIN = Path(sys.executable).parent
MM = pcbnew.FromMM
OUT = HERE / "v3_wrench.kicad_pcb"

b = pcbnew.NewBoard(str(OUT))
ds = b.GetDesignSettings()
ds.SetBoardThickness(MM(P.BOARD[1]))
ds.m_TrackMinWidth, ds.m_MinClearance = MM(0.12), MM(0.1)
ds.m_ViasMinSize, ds.m_MinThroughDrill, ds.m_ViasMinAnnularWidth = MM(0.5), MM(0.3), MM(0.1)
ds.m_CopperEdgeClearance = MM(0.2)
ds.m_HoleClearance, ds.m_HoleToHoleMin = MM(0.2), MM(0.25)
nc = ds.m_NetSettings.GetDefaultNetclass()
nc.SetClearance(MM(0.1))
nc.SetTrackWidth(MM(0.15))
nets = {}
for n in ("GND", "+3V3", "SDA", "SCL", "INT1", "INT2", "INT3", "INT4"):
    nets[n] = pcbnew.NETINFO_ITEM(b, n)
    b.Add(nets[n])


def at(x, y):
    return pcbnew.VECTOR2I(MM(100 + x), MM(100 + y))  # x, y = board view, origin = fingertip (0, 0)


def track(net, pts, w=0.15, layer=pcbnew.F_Cu):
    for p, q in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(at(*p))
        t.SetEnd(at(*q))
        t.SetWidth(MM(w))
        t.SetLayer(layer)
        t.SetNet(nets[net])
        b.Add(t)


def via(net, x, y):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(at(x, y))
    v.SetDrill(MM(0.3))
    v.SetWidth(MM(0.5))
    v.SetNet(nets[net])
    b.Add(v)


def text(f, ref):
    f.SetReference(ref)
    f.Reference().SetVisible(False)
    f.Value().SetVisible(False)


parts = []


def hall(ref, x, y, rot, n, mpn):
    """SG-WFWLB-5-2, land from datasheet Fig. 11 (top view: A left, row 1 at the bottom)."""
    f = pcbnew.FOOTPRINT(b)
    text(f, ref)
    f.SetFPID(pcbnew.LIB_ID("v3", "SG-WFWLB-5-2"))
    f.SetAttributes(pcbnew.FP_SMD)
    for name, px, py, net in (
        ("A1", -0.329, 0.229, f"INT{n}"), ("A3", -0.329, -0.229, "SDA"), ("B2", 0, 0, "SCL"),
        ("C1", 0.329, 0.229, "GND"), ("C3", 0.329, -0.229, "+3V3"),
    ):  # fmt: skip
        p = pcbnew.PAD(f)
        p.SetNumber(name)
        p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetSize(pcbnew.VECTOR2I(MM(0.25), MM(0.25)))
        p.SetPosition(pcbnew.VECTOR2I(MM(px), MM(py)))
        p.SetLayerSet(pcbnew.PAD.SMDMask())
        p.SetLocalSolderMaskMargin(MM(0.02))  # web between balls 0.111 (JLC min 0.10)
        p.SetNet(nets[net])
        p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_NONE)  # balls connect by tracks only: even solder
        f.Add(p)
    for lay, m, w in ((pcbnew.F_CrtYd, 0.15, 0.05), (pcbnew.F_Fab, 0.0, 0.1)):
        s = pcbnew.PCB_SHAPE(f, pcbnew.SHAPE_T_RECT)
        s.SetStart(pcbnew.VECTOR2I(MM(-0.565 - m), MM(-0.465 - m)))
        s.SetEnd(pcbnew.VECTOR2I(MM(0.565 + m), MM(0.465 + m)))
        s.SetLayer(lay)
        s.SetWidth(MM(w))
        f.Add(s)
    dot = pcbnew.PCB_SHAPE(f, pcbnew.SHAPE_T_CIRCLE)  # ball A1 mark, outside the body
    dot.SetCenter(pcbnew.VECTOR2I(MM(-0.329), MM(0.68)))
    dot.SetEnd(pcbnew.VECTOR2I(MM(-0.249), MM(0.68)))
    dot.SetLayer(pcbnew.F_SilkS)
    dot.SetWidth(MM(0.12))
    f.Add(dot)
    b.Add(f)
    f.SetPosition(at(x, y))
    f.SetOrientationDegrees(rot)
    parts.append((ref, mpn, "SG-WFWLB-5-2", x, y, rot))
    return f


def lib(ref, folder, name, x, y, rot, value, pads):
    root = Path(BIN).parent / "share/kicad/footprints"
    f = pcbnew.FootprintLoad(str(root / f"{folder}.pretty"), name)
    text(f, ref)
    b.Add(f)
    f.SetPosition(at(x, y))
    f.SetOrientationDegrees(rot)
    for p in f.Pads():
        if p.GetNumber() in pads:
            p.SetNet(nets[pads[p.GetNumber()]])
    parts.append((ref, value, name, x, y, rot))
    return {p.GetNumber(): ((p.GetPosition().x / 1e6) - 100, (p.GetPosition().y / 1e6) - 100) for p in f.Pads()}


# outline: narrow part inside the shell, wide tail outside
W, Z1 = P.BOARD[0] / 2, P.BOARD[2]
TAIL_W, Z_STEP, Z0 = 5.5, 2.5, -17.0
poly = [
    (-W, -Z1),
    (W, -Z1),
    (W, -Z_STEP),
    (TAIL_W, -Z_STEP + 1.5),
    (TAIL_W, -Z0),
    (-TAIL_W, -Z0),
    (-TAIL_W, -Z_STEP + 1.5),
    (-W, -Z_STEP),
]
for p, q in zip(poly, poly[1:] + poly[:1]):
    s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(at(*p))
    s.SetEnd(at(*q))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(MM(0.05))
    b.Add(s)

RAIL = 2.86
CX, (ZL, ZH) = P.CHIP_X, P.CHIP_Z
MPN = {i + 1: f"TLI493DW2BWA{i}XTMA1" for i in range(4)}  # four variants = four I2C addresses: never swap them
ORDER = {  # value -> (manufacturer part, LCSC, note)
    "TLI493DW2BWA0XTMA1": ("C1513468", "marking 3DW0, address 0x35"),
    "TLI493DW2BWA1XTMA1": ("C1513464", "marking 3DW1, address 0x22"),
    "TLI493DW2BWA2XTMA1": ("C3715962", "marking 3DW2, address 0x78"),
    "TLI493DW2BWA3XTMA1": ("C3716223", "marking 3DW3, address 0x44"),
}
n = 0
for z in (ZH, ZL):
    for sx in (-1, 1):  # board view: right (+) = finger -x
        n += 1
        y = -z
        # balls C (and the Hall point) face outward, to the board's edge
        hall(f"U{n}", sx * CX, y, 0 if sx > 0 else 180, n, MPN[n])
        track("+3V3", [(sx * (CX + 0.329), y - sx * 0.229), (sx * RAIL, y - sx * 0.229)], 0.13)
        track("SDA", [(sx * (CX - 0.329), y - sx * 0.229), (0, y - sx * 0.229)])
        vy = y - sx * 0.72
        track("SCL", [(sx * CX, y), (sx * CX, vy)], 0.12)
        via("SCL", sx * CX, vy)
        track("SCL", [(sx * CX, vy), (0, vy)], 0.15, pcbnew.B_Cu)
        gy = y + sx * 0.72
        track("GND", [(sx * (CX + 0.329), y + sx * 0.229), (sx * (CX + 0.329), y + sx * 0.4), (sx * 2.4, gy)], 0.12)
        via("GND", sx * 2.4, gy)
        cy = y + 1.6 if z == ZH else y - 1.6  # between the chip rows, clear of the silicone pad at the joint end
        pd = lib(
            f"C{n}",
            "Capacitor_SMD",
            "C_0402_1005Metric",
            sx * 2.1,
            cy,
            0 if sx > 0 else 180,
            "100nF 0402 X7R",
            {"1": "GND", "2": "+3V3"},
        )
        track("+3V3", [pd["2"], (sx * RAIL, cy)], 0.13)
        track("GND", [pd["1"], (sx * 0.95, cy)], 0.2)
        via("GND", sx * 0.95, cy)

conn = lib(
    "J1",
    "Connector_JST",
    "JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
    0,
    14.0,
    0,
    "SM04B-SRSS-TB (Qwiic)",
    {"1": "GND", "2": "+3V3", "3": "SDA", "4": "SCL", "MP": "GND"},
)
print("J1 pads", {k: (round(v[0], 2), round(v[1], 2)) for k, v in conn.items()})
c5 = lib("C5", "Capacitor_SMD", "C_0603_1608Metric", -3.2, 6.0, 90, "10uF 0603 X5R 10V", {"1": "+3V3", "2": "GND"})
r1 = lib("R1", "Resistor_SMD", "R_0402_1005Metric", 1.6, 6.0, 90, "1.5k 0402 1%", {"1": "SDA", "2": "+3V3"})
r2 = lib("R2", "Resistor_SMD", "R_0402_1005Metric", 3.2, 6.0, 90, "1.5k 0402 1%", {"1": "SCL", "2": "+3V3"})
top = -(Z1 - 0.3)
track("+3V3", [(-RAIL, 3.4), (-RAIL, top), (RAIL, top), (RAIL, 3.4)], 0.13)  # the two rails join round the tip end
track("+3V3", [(-RAIL, 3.4), (-4.3, 4.84), (-4.3, 6.0), (-3.525, 6.775), c5["1"]], 0.3)
track("+3V3", [c5["1"], (-3.2, 8.5), (-0.5, 11.2), conn["2"]], 0.3)
track("+3V3", [(RAIL, 3.4), (3.2, 3.74), r2["2"], r1["2"]], 0.15)
track("SDA", [(0, -ZH - 0.229), (0, 11.0), (0.5, 11.5), conn["3"]])
track("SDA", [r1["1"], (0, 8.11)])
track("SCL", [(0, -ZH - 0.72), (0, 5.0), (3.2, 8.2)], 0.15, pcbnew.B_Cu)
via("SCL", 3.2, 8.2)
track("SCL", [r2["1"], (3.2, 8.2), (1.5, 9.9), conn["4"]])
for p, q in ((c5["2"], (-2.1, 5.225)), (conn["1"], (-2.7, 12.0))):
    track("GND", [p, q], 0.3)
    via("GND", *q)
for x, y in (
    (4.6, 3.0),
    (4.6, 10.5),
    (-4.6, 10.5),
    (-1.2, -5.0),
    (1.2, -5.0),
    (-1.2, 0.5),
    (1.2, 0.5),
    (-1.2, -13.2),
    (1.2, -13.2),
):
    via("GND", x, y)
i = 0.25  # the ground fill stays inside the outline
fill = [(x - i * (1 if x > 0 else -1), y + (i if y < 0 else -i)) for x, y in poly]
for lay in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(b)
    z.SetLayer(lay)
    z.SetNet(nets["GND"])
    z.SetLocalClearance(MM(0.16))
    z.SetMinThickness(MM(0.13))
    z.SetThermalReliefGap(MM(0.15))
    z.SetThermalReliefSpokeWidth(MM(0.2))
    o = z.Outline()
    o.NewOutline()
    for q in fill:
        o.Append(at(*q))
    b.Add(z)
for i, (s, x, y, size) in enumerate(
    (("1 GND 2 3V3", 0, 8.6, 1.0), ("3 SDA 4 SCL", 0, 10.2, 1.0), ("TENDRA V3", 0, 2.2, 1.0))
):
    if size:
        t = pcbnew.PCB_TEXT(b)
        t.SetText(s)
        t.SetPosition(at(x, y))
        t.SetLayer(pcbnew.B_SilkS)
        t.SetMirrored(True)
        t.SetTextSize(pcbnew.VECTOR2I(MM(size * 0.8), MM(size)))
        t.SetTextThickness(MM(0.15))
        b.Add(t)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(str(OUT), b)

cli = str(BIN / "kicad-cli.exe")
subprocess.run(
    [cli, "pcb", "drc", "--format", "json", "--severity-all", "-o", str(HERE / "fab/drc.json"), str(OUT)],
    check=True,
    capture_output=True,
)
d = json.loads((HERE / "fab/drc.json").read_text(encoding="utf8"))
kinds = {}
for v in d["violations"] + d["unconnected_items"]:
    k = (v["severity"], v["type"])
    kinds.setdefault(k, []).append(
        [i["description"] + f" @{i['pos']['x'] - 100:.2f},{i['pos']['y'] - 100:.2f}" for i in v["items"]]
    )
for k, v in kinds.items():
    print(k, len(v), v[:4])
print(
    "DRC errors", sum(len(v) for k, v in kinds.items() if k[0] == "error"), "unconnected", len(d["unconnected_items"])
)
if "--fab" in sys.argv:
    g = HERE / "fab/gerbers"
    g.mkdir(parents=True, exist_ok=True)
    layers = "F.Cu,B.Cu,F.Paste,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts"
    for a in (["gerbers", "--layers", layers, "-o", str(g) + "/"], ["drill", "-o", str(g) + "/"]):
        subprocess.run([cli, "pcb", "export", *a, str(OUT)], check=True, capture_output=True)
    pos = {"JLC": ("Designator", "Mid X", "Mid Y", "Layer", "Rotation")}
    with (HERE / "fab/cpl.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(pos["JLC"])
        for ref, _, _, x, y, rot in parts:
            w.writerow([ref, f"{100 + x:.3f}mm", f"{-(100 + y):.3f}mm", "Top", rot])
    with (HERE / "fab/bom.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(("Comment", "Designator", "Footprint", "LCSC Part #", "Note"))
        by = {}
        for ref, val, fp, *_ in parts:
            by.setdefault((val, fp), []).append(ref)
        for (val, fp), refs in by.items():
            w.writerow([val, ",".join(refs), fp, *ORDER.get(val, ("", ""))])
