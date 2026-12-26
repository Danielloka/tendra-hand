"""layout.json -> v3_flex.kicad_pcb, DRC, fab files. ~20 s. Run layout.py first.

  "C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen_board.py [--fab]

With TENDRA_BOARD=slim: the board of the 13 mm tip, in ../fingertip_slim_flex/.

Board view = the parts' side. KiCad X = 100 + u, Y = 100 - s (see layout.py). Never edit the board by hand.
"""

import csv
import importlib.util
import json
import math
import os
import subprocess
import sys
import zipfile
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
LIB = HERE
SLIM = os.environ.get("TENDRA_BOARD") == "slim"
if SLIM:
    HERE = HERE.parent / "fingertip_slim_flex"
    if not (HERE / "v3_flex.kicad_pro").exists():
        (HERE / "v3_flex.kicad_pro").write_bytes((LIB / "v3_flex.kicad_pro").read_bytes())
BIN = Path(sys.executable).parent
OUT = HERE / "v3_flex.kicad_pcb"
MM = pcbnew.FromMM
D = json.loads((HERE / "layout.json").read_text())
assert not D["bad"], D["bad"]
FINE = 0.09 if SLIM else 0.1  # least line and gap: the slim grid needs 0.09 (JLC flex, 12 um copper: 0.076 is their usual limit)
PASTE_FREE = ("GRID", "TP1", "J2")
TC = D["tc"]
LIBS = {
    "QFN28": ("Package_DFN_QFN", "QFN-28_4x4mm_P0.5mm"),
    "LGA14": ("Package_LGA", "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y"),
    "RA4": ("Resistor_SMD", "R_Array_Convex_4x0402"),
    "C0402": ("Capacitor_SMD", "C_0402_1005Metric"),
    "R0402": ("Resistor_SMD", "R_0402_1005Metric"),
    "JST": ("Connector_JST", "JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal"),
}
HALL_LCSC = ("C3715872", "C2654990", "C2654994", "C2654992")  # seen on JLC's part pages 2026-12-24, stock 895 / 0 / 1 / 0
LCSC = {
    "TLE493DW2B6A0HTSA1": (HALL_LCSC[0], "address 0x35"),
    "TLE493DW2B6A1HTSA1": (HALL_LCSC[1], "address 0x22, consign (DigiKey)"),
    "TLE493DW2B6A2HTSA1": (HALL_LCSC[2], "address 0x78, consign (DigiKey)"),
    "TLE493DW2B6A3HTSA1": (HALL_LCSC[3], "address 0x44, consign (DigiKey)"),
    "STM32G031G8U6": ("C432211", ""),
    "LSM6DSOTR": ("C2655100", "address 0x6A"),
    "2.2k x4 0402 array": ("C26075", "4D02WGJ0222TCE"),
    "220R 0402 1%": ("C25091", "0402WGF2200TCE"),
    "1.5k 0402 1%": ("C25867", "0402WGF1501TCE"),
    "100nF 0402 X7R": ("C1525", "CL05B104KO5NNNC"),
    "4.7uF 0402 X5R 10V": ("C23733", "CL05A475MP5NRNC, 10 V"),
    "SM04B-SRSS-TB": ("C160404", ""),
}
b = pcbnew.NewBoard(str(OUT))
ds = b.GetDesignSettings()
ds.SetBoardThickness(MM(0.11))
ds.m_TrackMinWidth, ds.m_MinClearance = MM(FINE), MM(FINE)
ds.m_ViasMinSize, ds.m_MinThroughDrill, ds.m_ViasMinAnnularWidth = MM(0.35), MM(0.15), MM(0.1)
ds.m_CopperEdgeClearance, ds.m_HoleClearance, ds.m_HoleToHoleMin = MM(0.3), MM(0.15), MM(0.25)
ds.m_SolderMaskExpansion = MM(0.1)  # JLC flex: openings 0.1 wider than the pads, webs under 0.5 fall out
ds.m_SolderMaskMinWidth = MM(0.5)
nc = ds.m_NetSettings.GetDefaultNetclass()
nc.SetClearance(MM(FINE))
nc.SetTrackWidth(MM(0.1))
nc.SetViaDiameter(MM(0.35))
nc.SetViaDrill(MM(0.15))
conn = dict(ref="J1", fp="JST", at=[TC, -11.2], rot=0, value="SM04B-SRSS-TB", nets={"1": "GND", "2": "+3V3", "3": "TX_OUT", "4": "RX", "MP": "GND"})
D["parts"].append(conn)
def nc(p):
    """Net name of an unused MCU pin: KiCad's no-connect form, so no net has a single pad by accident."""
    return {k: f"unconnected-({p['ref']}-Pad{k})" if v.startswith("NC") else v for k, v in p["nets"].items()}


for q in D["parts"]:
    q["nets"] = nc(q)
names = {t["net"] for t in D["tracks"]} | {n for p in D["parts"] for n in p["nets"].values()}
nets = {}
for n in sorted(names):
    nets[n] = pcbnew.NETINFO_ITEM(b, n)
    b.Add(nets[n])


def at(u, s):
    return pcbnew.VECTOR2I(MM(100 + u), MM(100 - s))


def track(net, layer, pts, w):
    for p, q in zip(pts, pts[1:], strict=False):
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(at(*p))
        t.SetEnd(at(*q))
        t.SetWidth(MM(w))
        t.SetLayer(pcbnew.F_Cu if layer == "F" else pcbnew.B_Cu)
        t.SetNet(nets[net])
        b.Add(t)


seen = set()


def via(net, u, s):
    if (round(u, 3), round(s, 3)) in seen:
        return
    seen.add((round(u, 3), round(s, 3)))
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(at(u, s))
    v.SetDrill(MM(0.15))
    v.SetWidth(MM(0.35))
    v.SetNet(nets[net])
    b.Add(v)




def smd(f, num, x, y, w, h, net, shape, r=0.0, paste=True):
    p = pcbnew.PAD(f)
    p.SetNumber(num)
    p.SetShape(shape)
    p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    p.SetSize(pcbnew.VECTOR2I(MM(w), MM(h)))
    if r:
        p.SetRoundRectRadiusRatio(r / min(w, h))
    p.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    ls = pcbnew.PAD.SMDMask()
    if not paste:  # solder on a touch cell or test pad would ruin it
        ls.RemoveLayer(pcbnew.F_Paste)
    p.SetLayerSet(ls)
    if net:
        p.SetNet(nets[net])
    f.Add(p)
    return p


def blank(ref, name, u, s, rot=0):
    f = pcbnew.FOOTPRINT(b)
    f.SetReference(ref)
    f.Reference().SetVisible(False)
    f.Value().SetVisible(False)
    f.SetFPID(pcbnew.LIB_ID("v3", name))
    f.SetAttributes(pcbnew.FP_SMD)
    return f


def dot(f, x, y):
    """Pin-1 mark (silkscreen)."""
    c = pcbnew.PCB_SHAPE(f, pcbnew.SHAPE_T_CIRCLE)
    c.SetCenter(pcbnew.VECTOR2I(MM(x), MM(y)))
    c.SetEnd(pcbnew.VECTOR2I(MM(x + 0.08), MM(y)))
    c.SetLayer(pcbnew.F_SilkS)
    c.SetWidth(MM(0.15))
    f.Add(c)


def place(f, u, s, rot):
    b.Add(f)
    f.SetPosition(at(u, s))
    f.SetOrientationDegrees(rot)


for q in D["parts"]:
    if q["fp"] == "TSOP6":  # Infineon TLE493D-W2B6 datasheet 1.2, figure 10 (land) and figure 2 (pins, top view)
        f = blank(q["ref"], "PG-TSOP6-6-8", *q["at"])
        for num, x, y in (("1", -0.95, 1.325), ("2", 0, 1.325), ("3", 0.95, 1.325), ("4", 0.95, -1.325), ("5", 0, -1.325), ("6", -0.95, -1.325)):
            smd(f, num, x, y, 0.5, 0.75, q["nets"][num], pcbnew.PAD_SHAPE_RECTANGLE)
        dot(f, -1.2, 0.55)
    elif q["fp"] == "WIRES":  # for 4 thin wires, instead of J1: no paste, not a bought part
        f = blank(q["ref"], "WIRES_4x1.0", *q["at"])
        f.SetAttributes(pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM)
        for k in range(4):
            smd(f, str(k + 1), -1.5 + k, 0, 0.6, 1.0, q["nets"][str(k + 1)], pcbnew.PAD_SHAPE_ROUNDRECT, 0.1, paste=False)
    elif q["fp"] == "TP":
        f = blank(q["ref"], "TP_0.7x0.6", *q["at"])
        f.SetAttributes(pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM)
        smd(f, "1", 0, 0, 0.7, 0.6, q["nets"]["1"], pcbnew.PAD_SHAPE_RECTANGLE, paste=False)
    else:
        lib, name = LIBS[q["fp"]]
        f = pcbnew.FootprintLoad(str(BIN.parent / f"share/kicad/footprints/{lib}.pretty"), name)
        f.SetReference(q["ref"])
        f.Reference().SetVisible(False)
        f.Value().SetVisible(False)
        for g in list(f.GraphicalItems()):  # no room for silkscreen here
            if g.GetLayer() == pcbnew.F_SilkS and q["fp"] != "JST":
                f.Remove(g)
        if q["fp"] in ("QFN28", "LGA14"):
            dot(f, *((-2.15, -2.15) if q["fp"] == "QFN28" else (-1.78, -0.75)))
        for p in f.Pads():
            if p.GetNumber() in q["nets"]:
                p.SetNet(nets[q["nets"][p.GetNumber()]])
                if q["fp"] == "LGA14":
                    p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    place(f, *q["at"], q["rot"])
# the grid: bare gold dots; one coverlay window over dots and rings
g = blank("GRID", "TOUCH_8x11", 0, 0)
g.SetAttributes(pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM)
for p in D["pads"]:
    q = smd(g, p["num"], p["at"][0], -p["at"][1], *p["size"], p["net"], pcbnew.PAD_SHAPE_ROUNDRECT, p["r"], paste=False)
    if p.get("turn"):
        q.SetOrientationDegrees(p["turn"])
place(g, 0, 0, 0)


def rect(layer, u0, u1, s0, s1, fill=False, w=0.1):
    r = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_RECT)
    r.SetStart(at(u0, s0))
    r.SetEnd(at(u1, s1))
    r.SetLayer(layer)
    r.SetFilled(fill)
    r.SetWidth(MM(w))
    b.Add(r)


ys = [p["at"][1] for p in D["pads"]]
if SLIM:  # follows the petals
    m = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_POLY)
    m.SetPolyPoints(pcbnew.VECTOR_VECTOR2I([at(*q) for q in D["window"]]))
    m.SetLayer(pcbnew.F_Mask)
    m.SetFilled(True)
    m.SetWidth(0)
    b.Add(m)
else:
    rect(pcbnew.F_Mask, D["u0"] - 0.05, -D["u0"] + 0.05, min(ys) - 0.72, max(ys) + 0.72, True, 0.0)
for t in D["tracks"]:
    track(t["net"], t["layer"], t["pts"], t["w"])
for v in D["vias"]:
    via(v["net"], *v["at"])
cp = {p.GetNumber(): (p.GetPosition().x / 1e6 - 100, 100 - p.GetPosition().y / 1e6) for p in b.FindFootprintByReference("J1").Pads()}
wp = {p.GetNetname(): (p.GetPosition().x / 1e6 - 100, 100 - p.GetPosition().y / 1e6) for p in b.FindFootprintByReference("J2").Pads()}
S_IN = D["tongue"][2] - 0.85  # below the cut the lines draw together (0.75 apart), all on the front, 0.7 free between them at the cut
for num, net in list(conn["nets"].items())[:4]:
    u, (x0, y0), (x, _) = TC + D["tail"][net], wp[net], cp[num]
    head = [(x0, y0), (x0, S_IN), (u, S_IN - abs(x0 - u))]
    if net == "GND":  # crosses under 3V3 to pin 1, on the connector's stiffener
        v0, v1 = (u, -6.6), (TC - 1.75, -7.2)
        track(net, "F", [*head, v0], 0.3)
        via(net, *v0)
        track(net, "B", [v0, (v1[0] + 0.6, v0[1]), v1], 0.3)
        via(net, *v1)
        track(net, "F", [v1, cp[num]], 0.3)
    else:
        track(net, "F", [*head, (u, -7.25), (x, -7.25 - abs(x - u)), cp[num]], 0.3)
# the connector's two holding pads, on ground
track("GND", "F", [cp["1"], (TC - 2.8, cp["1"][1]), (TC - 2.8, -14.4), (TC + 2.8, -14.4), (TC + 2.8, -13.1)], 0.3)
o = D["outline"]
for p, q in zip(o, o[1:] + o[:1], strict=True):
    s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(at(*p))
    s.SetEnd(at(*q))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(MM(0.05))
    b.Add(s)
tu, tw, t0, t1 = D["tab"]
HW, HE, HT = D["hall"]  # Hall section: half width, end, start of its stiffener
for lay in (pcbnew.F_Cu, pcbnew.B_Cu):
    for u0, u1, s0, s1 in ((tu + 0.35, tu + tw - 0.35, t0 + 0.35, t1 - 0.35), (-HW + 0.35, HW - 0.35, HE + 0.35, D["hall_s"] - 8.05), (TC - 4.15, TC + 4.15, -14.65, -10.5 if lay == pcbnew.F_Cu else -6.35)):
        z = pcbnew.ZONE(b)
        z.SetLayer(lay)
        z.SetNet(nets["GND"])
        z.SetLocalClearance(MM(0.13))
        z.SetMinThickness(MM(0.12))
        z.SetThermalReliefGap(MM(0.13))
        z.SetThermalReliefSpokeWidth(MM(0.15))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        a = z.Outline()
        a.NewOutline()
        for q in ((u0, s0), (u1, s0), (u1, s1), (u0, s1)):
            a.Append(at(*q))
        b.Add(z)
# no ground pour in the coverlay openings (as the fab makes them): bare ground next to a pad invites solder bridges
for ring in D["keepout"]:
    z = pcbnew.ZONE(b)
    z.SetIsRuleArea(True)
    z.SetDoNotAllowZoneFills(True)
    for off in ("SetDoNotAllowTracks", "SetDoNotAllowVias", "SetDoNotAllowPads", "SetDoNotAllowFootprints"):
        getattr(z, off)(False)
    z.SetLayer(pcbnew.F_Cu)
    a = z.Outline()
    a.NewOutline()
    for q in ring:
        a.Append(at(*q))
    b.Add(z)
# stiffeners (behind the parts), for the fab: FR4 on the back
ta, tb, tz = D["tongue"]
TABS = [(tu + 0.05, t0), (TC + ta, t0), (TC + ta, tz), (TC + tb, tz), (TC + tb, t0), (tu + tw, t0), (tu + tw, t1), (tu + 0.05, t1)]
box4 = lambda u0, u1, s0, s1: [(u0, s0), (u1, s0), (u1, s1), (u0, s1)]  # noqa: E731
STIFF = (("FR4 0.4", box4(-HW, HW, HE, HT)), ("FR4 0.2", TABS), ("FR4 0.4", box4(TC - 4.5, TC + 4.5, -15.0, -6.0)))


def line(layer, p, q, w):
    c = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT)
    c.SetStart(at(*p))
    c.SetEnd(at(*q))
    c.SetLayer(layer)
    c.SetWidth(MM(w))
    b.Add(c)


def text(s, u, v, layer, h, mirror=False, turn=0):
    t = pcbnew.PCB_TEXT(b)
    t.SetText(s)
    t.SetPosition(at(u, v))
    t.SetLayer(layer)
    t.SetMirrored(mirror)
    t.SetTextAngleDegrees(turn)
    t.SetTextSize(pcbnew.VECTOR2I(MM(h * 0.9), MM(h)))
    t.SetTextThickness(MM(0.15))
    b.Add(t)


for name, pts in STIFF:
    for p, q in zip(pts, pts[1:] + pts[:1], strict=True):
        line(pcbnew.Dwgs_User, p, q, 0.1)
    text(f"STIFFENER {name} BACK", sum(p[0] for p in pts) / len(pts), min(p[1] for p in pts) - 0.8, pcbnew.Dwgs_User, 0.6)
# finger build: cut the tail off here and solder 4 wires above the line
for k in range(5):
    line(pcbnew.F_SilkS, (TC + ta + 0.2 + 0.93 * k, D["cut"]), (TC + ta + 0.7 + 0.93 * k, D["cut"]), 0.15)
for k, (net, name) in enumerate((("+3V3", "3V3"), ("GND", "GND"), ("TX_OUT", "TX"), ("RX", "RX"))):  # in two steps: too narrow side by side
    text(name, TC + D["tail"][net] * 1.0, 4.6 - 2.5 * (k % 2), pcbnew.F_SilkS, 0.8, turn=90)
text("CUT", TC, 0.0, pcbnew.F_SilkS, 0.8)
text("+", TC + ta + 0.55, 7.8, pcbnew.F_SilkS, 0.9)  # beside the 3V3 pad: stays when the tail is gone
text("RX TX 3V3 GND", TC, -4.8, pcbnew.B_SilkS, 1.0, True)
text("TENDRA V3.5S" if SLIM else "TENDRA V3.2", 0, 6.4 if not SLIM else 10.4, pcbnew.B_SilkS, 0.9, True)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())


def body_gaps():
    """Body to body, from the placed footprints. KiCad's own courtyard rule is off (no courtyards on a board this full), so this guards it.
    Sizes along the footprint's own x and y, leads included: usual, and the biggest the datasheets allow."""
    spec = importlib.util.spec_from_file_location("full_params", HERE.parents[1] / "cad/fingertip_v3/full_params.py")
    P = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(P)
    size = {k: v for k, v in P.BODY.items() if k != "WIRES"}
    fp = {q["ref"]: q["fp"] for q in D["parts"] if q["fp"] in size}
    out = []
    for worst, least in ((0, 0.15), (1, 0.08)):
        r = {}
        for f in b.GetFootprints():
            if f.GetReference() in fp:
                w, h = size[fp[f.GetReference()]][worst]
                if round(f.GetOrientationDegrees()) % 180 == 90:
                    w, h = h, w
                r[f.GetReference()] = (f.GetPosition().x / 1e6, f.GetPosition().y / 1e6, w / 2, h / 2)
        assert len(r) == len(fp), set(fp) - set(r)
        g = []
        for i, m in enumerate(k := sorted(r)):
            for n in k[i + 1 :]:
                dx, dy = abs(r[m][0] - r[n][0]) - r[m][2] - r[n][2], abs(r[m][1] - r[n][1]) - r[m][3] - r[n][3]
                g.append((round(math.hypot(dx, dy) if dx > 0 and dy > 0 else max(dx, dy), 3), m, n))
        g.sort()
        assert g[0][0] >= least, f"parts too close: {g[0]}, least {least}"
        out.append(g[:6])
    return out


print("body gaps, usual:", *(gaps := body_gaps())[0], "\nbody gaps, biggest parts:", *gaps[1])
for f in b.GetFootprints():
    assert f.GetReference() not in PASTE_FREE or not any(p.IsOnLayer(pcbnew.F_Paste) for p in f.Pads()), "paste on the grid"
pcbnew.SaveBoard(str(OUT), b)
pro = HERE / "v3_flex.kicad_pro"
j = json.loads(pro.read_text(encoding="utf8"))
# the rule check reads its limits from this file, not from the board: without this it kept an old edge limit
j["board"]["design_settings"].setdefault("rules", {}).update(min_copper_edge_clearance=0.3, min_hole_clearance=0.15, min_hole_to_hole=0.25, min_clearance=FINE,
                                                               min_track_width=FINE, min_via_diameter=0.35, min_through_hole_diameter=0.15, min_via_annular_width=0.1)  # fmt: skip
sev = j["board"]["design_settings"].setdefault("rule_severities", {})
# the grid is one open window on purpose; library footprints are placed without their library; no courtyards on a full tab
sev |= {"solder_mask_bridge": "warning", "lib_footprint_issues": "ignore", "lib_footprint_mismatch": "ignore", "courtyards_overlap": "ignore", "silk_edge_clearance": "ignore",
        "silk_overlap": "ignore", "silk_over_copper": "ignore", "text_height": "ignore", "text_thickness": "ignore"}  # fmt: skip
pro.write_text(json.dumps(j, indent=2), encoding="utf8", newline="\n")

(HERE / "fab").mkdir(exist_ok=True)
cli = str(BIN / "kicad-cli.exe")
subprocess.run([cli, "pcb", "drc", "--format", "json", "--severity-all", "-o", str(HERE / "fab/drc.json"), str(OUT)], check=False)
d = json.loads((HERE / "fab/drc.json").read_text(encoding="utf8"))
kinds = {}
win = [min(ys) - 0.8, max(ys) + 0.8]
d["violations"] = [v for v in d["violations"] if not (v["type"] == "solder_mask_bridge" and all(i["description"].startswith("Pad") for i in v["items"]))]  # pads share an opening by design
d["violations"] = [v for v in d["violations"] if not (v["type"] == "solder_mask_bridge" and all(abs(i["pos"]["x"] - 100) < (5.6 if SLIM else 4.8) and win[0] < 100 - i["pos"]["y"] < win[1] for i in v["items"]))]
for v in d["violations"] + d["unconnected_items"]:
    kinds.setdefault((v["severity"], v["type"]), []).append(
        [i["description"][:60] + f" @{i['pos']['x'] - 100:.2f},{100 - i['pos']['y']:.2f}" for i in v["items"]]
    )
for k, v in kinds.items():
    print(k, len(v), *v[:14], sep="\n    ")
print("DRC errors", sum(len(v) for k, v in kinds.items() if k[0] == "error"), "unconnected", len(d["unconnected_items"]), "vias", len(seen))
if "--fab" in sys.argv:
    gd = HERE / "fab/gerbers"
    gd.mkdir(parents=True, exist_ok=True)
    old = [p for p in gd.iterdir() if p.suffix != ".zip"]
    layers = "F.Cu,B.Cu,F.Paste,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts,Dwgs.User"
    for a in (["gerbers", "--layers", layers, "-o", str(gd) + "/"], ["drill", "-o", str(gd) + "/"]):
        subprocess.run([cli, "pcb", "export", *a, str(OUT)], check=True, capture_output=True)
    real = [q for q in D["parts"] if q["fp"] not in ("TP", "WIRES")]
    jlc_pads = json.loads((LIB / "jlc_pads.json").read_text(encoding="utf8"))  # LCSC number -> [pad, x, y] in JLC's own drawing

    def jlc_rotation(q):
        """JLC's drawings lie differently from KiCad's, even between the four Hall chips: turn theirs until it fits our pads."""
        pads = [(p.GetNumber(), p.GetPosition().x / 1e6, -p.GetPosition().y / 1e6) for p in b.FindFootprintByReference(q["ref"]).Pads() if p.IsOnLayer(pcbnew.F_Cu)]
        cx, cy = ((min(p[i] for p in pads) + max(p[i] for p in pads)) / 2 for i in (1, 2))
        lib = jlc_pads[LCSC[q["value"]][0]]
        array = q["ref"].startswith("RN")  # JLC numbers it mirrored; four separate resistors work either way round

        def miss(turn):
            c, s = round(math.cos(math.radians(turn))), round(math.sin(math.radians(turn)))
            their = [(n, cx + x * c - y * s, cy + x * s + y * c) for n, x, y in lib]
            return max(min((math.dist(p[1:], m[1:]) for m in their if array or m[0] == p[0]), default=0.0 if q["ref"] == "J1" else 9.0) for p in pads)

        turn = min((0, 90, 180, 270), key=miss)
        assert miss(turn) < 0.2, f"{q['ref']}: JLC's part does not fit our pads ({miss(turn):.2f} mm)"
        return turn

    with (HERE / "fab/cpl.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(("Designator", "Mid X", "Mid Y", "Layer", "Rotation"))
        for q in real:
            w.writerow([q["ref"], f"{100 + q['at'][0]:.3f}mm", f"{-(100 - q['at'][1]):.3f}mm", "Top", jlc_rotation(q)])
    by = {}
    for q in real:
        by.setdefault((q["value"], q["fp"]), []).append(q["ref"])
    with (HERE / "fab/bom.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(("Comment", "Designator", "Footprint", "LCSC Part #", "Note"))
        for (val, fp), refs in by.items():
            w.writerow([val, ",".join(refs), LIBS.get(fp, ("", "PG-TSOP6-6-8 (SOT-23-6, 0.95 pitch)"))[1], *LCSC.get(val, ("", ""))])
    missing = [p.name for p in old if not p.exists()]
    assert not missing, missing
    with zipfile.ZipFile(HERE / "fab" / ("tendra_v3.5s_gerbers.zip" if SLIM else "v3_flex_gerbers.zip"), "w", zipfile.ZIP_DEFLATED) as z:  # the file to upload
        for p in sorted(gd.iterdir()):
            if p.suffix != ".gbrjob":  # KiCad's job file says 35 um copper on FR4: wrong, and only confusing
                z.write(p, p.name)
