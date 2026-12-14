"""Project-local KiCad libraries for the TT5 fingertip flex (written by gen_tt5.py, plain Python).

lib/tt5.pretty/
  MLX90393_QFN-16-1EP_3x3mm_P0.5mm_EP1.675mm  Melexis MLX90393 xLW (QFN-16, 3 x 3 x 1 mm, 0.5 pitch).
      Datasheet rev 012 (18-Nov-2025) section 18.1.1, Figure 26: body 2.90-3.10, lead width 0.18-0.30,
      lead length L 0.30-0.50, exposed pad 1.55-1.80 (nominal 1.675), height 0.80-1.00.
      Land pattern: pads 0.25 x 0.70, from 1.00 to 1.70 mm off centre (heel 0.0-0.2 inside the lead's inner end,
      toe 0.15-0.25 past the body). The toe is shorter than the usual IPC nominal (KiCad's generic footprint ends at
      1.875) so the pads keep 0.3 mm copper-to-edge where a chip side sits 2.0 mm from the board edge.
      EP 1.675 square, paste in 4 windows (~58 % coverage). Pin 1 = top left, counter-clockwise (Figure 27).
  TT5_TailPads_2x2   4 wire pads (0.55 x 0.90) in a 2 x 2 grid, 0.75 pitch across, 1.10 along.
  TT5_Hole_M1.6      1.8 mm NPTH for the M1.6 brass screw (no copper).
lib/tt5.kicad_sym
  MLX90393xLW        symbol (pins per datasheet Table 3, EP = pin 17).
"""

from __future__ import annotations

from pathlib import Path

FP_VERSION = "20241229"
SYM_VERSION = "20241209"

# QFN land pattern numbers (see the module docstring)
QFN_PAD_IN = 1.00
QFN_PAD_OUT = 1.70
QFN_PAD_W = 0.25
QFN_EP = 1.675
QFN_PITCH = 0.5
QFN_PAD_C = (QFN_PAD_IN + QFN_PAD_OUT) / 2  # 1.35
QFN_PAD_L = QFN_PAD_OUT - QFN_PAD_IN  # 0.70
QFN_CRT = 1.80  # courtyard half size

TAIL_PAD = (0.55, 0.90)
TAIL_PITCH_X = 0.75
TAIL_PITCH_U = 1.10


def qfn_pad_local(n: int) -> tuple[float, float, bool]:
    """(x, y, horizontal) of QFN pad n in the footprint frame (KiCad: y down). Pin 1 top left, CCW."""
    k = (n - 1) % 4
    off = -0.75 + 0.5 * k
    if 1 <= n <= 4:  # left side, top -> bottom
        return (-QFN_PAD_C, off, True)
    if 5 <= n <= 8:  # bottom, left -> right
        return (off, QFN_PAD_C, False)
    if 9 <= n <= 12:  # right side, bottom -> top
        return (QFN_PAD_C, -off, True)
    return (-off, -QFN_PAD_C, False)  # 13..16 top, right -> left


def _fp_line(x1, y1, x2, y2, layer, w):
    return f'\t(fp_line (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (stroke (width {w}) (type solid)) (layer "{layer}"))\n'


def _fp_rect(x1, y1, x2, y2, layer, w):
    return f'\t(fp_rect (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (stroke (width {w}) (type solid)) (fill no) (layer "{layer}"))\n'


def _fp_text(kind, text, x, y, layer, size=0.5, hide=False):
    h = " (hide yes)" if hide else ""
    return (
        f'\t(property "{kind}" "{text}" (at {x} {y} 0) (layer "{layer}"){h}\n'
        f"\t\t(effects (font (size {size} {size}) (thickness {size * 0.15:.3f}))))\n"
    )


def qfn_footprint() -> str:
    name = "MLX90393_QFN-16-1EP_3x3mm_P0.5mm_EP1.675mm"
    s = f'(footprint "{name}"\n\t(version {FP_VERSION})\n\t(generator "tt5_libs")\n\t(layer "F.Cu")\n'
    s += (
        '\t(descr "Melexis MLX90393 xLW QFN-16 3x3 mm 0.5 pitch, EP 1.675 (datasheet rev 012 Fig. 26); '
        'pads 1.00-1.70 off centre (short toe, see tt5_libs.py)")\n'
    )
    s += '\t(tags "QFN MLX90393 magnetometer")\n'
    s += _fp_text("Reference", "REF**", 0, -2.3, "F.Fab", 0.4)
    s += _fp_text("Value", name, 0, 2.3, "F.Fab", 0.3, hide=True)
    s += "\t(attr smd)\n"
    s += _fp_rect(-1.5, -1.5, 1.5, 1.5, "F.Fab", 0.05)
    s += _fp_line(-1.5, -1.0, -1.0, -1.5, "F.Fab", 0.05)
    s += _fp_rect(-QFN_CRT, -QFN_CRT, QFN_CRT, QFN_CRT, "F.CrtYd", 0.05)
    for n in range(1, 17):
        x, y, horiz = qfn_pad_local(n)
        sx, sy = (QFN_PAD_L, QFN_PAD_W) if horiz else (QFN_PAD_W, QFN_PAD_L)
        s += (
            f'\t(pad "{n}" smd roundrect (at {x:.4f} {y:.4f}) (size {sx} {sy}) '
            f'(layers "F.Cu" "F.Mask" "F.Paste") (roundrect_rratio 0.25))\n'
        )
    s += (
        f'\t(pad "17" smd rect (at 0 0) (size {QFN_EP} {QFN_EP}) (layers "F.Cu" "F.Mask") '
        "(zone_connect 2))\n"
    )
    # 4 paste windows (~43 % of the EP), kept clear of the 0.3 mm EP via hole in the centre
    w, o = 0.55, 0.45
    for px in (-o, o):
        for py in (-o, o):
            s += f'\t(pad "" smd roundrect (at {px} {py}) (size {w} {w}) (layers "F.Paste") (roundrect_rratio 0.2))\n'
    s += ")\n"
    return s


def tail_pads_footprint() -> str:
    name = "TT5_TailPads_2x2"
    s = f'(footprint "{name}"\n\t(version {FP_VERSION})\n\t(generator "tt5_libs")\n\t(layer "F.Cu")\n'
    s += '\t(descr "TT5 flex tail: 4 solder pads for 36 AWG wires, 2 x 2 grid (fingertip CAD tail 2 mm wide)")\n'
    s += _fp_text("Reference", "REF**", 0, -1.4, "F.Fab", 0.4)
    s += _fp_text("Value", name, 0, 1.4, "F.Fab", 0.3, hide=True)
    s += "\t(attr smd exclude_from_bom)\n"
    # pad numbering: 1 = top left, 2 = top right, 3 = bottom left, 4 = bottom right (KiCad y down = top)
    pos = {
        1: (-TAIL_PITCH_X / 2, -TAIL_PITCH_U / 2),
        2: (TAIL_PITCH_X / 2, -TAIL_PITCH_U / 2),
        3: (-TAIL_PITCH_X / 2, TAIL_PITCH_U / 2),
        4: (TAIL_PITCH_X / 2, TAIL_PITCH_U / 2),
    }
    for n, (x, y) in pos.items():
        s += (
            f'\t(pad "{n}" smd roundrect (at {x} {y}) (size {TAIL_PAD[0]} {TAIL_PAD[1]}) '
            f'(layers "F.Cu" "F.Mask") (roundrect_rratio 0.15))\n'
        )
    hx = TAIL_PITCH_X / 2 + TAIL_PAD[0] / 2 + 0.05
    hy = TAIL_PITCH_U / 2 + TAIL_PAD[1] / 2 + 0.05
    s += _fp_rect(-hx, -hy, hx, hy, "F.CrtYd", 0.05)
    s += ")\n"
    return s


def hole_footprint() -> str:
    name = "TT5_Hole_M1.6"
    s = f'(footprint "{name}"\n\t(version {FP_VERSION})\n\t(generator "tt5_libs")\n\t(layer "F.Cu")\n'
    s += '\t(descr "1.8 mm NPTH for an M1.6 brass screw (head 3.0); copper keep-out is a board rule area")\n'
    s += _fp_text("Reference", "REF**", 0, -2.0, "F.Fab", 0.4, hide=True)
    s += _fp_text("Value", name, 0, 2.0, "F.Fab", 0.3, hide=True)
    s += "\t(attr board_only exclude_from_pos_files exclude_from_bom)\n"
    s += '\t(pad "" np_thru_hole circle (at 0 0) (size 1.8 1.8) (drill 1.8) (layers "*.Cu" "*.Mask"))\n'
    s += '\t(fp_circle (center 0 0) (end 1.5 0) (stroke (width 0.05) (type solid)) (fill no) (layer "F.Fab"))\n'
    s += '\t(fp_circle (center 0 0) (end 1.7 0) (stroke (width 0.05) (type solid)) (fill no) (layer "F.CrtYd"))\n'
    s += ")\n"
    return s


# ------------------------------------------------------------------------------------------------
# symbol
# ------------------------------------------------------------------------------------------------
MLX_PINS = [  # number, name, type, side, position (symbol units mm), hidden
    ("1", "INT", "output", "L", -5.08),
    ("2", "MS/~{CS}", "input", "L", 7.62),
    ("3", "SCL", "input", "L", 5.08),
    ("5", "SDA", "bidirectional", "L", 2.54),
    ("6", "MISO", "output", "L", 0.0),
    ("7", "INT/TRIG", "bidirectional", "L", -2.54),
    ("8", "VDD_IO", "power_in", "T", 2.54),
    ("15", "VDD", "power_in", "T", -2.54),
    ("11", "A1", "input", "R", 5.08),
    ("12", "A0", "input", "R", 7.62),
    ("4", "NC", "passive", "R", -2.54),
    ("9", "NC", "passive", "R", -2.54),
    ("10", "NC", "passive", "R", -2.54),
    ("14", "NC", "passive", "R", -2.54),
    ("16", "NC", "passive", "R", -2.54),
    ("13", "VSS", "power_in", "B", 0.0),
    ("17", "EP", "passive", "B", 0.0),
]


def _pin(num, name, ptype, side, pos, hidden=False, stacked=False):
    if side == "L":
        at = f"-12.7 {pos} 0"
    elif side == "R":
        at = f"12.7 {pos} 180"
    elif side == "T":
        at = f"{pos} 12.7 270"
    else:
        at = f"{pos} -12.7 90"
    hid = " (hide yes)" if hidden else ""
    return (
        f"\t\t\t(pin {ptype} line (at {at}) (length 2.54){hid}\n"
        f'\t\t\t\t(name "{name}" (effects (font (size 1.27 1.27))))\n'
        f'\t\t\t\t(number "{num}" (effects (font (size 1.27 1.27)))))\n'
    )


def mlx_symbol_body(name: str = "MLX90393xLW") -> str:
    """The (symbol ...) block; `name` may carry a library prefix (for a schematic's lib_symbols)."""
    base = name.split(":")[-1]
    s = f'\t(symbol "{name}"\n\t\t(exclude_from_sim no) (in_bom yes) (on_board yes)\n'
    props = [
        ("Reference", "U", "-10.16 13.97 0", False),
        ("Value", base, "0 13.97 0", False),
        ("Footprint", "tt5:MLX90393_QFN-16-1EP_3x3mm_P0.5mm_EP1.675mm", "0 -17.78 0", True),
        (
            "Datasheet",
            "https://media.melexis.com/-/media/files/documents/datasheets/MLX90393-datasheet-melexis.pdf",
            "0 -20.32 0",
            True,
        ),
        (
            "Description",
            "Triaxis 3-axis magnetometer, I2C/SPI, QFN-16 3x3 (xLW)",
            "0 -22.86 0",
            True,
        ),
    ]
    for k, v, at, hide in props:
        h = " (hide yes)" if hide else ""
        s += f'\t\t(property "{k}" "{v}" (at {at}){h} (effects (font (size 1.27 1.27))))\n'
    s += f'\t\t(symbol "{base}_0_1"\n'
    s += "\t\t\t(rectangle (start -10.16 10.16) (end 10.16 -10.16) (stroke (width 0.254) (type default)) (fill (type background)))\n"
    s += "\t\t)\n"
    s += f'\t\t(symbol "{base}_1_1"\n'
    # NC pins are stacked at one point on the right side: all but the first are hidden
    seen_nc = False
    for num, pname, ptype, side, pos in MLX_PINS:
        hidden = False
        if pname == "NC":
            hidden = seen_nc
            seen_nc = True
        if num == "17":
            hidden = True  # EP stacked on VSS
        s += _pin(num, pname, ptype, side, pos, hidden)
    s += "\t\t)\n\t)\n"
    return s


def symbol_lib() -> str:
    return f'(kicad_symbol_lib\n\t(version {SYM_VERSION})\n\t(generator "tt5_libs")\n{mlx_symbol_body()})\n'


STOCK_FP = Path("C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/share/kicad/footprints")


def stock_0402_nosilk(stock_dir: Path = STOCK_FP) -> str:
    """KiCad's Capacitor_SMD:C_0402_1005Metric with its silkscreen lines removed and its text moved to
    F.Fab (the flex has no silkscreen). Pads, courtyard, fab drawing and 3D model are unchanged."""
    text = (stock_dir / "Capacitor_SMD.pretty" / "C_0402_1005Metric.kicad_mod").read_text(encoding="utf8")
    out, i = [], 0
    while True:
        j = text.find("\n\t(fp_line", i)
        if j < 0:
            out.append(text[i:])
            break
        out.append(text[i:j])
        k, depth = j + 1, 0
        while True:  # end of this balanced block
            if text[k] == "(":
                depth += 1
            elif text[k] == ")":
                depth -= 1
                if depth == 0:
                    break
            k += 1
        block = text[j : k + 1]
        if '(layer "F.SilkS")' not in block:
            out.append(block)
        i = k + 1
    return "".join(out).replace('(layer "F.SilkS")', '(layer "F.Fab")')


def write(lib_dir: Path) -> None:
    pretty = lib_dir / "tt5.pretty"
    pretty.mkdir(parents=True, exist_ok=True)
    (pretty / "MLX90393_QFN-16-1EP_3x3mm_P0.5mm_EP1.675mm.kicad_mod").write_text(
        qfn_footprint(), encoding="utf8"
    )
    (pretty / "TT5_TailPads_2x2.kicad_mod").write_text(tail_pads_footprint(), encoding="utf8")
    (pretty / "TT5_Hole_M1.6.kicad_mod").write_text(hole_footprint(), encoding="utf8")
    (pretty / "C_0402_1005Metric.kicad_mod").write_text(stock_0402_nosilk(), encoding="utf8")
    (lib_dir / "tt5.kicad_sym").write_text(symbol_lib(), encoding="utf8")


def sym_uuid(ref: str) -> str:
    """Deterministic UUID of a schematic symbol (the PCB footprint path is "/<this>")."""
    import uuid

    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"tendra-hand/tt5/{ref}"))
