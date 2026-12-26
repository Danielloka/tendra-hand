"""Project-local KiCad footprints for the TT6 fingertip flex (plain Python; writes lib/tt6.pretty/).

MSP430FR2676_RHB_VQFN-32_EP2.5
    TI MSP430FR2676 in RHB (VQFN-32, 5 x 5 x 1 mm, 0.5 pitch). Datasheet SLASEO9 package RHB0032E:
    body 4.9-5.1, terminal width 0.2-0.3, L 0.3-0.5, exposed pad 3.45. Land pattern from TI's example board layout:
    32 pads 0.25 x 0.6 on a 4.8 mm centre square (outer pad edges at +-2.7), NSMD.
    The exposed-pad copper is 2.5 (TI: 3.45) so the pins boxed in by the nail screws can escape inward to vias
    in the ring between the pads and the EP (TT6_SPEC 3.4, B1). The EP carries GND only (the MCU dissipates mW:
    no thermal via grid). Paste on the EP: 4 windows, ~45 %.
R_C_0201_TT6 / R_C_0402_TT6 / R_C_0603_TT6
    Compact 2-pad lands for the tab pockets (pads from tt6_tab.LANDS).
TestPoint_Pad_D0.6
    SBW pogo-pin pad, 0.6 square.
TT6_Hole_M1.6
    1.8 mm NPTH for an M1.6 brass nail screw (copper keep-out by the board's hole-clearance rule).
"""

from __future__ import annotations

from pathlib import Path

import tt6_tab as T

FP_VERSION = "20241229"
HERE = Path(__file__).resolve().parent
LIB = HERE / "lib" / "tt6.pretty"


def _head(name: str, descr: str, attr: str = "smd") -> str:
    return (
        f'(footprint "{name}"\n\t(version {FP_VERSION})\n\t(generator "tt6_libs")\n\t(layer "F.Cu")\n'
        f'\t(descr "{descr}")\n'
        f'\t(property "Reference" "REF**" (at 0 -1 0) (layer "F.Fab")\n\t\t(effects (font (size 0.3 0.3) (thickness 0.05))))\n'
        f'\t(property "Value" "{name}" (at 0 1 0) (layer "F.Fab") (hide yes)\n\t\t(effects (font (size 0.3 0.3) (thickness 0.05))))\n'
        f"\t(attr {attr})\n"
    )


def _rect(x0, y0, x1, y1, layer, w=0.05) -> str:
    return f'\t(fp_rect (start {x0:.4f} {y0:.4f}) (end {x1:.4f} {y1:.4f}) (stroke (width {w}) (type solid)) (fill no) (layer "{layer}"))\n'


def mcu() -> tuple[str, str]:
    name = "MSP430FR2676_RHB_VQFN-32_EP2.5"
    s = _head(
        name,
        "TI MSP430FR2676 RHB0032E VQFN-32 5x5 0.5 pitch; TI land 0.25x0.6 at 4.8; EP copper 2.5 (TT6)",
    )
    s += _rect(-2.5, -2.5, 2.5, 2.5, "F.Fab")
    s += '\t(fp_line (start -2.5 -1.9) (end -1.9 -2.5) (stroke (width 0.05) (type solid)) (layer "F.Fab"))\n'
    s += _rect(-2.8, -2.8, 2.8, 2.8, "F.CrtYd")  # 0.1 past the pads (IPC least)
    for n in range(1, 33):
        lx, ly, horiz = T.qfn_local(n)
        sx, sy = (T.QFN_L, T.QFN_W) if horiz else (T.QFN_W, T.QFN_L)
        s += (
            f'\t(pad "{n}" smd roundrect (at {lx:.4f} {ly:.4f}) (size {sx} {sy}) '
            f'(layers "F.Cu" "F.Mask" "F.Paste") (roundrect_rratio 0.25))\n'
        )
    s += f'\t(pad "33" smd rect (at 0 0) (size {T.EP} {T.EP}) (layers "F.Cu" "F.Mask"))\n'
    w, o = 0.8, 0.6
    for px in (-o, o):
        for py in (-o, o):
            s += f'\t(pad "" smd roundrect (at {px} {py}) (size {w} {w}) (layers "F.Paste") (roundrect_rratio 0.2))\n'
    return name, s + ")\n"


def passive(size: str) -> tuple[str, str]:
    (pl, pw), off = T.LANDS[size]
    name = f"R_C_{size}_TT6"
    s = _head(
        name,
        f"{size} resistor/capacitor, compact land {pl} x {pw} at +-{off}",
    )
    for n, x in (("1", -off), ("2", off)):
        s += f'\t(pad "{n}" smd roundrect (at {x} 0) (size {pl} {pw}) (layers "F.Cu" "F.Mask" "F.Paste") (roundrect_rratio 0.2))\n'
    hx, hy = off + pl / 2 + 0.05, pw / 2 + 0.05
    s += _rect(-hx, -hy, hx, hy, "F.CrtYd")
    return name, s + ")\n"


def testpoint() -> tuple[str, str]:
    name = "TestPoint_Pad_D0.6"
    s = _head(name, "SBW pogo-pin test pad, 0.6 square, no paste", "smd exclude_from_bom")
    s += '\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask"))\n'
    s += _rect(-0.3, -0.3, 0.3, 0.3, "F.CrtYd")
    return name, s + ")\n"


def hole() -> tuple[str, str]:
    name = "TT6_Hole_M1.6"
    s = _head(
        name,
        "1.8 mm NPTH, M1.6 brass nail screw",
        "board_only exclude_from_pos_files exclude_from_bom",
    )
    s += '\t(pad "" np_thru_hole circle (at 0 0) (size 1.8 1.8) (drill 1.8) (layers "*.Cu" "*.Mask"))\n'
    s += '\t(fp_circle (center 0 0) (end 1.0 0) (stroke (width 0.05) (type solid)) (fill no) (layer "F.CrtYd"))\n'
    return name, s + ")\n"


def write() -> None:
    LIB.mkdir(parents=True, exist_ok=True)
    for name, text in (
        mcu(),
        passive("0201"),
        passive("0402"),
        passive("0603"),
        testpoint(),
        hole(),
    ):
        (LIB / f"{name}.kicad_mod").write_text(text, encoding="utf8")
    (HERE / "fp-lib-table").write_text(
        '(fp_lib_table\n  (version 7)\n  (lib (name "tt6")(type "KiCad")(uri "${KIPRJMOD}/lib/tt6.pretty")'
        '(options "")(descr "Tendra TT6 fingertip footprints"))\n)\n',
        encoding="utf8",
    )


if __name__ == "__main__":
    write()
    print("wrote", LIB)
