"""Write tt5_flex.kicad_sch from tt5_layout.py (same parts, nets and UUIDs as the board).

Run with KiCad's Python or any Python 3 (no KiCad modules needed). Every symbol pin gets a short wire
to a net label, a power symbol, or a no-connect flag; the nets come from tt5_layout.chip_pin_nets(), so
the schematic and the board can't drift apart (DRC runs with --schematic-parity to prove it).
"""

from __future__ import annotations

import re
import sys
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import tt5_layout as L  # noqa: E402
import tt5_libs  # noqa: E402
from tt5_libs import sym_uuid  # noqa: E402

KICAD_SYM = Path("C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/share/kicad/symbols")
SCH = HERE / "tt5_flex.kicad_sch"
ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "tendra-hand/tt5/root"))
GRID = 2.54
STUB = 2.54  # wire length from a pin to its label / power symbol


def uid(tag: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"tendra-hand/tt5/{tag}"))


# ------------------------------------------------------------------------------------------------
# library symbols
# ------------------------------------------------------------------------------------------------
def _extract(lib_file: Path, name: str) -> str:
    """Top-level (symbol "name" ...) block of a .kicad_sym file, renamed to "lib:name"."""
    text = lib_file.read_text(encoding="utf8")
    m = re.search(r'\n\t\(symbol "' + re.escape(name) + r'"', text)
    if not m:
        raise KeyError(name)
    i = m.start() + 1
    depth = 0
    j = i
    in_str = False
    while True:
        ch = text[j]
        if ch == '"' and text[j - 1] != "\\":
            in_str = not in_str
        elif not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    break
        j += 1
    block = text[i : j + 1]
    lib = lib_file.stem
    return block.replace(f'(symbol "{name}"', f'(symbol "{lib}:{name}"', 1)


def _pins(block: str) -> list[tuple[str, float, float, int]]:
    """(number, x, y, angle) of every pin in a symbol block (symbol units, y up)."""
    out = []
    for m in re.finditer(
        r'\(pin \w+ \w+\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\).*?\(number "([^"]*)"', block, re.S
    ):
        out.append((m.group(4), float(m.group(1)), float(m.group(2)), int(m.group(3))))
    return out


LIBSYM = {
    "tt5:MLX90393xLW": tt5_libs.mlx_symbol_body("tt5:MLX90393xLW"),
    "Device:C": _extract(KICAD_SYM / "Device.kicad_sym", "C"),
    "Connector_Generic:Conn_01x04": _extract(
        KICAD_SYM / "Connector_Generic.kicad_sym", "Conn_01x04"
    ),
    "power:+3V3": _extract(KICAD_SYM / "power.kicad_sym", "+3V3"),
    "power:GND": _extract(KICAD_SYM / "power.kicad_sym", "GND"),
    "power:PWR_FLAG": _extract(KICAD_SYM / "power.kicad_sym", "PWR_FLAG"),
}
PINS = {k: _pins(v) for k, v in LIBSYM.items()}

# ------------------------------------------------------------------------------------------------
# schematic items
# ------------------------------------------------------------------------------------------------
items: list[str] = []
_pwr_n = [0]


def _fmt(v: float) -> str:
    return f"{round(v, 4):g}"


def wire(a, b, tag):
    items.append(
        f"\t(wire (pts (xy {_fmt(a[0])} {_fmt(a[1])}) (xy {_fmt(b[0])} {_fmt(b[1])}))\n"
        f'\t\t(stroke (width 0) (type default)) (uuid "{uid("w/" + tag)}"))\n'
    )


def label(net, p, angle, tag):
    just = "left bottom" if angle in (0, 90) else "right bottom"
    items.append(
        f'\t(label "{net}" (at {_fmt(p[0])} {_fmt(p[1])} {angle}) (fields_autoplaced yes)\n'
        f"\t\t(effects (font (size 1.27 1.27)) (justify {just}))\n"
        f'\t\t(uuid "{uid("l/" + tag)}"))\n'
    )


def no_connect(p, tag):
    items.append(f'\t(no_connect (at {_fmt(p[0])} {_fmt(p[1])}) (uuid "{uid("nc/" + tag)}"))\n')


def text(s, p, size=1.27):
    s = s.replace('"', '\\"')
    s = s.replace("\n", "\\n")
    items.append(
        f'\t(text "{s}" (exclude_from_sim no) (at {_fmt(p[0])} {_fmt(p[1])} 0)\n'
        f"\t\t(effects (font (size {size} {size})) (justify left top))\n"
        f'\t\t(uuid "{uid("t/" + s[:40])}"))\n'
    )


def symbol(lib_id, ref, value, at, rot=0, footprint="", fields=None, sym_id=None, power=False, bom=True):
    sid = sym_id or uid("s/" + ref)
    props = [("Reference", ref, not power and True), ("Value", value, True)]
    out = (
        f'\t(symbol (lib_id "{lib_id}") (at {_fmt(at[0])} {_fmt(at[1])} {rot}) (unit 1)\n'
        f"\t\t(exclude_from_sim no) (in_bom {'no' if power or not bom else 'yes'}) (on_board {'no' if power else 'yes'}) (dnp no)\n"
        f'\t\t(uuid "{sid}")\n'
    )
    # visible field positions (offset from the symbol origin, justify)
    if lib_id == "tt5:MLX90393xLW":
        spots = [(0, 15.24, "center"), (0, 17.78, "center")]
    elif lib_id == "Device:C":
        spots = [(2.54, -1.27, "left"), (2.54, 1.27, "left")]
    elif lib_id.startswith("Connector"):
        spots = [(0, -5.08, "center"), (0, 7.62, "center")]
    else:  # power symbols: only the value shows, placed past the symbol's body
        d = {0: (0, -1), 90: (-1, 0), 180: (0, 1), 270: (1, 0)}[rot]
        if lib_id == "power:GND":
            d = (-d[0], -d[1])
        if lib_id == "power:PWR_FLAG":
            d = (0, -1)
        just = "center" if d[0] == 0 else ("left" if d[0] > 0 else "right")
        spots = [(0, 0, "center"), (d[0] * 3.3, d[1] * 3.8, just)]
    for (k, v, shown), (ox, oy, just) in zip(props, spots):
        hide = "" if shown else " (hide yes)"
        j = "" if just == "center" else f" (justify {just})"
        out += (
            f'\t\t(property "{k}" "{v}" (at {_fmt(at[0] + ox)} {_fmt(at[1] + oy)} 0){hide}\n'
            f"\t\t\t(effects (font (size 1.27 1.27)){j}))\n"
        )
    allf = [("Footprint", footprint), ("Datasheet", "")] + list((fields or {}).items())
    for k, v in allf:
        out += (
            f'\t\t(property "{k}" "{v}" (at {_fmt(at[0])} {_fmt(at[1])} 0) (hide yes)\n'
            f"\t\t\t(effects (font (size 1.27 1.27))))\n"
        )
    for num, *_ in PINS[lib_id]:
        out += f'\t\t(pin "{num}" (uuid "{uid(f"p/{ref}/{num}")}"))\n'
    out += (
        f'\t\t(instances (project "tt5_flex" (path "/{ROOT_UUID}" (reference "{ref}") (unit 1))))\n'
        "\t)\n"
    )
    items.append(out)


# rotation that points a power symbol's body along the stub direction d (KiCad rotates CCW on screen)
PWR_ROT = {
    "+3V3": {(0, -1): 0, (-1, 0): 90, (0, 1): 180, (1, 0): 270},
    "GND": {(0, 1): 0, (1, 0): 90, (0, -1): 180, (-1, 0): 270},
}


def power(net, p, tag, d=None):
    _pwr_n[0] += 1
    ref = f"#PWR{_pwr_n[0]:02d}"
    lib = {"+3V3": "power:+3V3", "GND": "power:GND"}[net]
    rot = PWR_ROT[net][d] if d else 0
    symbol(lib, ref, net, p, rot, sym_id=uid("pwr/" + tag), power=True)


def pin_end(lib_id, at, num):
    """Schematic position of pin `num` and its outward direction (unrotated symbol)."""
    for n, x, y, ang in PINS[lib_id]:
        if n == num:
            d = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}[ang]
            return (at[0] + x, at[1] - y), d
    raise KeyError(num)


def attach(net, end, d, tag):
    """Short wire from a pin end outward, then a label / power symbol; or a no-connect flag."""
    if not net:
        no_connect(end, tag)
        return
    q = (end[0] + d[0] * STUB, end[1] + d[1] * STUB)
    if net in ("+3V3", "GND"):
        wire(end, q, tag)
        power(net, q, tag, d)
    else:
        wire(end, q, tag)
        label(net, q, 180 if d[0] < 0 else 0, tag)


# ------------------------------------------------------------------------------------------------
# build
# ------------------------------------------------------------------------------------------------
def build() -> str:
    mlx = "tt5:MLX90393xLW"
    parts = {p.ref: p for p in L.parts}
    origins = {
        "U1": (45.72, 50.8),
        "U2": (116.84, 50.8),
        "U3": (187.96, 50.8),
        "U4": (45.72, 114.3),
    }
    origins["U5"] = (116.84, 114.3)
    for c in L.CHIPS:
        at = origins[c.ref]
        part = parts[c.ref]
        symbol(
            mlx,
            c.ref,
            part.value,
            at,
            footprint=part.fp,
            fields={
                "LCSC": part.lcsc,
                "MPN": part.mpn,
                "Address": f"0x{c.addr:02X}",
                "Taxel": c.name,
            },
            sym_id=sym_uuid(c.ref),
        )
        nets = L.chip_pin_nets(c)
        done = set()
        for num, x, y, _ang in PINS[mlx]:
            if (x, y) in done:
                assert nets[num] == nets[[n for n, xx, yy, _ in PINS[mlx] if (xx, yy) == (x, y)][0]]
                continue
            done.add((x, y))
            end, d = pin_end(mlx, at, num)
            attach(nets[num], end, d, f"{c.ref}/{num}")
        text(
            f"{c.ref} {c.name}  I2C 0x{c.addr:02X}  (A1={c.a1}, A0={c.a0})",
            (at[0] - 12.7, at[1] + 21.59),
        )
        # its decoupling cap, to the right of the chip
        cap = parts[c.cap_ref]
        cat = (at[0] + 25.4, at[1])
        symbol(
            "Device:C",
            cap.ref,
            cap.value,
            cat,
            footprint=cap.fp,
            fields={"LCSC": cap.lcsc, "MPN": cap.mpn},
            sym_id=sym_uuid(cap.ref),
        )
        for num, net in (("1", "+3V3"), ("2", "GND")):
            end, d = pin_end("Device:C", cat, num)
            attach(net, end, d, f"{cap.ref}/{num}")

    # bulk cap
    c6 = parts["C6"]
    cat = (187.96, 114.3)
    symbol(
        "Device:C",
        "C6",
        c6.value,
        cat,
        footprint=c6.fp,
        fields={"LCSC": c6.lcsc, "MPN": c6.mpn},
        sym_id=sym_uuid("C6"),
    )
    for num, net in (("1", "+3V3"), ("2", "GND")):
        end, d = pin_end("Device:C", cat, num)
        attach(net, end, d, f"C6/{num}")

    # tail pads (J1) with the power flags
    j1 = parts["J1"]
    jat = (215.9, 114.3)
    symbol(
        "Connector_Generic:Conn_01x04",
        "J1",
        "TAIL",
        jat,
        footprint=j1.fp,
        sym_id=sym_uuid("J1"),
        bom=False,  # bare solder pads, nothing to buy
    )
    for num, net in j1.pads.items():
        end, d = pin_end("Connector_Generic:Conn_01x04", jat, num)
        attach(net, end, d, f"J1/{num}")
    # power flags: the supply comes in through the tail pads, so mark both rails as driven
    for i, net in enumerate(("+3V3", "GND")):
        p = (241.3 + 12.7 * i, 101.6)
        symbol("power:PWR_FLAG", f"#FLG0{i + 1}", "PWR_FLAG", p, sym_id=uid(f"flg/{net}"), power=True)
        q = (p[0], p[1] + 5.08)
        wire(p, q, f"flg/{net}")
        power(net, q, f"flgp/{net}", (0, 1))

    text(
        "Tendra TT5 fingertip flex - 4 x MLX90393-011 (0x0C..0x0F) on the pad + 1 x MLX90393-012 (0x10) on the tip.\n"
        "I2C only: MS/CS high, MISO floating, INT and INT/TRIG unused (polled). NC pins to GND (datasheet).\n"
        "Pull-ups (10 k) are on the hub board, not here. 100 nF per chip on VDD/VDD_IO (tied), 1 uF bulk.\n"
        "Tail pads J1: 1 GND, 2 SCL, 3 3V3, 4 SDA. Generated by gen_sch.py from tt5_layout.py - do not edit by hand.",
        (20.32, 160.02),
    )

    head = (
        '(kicad_sch\n\t(version 20250114)\n\t(generator "tt5_gen_sch")\n\t(generator_version "10.0")\n'
        f'\t(uuid "{ROOT_UUID}")\n\t(paper "A4")\n'
        '\t(title_block (title "Tendra TT5 fingertip flex") (rev "A") (company "Tendra Hand") '
        '(comment 1 "CERN-OHL-S-2.0"))\n'
        "\t(lib_symbols\n"
    )
    libs = "".join("\t" + blk.replace("\n", "\n\t").rstrip("\t") + "\n" for blk in LIBSYM.values())
    tail = '\t(sheet_instances (path "/" (page "1")))\n\t(embedded_fonts no)\n)\n'
    return head + libs + "\t)\n" + "".join(items) + tail


if __name__ == "__main__":
    SCH.write_text(build(), encoding="utf8")
    print("wrote", SCH)
