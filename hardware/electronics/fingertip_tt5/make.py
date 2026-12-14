"""Regenerate the whole TT5 flex project: libraries, project, board, schematic, ERC, DRC and fab/.

Run from anywhere with KiCad 10's Python (it has pcbnew and sits next to kicad-cli):

    "C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" hardware/electronics/fingertip_tt5/make.py

Options: --no-render (skip the 3D PNG renders, ~1 min), --no-fab (stop after ERC/DRC).
Exits non-zero if ERC or DRC (with schematic parity) reports anything at all, warnings included.
"""

from __future__ import annotations

import csv
import re
import shutil
import subprocess
import sys
import zipfile
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

CLI = Path(sys.executable).with_name("kicad-cli.exe")
if not CLI.exists():
    CLI = Path(shutil.which("kicad-cli") or "kicad-cli")
PCB = HERE / "tt5_flex.kicad_pcb"
SCH = HERE / "tt5_flex.kicad_sch"
FAB = HERE / "fab"
REPORTS = HERE / "reports"

GERBER_LAYERS = [
    ("F.Cu", "top copper"),
    ("B.Cu", "bottom copper"),
    ("F.Mask", "top coverlay openings"),
    ("B.Mask", "bottom coverlay openings"),
    ("F.Paste", "top stencil"),
    ("Edge.Cuts", "outline"),
    ("User.2", "stiffener (FR4 0.2 mm, back side)"),
    ("User.1", "fold lines (information)"),
]


def run(*args: str) -> str:
    r = subprocess.run(
        [str(a) for a in args], capture_output=True, text=True, encoding="utf8", errors="replace"
    )
    if r.returncode not in (0, 5):  # 5 = ERC/DRC found violations (checked separately)
        print(r.stdout, r.stderr)
        raise SystemExit(f"failed: {' '.join(map(str, args))}")
    return r.stdout


def generate() -> None:
    import gen_pcb
    import gen_project
    import gen_sch
    import tt5_libs

    tt5_libs.write(HERE / "lib")
    gen_project.write()
    gen_sch.SCH.write_text(gen_sch.build(), encoding="utf8")
    import pcbnew

    pcbnew.SaveBoard(str(PCB), gen_pcb.build())
    print("generated libs, project, schematic, board")


def _count(report: Path) -> int:
    return len(re.findall(r"^\[", report.read_text(encoding="utf8"), re.M))


def checks() -> bool:
    REPORTS.mkdir(exist_ok=True)
    erc = REPORTS / "erc.rpt"
    drc = REPORTS / "drc.rpt"
    run(CLI, "sch", "erc", "--severity-all", "-o", erc, SCH)
    run(CLI, "pcb", "drc", "--severity-all", "--schematic-parity", "-o", drc, PCB)
    n_erc, n_drc = _count(erc), _count(drc)
    unconn = re.search(r"Found (\d+) unconnected", drc.read_text(encoding="utf8"))
    print(
        f"ERC: {n_erc} issues   DRC: {n_drc} issues (incl. parity), unconnected: {unconn.group(1) if unconn else '?'}"
    )
    return n_erc == 0 and n_drc == 0


def bom_and_cpl() -> None:
    import tt5_layout as L

    # BOM, JLCPCB format
    groups: dict[tuple, list[str]] = defaultdict(list)
    for p in L.parts:
        if not p.lcsc:
            continue  # J1 (bare pads) and H1 (hole)
        fp = p.fp.split(":")[1]
        pkg = "QFN-16_3x3mm" if fp.startswith("MLX") else "0402"
        groups[(p.mpn or p.value, pkg, p.lcsc, p.value)].append(p.ref)
    with open(FAB / "tt5_flex_bom_jlcpcb.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (mpn, pkg, lcsc, value), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            comment = f"{value} {mpn}" if value != mpn else mpn
            w.writerow([comment, ",".join(sorted(refs)), pkg, lcsc])

    # CPL from KiCad's own placement export (drill/place origin = developed-frame origin)
    raw = FAB / "tt5_flex_pos_kicad.csv"
    run(CLI, "pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "front",
        "--use-drill-file-origin", "--smd-only", "-o", raw, PCB)  # fmt: skip
    with open(raw, encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    with open(FAB / "tt5_flex_cpl_jlcpcb.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in rows:
            if r["Ref"] == "J1":
                continue
            rot = float(r["Rot"]) % 360
            w.writerow(
                [
                    r["Ref"],
                    f"{float(r['PosX']):.4f}mm",
                    f"{float(r['PosY']):.4f}mm",
                    "Top",
                    f"{rot:g}",
                ]
            )
    raw.unlink()


def gerbers() -> None:
    gdir = FAB / "gerber"
    if gdir.exists():
        shutil.rmtree(gdir)
    gdir.mkdir(parents=True)
    layers = ",".join(name for name, _ in GERBER_LAYERS)
    run(
        CLI, "pcb", "export", "gerbers", "--no-protel-ext", "-l", layers, "-o", str(gdir) + "/", PCB
    )
    run(CLI, "pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map",
        "--map-format", "pdf", "-o", str(gdir) + "/", PCB)  # fmt: skip
    zpath = FAB / "tt5_flex_gerbers.zip"
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(gdir.iterdir()):
            z.write(p, p.name)
    print("gerbers:", ", ".join(p.name for p in sorted(gdir.iterdir())))


def plots(render: bool) -> None:
    pdir = FAB / "plots"
    if pdir.exists():
        shutil.rmtree(pdir)
    pdir.mkdir(parents=True)
    layers = "F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,F.Fab,User.1,User.2"
    run(CLI, "pcb", "export", "pdf", "--mode-separate", "-l", layers, "--cl", "Edge.Cuts", "--sp",
        "--scale", "4", "-o", str(pdir) + "/", PCB)  # fmt: skip
    run(CLI, "pcb", "export", "svg", "--mode-single", "-l", "F.Cu,B.Cu,Edge.Cuts,User.1,User.2",
        "--fit-page-to-board", "--exclude-drawing-sheet", "-o", pdir / "tt5_flex-all.svg", PCB)  # fmt: skip
    run(CLI, "sch", "export", "pdf", "-o", FAB / "tt5_flex_schematic.pdf", SCH)
    if render:
        for side in ("top", "bottom"):
            run(CLI, "pcb", "render", "--side", side, "-w", "1000", "-h", "1600", "--quality", "high",
                "-o", FAB / f"tt5_flex_render_{side}.png", PCB)  # fmt: skip


def main() -> None:
    generate()
    ok = checks()
    if "--no-fab" not in sys.argv:
        FAB.mkdir(exist_ok=True)
        gerbers()
        bom_and_cpl()
        plots(render="--no-render" not in sys.argv)
        print("fab outputs in", FAB)
    if not ok:
        raise SystemExit("ERC/DRC not clean: see reports/")


if __name__ == "__main__":
    main()
