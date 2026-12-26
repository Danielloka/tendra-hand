# TT6 fingertip flex (fingertip v2), KiCad 10, generated

The TT6 flex is the one folded circuit of the fingertip v2 (`hardware/cad/fingertip/`, `TENDRA_TIP=v2`). It goes: 8 × 8 capacitive sheet → −x arm → MCU tab under the nail → +x arm → MLX pad section (+ IMU) → tip tab → tail. Spec: `research/experiments/2026-12-15-dense-tactile-tip/electronics/TT6_SPEC.md`.

**Status (2026-12-17): the MCU tab only.** It's drawn as its own small board with short stubs of the two arms, so its pin escape could be checked first (TT6_SPEC §3.4). The sheet, arms, pad section and tail come next and will join the same generator.

## Run

```bash
K="C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe"
"$K" gen_tab_pcb.py      # footprints, routing, tt6_tab.kicad_pcb, KiCad DRC -> reports/tab_drc.rpt
"$K" check_tab.py        # Rx/Tx checks and the arm map (PASS/FAIL)
uv run --no-project --with numpy --with matplotlib python plot_tab.py   # reports/tt6_tab_route.png
```

The board is regenerated every run. Don't hand-edit it: change `tt6_tab.py`.

## Files

| File | What |
|---|---|
| `tt6_tab.py` | Geometry (from `params.py` section 10), parts, pin nets, arm slots, the drawn corridors and a small 2-layer grid router (A*, 0.05 mm grid, 45° moves) |
| `tt6_libs.py` | Footprints → `lib/tt6.pretty/` (MSP430FR2676 RHB with EP 2.5, compact 0201/0402/0603, 0.6 test pad, M1.6 NPTH) |
| `gen_tab_pcb.py` | Builds the board with pcbnew, checks that every KiCad pad sits exactly where the router assumed, writes the rules (`.kicad_pro`, `.kicad_dru`) and runs DRC |
| `check_tab.py` | What DRC can't check, read from the built board: every Rx track, via and pad against every Tx one, edge to edge. No Rx over or under Tx, no opposite-layer near miss ≤ 0.25, Rx–Tx side coupling per pair (budget 10 fF), and the arm map the sheet must follow |
| `plot_tab.py` | Picture of the routing (board view, fingertip +x on the left) |

## Frame and rules

- Board view = the tab seen from its component side (+y, toward the nail): KiCad X = 100 − x, Y = 100 − z (fingertip frame, mm). So fingertip +x is on the **left**.
- JLCPCB 2-layer flex, 18 µm Cu: track/space 0.10/0.10, via 0.30/0.10 (JLC "extreme" 2-layer via, extra cost), copper ≥ 0.30 from the outline, ≥ 0.20 from any hole, ≥ 0.25 from the nail screw holes (custom DRC rule).
- The router keeps an extra 0.02 from pads, holes and edges, because a diagonal grid step can cut a corner. KiCad's DRC is the final word.

## How the tab is laid out (the reasoning)

- **MCU MSP430FR2676 (RHB, 5 × 5)** at (0, 14.15). Pin 1 is at the distal +x corner, so the digital pins face the +x arm and the CapTIvate pins face the −x arm. Two M1.6 nail screws at z 10.2 and 18.1 box in the middle pins of the proximal and distal rows. Those pins escape inward to vias in the ring between the pads and the **2.5 mm exposed pad** (TI's land is 3.45; shrunk on purpose).
- **Rx never crosses Tx**, on either layer. That's why the roles are planned around the geometry: Rx = pins 17–19, 21, 23–26; Tx = 12–16, 22, 27, 28.
  - Rx 21, 23–26 go down the −x side on F as nested L-shapes (drawn, not routed). 21 is Rx, not 22, so the inner lane passes no Tx pad end.
  - Rx 17–19 drop through vias and run straight out on B.
  - Tx 14–16 fan downward on F; the other Tx cross under the chip on B.
  - No Rx and Tx copper (tracks, vias, pads) come within 0.25 mm of each other, except the package's own pins. Per CapTIvate block that's 0/3/3/2 Rx, so 24 scan slots per frame instead of 16 (an open question, see the spec §3.5).
- **Vias** (coverlay at 0.5 pitch): every via keeps ≥ 0.25 copper gap to any other net's pad (0.2 coverlay web + 0.05 mask expansion; router + custom DRC rule in `tt6_tab.kicad_dru`). In the ring only on its centre line (1.675 ± 0.05 from the chip centre) and in line with their own pin. EP vias are fully inside the EP.
- **VREG** (pin 20 → C1) and C1's GND return are 0.25 wide.
- **−x arm at the tab edge** (top → bottom): Rx F ×5, Rx B ×3 (not under any F line), GND guard 0.3 on both layers, Tx F ×3 + Tx B ×5 (Tx may stack on Tx). `check_tab.py` prints the full pin → line map.
- **+x arm** is one layer (R 0.66 bend), 10 lines, bottom → top: GND, SCL, SDA, SDO, CS, SPC, SDI, RXD, TXD, +3V3. Pins 3–8 reach it as drawn L-shapes.
- **SBW programming:** two 0.6 test pads (TP1 TEST, TP2 RST), reached with the nail off. Updates go over the UART through the MSP430's ROM bootloader. 12 lines (with SBW) don't fit beside the +x pin column.
- **Passives:**
  - Distal +x pocket: C2 10 µF 0603 at z 18.40 (tight land: body 0.20 from the z 19.0 wall; pick 10 V+ X5R so ≥ 4.7 µF stays at 3.3 V), C3 100 nF, C4 1 nF and R1 47 kΩ (0201, ±0.25 land; C3 at x 1.8 is 0.15 from the x 1.5 wall).
  - Distal −x pocket: C1 VREG 1 µF 0402.

## Results (2026-12-18, after the electronics review)

- DRC: 0 violations, 0 unconnected. The 28 "dangling track" warnings are the 28 arm-stub lines, cut where the arms continue in the full flex.
- `check_tab.py`: PASS.
