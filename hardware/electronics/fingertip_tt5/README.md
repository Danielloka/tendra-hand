# TT5 fingertip flex PCB

A 2-layer flex PCB that carries the five magnetometers of the **TT5 magnetic fingertip**
(`hardware/cad/fingertip/`): four MLX90393 on the finger pad (a 2 × 2 grid of taxels) and one on the tip.
It folds once (60°) around the fingertip core, so the tip chip ends up under the rounded tip. The
electrical spec is in `research/experiments/2026-12-05-fingertip-sensor/electronics/PCB_SPEC.md`.

Everything here is **generated** from the fingertip CAD numbers (`hardware/cad/fingertip/params.py`).
Do not edit the `.kicad_*` files by hand. Change `params.py` or the `tt5_*.py` scripts and regenerate (see
the end of this page).

## The board

| | |
|---|---|
| Flat (developed) size | **12.0 × 21.55 mm** (pad 12 × 10, neck 4 wide, tip tab 6 × 6, tail 2 wide) |
| Stack | 2-layer flex, polyimide, 0.11 mm, 18 µm (½ oz) Cu, ENIG, yellow coverlay both sides |
| Stiffener | FR4 0.2 mm on the **back (B) side**, two pieces (pad + tail, tip tab), ≥ 0.5 mm from the bend |
| Parts | U1–U4 MLX90393SLW-ABA-**011** (I²C 0x0C–0x0F), U5 MLX90393ELW-ABA-**012** (0x10), C1–C5 100 nF, C6 1 µF, all 0402/QFN on the top (F) side |
| Interface | 4 solder pads on the tail (J1): **1 GND · 2 SCL · 3 3V3 · 4 SDA** (top-left, top-right, bottom-left, bottom-right seen from the chip side, tail pointing down) |
| Rules | 0.10 / 0.10 mm track/space (signals 0.15, power 0.20–0.25), via 0.30 / 0.55, copper ≥ 0.30 from the edge, GND pour on both layers |

| Ref | Taxel | I²C | A1 A0 | Board (x, u) mm | Fingertip (x, y, z) mm |
|---|---|---|---|---|---|
| U1 | pad_dist_r | 0x0C | 0 0 | (3, 16) | (3, −2.355, 16) |
| U2 | pad_dist_l | 0x0D | 0 1 | (−3, 16) | (−3, −2.355, 16) |
| U3 | pad_prox_r | 0x0E | 1 0 | (3, 10) | (3, −2.355, 10) |
| U4 | pad_prox_l | 0x0F | 1 1 | (−3, 10) | (−3, −2.355, 10) |
| U5 | tip | 0x10 | 0 0 | (0, 23.052) | (0, 0.838, 21.430) |

(Fingertip coordinates are the flex mid-surface under the chip centre. The Hall point is further out by
half the flex, the solder joint and the sensing depth inside the package, datasheet Fig. 26.)

**Pull-ups are not on this board** (10 kΩ at the hub). INT, INT/TRIG and MISO are unconnected (the chips
are polled). MS/CS is tied high (I²C mode) and the NC pins go to GND, both as the datasheet recommends.
No silkscreen: the board is full of pads and the coverlay carries no useful marking.

## Board coordinates → fingertip frame

The fingertip frame (from `params.py`): origin on the DIP axis, **X** = DIP axis, **−Y** = palm side (the pad),
**+Z** = toward the tip.

The board is drawn in the **developed frame (x, u)**: x is the same as the fingertip X, and u is the arc
length along the flex mid-surface, measured from the same origin. The **drill/place origin is set to
(x, u) = (0, 0)**, so the coordinates in the pick-and-place file and in KiCad's status bar (with that origin)
are directly (x, u). In KiCad's absolute coordinates, X = 100 + x and Y = 100 − u.

- **Pad section and tail (u ≤ 17.9):** flat on the pocket floor. Fingertip point = (x, −2.355, u).
  The flex mid-surface sits 0.305 mm outside the floor (y = −2.05): 0.2 FR4 + 0.05 adhesive + half the flex.
- **Bend (u 17.9 … 21.052):** 0.5 mm flat, a 60° arc of radius 2.055 (u 18.4 … 20.552) round the fold
  corner, 0.5 mm flat. No vias, no pours, only 4 straight traces across it.
- **Tip tab (u ≥ 21.052):** flat on the tip floor; s along the tip floor = 1.510 + (u − 21.052).
  `tt5_geometry.to_fingertip(x, u)` gives the 3-D point for any flat-section (x, u).

The neck (3.152 mm) lies on the core's raised neck band (`params.NECK_BAND`, 4.4 wide, 0.25 high = the
stiffener stack), so the flex stays at stiffener height and runs into the bend without kinks. The band's
outer radius is `FLEX_BEND_R` = 2.0, so the flex mid-surface bends at 2.055.
U5's chip top lands at (0, 0.265, 22.421), the CAD tip chip top.

## Folding

1. Chips face **out** (they face the skin). The stiffeners are on the inside, against the core.
2. Lay the pad section on the core's pad floor. The M1.6 screw goes through the Ø1.8 hole at (0, 13);
   the stiffener has a Ø2.2 clearance. The screw head sits in a copper keep-out (no copper within 1.65 mm
   of the hole centre on the top side).
3. Bend the neck 60° round the fold corner (lines on the *Fold* layer: BEND START / FOLD / BEND END) and
   lay the tip tab on the tip floor. Bend radius is about 2.05 mm (inner 2.0, the neck band), about 18× the flex thickness. Fold once,
   do not crease it, and don't bend it back and forth.
4. Solder 4 wires (36 AWG) to the tail pads, or a 4-way FFC.

## Ordering at JLCPCB (flex + assembly)

Upload `fab/tt5_flex_gerbers.zip`. Choose **Flex PCB**, 2 layers, 0.11 mm, ENIG, yellow coverlay,
18 µm (½ oz) copper. Gerber files in the zip:

| File | Content |
|---|---|
| `tt5_flex-F_Cu.gbr`, `-B_Cu.gbr` | copper |
| `tt5_flex-F_Mask.gbr`, `-B_Mask.gbr` | coverlay openings |
| `tt5_flex-F_Paste.gbr` | stencil |
| `tt5_flex-Edge_Cuts.gbr` | outline |
| `tt5_flex-Stiffener.gbr` | **stiffener shapes** (filled) |
| `tt5_flex-Fold.gbr` | fold lines (information only, not to be made) |
| `tt5_flex-PTH.drl`, `-NPTH.drl` | vias (0.30) and the screw hole (1.8) |

**Stiffener:** JLC sets it by hand. Pick "FR4 stiffener" with thickness 0.2 mm and paste this into the
order remark:

> FR4 stiffener 0.2 mm on the BOTTOM side (side without components), shapes as filled areas in
> tt5_flex-Stiffener.gbr: two pieces, (1) pad + tail with a 2.2 mm hole at the 1.8 mm NPTH, (2) the tip tab.
> No stiffener in the neck between them (that is the bend). Please do not use steel stiffener (magnetic
> sensors). The Fold layer (tt5_flex-Fold.gbr) is for information only.

**Assembly** (top side only): upload `fab/tt5_flex_bom_jlcpcb.csv` and `fab/tt5_flex_cpl_jlcpcb.csv`.
- The CPL is in the developed frame (mm, origin = drill origin). Check the part rotations in JLC's
  preview: pin 1 of each QFN must be on the pin-1 corner of its footprint (U1/U2 are turned 180°).
- **MLX90393ELW-ABA-012-RE (U5, LCSC C3716135) had 0 stock** when this was made. Order it from
  Digi-Key/Mouser and **consign** it to JLC (Global Sourcing / consigned parts), or swap U5 for the -011
  part and accept an address clash (not recommended; it would need a second bus). The -011 (C2649492) is
  an extended part; check stock too.
- The tail pads (J1) and the screw hole (H1) are not in the BOM/CPL.
- Panel: let JLC panelise (2 mm spacing, 5 mm rails, fiducials and tooling holes on the rails); the board
  itself has no room for fiducials.
- The exposed-pad via in each QFN is not plugged; that is normal for QFN, but a little solder may wick
  into it.

## Files

| Path | What |
|---|---|
| `tt5_flex.kicad_pro/.kicad_sch/.kicad_pcb` | the KiCad 10 project (generated) |
| `lib/tt5.kicad_sym`, `lib/tt5.pretty/` | MLX90393 symbol and land pattern (datasheet rev 012, Fig. 26: shortened 0.7 mm pads that end 1.70 mm from the centre), tail pads, screw hole, a silk-free 0402 |
| `tt5_geometry.py` | reads `params.py`; developed lengths, bend zone, `to_fingertip()` |
| `tt5_layout.py` | parts, nets, tracks, vias, outline and stiffeners in (x, u); `python tt5_layout.py` prints a summary |
| `tt5_libs.py`, `gen_project.py`, `gen_sch.py`, `gen_pcb.py` | writers for the libraries, project/rules, schematic and board |
| `make.py` | runs everything below |
| `fab/` | gerbers + drill (zip and loose), JLC BOM and CPL, layer plots (PDF + one SVG), schematic PDF, top/bottom renders |
| `reports/` | the last ERC and DRC reports |

## Regenerating

```bash
"C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" hardware/electronics/fingertip_tt5/make.py
```

It writes the libraries, project, schematic and board, runs **ERC** and **DRC with schematic parity**
(both with every severity on, so warnings count too), then exports `fab/`. It stops with an error if
ERC or DRC finds anything. `--no-render` skips the 3-D renders (≈1 min); `--no-fab` stops after the checks.
Status at the last run (2026-12-06): **ERC 0, DRC 0, unconnected 0, parity 0.**

If `params.py` changes (pad size, chip positions, fold geometry), the outline, bend zone and tip
position follow, but the routing in `tt5_layout.py` is hand-placed for this geometry. Re-run and fix
whatever DRC reports.

## Open points

- **Caps:** the decoupling caps sit beside each chip (pad caps around u 12.5–13.5, tip cap on the far
  side of the tip chip). The CAD's `params.CAPS` follows them; `hardware/cad/tests` checks it against
  `fab/tt5_flex_cpl_jlcpcb.csv`, so re-run those tests after moving a cap.
- **Flex thickness:** 0.11 mm is JLC's finished thickness including coverlay (as used here).
- No INT test pads: there is no room left, and the chips are polled.
