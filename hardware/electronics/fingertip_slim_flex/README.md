# Flex board for the slim fingertip (silkscreen "TENDRA V3.5S")

> **Routed and checked, not ordered (2026-12-26).** Fold a paper copy on the printed shell first (below).

The same circuit and parts as V3.2 ([`../fingertip_v3_flex/`](../fingertip_v3_flex/README.md)), laid out for the 13 mm tip in
[`../../cad/fingertip_slim/`](../../cad/fingertip_slim/README.md). Shopping list: V3.2's [`BOM.md`](../fingertip_v3_flex/BOM.md).
**The V3.2 board does not fit this tip, nor this board the old one.** Throw away files named V3.3S (flat across) and **V3.4S (faulty: ghost touches)**.

**The grid bends both ways** (`slimgrid.py`): a 0.2 mm slit above row 3 makes two petals. Rows 4-10 are therefore two halves, each with its own
return on the back. The halves meet **below the grid, under the coverlay**. Never between the rows: the film lies on bare gold there, and a bare
line of row 8 between rows 0 and 1 made touches show up at row 8 too (V3.4S; up to 37 % in simulation, now 0.01 %). `slimgrid.strays()` and a test guard this.
The price of the slit: a bare stripe 0.9 mm wide down the middle, smaller gold dots (0.65 mm), lines of 0.09 mm, and a grid that starts 1.4 mm further from the joint.
The PC software knows every cell's place (`tendra.fingertip`, pad `v3.5s`).

Everything here is made by V3.2's scripts; never edit by hand:

```bash
# 1. sizes: hardware/cad/fingertip_slim/slim.py writes out/board.json
# 2. route (~2-3 min) and check
TENDRA_BOARD=slim uv run --no-project --with numpy --with numba --with matplotlib --with shapely --with scipy python hardware/electronics/fingertip_v3_flex/layout.py
TENDRA_BOARD=slim "<KiCad 10>/bin/python.exe" hardware/electronics/fingertip_v3_flex/gen_board.py --fab
# 3. slim.py again: it folds the real board and checks it
```

To upload: `fab/tendra_v3.5s_gerbers.zip`, `fab/bom.csv`, `fab/cpl.csv`.

## Checked

- KiCad: 0 rule errors, nothing unconnected. 199 mask warnings, the same kind as V3.2 (199 is probably where KiCad stops counting).
- **Independent review, twice (2026-12-26), on the real gerbers:** the first found V3.4S's ghost touches; the second found V3.5S clean: 88 cells, no shorts, every row and column one
  piece, every chip pin on the same net as V3.2, zip = board.
- Folded in the computer: clear of every hard part, strain at most 2.0 % (4 mm² above 1 %), no via, part or stiffener in a bend.
- Bends (middle of the flex): 1.6 mm at the joint end, 1.0 at the sheet's edge, 1.2 onto the back. The 1.0 mm one is just under
  JLCPCB's advice (10 × thickness = 1.1). Fold it once, slowly, round a 2 mm rod.
- An independent review of V3.3S found the back's stiffener reaching into the last bend. Fixed, and `slim.py` now tests for it.

## Before ordering

0. **Film test** ([`BOM.md`](../fingertip_v3_flex/BOM.md) section 1): a cell must stay above **3 kΩ** at the hardest press, or a row pin gives more than 15 mA.
   Cut the film with [`film_template.svg`](../../cad/fingertip_slim/out/film_template.svg).
   Ask JLC in writing: 12 µm copper; bare gold gaps of 0.10-0.12 mm inside the grid; the 0.2 mm slit (round end r 0.1, no relief hole, outline ±0.05 mm);
   the 0.345 mm coverlay rim beside the grid; the coverlay islands under U5 and U6.
1. Print the outline 1:1 on paper with a piece of 0.2 mm card as the stiffener, and fold it on the printed shell.
2. V3.2's open points still count: the pressure-film test and JLC's answer about the coverlay (its BOM and README).
3. First step worth its money: a few bare boards without parts, to test fold, slit and film together. **Measure R0-R3 before and after folding:** the side
   bend starts 0.05 mm from the coverlay's edge at 1.0 mm radius, so those lines are 0.2 mm wide there.
