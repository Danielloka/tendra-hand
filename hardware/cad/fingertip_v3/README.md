# Fingertip v3

**Two versions:** the **full sensing tip** (touch grid + force + vibration, [FULL_TIP.md](FULL_TIP.md), 2026-12-23) is the one to build. Below is the force-only "wrench tip", its first step.

> **The wrench tip is superseded: don't order it.** Its Hall chip (TLI493D-W2BW) is discontinued. Its force numbers below also came from a magnet formula that is wrong this close to a magnet; noise is really about 1.5 × higher.

## Prototype 1: the "wrench tip"

*2026-12-22. Designed and checked in CAD and simulation. **Not printed, not ordered, nothing measured.** Why this design: `research/experiments/2026-12-22-fingertip-first-principles/README.md`.*

A real-size fingertip that measures **3 forces and 3 torques** wherever you touch it. A stiff shell floats on 15 small silicone pads round a printed bone. Four Hall chips on a board in the shell watch four magnets in the bone. It proves (or kills) the force half of v3. The 8 × 8 touch array on the pad comes next; its 1.36 mm of space is already kept free.

![views](out/views.png)

| File | What |
|---|---|
| `params.py` | All numbers (the board generator reads them too) |
| `tip.py` | Builds `out/shell_pad`, `shell_nail`, `bone` (STL + STEP) and checks them, ~30 s |
| `wrench.py` | Force model: movement, field, noise, steel error, random builds, ~3 min. Runs the full tip; add `old` for this one |
| `pads.py` | Harder check of the bed: pads can slip and lift off, a few seconds. Also the full tip unless `old` |
| `render.py` | The picture |
| `hardware/electronics/fingertip_v3_wrench/` | The sensor board, `gen_board.py --fab` |

## Model results (assumed: 40 A silicone at 1.4 N/mm², N52 at 1.43 T)

| | Value | Goal |
|---|---|---|
| Force noise x / y (press) / z, 8 readings averaged | 39 / 14 / 20 mN | ≤ 20 mN. x needs ~4 × more averaging |
| Steel plate touching the skin | 0.12 N false force | ≤ 0.3 N (v2: 3–5 N) |
| Movement at 20 N on the pad | 0.11–0.15 mm | < 0.4 (hard stop) |
| Worst use of the stop, all loads, slippery pads and ± 10 % sheet (`pads.py`) | 0.33 mm (10 N down on the nail tip) | < 0.4 |
| Field at the chips, rest / peak | 85 / 120 mT | < 160 mT (chip range, typical) |

**Rated load: 20 N on the pad.** Past about 0.25 mm of straight pressing the chips saturate before the stop is reached: firmware must flag it.

CAD checks (`out/checks.json`): walls ≥ 1.1 mm, no part overlaps, the shell can move 0.3 mm both ways along every axis, every pad has 0.3 mm of free room to bulge, the plug clears the block by 2 mm.

**Reviewed 2026-12-22** by the electronics and mechanical reviewers. Mechanical found two blockers, both fixed: nothing but friction held the shell on (now a rib in the nail half with its own pad), and tight pad pockets would have made the bed ~5 × stiffer (now open grooves). The fixes were checked with the scripts here, not by a second review.

## Shopping list (one tip; buy spares)

| Part | Qty | Note |
|---|---|---|
| Sensor board, assembled | 1 (order 5) | 0.6 mm FR4. JLCPCB had almost no TLI493D-W2BW on 2026-12-22, so consign the chips or let them source them |
| TLI493D-W2BW **A0, A1, A2, A3** | 1 of each per tip | Four variants = four addresses on one bus. DigiKey / Farnell |
| N52 disc magnet Ø1.5 × 0.5 | 4 | |
| Silicone sheet **1.0 mm, 40 Shore A** | 10 × 10 cm | Also 30 A and 50–60 A to compare |
| M1.6 × 5 countersunk screw, **brass or nylon** | 1 | Never steel here |
| Silicone adhesive (Sil-Poxy or similar) | 1 | Holds the pads on the bone; CA glue doesn't stick to silicone |
| Dyneema or strong thread | 30 cm | Ties the open end of the shell |
| Qwiic / STEMMA QT cable | 1 | To an ESP32-S3 (3.3 V only) |

## Assembly

1. Print the three parts in PETG, 0.2 mm nozzle, 0.1 mm layers. Shell halves: split face up, supports outside only (sand the pad face afterwards). The bone lies on its back (+y). **Print the bone and shell first and test the fit before ordering the board.**
2. Glue the magnets into the bone with CA glue: **checkerboard** (diagonal ones the same way). Mark N.
3. Measure the silicone sheet: 0.95–1.1 mm is fine. Cut 6 × 2.5 × 2.5, 4 × 2.0 × 2.5, 2 × 2 × 2, 1 × 3 × 2.2, 1 × 5 × 2, 1 × 5 × 1.5. Glue each one in the middle of its groove on the bone with a thin film of silicone adhesive, leaving its sides free. The 3 × 2.2 one goes on the tip-side wall of the notch in the back. **No grease.**
4. Lay the board in the pad half, chips up. Fix it with a drop of glue at the edges (no tape under it: it eats the chip gap).
5. Lower the bone into the pad half, close the nail half, drive the screw gently, wind 2–3 tight turns of thread in the groove, knot it and lock the knot with CA.
6. Bolt the block down with 2–4 × M3. Leave the cable loose: a stiff cable pushes on the shell and reads as force.

## Tests and pass marks

| Test | Pass |
|---|---|
| **First:** one pad in its groove, pressed to 10 N on a scale | about 0.15–0.25 mm of squeeze |
| Known weights in 6 directions, 0–20 N (kitchen scale) | error ≤ 5 % |
| 10 N for 10 min, release | back within 2 % |
| 1000 presses at 10 N | gain change < 5 % |
| Knife, pan, magnet touching | ≤ 0.3 N after correction |
| Warm it from 20 to 35 °C (hair dryer) | drift ≤ 0.3 N after temperature correction |

**Next after a pass:** the 8 × 8 array on the pad (capacitive and resistive coupons), then the MCU and accelerometer inside, then the real finger joint instead of the block.
