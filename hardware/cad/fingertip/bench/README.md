# Bench test rig for the single-taxel and fingertip tests

Printable fixtures for steps 2, 3, 6 and 7 of `research/experiments/2026-12-05-fingertip-sensor/PLAN.md`. They answer the open questions of `magnetics/RESULTS.md`: **which magnet (Ø2×1 or Ø3×1), which soft gap (2.5 / 3.5 / 4.5 mm), which silicone, how much force the skin takes before the chip saturates, how big the shear signal is, and how much steel and a second fingertip fool the sensor.** Everything is a CadQuery model: numbers in `bench_params.py`, code in `bench.py`.

```
uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip/bench/bench.py
```
Output in `out/`: one STL (already in printing orientation) and one STEP per part, `views_overview.png`, `checks.json`.

## Where the numbers come from

- **Adafruit MLX90393 breakout, product 4022** (STEMMA QT): read from Adafruit's own Eagle file `Adafruit MLX90393 QT.brd` in <https://github.com/adafruit/Adafruit-MLX90393-PCB>. Board **25.4 × 17.78 mm** (1.0 × 0.7 in), corner radius 2.54. Four plated holes **Ø2.5** at (2.54, 2.54), (22.86, 2.54), (2.54, 15.24), (22.86, 15.24) from the lower-left corner (pitch 20.32 × 12.7). The **chip centre is at (12.573, 8.255)**, i.e. 0.127 mm left of and 0.635 mm below the board centre. Two JST-SH plugs sit on the two short ends. Not in the file, so **assumed**: board 1.6 mm thick, chip top 1.0 mm above the board. **Check both with calipers** (and the tallest part within 7 mm of the chip: the model assumes at most ~1.3 mm).
- Stack numbers (magnet, cover 1.0, gap 3.5, hole allowance) are read from the fingertip's `params.py`, so the bench and the fingertip agree.

## Parts (files in `out/`)

| Part | Files | What it does | Print |
|---|---|---|---|
| Breakout holder | `holder_base`, `holder_lid` | Base has 4 pins Ø2.3 in the board's holes (±0.1 mm). Lid has 4 hold-down tabs, a window for the puck and STEMMA QT notches at both ends. **Window datum:** push the puck into the −X −Y corner and its magnet is exactly over the chip (window 14.4 for a 14.0 puck, so ±0.2 worst case). 2 × M3×12 + nuts clamp it (nut traps below). | PETG or PLA, 0.2 layer, 3 perimeters |
| Puck moulds | `puck_mould_g2.5 / g3.5 / g4.5`, `puck_lid`, `puck_template_D2 / D3` | See "Making pucks". Each cast makes 4 pucks: 2 with a chamfered corner (= N pole out), 2 plain (= S out). | PETG, 0.12 layer for the cavity floor, wipe with mould release |
| Press fixture | `press_crossbar`, `press_leg`, `press_leg_mirror`, `press_knob`, `press_rod_screw`, `press_rod_weights`, `press_head_flat6x6`, `press_head_ball10` | Gantry that **straddles the scale** (feet on the table), so the screw force goes through the puck into the scale, not into the gantry. | PETG, 4 perimeters |
| Stage | `stage` | Plate with a pocket for the holder, interference-post pins, a pulley fork at one end and a screw bracket at the other. Sits on the scale or the table. | PETG |
| Shear parts | `shear_slider`, `shear_pulley`, `shear_hanger` | Slider with an 8 × 8 mm pad, pulley for the hanging weight, cup for coins or calibration weights. | PETG |
| Interference jig | `jig_posts_d2 / d4 / d8 / d16`, `jig_carrier` | Carrier plate held 2 / 4 / 8 / 16 mm above the puck by pairs of posts. | PETG, posts and carrier flat on the bed |

All parts fit a 220 × 220 mm bed (largest: crossbar 160 × 30, stage 147 × 84). Printing needs no supports: hex nut traps open to a face, pins and bores are vertical, the lid and templates print plate down with the plugs up. Fits: pins −0.2 mm, bores and sliding fits +0.2 mm, holes +0.15 mm (`HOLE_ALLOW`), nut traps +0.25 across flats. **Print the holder first and test-fit your board; adjust `CLR`, `PIN_CLR` in `bench_params.py` if it is too tight or loose.**

### Hardware to buy or find

- **M4 threaded rod, 80 mm** (0.7 mm per turn) or M3 (0.5 mm per turn; set `SCREW = "M3"` and rebuild); **8 M4 nuts** (3 stack inside the boss, 3 in the shear bracket, 2 on the knob) and 4 more M4 × 25 bolts + nuts for the crossbar-to-leg joints (M4 × 25: 2 per end).
- 2 × M3 × 12 screws + 2 nuts for the holder (**nylon if you have them**: steel near the sensor is itself an interference source; the screws are 20 mm from the chip), 1 × M3 × 25 bolt + nut as the pulley axle, optionally a 623 bearing (3 × 10 × 4) in the pulley.
- Thin braided line or strong sewing thread (about 1 m), a plastic card for levelling silicone, mould release, a drop of silicone adhesive or Sil-Poxy, petroleum jelly.
- Measure **your scale's platform width** and its **height above the table** and set `SCALE_SPAN` (default 160) and `SCALE_H` (default 20) before printing the crossbar and legs.
- Your kitchen scale in 0.1 g mode, calibration weights, calipers, a compass or a second magnet to find N.

## Making pucks (2 casts, about an afternoon)

A puck is 14 × 14 mm and 4.5 / 5.5 / 6.5 mm thick (= gap + 1.0 magnet + 1.0 cover). It sits on a 5 × 5 mm **foot** over the chip and is relieved 0.5 mm elsewhere, because the breakout has taller parts (resistor packs, 10 µF caps) around the chip. (The real fingertip's skin sits on a flat board, so a puck is softer than the fingertip; the **trend** between magnets, gaps and silicones is what you read. If your calipers show nothing taller than the chip, set `PART_RELIEF = 0` and rebuild.)

1. Spray mould release on the mould, the lid and the templates.
2. **Cast 1, the soft gap layer:** mix **Dragon Skin 10** (the soft body), degas if you can. Put `puck_lid` upside down on the mould (plugs down into the cavities; chamfered plugs over the chamfered cavities), clamp with two rubber bands. Pour through the Ø3 hole of each cavity until silicone shows in the Ø1.2 vent. Cure fully (see the kit's time). Remove the lid, cut the two small sprues flush with the layer. The layer is now exactly `gap` thick.
3. **Place the magnets:** put the matching `puck_template` (D2 or D3) on the mould. Put a tiny drop of uncured silicone on the layer through each hole, drop a magnet through the hole **with the pole you want facing UP** (up = toward the finished surface). Find N with a compass (its north needle points to the magnet's S face; N face repels the needle's north end) and write down which stack is which. Chamfered cavities get N up, plain cavities S up, always, so you can tell pucks apart later. Lift the template straight up. Check with calipers or by eye that the magnet is centred.
4. **Cast 2, cover:** mix **Dragon Skin 20** (two-material puck, like the fingertip) or Dragon Skin 10 again (single-material puck). Pour into the cavity until it is above the rim and draw the plastic card across the rim to level it. The 1.0 mm layer over the magnet is set by the cavity depth. Cure, then peel the pucks out (slide a thin blade along the walls; they come out foot-side first).
5. Label the bottom (foot side) with a marker: gap, magnet, silicone, N or S.

Set to make: gaps **2.5 / 3.5 / 4.5** × magnets **Ø2×1 / Ø3×1** × (DS20 over DS10, DS10 only) = 12 pucks, 3 casts per material. (Cast 4 pucks of each gap with the same magnet; a puck set for Ø3×1.5 magnets needs `MAGNETS` extended and a mould one 0.5 mm deeper.)

## Test A: single taxel (step 2). What, how many points, what it decides

**Setup:** holder on the scale, chip wired to the ESP32 (`tactile_bench`, reads only). Slide the puck into its datum corner. Gantry over the scale, **flat 6 × 6 indenter** first. Tare the scale with the holder and the indenter just touching (the rod's weight is then not counted). Press height of a gap-3.5 puck above the scale: 12.1 mm.

1. **Rest and noise (every puck):** 5 s of readings with nothing touching. Write down the rest field per axis and the noise (standard deviation) at your chip settings (gain 0, a few filter settings, read time). Decides: is the rest field below ~50 % of range? Is the noise small against 1 mT?
2. **Force vs field vs displacement (every puck), 12 to 18 points up and 12 down:** turn the knob in steps of **2 marks (0.117 mm with M4)**, at each stop wait 3 s, then note scale grams, knob marks since first touch, and the mean field (Bx, By, Bz). Go up to the chip's range limit (Bz about 40 mT or the signal flat-lining) or 2.5 mm (about 43 marks), whichever is first, then back down in the same steps. Decides:
   - **Gap:** the largest travel and the largest force before saturation. Need at least 1.5 mm and ideally 3-5 N. Gap 3.5 should come out with about 1.8 mm usable travel.
   - **Magnet size:** Ø3 gives about twice the signal but saturates earlier; Ø2 wins unless Ø2's noise swallows the 1 N signal.
   - **Silicone:** force at 1.5 mm travel. Soft (DS10 only) vs DS20 over DS10. You want about 3 N at 1.5 mm; softer than that and the skin bottoms out at 1.8 N.
   - Hysteresis: the gap between the up and the down curve at the same force (down curve read 3 s per step); creep: hold 1 N for 30 s and watch the drift.
3. **Press with the Ø10 hemisphere** instead of the flat head, 8 points up to 2 N, and a **tilted press** (put a 1 mm shim under one side of the holder): Decides whether a rounded contact (a grape, a pen) reads the same as a flat one.
4. **Weights instead of the screw** (check, 5 points): take out the screw and rod, put in `press_rod_weights`, stack calibration weights on the flange (0.5 N = 51 g; add the rod's own weight). Same field readings. Decides whether the screw's friction fooled you.

## Test B: interference (step 3)

Put `stage` on the table, the holder in its pocket, a gap-3.5 puck in place, and `jig_carrier` on the posts for distance d (2, 4, 8, 16 mm; plate bottom at d − 0.8 above the puck surface, for a 5.5 mm puck; for other pucks add the thickness difference). Record the field change from the rest field.

1. **Steel:** a steel spoon bowl, knife blade, small pan base (lay it on the carrier; its underside is 0.8 mm above the second puck distance, so d + 0.8) and a **fridge magnet**. 4 distances, 3 objects: tare before bringing the object, 5 s each. Decides: how many mT a steel object fakes at each distance (the simulation said about 1.3 mT touching, 0.07 mT at 4 mm), and so whether you need a reference chip.
2. **Second puck pinch:** put a second puck upside down (surface facing the first one) in the carrier window, d = 2 / 4 / 8 / 16 mm. Do N over N and N over S. Decides how much a pinch partner adds (simulated up to 2.4 mT at 2 mm).
3. Also move the carrier sideways by hand (±3 mm) at d = 4: this is the part a tare cannot remove.

## Test C: shear and slip (steps 6 and 7)

Holder in the stage pocket, slider on the puck, **the slider's 8 × 8 pad centred over the magnet** (the pad is centred on the slider). Put calibration weights on the slider for the normal load (**keep the stack low and centred**, under 5 N, or the slider tips: the weight height times the pull must stay below half the pad width times the weight).

1. **Displacement control (screw):** put the knob screw through the bracket nuts (the pointer arm is on the bracket). Turn until it touches, then in steps of **1 mark (0.058 mm)** up to 1.0 mm (17 marks), noting the field. Do it at 3 normal loads (for example 1, 2, 3 N). Decides the **shear signal per mm** (simulated 3.3 mT/mm at gap 3.5) and whether the pad's friction holds to 1 mm.
2. **Force control (string):** screw backed out; tie the line to the slider (up through the hole to the knot recess on top), over the pulley, to `shear_hanger`. Add coins or weights in 10 g steps (0.1 N) until the slider slips. Record field against hanging weight. Decides the **slip threshold** (the ratio of pull to normal load) and what the signal does at the moment of slip (a sudden jump in the in-plane field = the slip detector for step 7). The hanging weight pulls down on the stage too, so the scale reading rises by the hanging weight; subtract it.
3. **Slip with an object:** press any object (a pen, a glass) on the puck with a known weight and pull it by the line; repeat with the foot-down side wet or oily. 10 pulls each. This is data for the slip detector.

## What the three tests decide

| Open question | Decided by |
|---|---|
| Magnet Ø2×1 or Ø3×1 | A2 (range and noise vs signal) |
| Gap 2.5 / 3.5 / 4.5 | A2 (usable travel and force before saturation) |
| Silicone: DS10 only, DS20 over DS10, firmer layer | A2 (force at 1.5 mm), A4 |
| Is a hard stop or a stiffer top layer needed | A2 (force at saturation vs the 3-5 N goal) |
| Chip gain and filter settings | A1 |
| Steel interference, need a reference chip | B1 |
| Pinch interference and pairing | B2 |
| Shear gain and slip detection | C1, C2, C3 |

## Notes and limits

- The crossbar bends about 0.035 mm under 10 N (beam estimate, PETG), small against the 0.058 mm per knob mark. Use the weight check (A4) once to confirm.
- A puck is not bonded to the board and rests on a 5 × 5 foot, so absolute force vs travel differs from the fingertip's. Compare options with each other, then repeat the winner on the fingertip test block (step 5).
- The 623 bearing and the grooved pulley have a little friction (a few percent of the hanging weight): use the field vs weight curve, not absolute numbers, for slip.
- No printed part touches the magnet field except the M3 screws and the nuts in the bracket and boss; use brass or nylon if you see an offset when you move the screws.
- Reference points above the scale: puck top 12.1 mm; rod top at contact 67.1 mm; the 3-nut stack and its web sit at 77 mm to 91 mm (`checks.json`).
