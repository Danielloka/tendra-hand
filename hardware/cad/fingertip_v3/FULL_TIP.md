# Full sensing tip (fingertip v3)

*2026-12-23, redrawn 2026-12-24 for the new Hall chip (TLE493D-W2B6). CAD and board pass our checks, the rest is simulation. **Not printed, not ordered, nothing measured.***

A fingertip that feels **where** (88 touch cells), **how hard and in which direction** (3 forces, 3 torques) and **vibration** (slip).

![views](out_full/views.png)

See it in 3D and press it yourself: open [`viewer/index.html`](viewer/index.html) in a browser.

## How it works

- A stiff printed shell floats on 15 small silicone pads round a printed bone. Four Hall chips in the shell watch four magnets in the bone, so any push on the shell is measured, wherever it lands.
- On the pad lies a sheet with 8 × 11 gold cells, then a thin pressure film, then 0.8 mm of silicone skin. Where you press, the film conducts better.
- **They check each other:** the film gives a fine picture but drifts. The magnets give the true force. The software scales the picture until both agree.
- A small chip under the nail cap reads everything about 300 times a second and sends it over 4 wires.

## Simulated results (`wrench.py`, `pads.py`, `research/experiments/2026-12-23-touch-grid/`)

| | Result |
|---|---|
| Where is the touch? | 0.08 mm typical, 0.4 mm worst 5 % |
| Force, pushes above 1 N | 1.5 % typical, 7 % worst 5 % |
| Force noise x / press / z, one reading | 340 / 140 / 175 mN |
| … average of 8 readings (~25 ms) | 120 / 50 / 60 mN |
| … average of 30 readings (~0.1 s) | 60 / 26 / 32 mN. **The goal of 20 mN is not met** |
| **False force from touching steel** | **0.2 N** (goal ≤ 0.3) |
| Field at the chips, at rest / hardest push | 50 / 73 mT (the chips read to at least 160) |
| … with every chip and magnet 0.1 mm off (1 σ) | 0.3 % of 3000 random builds pass 160 mT |
| Most movement of the shell (hard stop at 0.40) | 0.31 mm at 20 N straight; **0.39 at 20 N + 12 N sideways: almost no margin**. With softer silicone than assumed it reaches the stop at about 16 N + 10 N. There, force passes the sensor by; nothing breaks |

The older, better noise numbers (64 / 22 / 27 mN) came from a magnet formula that is wrong this close to a magnet.

**Assumed:** silicone stiffness, magnet strength, how the film behaves. **Not in the simulation:** the shell's floor bending under the Hall
chips (a reviewer's estimate: 15–25 % extra signal, depending on where you press; gluing the Hall section over its whole back and
calibrating at several places should remove most of it), creep, hysteresis, temperature of the
film and the rubber.

**Expected, not measured:**
- Warm magnets are weaker (about −0.12 % per °C). Uncorrected, that reads as about **0.1 N of false press per °C**. The software corrects it with the chips' own thermometers.
- Lightest touch: 0.05–0.1 N. Two touches seen as two: from about 3 mm.

## Parts

| File | What |
|---|---|
| `full_params.py` | All numbers |
| `full_tip.py` | Builds and checks everything into `out_full/`; run it in groups: `inner outer bone cap`, `shell_pad shell_nail sleeve`, `core walls mould_pad mould_nail`, `fits` |
| `render_full.py` | The picture |
| `hardware/electronics/fingertip_v3_flex/` | The board, with order guide and first power-on |

**Print (PETG, 0.2 mm nozzle, 0.1 mm layers):** shell_pad pad face down with the curved end supported (sand it: steps show up in the touch picture), shell_nail nail flat down, cap open side down, bone on its back, moulds and core any way up. `sleeve` is cast, not printed.

## Shopping list

Everything, with shops and prices: [`hardware/electronics/fingertip_v3_flex/BOM.md`](../../electronics/fingertip_v3_flex/BOM.md).

## Assembly

1. **Dry fit first:** print bone, shell halves and cap. Nothing should rub when the shell moves 0.3 mm each way. The Hall section has 0.2 mm of room on each side: if its cut edge is rough, file the edge, not the shell.
2. Cut the thread in the screw hole once with a steel screw, **before** the magnets go in. Later, turn a screw backwards until it drops into the same thread.
   Then the magnets into the bone with CA glue, **flush** with the surface, checkerboard (diagonal ones the same way). Mark N first.
3. Cut 15 pads from the 1 mm sheet: 6 × (2.5 × 2.5), 4 × (2.0 × 2.5), 2 × (2 × 2), 1 × (5 × 2), 1 × (5 × 1.3) at the joint end, 1 × (3 × 2) on the notch in the back. A thin film of silicone adhesive, in the middle of each groove, sides free. **No grease.**
4. Test and flash the board flat (board README). Then bend the U only **to about 90°**, round a 1.6 mm rod.
5. Hall section into the pad half, pushed toward the tip, its **whole back** glued with a very thin film of epoxy: this makes the floor about 6 × stiffer. No tape here (it eats the chips' room). Let all glue cure, wet the side pads with isopropanol, bone in, nail half on. Hold it with the **temporary M1.6 × 6 brass screw**.
6. Wind 2–3 turns of thread in the groove (it also crosses the nail flat), lock the knot with CA at the side of the tip, where the groove is deepest. This must be done **before** the sheet covers the groove.
7. Finish the fold while taping the sheet onto the pad face, over the thread. Lead the arm round the +x side and tape the tab onto the nail flat. Place the tab where the cap fits over it; the arm is about 0.3 mm longer than it needs, so don't pull it tight.
8. Lay the film on the grid. Cut it so that it lies **wholly inside the coverlay window**. Tack it with one strip of thin tape, 10 × 2 mm, across the joint end (8.1–10.2 mm from the joint axis along the sheet), not over the cells.
9. Sleeve on (its bead goes in the groove on the −x side). A thin line of **neutral-cure** silicone adhesive along the open end only, with a small gap as an air vent. Fill the 0.5 mm slot where the arm passes under the cap too. Glue that smells of vinegar corrodes the board.
10. Hold the tip closed (two pads push it open with about 10 N), take out the temporary screw, put on the cap so it clamps the sleeve's edge, and drive the **M1.6 × 8 brass** screw gently.
11. Bench: glue the connector into its seat in the block. The tail must **bow about 2 mm**: a straight tail would carry half of a lengthwise force past the sensor. Finger: cut the tail off at the printed line and solder 4 wires (board README).

**Sleeve:** the mould has 0.1 mm of play round the core. If the halves don't close, sand the core's block; if the core rattles, add a strip of tape. Release agent on mould and core, core in, bolt the halves. Hold the tip end up, inject through the 2 mm hole in the side until silicone comes out of every vent; tilt and tap it, two small corners can trap air. The core is made 0.12 mm low over the pad to help the sleeve's edges sit tight. Don't count on it pressing the film: in the middle of the pad the rubber just bridges, so the preload there is about zero.

## Tests, in this order

| Test | Pass |
|---|---|
| 1. The **5 × 2** silicone pad in its groove, 10 N on a scale (a 2.5 × 2.5 pad gives about 0.4 mm) | 0.15–0.25 mm |
| 2. Film on a bare board with a multimeter, 1–300 kPa | steady, repeatable; each cell stays above 3 kΩ |
| 3. Skin over film on a flat plate with 0 / 0.1 / 0.2 mm squeeze | no dead zone at 0.1 |
| 4. Whole tip: known weights, 6 directions, 0–20 N | error ≤ 5 % |
| 5. 10 N lengthwise with the tail bowed and straight | bowed: no change |
| 6. Poke 20 marked points with a 1 mm pin | within 0.5 mm |
| 7. 10 N for 10 min; 1000 presses | back within 2 %; gain change < 5 % |
| 8. Knife, pan, magnet | ≤ 0.3 N after correction |
| 9. Warm it from 20 to 35 °C | ≤ 0.3 N after correction |

## Known limits

- **Bench version.** On the real V1 finger the tail would need 6–10 mm of extra length when the DIP bends, and the shell passes only 0.2 mm from the middle phalanx. For the finger: cut the tail and solder 4 thin wires (`hardware/electronics/hand_wiring/README.md`), and start the shell 0.5 mm further out.
- 15.0 × 16.2 mm and 29.3 mm past the DIP: 2 mm wider and 3.8 mm longer than V1's tip.
- Meant for 20 N on the pad; not proven until tests 1 and 4.
- The U-bend has a radius of 0.77 mm, 7 × the flex's thickness. JLCPCB advises 10 × (1.1 mm), which has no room here. One copper layer runs through the bend and it is bent once. The bare-board fold test decides.
- Reviewed by the electronics, firmware and mechanical reviewers. The redraw of 2026-12-24 was reviewed again the same day (electronics and mechanics): nothing blocks a dry fit. The changes made after that (more room in the cap and moulds) are checked by our scripts only.
