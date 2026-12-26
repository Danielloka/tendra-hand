# Wire tray and its bending rig

The tray lets four thin wires cross a finger joint without a sharp bend (why and where: `hardware/electronics/hand_wiring/README.md`).
This rig answers one question before any finger is changed: **do the wires survive 100,000 bends?** The tray in it is the real one.

> Not printed yet. The CAD checks pass: no part touches another from −5° to 95°, and the calculated wire shape passes freely.

`uv run --no-project --with cadquery python hardware/cad/wire_tray/rig.py` builds, checks and writes `out/*.stl` + `out/rig.step` (~1 min).
All sizes: `params.py`. The tray's own numbers are at the top; the finger gets the same ones.

## Parts for one rig (make 2–3; one ESP32 drives up to 3)

7 prints (~34 g PETG, 0.2 mm nozzle) · 1 × MR128ZZ bearing (as in the forearm) · 2 × M3 × 30 + nuts · 2 × M2 × 8 (fixed clamp) + 3 × M2 × 6 (arm clamp, centre) self-tapping ·
1 micro servo, metal gears (MG90S size), with its straight horn and screws. Shared: ESP32-S3 with **nothing else connected**, 5 V supply for
the servos (≥ 2 A), 1 kΩ per rig, multimeter.

**Measure your servo first** (`SERVO_*`, `TAB_TO_HORN`, `HORN_W` in `params.py`): these differ between makes.

## Build

1. Sand the tray floor and both groove mouths smooth. A burr here would fail the test for the wrong reason.
2. Press the bearing into the bridge from below. Push the lid's hub up through it, put the dog on top, one M2 × 6 down the middle.
   **Not M2 × 8** here or in the arm clamp: in the middle it bottoms out before it clamps, in the arm its tip hits the bridge from about 60°.
   It must turn freely with no up-and-down play.
3. Cut 4 wires of ~250 mm. Lay them in the **fixed clamp**, screw it down over a drop of neutral-cure silicone.
   The small rib on each clamp plate presses on the wires, laid 2 × 2 (it is made for Ø0.33 wire). For thinner wire, put a strip of tape
   under the rib until a gentle pull doesn't move the wires: a wire that slides in the clamp spoils the test.
4. Set the lid to **0°** (arm straight away from the fixed side), lay the wires through its groove with **14.5 mm free** between the two
   groove mouths, and clamp them. Mark both wires' length with a pen first: 13.8–15.6 mm is allowed.
5. Bridge and deck on, two M3 × 30. Look in from the side: the wires must lie loose, none crossed or pinched.
6. Join the wires **in series**: at the moving end solder 1–2 and 3–4, at the fixed end 2–3. Two leads remain, 1 and 4.
7. Wire 1 → 1 kΩ → 3.3 V, and the point between wire 1 and the resistor → GPIO 15 (rig 2: 16, rig 3: 7). Wire 4 → GND.
8. Servo signal → GPIO 4 (5, 6), power from the 5 V supply, all grounds joined.

## Run

`cd firmware && pio run -e wire_test -t upload`, then `pio device monitor -e wire_test`. Nothing moves until you say so.

| Command | |
|---|---|
| `M 1500` | Hold a position for 60 s, then let go (so a blocked servo can't cook). Fit the horn so the arm stands in the middle (45°), then find the pulses for −5° and 95° |
| `P 1000 2000` | Set those two pulses. **Stay inside −5…95°:** past it the arm hits the fixed clamp |
| `G 100` | 100 cycles while you watch. Then `G` = 100,000 (~28 h at 1 per second). A mistyped number is refused |
| `R`, `X`, `Z` | Status, stop at once, clear the counts |

Every 100 cycles it prints the number of breaks (≥ 10 µs), the longest, and the cycle of the first one. **Counts are lost at a power cut:** log the
monitor to a file.

**It does not stop by itself** when a wire breaks or something jams: it runs until the count is reached or `X`. Use a fused or
current-limited servo supply. The first `G` or `M` after power-on can jump, because the servo's position is not known yet: keep fingers clear.

By hand, before, every ~20,000 cycles and after: 40 mA through the chain (disconnect the ESP32), read the millivolts across it.

**Samples:** 3 × 36 AWG, 3 × 40 AWG, 1 × solid Ø0.2. **Pass:** 100,000 cycles, resistance change < 5 %, no breaks. The solid wire *should* break
early; if it doesn't, the rig is too kind and a pass means nothing.
