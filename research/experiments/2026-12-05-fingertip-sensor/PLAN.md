# Fingertip touch sensor: build plan (2 × 2 magnets per finger)

*Plan, 2026-12-05. Owner's decisions: **2 × 2 grid, 4 magnets over 4 three-axis magnetic sensors in every fingertip**, under silicone. Use the fingertip in the Fusion design **"Tendra Finger"** as the reference. Background and risks: `research/references/hands/magnetic-fingertip.md`.*

Tags: **[measured]** = measured in Fusion or the repo today; **[estimate]** = my calculation or judgement, to be checked on the bench; **[check]** = look up before ordering.

---

## 1. Reference fingertip (Fusion "Tendra Finger")

Measured read-only from the open document "Tendra Finger", body `Body30 (1) (1) (1) (1)` (the distal phalanx). The finger lies along −Y and is rotated 45° about Y in that file, so the sizes below are in the finger's own frame. **[measured]**

| What | Value |
|---|---|
| DIP axis | y = −67.0 mm, Ø4 pin hole (r 1.98), knuckle r 7.5 / 8.5 |
| Tip block (pad zone) | y −74 … −90, so **~16 mm long** beyond the knuckle slot |
| Cross-section of the tip block | **~14.5 mm wide × ~14.5 mm thick**, rounded corners, solid |
| Tip rounding | one side curves down from y ≈ −83 to the end; the other side stays full to y ≈ −88 |
| Flat pad area for a sensor board | **~13 × 11 mm** (width × length, y −74 … −85) |
| Volume | 4.4 cm³ |

For comparison: the V1 export (`v1_export/meshes/*_distal.stl`) has a smaller tip of **11 × 15 × 30 mm** (all four fingers are the same). The V1 thumb tip is **19.4 × 19.5 × 30 mm**. **[measured]**

**Confirmed by the owner (2026-12-05):** (a) "Tendra Finger" is the finger V1 will use (not the 11 mm V1 export); (b) the palm (pad) side is the side that stays full to the tip; the other side curves down toward the end.

## 2. The sensor in one picture

```
        silicone skin (cap, replaceable)
   ┌──────────────────────────────────────┐   ← outer layer 0.5–1 mm, firmer, textured (grip)
   │   [N]          [S]                    │   ← magnets Ø2–3 × 1 mm, alternating polarity
   │                                       │   ← soft layer, gap 3–4 mm (this compresses)
   │  ▣ MLX       ▣ MLX                    │   ← 2 × 2 chips, 6 mm pitch, on a 12 × 12 mm PCB
   ╞═══════════════════════════════════════╡   ← PCB 0.6–0.8 mm in a pocket in the printed core
   │        printed distal phalanx         │
   └──────── 4 wires (3V3, GND, SDA, SCL) → DIP → PIP → MCP → palm hub
```

Top view of the 2 × 2 grid (checkerboard polarity, so diagonals match):

```
   N   S        chip addresses   0x0C  0x0D
   S   N                         0x0E  0x0F
```

## 3. Key numbers (first guesses, bench test will decide) **[estimate]**

- **Grid:** 2 × 2, **6 mm pitch** in both directions. That fits the ~13 × 11 mm pad with ~1 mm of margin.
- **Magnet field on the chip axis** (N52, Br ≈ 1.44 T, single magnet, no neighbours):

  | Magnet | gap 4 mm | 3.5 mm | 3 mm | 2.5 mm | 2 mm |
  |---|---|---|---|---|---|
  | Ø2 × 1 mm | 8 mT | 11 | 15 | 24 | 39 |
  | Ø3 × 1 mm | 15 mT | 21 | 30 | 44 | 68 |
  | Ø3 × 1.5 mm | 20 mT | 28 | 39 | 57 | 86 |

  The MLX90393's range is 5–50 mT, set by its programmable gain (Melexis datasheet). Besides the 4 A0/A1 addresses, other ordering codes have a different base address, so a 5th (reference) MLX90393 can share the bus if it is a different ordering code **[check the ordering-code table]**. So the chip must not see more than ~45 mT at full compression. Two good starting points are: **Ø2 × 1 at a 3.5 mm gap** (11 → 39 mT over 1.5 mm of compression) and **Ø3 × 1 at a 4 mm gap** (15 → 44 mT over 1.5 mm). The eFlesh fingertip uses 4.8 × 1.6 mm magnets, which are too big for a 6 mm pitch and too strong at this gap.
- **Skin thickness over the pad:** ~5 mm (3.5–4 soft + magnet + 0.5–1 outer). On the sides and back, ~1 mm.
- **Outer size of the finished tip:** the printed core gets ~3 mm thinner on the pad side to make room, so the finished tip is about **16–17 mm thick × 16 mm wide**, close to a human fingertip.
- **Force range:** 0.05–5 N (V1 can push ~3.4 N at the tip).
- **Read rate goal:** 200 Hz for all 4 chips of a finger (fast enough for slip by shear/normal ratio).

## 4. Electronics

### 4.1 Fingertip board "TT-4" (one per finger, 5 per hand)

- **Size:** 12 × 12 mm, 2-layer, **0.6 mm thick** FR4 (thin so the tip stays slim).
- **Parts:** 4 × MLX90393 (QFN-16, 3 × 3 mm), 4 × 100 nF 0402 decoupling, maybe one 1 µF. Each chip's A0/A1 pins are tied to give **0x0C, 0x0D, 0x0E, 0x0F**. Use the same part-number suffix on all four (the suffix sets the address range) **[check]**.
- **No pull-ups on the tip:** they go on the hub, one set per finger.
- **Connection:** 4 pads at the back edge (3V3, GND, SDA, SCL). Optional 5th pad for the chips' INT/DRDY line (lets the hub know a reading is ready).
- **Optional reference sensor:** a TMAG5273 (different chip, different I²C address, so it shares the same bus) on the back (nail) side of the core, far from the magnets. It sees only the background field (steel, the other fingertip's magnets), so we can subtract it. Decide after the interference test (step 3).
- **Made by:** design in **KiCad** (open source, fits the project). QFN chips are hard to solder by hand, so order the boards **assembled** (e.g. JLCPCB PCBA). Check that the MLX90393 is in stock there **[check]**; otherwise send them the chips or use a hot-air station with stencil.
- **Alternative chip:** TMAG5273 (SOT-23, larger range ±133 mT for the A2 version, programmable address, easy to solder by hand). Keep it as plan B if the MLX90393 is hard to get or saturates.

### 4.2 Wires through the finger

- 4 (or 5) very thin wires: **36 AWG silicone-insulated** (very flexible) or a custom **flex PCB tail**. Start with wires; flex PCB later if wires break.
- They must cross the DIP, PIP and MCP **on or near the joint axis**, like the pass-through tendons, so bending doesn't stretch them. Route them on the side away from the DIP linkage plates (the linkage is on the −x side) and outside the tendon channels.
- Leave a small service loop in the palm.

### 4.3 Hub in the palm (for the full hand, later)

Two options:

| Option | How | Pros / cons |
|---|---|---|
| **A. TCA9548A mux** on the main ESP32-S3's second I²C port | One mux channel per finger (each finger reuses 0x0C–0x0F) | Simple, one chip. ~200 Hz for 20 chips is tight but possible **[estimate]**. Adds load to the ESP32 that runs the servos. |
| **B. Small tactile MCU** (e.g. RP2040) | 5 I²C buses in parallel (PIO), reads all fingers at the same time, sends packets to the main ESP32 or straight to the PC | Faster (400 Hz+), keeps the servo controller free. One more board and firmware. |

**Recommendation:** use A for the bench and the first hand; plan B when we need speed. Decide once the bench shows the real read time per chip.

## 5. Mechanical assembly of one fingertip

1. **Printed core (PETG):** the Tendra Finger distal phalanx with a **12.4 × 12.4 × ~1 mm pocket** on the pad side for the board, a **Ø1.5 mm wire channel** from the pocket to the DIP axis, and a **groove (lip lock) around the tip** for the skin cap. The pad side is ~3 mm lower than now.
2. **Board:** pressed into the pocket and held by **two printed clips or one M1.4 screw**, not glue, so it can be swapped. The wires are soldered on before the board is fitted.
3. **Skin cap (silicone, cast in a printed mould):**
   - The mould has **4 small pins/pockets** that hold the magnets at the exact grid positions (±0.3 mm over the chip centres) with the polarity marked.
   - **Cast 1:** soft inner layer (e.g. **Ecoflex 00-30**) with the magnets in it.
   - **Cast 2:** a thin firmer outer layer (e.g. **Dragon Skin 10/20**) with a fingerprint-like texture for grip.
   - The cap has an **inward lip** that snaps into the groove on the core, plus a key so it can only go on one way (keeps magnets over the right chips).
4. **Alternative skin (compare on the bench):** eFlesh-style **TPU 95A print** with a pause to drop the magnets in, then a thin silicone coat for grip. No mould, stiffness tunable in CAD.
5. **Fit check:** the finished tip must still clear the neighbouring fingers and the thumb in a pinch.

## 6. Step-by-step plan

| Step | What | Output | Needs |
|---|---|---|---|
| **0. Decide** | Confirm the reference fingertip (§1), palm side, and that we design the PCB ourselves in KiCad | Go-ahead | Owner |
| **1. Order parts** | §7 bench list | Parts at home | Owner, ~1–2 weeks shipping |
| **2. Single-taxel test** | One MLX90393 breakout, a printed holder, one magnet in a silicone puck. Try magnet sizes and gaps. Measure field vs force with a kitchen scale, noise, saturation, read time | Magnet size + gap + silicone choice | Bench firmware `tactile_bench` (reads only, no motors), PC logger |
| **3. Interference test** | Same rig: steel spoon, knife, pan, fridge magnet, a second magnet puck at pinch distance | How much steel fools it; do we need the reference chip | Step 2 |
| **4. Design TT-4 PCB** (can run in parallel with 2–3) | KiCad schematic + 12 × 12 mm layout, check, order 5–10 assembled | Boards | Owner approves before ordering |
| **5. Fingertip test block** | Printed copy of the Tendra Finger tip with pocket, TT-4 board, cast cap (silicone) and printed cap (TPU) | 2 complete test tips | Steps 2 and 4 |
| **6. Calibration rig + data** | Printed rig that presses (normal) and drags (shear) with known weights on the kitchen scale; record raw field + force | Dataset, first calibration (polynomial, then a small neural net) | Python in `tendra` (new `tactile` module) |
| **7. Slip test** | Hold an object in a pinch, pull it out slowly; detect slip from the shear/normal ratio and from fast changes | Slip detector + reaction time | Step 6 |
| **8. Integrate into V1** | Finger CAD with pocket, wire channels across the joints, cap groove; thumb tip version; hub (option A); firmware env; MuJoCo touch sensors | V1 fingertips with touch | All above |

Rule at every step: **log it in `research/log.md`**. Firmware changes go through the `firmware-safety-reviewer` before flashing.

## 7. Bench parts list (first order) **[check prices and stock]**

| Part | Qty | Note |
|---|---|---|
| MLX90393 breakout (Adafruit 4022 or similar) | 2 | For steps 2–3; too big for the 2 × 2 grid itself |
| N52 disc magnets, assortment Ø2 × 1, Ø3 × 1, Ø3 × 1.5 mm | ~20 of each | Axially magnetised; mark the poles |
| Silicone: Ecoflex 00-30 trial kit | 1 | Soft layer |
| Silicone: Dragon Skin 10 or 20 trial kit | 1 | Outer grip layer |
| Mold release (e.g. Ease Release 200) | 1 | Silicone sticks to printed moulds without it |
| TPU 95A filament | 1 spool | eFlesh-style printed skin |
| 36 AWG silicone wire | a few metres | Finger wiring |
| TCA9548A breakout | 1 | Only needed when testing several boards |
| Digital kitchen scale (0.1 g) | 1 | Force reference (you may have one) |
| Later: TT-4 PCBs assembled (JLCPCB) | 5–10 | After step 4 |

## 8. Software and firmware (outline)

- **Firmware:** a new PlatformIO env `tactile_bench` on the ESP32-S3: reads the MLX90393s in burst mode and streams compact binary packets (timestamp + 4 × XYZ) over USB. It moves nothing. Later the same reader code goes into `hand_v1_servo` as a `TactileArray` class (one class per driver, project convention).
- **PC (`tendra.tactile`):** serial reader, auto-tare (re-zero when the tip is known to be free), calibration model (field → normal + shear force + contact point), slip detector, a live plot.
- **Sim:** add MuJoCo touch/force sensor sites on the fingertips so learned skills can use the same signals.

## 9. Open questions

1. ~~Reference tip~~ and 2. ~~pad side~~: answered 2026-12-05 (§1).
3. Same TT-4 board in the thumb tip? It fits easily (19 × 19 mm tip), but the thumb might later get a bigger grid.
4. Hub option A or B (decide after step 2's timing).
