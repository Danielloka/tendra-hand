# Sensing fingertip (CadQuery, started 2026-12-05)

A replacement distal phalanx for the **"Tendra Finger"** (Fusion) with touch sensing: **4 taxels on the pad (2 × 2) + 1 taxel on the tip top**, each a 3-axis magnetometer chip under a small magnet embedded in a silicone skin. Plan and background: `research/experiments/2026-12-05-fingertip-sensor/PLAN.md` and `research/references/hands/magnetic-fingertip.md`.

**Two versions** share this code, picked with the environment variable `TENDRA_TIP`:
- `tt5` (default): the tip described below (5 magnets in a two-cast skin cap, flex TT5). Outputs in `out/`.
- `v2`: **fingertip v2** (2026-12-15): + an 8 × 8 capacitive sheet and an MCU tab. See [Fingertip v2](#fingertip-v2-tendra_tipv2) below. Outputs in `out_v2/`.

## Reference geometry (`ref/`)

Exported read-only from the Fusion design "Tendra Finger" (visible bodies, 2026-12-05):
- `ref/tendra_finger_distal.step` / `.stl`: the current distal phalanx (occurrence `Body30 (1) (1):1`), **world** coordinates of that design.
- `ref/tendra_finger_middle.step`: the middle phalanx (root body `Body30`), world coordinates, for DIP clearance checks.

**Fingertip frame** used by all code here: the world frame shifted so the origin is the **DIP axis centre** (world (−8.53, 19.02, 140.98) mm), axes unchanged:
- **X** = DIP axis (finger width), **−Y = palm / pad side**, **+Y = back (nail) side**, **+Z = toward the tip**. Same directions as the V1 world frame. Flexion bends the tip toward −Y.
- Load with: `importStep(...).translate((8.53, -19.02, -140.98))`.

Measured in this frame:

| Feature | Value |
|---|---|
| DIP pin bores (in the distal) | Ø3.96, axis along X through the origin, at x −5.5…−2.5 and +2.5…+5.5 (3 mm each); the middle phalanx has Ø8.1 bores on the same axis |
| Knuckle hub | r 7.5 about the axis (z −7.5…+0.5); narrow neck z 0.5…5 |
| Main block | z 5 … 25.5, **x ±6.5 (13 wide), y −7.5 … +8.5 (16 thick)** |
| Pad (palm) face | flat at y = −7.5 from z ≈ 5 to z 20.5, then a r 5 arc (centre y −2.5, z 20.5) to the tip top |
| Back (nail) side | flat y = +8.5 to z 13.5, then a straight bevel to y ≈ +5.2 at z 21, then a r 4 arc (centre y 0.62, z 21.5) |
| Tip top | z = 25.5 |
| Tendon anchor holes | Ø2 along X at (y −5.47, z −1.53) and (y −5.47, z +1.52); a strand channel near the palm side at z 1–2. **Keep everything at z < 5 unchanged.** |
| Volume | 4.23 cm³ |

## What it is

```
 back (+Y)   NAIL plate (printed, 2 × M2 screws) clamps the skin's back flange; hard edge for thin objects
             │
 core ───────┤  tip taxel: MLX90393-012 on a 6 × 6 tip tab, tilted 30° toward the palm, under the round tip
 (PETG)      │       ╲  magnet 5
 pad (−Y)  [m][m]   ← N52 magnets Ø2 × 1 in the outer shell, 1 mm under the surface, checkerboard N/S
           ~~~~~~   ← soft layer (Dragon Skin 10), 3.5 mm magnet-to-chip gap: this is what squeezes
           [c][c]   ← 2 × 2 MLX90393 at x ±3, z 10 / 16, on the flex's pad section (screwed to the core)
           ======   ← flex pad section; a 4 mm neck folds round the corner (r 2) to the tip tab
           tail     → down into a service pocket (4 solder pads) → wire channel → hollow brass DIP pin
```

Everything at z < 5 (the knuckle hub, pin stubs, tendon holes) is the original distal phalanx, unchanged,
except the +x pin stub, which becomes a brass tube, and the unused flexor slot around the axis (see "Wires").

Inputs: `research/experiments/2026-12-05-fingertip-sensor/electronics/PCB_SPEC.md` (board stack, chips,
tail, wires) and `.../magnetics/RESULTS.md` (magnet, gap, polarity, soft material).

### Key numbers (all in `params.py`)

| | |
|---|---|
| Outer size | 15.0 wide × 16.6 thick, tip 29.0 mm from the DIP axis (original: 13 × 16, 25.5; box shape 15 × 18.5, 28.5) |
| Outer shape (`SHAPE = "round"`, owner 2026-12-06: "round like a normal finger, grip all round") | cross-section: a gently curved pad (superellipse, `N_PAD` 3.5) meeting round sides at the equator y −2.3 (board level) and an elliptic back; side view: the pad line runs into one arc (R ≈ 13.2) through the tip taxel's surface point at its 30° tilt, so chips, board and fold are unchanged; front: a half circle. Below z 15.6 the section is constant (an exact prism), above it a loft through 30 rows closes at the apex. `SHAPE = "box"` rebuilds the 2026-12-05 shape |
| Skin | outer shell 1.0 mm Dragon Skin 20 (≥ 0.8 everywhere, checked); soft layer **Dragon Skin 10** (Ecoflex 00-50 = softer option; Ecoflex 00-30 is too soft for 5 N). The bench force-travel test decides |
| Pad stack (surface → pocket floor) | cover 1.0 + magnet 1.0 + gap 3.5 + chip top above floor 1.45 = 6.95 mm; skin over each chip 5.5 mm |
| Pad positions | surface y −9.0, magnet faces −8.0 / −7.0, chip tops −3.5, pocket floor −2.05 |
| Board | 2-layer flex 0.11 + 0.2 FR4 stiffener under the chips: chip top 1.45 above the floor, "pocket depth" 1.5. `BOARD_OPTION = "rigid"` switches to the 0.6 mm FR4 fallback (1.65); both pass all checks |
| Pad section | 12 × 10 mm, z 8…18 (the spec's z 7…19 does not fit: below z 8 the middle phalanx sweeps the palm side at full flexion, and every mm past the chips makes the tip longer) |
| Tip tab | 6 × 6 at 30° (round shape: the surface stays within 0.1 mm of the taxel's tangent plane over the magnet boss), chip centre 2.1 mm from the fold-side edge (so the U5 pads clear the stiffener edge) |
| Flex neck | 4 wide, 0.11 thick (JLC finished thickness incl. coverlay). It lies on a **raised band** on the core (4.4 wide, 0.25 high = stiffener + adhesive) from the pad stiffener's edge round the corner to the tip stiffener's edge, so it runs flush off both stiffeners (no kink). Inner bend radius 2.0 (the core corner under the band is r 1.75); developed length 3.15 mm: 0.5 flat + 2.15 arc (60°) + 0.5 flat |
| Tip taxel (fingertip frame) | chip top (0, 0.27, 22.42), magnet centre (0, −1.73, 25.89), skin surface (0, −2.48, 27.18), normal (0, −0.5, 0.866) |
| Board retention | one M1.6 × 3 pan-head screw, **brass, not steel** (a steel screw 3 mm from four magnetometers would swamp them), at the grid centre (0, 13), pilot Ø1.3 |
| Nail | 1.2 mm PETG plate, 2 × **M2 × 5 countersunk self-tapping** (A2 or brass) at z 10 and 16.5, pilots Ø1.6 |
| Skin flange | 0.9 mm (cast 1.05; the nail squeezes it 0.15), clamped area ≈ 159 mm² |
| Registration | 2 Ø1.6 pins on the core through the flange into the nail (the cap can only go on one way) |

**Polarity** (+1 = N pole out of the skin), the same on every finger: (−3, 10) +1, (+3, 10) −1,
(−3, 16) −1, (+3, 16) +1, tip +1. **Chip addresses:** (+3, 16) 0x0C, (−3, 16) 0x0D, (+3, 10) 0x0E,
(−3, 10) 0x0F, tip 0x10 (`CHIP_ADDR`).

**Why a screw for the pad section (not snap tabs):** tabs would need room at the board's edges, which the
skin's side walls already use, and printed tabs creep in PETG. One screw through the centre (between the 4
chips and the 2 caps, where nothing else is) holds it flat and is easy to undo. It must be non-magnetic: a
steel screw 3 mm from four magnetometers would swamp them. The PCB spec prefers no hole in the flex; if the
board is glued instead, set the screw aside (the pilot does no harm).

**No hard stop rim.** The magnetics study asked for a rigid stop so a magnet never comes closer than
1.7 mm to its chip. A rim standing 1.8 mm above the chip tops would not do that: a flat object only bottoms
out on it after squeezing the 3.7 mm of silicone above it, and by then the magnets (which sit 2 mm under
the surface) would already be past the chips. A real stop would have to stand about 1.8 mm under the skin
surface, where it would be felt and would carry load that the taxels should see. There is also no room for
it: the 12 mm board fills the 13 mm core, so a rim at the sides would be 0.35 mm wide. A stiffer soft layer
does the same job (that is why it is Dragon Skin 10 now).

### Wires: tail, service pocket, hollow DIP pin

The flex continues below the pad section as a **tail**, straight down in the floor plane to 4 solder pads
(3V3, GND, SDA, SCL) at z 5.4…7.6 in a **service pocket** in the core (x ±1.25, z 5…8). The core is
only 5 mm wide there (the original tongue, x −2.5…+2.5), so the tail is **2 mm wide with the pads in a
2 × 2 grid** (0.5 × 1.0 pads, 0.75 across, 1.2 along) instead of the spec's 3 mm row of 4: that keeps
1.25 mm walls. Pad order on the board (looking at the component side, tip up): top row **GND, SCL**,
bottom row **3V3, SDA**. Four 36 AWG silicone wires (0.5 OD) leave the pocket's floor through a Ø1.5 channel to the DIP
axis, turn there, and run **along the axis** inside a brass tube (4.0 OD / 3.1 ID) that replaces the **+x**
pin stub (the V1 DIP linkage plates and bar are on −x). Because they sit on the axis, bending the joint does not stretch them: **length change over
−5…95° = 0.000 mm**. Leaving the back of the hub would stretch them **10.1 mm** per bend, so that was
rejected.

**Change needed in the middle phalanx (not modelled here):** drill/print a **Ø4.1 hole** through its
+x cheek (x 5.5…6.5) on the DIP axis, so the tube passes out of the side of the finger. The tube is
the pin on that side (glue it into the distal core; it turns in the middle's bearing like the old stub).
**Flexor slot filled:** the original distal has a flexor-tendon slot in the +x half of the tongue that passes
~0.3 mm from the axis. V1's DIP has no tendon (the linkage drives it), so the core fills that slot within
r 4.5 of the axis (`FILL_TENDON_SLOT`), clear of the tendon anchor holes. For a tendon-driven DIP (V0) set
`TUBE_SIDE = -1` and `FILL_TENDON_SLOT = False`.

## Parts

| Part | File (in `out/`) | Material / how |
|---|---|---|
| Core | `core.step/.stl` | PETG, 0.4 nozzle, 0.12–0.16 layers, 100 % infill near the pilots. Orientation not tried yet: test in the slicer (the round hub and the pocket overhang both want supports somewhere) |
| Nail | `nail.step/.stl` | PETG, print outer face down |
| Skin outer shell | `skin_shell.*` | Dragon Skin 20, cast 1 |
| Skin soft layer | `skin_soft.*` | Dragon Skin 10 (or Ecoflex 00-50), cast 2 |
| Mould pad half | `mould_pad_half.*` | PLA or resin, cavity face up, fine layers (it is the visible skin surface) |
| Mould back half | `mould_back_half.*` | same; split at y = nail edge, so the seam hides under the nail |
| Cast-1 insert | `mould_insert_cast1.*` | carries the magnet bosses; shape of the inside of the shell |
| Cast-2 dummy core | `mould_dummy_core_cast2.*` | shape of the real core + boards + chips; pour hole down the handle, 2 vents |
| Envelopes | `env_*.step` | boards, chips, caps, flex neck, tail, magnets, screws, tube: for checks and the assembly, not printed |

`fingertip_assembly.step` holds everything in place (git-ignored, regenerate it). `views_*.png` and
`svg_*.svg` are drawings.

## Casting the skin, step by step

You need: Dragon Skin 20 and Dragon Skin 10 (A + B parts each), mould release (Ease Release 200 or a thin
coat of petroleum jelly), 4 × N52 Ø2 × 1 mm magnets, a small scale (0.01 g), cups, sticks, M3 bolts, and
ideally a vacuum chamber.

1. **Prepare the moulds.** Sand the cavity faces smooth if needed. Spray release on every face that will
   touch silicone. Let it dry.
2. **Cast 1 (outer shell, Dragon Skin 20).** Mix A:B 1:1 by weight, ~2 g total. **Degas** (vacuum
   chamber ~2 min until the foam collapses; without one, pour in a thin stream from high up and tap the
   cup). Fill the **pad half** a little over the brim, put the **back half** on (pins align it), bolt the
   halves, then press the **cast-1 insert** down its handle until it bottoms out. Silicone pushes out at
   the top; that is fine. Cure 4 h at room temperature (or as the datasheet says).
3. **Open and keep the shell in the mould halves.** Pull out the insert only. The shell stays in the outer
   mould, now with 5 empty magnet pockets.
4. **Place the magnets: polarity matters.** Each pocket with a **small dot (dimple) beside it** gets a
   magnet **N facing out** (toward the mould wall); pockets without a dot get **S out**. Check each
   magnet with a compass or a marked reference magnet before you push it in. The pad is a checkerboard
   (diagonal neighbours equal), the tip is N out. Same on every finger. A wrong magnet still works, but its neighbours'
   crosstalk gets worse and the calibration will look odd.
5. **Cast 2 (soft layer, Dragon Skin 10).** Insert the **dummy core** (it fits only one way). Mix ~2.5 g (A:B 1:1 by weight),
   degas, and pour slowly into the hole in the dummy's handle until silicone comes out of **both vents**
   on the back. Cure 4 h.
6. **Demould.** Unbolt, take the halves apart, pull the dummy core out of the cap. Trim the pour/vent
   sprues and any flash at the seam with small scissors. Check every magnet is still in its pocket.

## Assembly order

1. Glue the brass tube into the core's +x pin hole (end flush with the tongue side), wires not yet in.
2. Solder the 4 wires to the tail's pads (red 3V3, black GND, yellow SCL, green SDA), feed them down the
   core's channel and out through the tube, and lay the tail in the service pocket.
3. Fold the flex neck round the corner, seat the tip board on its tilted floor, seat the pad board in its
   pocket and fix it with the M1.6 × 3 brass screw (snug, not tight: PETG pilot).
4. Slide the silicone cap over the core; its flange holes go over the 2 registration pins.
5. Put the nail on the pins and drive the 2 M2 screws until the nail sits flat (it squeezes the flange
   0.15 mm, which seals it).
6. Fit the finger: tube side through the middle phalanx's new Ø4.1 hole, the other side on its normal pin.
7. Power up and read all 5 sensors before closing anything else up.

## How to run

CadQuery is not in the project venv, so run with uv's temporary environment (from the repo root):

```
uv run --no-project --with cadquery --with numpy --with matplotlib python hardware/cad/fingertip/fingertip.py   # build + export to out/
uv run --no-project --with cadquery --with numpy python hardware/cad/fingertip/check_fingertip.py              # all checks, writes out/checks.json
uv run pytest hardware/cad/tests/test_fingertip.py                                                              # fast rule tests (the CAD one is skipped without cadquery)
```

For **v2**, put `TENDRA_TIP=v2` in front of the first two (Git Bash; PowerShell: `$env:TENDRA_TIP = "v2"` first). Then they write to `out_v2/` with their own cache. The pytest file tests both versions.

**On a 16 GB machine** run one build or check at a time. The build caches each stage in `.cache/` (core, silicone, each mould), so a stopped run restarts where it was. The checks can run in parts, each its own process: `check_fingertip.py 0 1` (single solids + overlaps, the slow part, ~30 min) and `check_fingertip.py 2 3 4 5 6` (walls, magnets, DIP sweep, wire, skin, ~7 min); each writes `checks_<parts>.json`. Times on the owner's i3 laptop: v2 build ~20–35 min from scratch, ~6–9 min from the cache.

**The round shape is slow** (curved surfaces make every boolean take 10 s to minutes): a full build is
~25 min on the owner's laptop, the checks ~35 min. The slow stages (core, silicone volume, shell/soft split,
mould insert, moulds) are cached as BREP in `out/.cache/`, keyed by `params.py`, `geom.py`, the reference
STEP and the code of the functions they use, so a run that is stopped (e.g. by a 10 min tool timeout) just
continues where it was on the next run, and a change only rebuilds what it affects. Each stage also stops
with an error if it came out broken (a failed boolean can silently return pieces or nothing).
Booleans here must never meet two coincident curved surfaces (they fail or crawl): see the comments in
`build_core`, `build_skin`, `cap_envelope`, `build_moulds`.

`--no-views` skips the PNG/SVG drawings. `geom.py` holds all 2D layout maths (numpy only), `fingertip.py`
the solids, `check_fingertip.py` the checks.

### What the checks cover (box shape: all passing, 2026-12-05, with both board options)

> **Round shape (2026-12-07): full re-run still to do.** The last round run passed everything except a
> cast-1 fill result that looks false (the check's own boolean fails on coincident faces; the volumes add up).
> `out/checks.json` is from a run before the last fixes. Numbers below are from the box shape.

- Every part is one valid solid; no part overlaps another; the moulds don't overlap the casts and fill
  their cavity completely (besides the pour/vent channels).
- Walls around holes in the core ≥ 1.2 mm (service pocket 1.25; the wire channel near the hub 0.98 mm,
  allowed 0.8 there because the 5 mm tongue also carries a tendon slot); narrowest core section 83 mm²
  (original neck ≈ 70).
- All 5 magnets exactly over their chip axes (0.000 mm), gap 3.5 mm.
- DIP sweep −5…95° against the middle phalanx: no rigid overlap inside the original stops (0…90°), no
  silicone contact; beyond the stops the core collides no more than the original part did.
- Wire length change 0.000 mm (hollow pin) vs 10.1 mm (back exit).
- Skin ≥ 0.8 mm everywhere (min 1.00), flange clamp area 162 mm², nail edge 7.3 mm from the tip taxel.
- The 6 caps sit where the KiCad board puts them (`CAPS`, checked against the board's CPL file by pytest).

## Fingertip v2 (`TENDRA_TIP=v2`)

Plan: `research/experiments/2026-12-15-dense-tactile-tip/PLAN.md`. Fit check (step 0.1): `.../fit/FIT.md`. Flex spec (TT6 rev 2, 2026-12-17, reviewed by an electronics and a mechanical reviewer who then cross-checked each other): `.../electronics/TT6_SPEC.md`. Numbers: `params.py` sections 0, 3 and 10. The 5 magnets, the MLX pad section, the tip tab, the neck, the tail and the wires are **unchanged** from TT5.

Pad stack, outside → in: **grip sleeve 0.6 · ground 0.2 · dielectric 0.4 · sensing sheet 0.11 · glue 0.05 · magnet 1.0 · soft gap 3.5 · MLX chip**.
- **Pad surface 0.36 mm further out** (y −9.36), so the magnets' outer faces stay at y −8.0. The 3.5 mm gap and all magnetics results still hold. The tip moves out 0.36 mm along its normal too.
- **Sensing sheet** (`env_sheet`): a comb at depth 1.2–1.31, arc ±6.5. Columns at 1.346 mm pitch, rows at 1.234 (TT6 rev 2: routing bands at both ends of the base). The plain base carries the feed band and rows 1–5 (z 8.0–16.3). 8 fingers (1.146 wide, 0.2 slits) carry rows 6–8 to z 20.0, and a 2.4 mm tongue (fingers 4–5) carries the tip magnet. A plain sheet would need 3.8 % stretch on the distal pad. Measured on the v2 surface: base 0.178 %, outer fingers 0.180 %, tongue 0.019 % (limit 0.3 %).
- **Magnets glued under the sheet**, so there are no shell bosses. On the pad they tilt 6.5° with the sheet. Each outer face centre stays on its chip axis.
- **Flex arms** (in `env_sheet`), flush in 0.2 mm grooves in the core's side walls (prism zone: they bend one way only):
  - −x arm: sheet → MCU tab, z 9.5–13.9 (8 Rx + guard + 8 Tx). It leaves the sheet's edge at z 8.0–15.7 and tapers in the soft layer below the pad floor.
  - +x arm: MCU tab → the MLX pad section's +x edge, z 11.4–14.6 (11 lines on one layer), between the chip rows. There the pad stiffener stops at x 5.0, and a 0.25 band on the floor carries the flex on round an R 0.6 corner.
  - Both enter the MCU pocket through **open-top notches** (a one-piece flex can't be threaded through closed slots). The notch floors' outer lips are rounded R 1.1 (−x, 2 copper layers) and R 0.66 (+x), JLC's bend minimums. **Tongues on the nail's boss** fill the notches again and clamp the arms' flat runs; the −x one leaves 0.15 for the cover's ground-layer tongue (the galvanic ground contact). The sleeve's flange has slots there so the tongues pass it.
- **MCU tab** (`env_mcu_tab`, `env_mcu_chips`): 8 × 10.3 × 0.36 on the floor of a pocket under the nail (y 0.5, z 9.0–19.3). It carries the MSP430FR2676 (5 × 5), centred at z 14.15. Along the centre line: 0.3 edge, screw hole, MCU land 5.8 (+0.15 each side), screw hole, 0.3 edge. There is 2.55 mm of core between the pocket floor and the pad pocket.
- **Accelerometer** (LSM6DSO, in `env_chips`): on the MLX pad section's centre (x ±1.25, z 11.5–14.5), where TT5's board screw was. Glue the pad section to the floor so vibration isn't damped.
- **Nail = lid**: a boss fills the pocket. It presses the tab's ends and has an **open-sided recess** over the MCU (z 11.0–17.3, 1.15 high; it opens 0.1 into the bottoms of the screw holes) and pockets for the passives in its end zones.
  - **The boss carries load** (owner 2026-12-16): 0.1 clearance to the pocket's side walls, a **light press fit** (0) against its end walls (sand to a firm push fit). The pocket leaves only 31 mm² of core at z 13. With the screwed nail + boss + tongues the section is 87 mm² (the joint neck is ~70). Bench-test bending on a print (bench step 1D).
  - **2 × M1.6 × 8 brass countersunk screws** on the centre line (z 10.2, 18.1) go straight down through the boss and holes in the tab, into the floor under the pocket. Thread ≈ 2 mm; the tip stops 0.5 above the pad pocket floor.
  - A longer tab from z 8.2 (0.4 of boss round each hole) was tried first: the pocket's joint end was then 0.47 mm from the outside, and the first pilot 0.78 mm from the tail pocket.
  - The TT5 board screw and the flange registration pins are gone. The fit check's "screws at the shoulders" idea didn't fit beside an 8.3 mm pocket.
- **Pocket walls** (≥ 1.2 mm, checked):
  - Beside the pocket the sleeve's lip groove is only 1.1 mm deep (`LIP_DEPTH_AT_POCKET`; 2.1 elsewhere), so the side walls stay ≥ 1.29 mm up to the nail edge. Along those 10 mm the lip is 0.6 thick and doesn't reach under the nail.
  - Above the nail edge the core beside the pocket would be a 0–0.16 mm fin: it is cut off (`pocket_fins`) and left as air.
  - The tab ends at z 19.3, so the pocket's tip end keeps 1.2 mm to the tip board pocket's sloped floor.
- **Core**: grows only to 1.2 mm under the surface above the skin line (TT5: 1.0), level with the sheet's top. That way the soft cast's mould seals on it.
- **Silicone, three parts:**
  - `skin_soft` = **cast A, cast onto the core** with the flex, sheet and magnets in place. Moulds: `mould_soft_pad_half` + `mould_soft_back_half`. The cavity ends at the sheet's top. It is bottom-filled from the +x side (pour at y −4.4, clear of the sheet's edge) and vented at the tip.
  - `skin_cover` = ground + dielectric (0.6), laminated, not cast.
  - `skin_sleeve` = **cast B, the replaceable grip sleeve** (0.6, with the flange the nail clamps). Moulds: TT5's two outer halves + a printed former `mould_insert_sleeve`.

**Checks (2026-12-17, TT6 rev 2): all pass** (`out_v2/checks_*.json`): 22 parts single solids; 17 parts with no overlaps; moulds vs casts clear; both casts fill (cast A −2.0 mm³ after removing a double count of the pour channel: −10.9 in `checks_01.json`; cast B 0.45); walls ≥ 1.2 (MCU pocket 1.21, tail pocket 1.25, conduit 0.98 in the hub, limit 0.8); core bridge 87 mm²; magnets within 0.06 mm of their chip axes, gaps 3.38–3.5, ≥ 1.29 mm of cover over each; DIP sweep 0–90° clear; wire length constant; skin ≥ 1.20; flange 0.9 (191 mm² clamped).

Assembly (TT6 fold order): pad section + tail → neck + tip tab → +x arm into its notch → MCU tab into the pocket → −x arm into its notch → magnets + sheet → cast A → ground tongue over the −x notch → sleeve → nail (its tongues clamp the arms).

During cast A the pocket and the open notches are empty: plug them with a printed copy of the nail's boss + tongues, or seal each arm's entry at its lip round with RTV (they connect to the cavity through the grooves). Also seal the service pocket / wire channel with a dab of RTV. The cast runs onto the real core, so open holes would fill. Hold the sheet against the cavity wall during the cast, for example with low-tack tape on the mould (open question, bench step 1B).

## Open questions

- **Decided (owner, 2026-12-06):** the larger fingertip (15 × 18.5 mm, top 28.7 mm past the DIP; now 28.5) is OK.
  Then (same day) **round, like a real finger**: now 15 × 16.6 mm, tip 29.0 (`SHAPE = "round"`).
- **Round shape, open:** the nail screws' flat Ø3.8 countersunk heads sit 0.3 mm proud at their rim, because
  the round back falls away sideways (sinking them would leave no nail under the countersink). Options: a
  local 0.4 mm thicker nail round each screw, or low-head screws. The shell is 2.1 mm thick over a 1 mm band
  just below the nail edge (`FLANGE_LIP`, joins the flange to the shell).
  The 4 fingers use the DIP **linkage**, so the default build (`TUBE_SIDE = +1`, tendon slot filled) is the
  finger version. The **thumb** keeps its IP **tendon**: its version later uses `TUBE_SIDE = -1`,
  `FILL_TENDON_SLOT = False` and needs its own reference tip (thumb tip is 19.4 × 19.5 mm). Focus is on
  the fingers first.
- **Tip taxel:** re-simulated 2026-12-05 at chip top (0, 0.21, 22.62), magnet (0, −1.79, 26.08). Since the
  raised neck band and TIP_CHIP_FROM_EDGE 2.1 (2026-12-06) it sits at (0, 0.27, 22.42) / (0, −1.73, 25.89):
  0.2 mm away, same gap and normal, so the result should hold;
  (`magnetics/final_tip.py`): 8.2 mT rest, 82 % of range at the stop, tip polarity no longer matters (N out kept).
- **PCB outline differs from PCB_SPEC:** pad section z 8…18 (not 7…19), tail 2 wide with 2 × 2 pads (not
  3 wide with 4 in a row), one Ø1.8 hole at (0, 13) for the screw (keep-out Ø3.4; the caps sit beside
  their chips and C6 at (−0.2, 15.9), all clear of the screw head).
- **Middle phalanx:** needs the Ø4.1 hole in its +x cheek (away from the linkage on −x). Check that
  nothing else of V1 (e.g. a PIP drum or strand path) uses that cheek.
- **Hub wall near the tendon slot:** the wire channel passes 0.98 mm from what is left of the flexor slot. Fine for
  PETG at 2 perimeters; print a test hub first.
- **Magnet size:** Ø2 × 1 on all five; Ø3 × 1 is possible via `MAG_D`, but the bosses need more pitch.

## Sensing tips on the owner's tip shapes (ref_tip/, preview, 2026-12-07)

The owner modelled a human-like finger tip and thumb tip in Fusion: `ref/owner_finger_tip.stl` and
`ref/owner_thumb_tip.stl` (world coordinates of their designs; joint axes at (−88.531, 19.03, 141.0) and
(−143.781, 19.03, 145.15)). `ref_tip/build_ref_tip.py` puts the sensing tip inside those shapes: the joint
part below z 5 stays **exactly** as modelled, the owner's surface is the skin's outer surface, and the stack
(chips, magnets, two silicone layers, nail, screws) comes from `params.py`. Mesh-based (~1 min per tip), no
moulds and no STEP: it is for looking, before the shape moves into `fingertip.py`.

```
uv run --no-project --python 3.12 --with trimesh --with manifold3d --with libigl --with scikit-image --with shapely --with numpy --with matplotlib --with scipy --with networkx --with rtree python hardware/cad/fingertip/ref_tip/build_ref_tip.py
```

Opens as `ref_tip/out/ref_tip_viewer.html` (finger/thumb, skin solid/see-through/off, cuts, explode). Also
`sections_<tip>.png`, `report.json` (checks) and the STLs per part. Differences from the CadQuery tip: tilted
pad board, grid at z 14, 10.8 mm finger pad board, 4.6 mm tip tab (C5 beside the chip), and an **S-shaped flex
neck** (`fold_geometry`): the tip chip sits almost level with the pad board's plane, so one arc does not fit
between the two clamped board edges. The neck lifts off slightly, then wraps a cylinder on the core corner
(the raised band). Inner bend radius: thumb 2.0 mm, finger 1.5 mm (largest that fits; ~14× the 0.11 mm flex,
fine for a one-time bend at assembly). See `research/log.md`.

**In Fusion (2026-12-07):** `../fusion_scripts/SensingTips/` builds the same tips as real solids (26 bodies per
tip, named and coloured) from `ref_tip/fusion_layout.json`, which this script writes. Order: `prep.py` STAGE
`export` with the Palm design open (read-only), open a new design, `prep.py` STAGE `inner`, then
`sensing_tips.py` with TIP `finger` (OFFSET_MM 0) and `thumb` (30). Checked in Fusion: every body solid, joint
part volume identical to the owner's, the only overlaps are the nail screws in their PETG pilots.

## 3D explorer (viewer/)

`viewer/build_viewer.py` packs every part above (plus the moulds, the bench rig and the PCB renders) into one interactive page: assembly animation, casting steps, a live "how it senses" demo, section cut, explode and DIP bend. Rebuild after changing the CAD:
```
uv run --no-project --with cadquery --with numpy python hardware/cad/fingertip/viewer/build_viewer.py
```
Open `viewer/out/fingertip_viewer.html` (one file, works offline). `viewer/out/site/` is the same page with its data beside it, for publishing.
