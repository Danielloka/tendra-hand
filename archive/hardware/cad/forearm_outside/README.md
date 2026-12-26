# Spools-outside forearm (concept study, 2026-12-19)

The owner's idea (drawing 2026-12-19, "like 1X NEO"): the tendon tubes run **on the outside** of the forearm, each
ends in a **stop** right above its own spool, the **spool sits outside** the body so a tendon is easy to thread, knot
and tension, and a **screwed-on cover with a bearing** stiffens it. One identical module per motor. Not a decision:
the current bay (`../forearm/`) is unchanged.

## Version 2 "slim" (current, 2026-12-19)

Owner: "make it slimmer, closer to the current one". Version 1 (below) is kept in `study/v1/`.

- **Servo cases lie across the middle**, as in the current bay: each spool starts 13.75 mm from the axis (v1: 27.5).
- **8 layers of 2 servos** (pitch 12.5), the two turned 180° to each other; the next layer is mirrored. So only the
  **palm and back faces** carry spools: **2 columns of 4 per face** (y ±19.8, the columns 12.5 apart in z).
  The thumb and little-finger sides are plain walls with the servo cables inside.
- **Same module** as v1 for every spool (strand 18.5° → stop block → tube 8.5°). Where the inner tubes of the two
  columns of a face cross, they lie in different layers (hub strands at 23.85 from the axis, tensioner strands at
  30.55): ≥ 3.0 mm from the other column's blocks, ≥ 7.5 from its spools (`layout.cross_checks`). Each column's tubes
  turn straight up (R 15) above its top block.
- **Spine** (middle, both inner tabs of a layer) + **2 beams** (outer tabs), screwed into the top plate and the bottom
  rim: the servo block is built on the table, as in the current bay.
- **Face wall** per face (one part × 2) carries the 16 stop blocks and 6 pillars; **cover** per face (one part × 2)
  carries the 8 MR128ZZ tip bearings, 6 × M2 × 8. **Side wall** per side (× 2) with the corner posts.
- Wrist modules on 30 mm hollow stands on the top plate; **transition** straight 12 mm above the fan start, then
  lofted to the wrist.

### Tube guides and spool removal (2026-12-20, owner)

- **Spool path rule:** with the cover off a spool comes off straight along its shaft, so nothing may sit inside any
  spool's outline seen along the shaft (cup r 10.5 + 0.5). The stop blocks pass (>= 0.66 mm). The old cover pillars
  did not (their screw heads reached 1.5 mm into both neighbours' cups), so they were moved: **3 pillars** (5 x 5,
  M2 x 8 through the cover) at free spots found by `guides.py` (two in the middle between the columns).
  `study/check_guides.py` slides every hub and tensioner out along +x in 2 mm steps: no contact.
- **Exit comb:** a 3 mm plate on top of the face wall (which now rises to z −147.3), just above the top stop blocks
  (z −150.3 … −147.3): one Ø2.2 hole per tube along the tube (hole centres ≥ 3.7 apart). It sits inside the
  transition's straight base. Each tube is now held at both ends (stop block + comb).
- **Snap clips:** every tube with a free span over 40 mm (the 4 lowest spools per column, 16 tubes per face) gets a
  clip on the face wall within ±30 % of its span's middle: Ø2.1 bore, 1.7 throat open to the cover, 3 mm tall.
  Press the tube in from outside; the cover keeps it there.
- Checks: all 16 tubes of a face sit in their blocks, clips and comb holes with no overlap. The only remaining
  overlap is S6's tubes (1.7 mm³), 1 mm off at the comb: the display spline overshoots a ~10° kink where the fan
  route starts 2.5 mm above the comb, so the real tube is not affected. The swept tubes are now drawn through
  points every 2 mm: the old sparse splines bulged up to several mm off the real path.

### Screwed flat panels (2026-12-20, owner)

Owner: "a way to screw every face together", flat panels, no holes in the faces, easy to assemble. Chosen: M2 × 8
self-tapping screws (countersunk at first; since the print-ready pass below: **pan heads in plain Ø2.4 holes**).

| Joint | Screws |
|---|---|
| Cover → side walls' corner posts | 3 per edge (6), + 3 into the pillars |
| Comb plate → corner posts (vertical) | 4 |
| Face wall → top plate / bottom rim | 2 / 3 per face (spots no tube passes over: the tubes run 0.25 mm above the heads) |
| Face wall → side walls (new 8 mm pads inside the side walls) | 3 per side per face |
| Side wall → top plate / bottom rim | 2 / 2 per side |
| Transition → comb plate's blocks (sideways, from outside) | 4 |
| Spine and beams → top plate / bottom cap (from above / below) | 4 / 4 |

- **No holes through the covers:** the tip bearings sit in blind bosses; a 0.8 mm recess behind each lets the inner
  race and hat spin (1.6 mm skin outside).
- **No servo-screw access holes in the face walls:** build the servo block (spine, beams, 16 servos, top plate,
  bottom cap) on the table, then slide the face walls on (the horns pass the r 9.5 pockets), then the side walls,
  covers and transition. A servo swap needs that face wall off.
- **Side walls 2.4 mm** (was 1.6; kept for strength); built outward (the outermost tubes leave no room
  inside): section **83.7 × 94.0**.
- `study/check_screws.py`: every pilot has ≥ 0.4 mm plastic all round (32 screws).

### Flat plates and one comb plate (2026-12-20, owner)

- **Sharp corners:** every side wall, cover, face wall and the bottom plate is a flat rectangular plate that prints
  flat on the bed (the R 6 rounded corners are gone). The transition keeps its shape; its base corners are now
  nearly sharp (R 0.6) to sit on the body.
- **One flat comb plate** (`comb_plate`, 3 mm, 83.7 × 94.0) between the body and the transition replaces the two
  combs on the face walls: one Ø2.2 hole per tube, now ≥ 2.55 mm from every edge (the outer holes broke through the
  old combs, −0.12 mm, and the driver holes for the transition screws broke the comb's corners). The walls and
  covers rise to its underside (z −150.3). 4 screws down into the side walls' corner posts.
- **Transition → comb plate:** 4 screws through its thumb/little walls (straight base) into blocks on
  the comb plate beside the wrist modules' stands; no driver holes needed.
- **Bearings with the cover:** in Fusion the 8 MR128ZZ belong to the cover (sub-component `MR128ZZ_x8`), not to the
  servo units: take the cover off and its bearings come with it.
- `study/check_comb_plate.py`: hole walls, tubes vs the plate and the taller walls (0 overlap), every new pilot in
  plastic.

### Print-ready pass (2026-12-20, owner)

Owner: no countersinks, no sloped stop blocks, no extra curves; strengthen thin parts; every hole must take an M2
screw and have room for a screwdriver.

- **Screws:** all M2 × 8 pan-head self-tapping in plain Ø2.4 clearance holes, Ø1.8 pilots (6–7 deep). The bottom
  cap (9 thick) has Ø4.4 × 6 counterbores so the screw still takes 5 mm in the spine/beams.
- **Square stop blocks:** 4 stacked square bands that follow the tilted bore (≥ 1.2 wall), all faces flat. One
  plain box was tried first: its top corner touched the ratchet cup of the spool above (0.66 mm) and its side the
  tubes passing up beside it. The guide search reruns with them (clips, pillars, screw spots all found).
- **Thin walls fixed** (cad DFM, 0.2 nozzle): beam end pilots moved off the tab pilots (0.36 → 1.1), comb blocks
  deeper and flush with the opening (0.15 → 1.15), side vents off the pads (0.1), top cover screw 2 mm lower,
  covers now full width over the side walls' ends (cover screw edge 0.6 → 1.6), posts 4.6 deep (`POST_Y0` 40),
  rim 5 tall (screw holes 0.8 → 1.3 from the panels' edge), transition flange filled to its wall and the module
  cut past the wall (0.41 sliver gone), clips 4 tall × 2.3 deep (2.0 wide is the most that fits between tubes; their
  flexing arms stay 0.64 thin).
- **Screwdriver access** (`study/check_drivers.py`): every one of the 128 screws gets a straight Ø4 × 50 driver in
  assembly order (servo block → top plate/bottom cap → side walls → face walls → hubs → comb plate → transition →
  covers). It found the face → side-pad screws hidden behind the corner posts: moved to y ±37, pads reach in.
- **Print files:** `print_parts.py` → `out/print/` (STEP + STL in print pose, `PRINT.md` with counts and poses).
  Every part passes `cad step dfm` (PLA, 0.2 nozzle, 0.1 layers) in its pose with no errors. Left: the top plate's
  round horn pockets (a 209 mm² arch, prints without support) and two 30 mm bridges in the transition (over the
  wrist-module openings, printed upside down).

### Swapping a tendon

Cover off (9 screws): all 8 spools of that face, their strands and stops are in front of you. Loosen the tensioner,
pull the strand, push the new one down the tube until it comes out of the stop's 1.1 hole, knot, click tight, cover
on. A **servo** comes out by its 4 tab screws (spine and beam), after its spool and the face wall are off.

### Numbers (v2)

| | Current bay | Spools outside v1 | **v2 slim** |
|---|---|---|---|
| Section | 82.9 × 86.2 | 114.2 × 114.2 | **83.7 × 94.0** (palm–back × thumb–little; 92.4 before the 2.4 mm side walls) |
| Wrist centre → end | 251 | 269 | **274** (8 layers × 12.5 + the 30 mm drop under the wrist modules) |
| Fan mean bending (worst) | ~103° | ~150° (188°) | **130° (151°)** |
| Tightest tube bend | R 18.7 | R 13.7 | **R 20.2** |
| Closest tube centres in the fan | | 1.83 (press) | **2.10** (no press) |
| Friction (capstan μ 0.15) | ~0.76 | ~0.67 | **~0.71** |

Heights (wrist frame): servo shafts −258 … −170.5, top plate −164 … −160, bottom rim from −270, cap underside −274,
fan start −146.4. Stack drop 30: with 20 the fan gets R 11 and a tube presses a module (0.19 mm).
Clash check (`check.py`): 0 clashes; smallest gaps 0.5 (hub ↔ face pocket, tensioner ↔ cover, top horn ↔ top plate
pocket). The top plate and the bottom rim have pockets round every horn.

### Open points (v2)

- Length 274 is 23 mm more than the current bay: the 30 mm drop gives the fan its height. A smarter fan (or wrist
  modules moved) could take some back.
- Tube guides along the faces (tubes are held only at the stops and the transition), screws for the wrist modules
  in the stands, a fan / vents, servo-cable route to the bottom notch.
- Servo swap needs the face wall off (all 16 stops of that face); a split wall per column would be kinder.
- Not reviewed (`mechanical-design-reviewer` before anything is printed).

## Version 1 (kept in `study/v1/`)

### Concept

- **4 identical levels**, each 4 × HLS3606M in a pinwheel round a 20 × 20 cable channel; every shaft points out
  through one face. Body 75.2 mm square, **114.2 mm square over the covers**.
- **One module per servo (all 16 the same):** spool (same ratchet hub + tensioner as the current bay) → each strand
  runs bare, 18.5° out from the forearm axis, ~12 mm into its **stop block** (Ø1.2 strand hole, 1.5 shoulder, Ø2.1
  tube grip 6 mm) → the tube bends 10° (R 15) and runs **straight**, 8.5° outward, past the modules above. Tubes of
  lower modules lie further out, so nothing crosses. Hub strand on the +dy side (hub groove plane), tensioner strand
  on −dy: same ratchet sense as the current bay, one spool part for all.
- **Face cover** (one part × 4, pinwheel): carries the 4 MR128ZZ tip bearings, held by 7 × M2 × 8 (3 pillars between
  the spools, 4 into the corner posts).
- **Corner posts** carry 4 × M3 rods (bottom cap → top plate). The **top plate** carries the wrist's two lead-screw
  modules on hollow 30 mm stands. The **transition** shell runs from there to the wrist interface.

### Swapping a tendon (after it is built)

1. Take the face cover off (7 screws): all 4 spools of that face, their strands and stops are in front of you.
2. Loosen the tensioner (12 mm hex), pull the broken strand out of the tube.
3. Push the new strand from the finger end down the tube until it comes out of the stop's 1.1 mm hole, knot it
   into the spool, click it tight with the ratchet, cover back on. No servo, level or other tendon moves.

A **servo** comes out straight through its face window (4 tab screws, reached through the window), but the tubes of
the modules below it run over that window and must be lifted aside.

### Numbers (2026-12-19)

| | |
|---|---|
| Module | strand 18.5°, stop 12.5 mm from the drum, tube 10° bend + 8.5° slant |
| Module checks | block ↔ cup 0.66, tube ↔ upper spool 2.2, ↔ upper block 0.62, ↔ next tube 1.7 mm |
| Heights (wrist frame) | levels −251.5 … −176.5, top plate −164 … −160, level 0 underside −264, bottom cap underside **−269** (current bay 251) |
| Fan to the wrist comb | mean bending **~150°** (worst 188°); closest tube centres 1.83 (tubes 2.0: they press ~0.2), tightest bend R 13.7, one tube 0.27 into a module stand |
| Friction (capstan, μ 0.15) | ~0.67 of the servo's pull reaches the joint (current bay ~0.76, radial v2 ~0.71) |
| Clash check (`check.py`) | 0 clashes; smallest gap 0.5 (hub ↔ face pocket) |

**Why the fan bends so much:** the tubes start 40–46 mm from the axis but the wrist comb is 21 × 8 mm, and the tubes
of the thumb- and little-finger faces must also go round the wrist's lead-screw modules. With the stack right
under the modules (fan 54 mm) the router could not keep the tubes apart at all (gap 1.5, R 4, into a module); 30 mm
lower it nearly works. Smoothness weights and a 60–90 mm drop did not lower the bending (the tubes must cross
over each other). The bend is the price of the outside tubes.

### Open points

- Fan: some tubes press (centres 1.83), R 13.7 < 15 somewhere, 0.27 mm into a module stand; a finer search or a slightly taller fan.
- Tube guides on the faces (the tubes are only held at the stops and the fan), transition fixing to the posts,
  wrist-module screws in the stands, servo-cable path to the bottom, a fan / vents, hollowing the corner posts.
- Not reviewed (`mechanical-design-reviewer` before anything is printed).

## Files

| File | What |
|---|---|
| `params.py` | every number (concept, frames), v2 |
| `layout.py` | module search, slots, fan router (`--search` for the assignment), checks |
| `build.py` | CAD: `--parts` (printed parts, ~10 s), then `--asm` (assembly + display) |
| `check.py` | clash check → `out/check.json` |
| `guides.py` | positions of the exit comb holes, tube clips and cover pillars (spool path rule) → `out/guides.json` |
| `study/check_guides.py`, `study/check_tubes.py`, `study/check_screws.py` | spool slide-out check, tubes in the guides, screw pilots in plastic |
| `assignment.json` | joint ↔ slot (+ which strand is on the hub), from `study/search_dz.py 30` (v2: `study/assignment2_dz30.json`) |
| `out/view_iso.png`, `out/view_open_iso.png`, `out/view_open_top.png` | pictures (closed / covers off; `build.py --asm` writes `out/view_open.step`) |
| `study/search_dz.py` | v2 assignment search (`python study/search_dz.py 30`, ~1 h) |
| `study/fusion_export.py` | files for the Fusion copy (`out/fusion/`: servo unit in its own frame, its 16 placement matrices, tube and strand curves) |
| `study/open_view.py` | v1 only (the v1 open view) |
| `study/v1/` | version 1's scripts, assignment and pictures |
| `concept.py`, `module.py` | the first sketches (`concept.png`, `module.png`) |

Run with `uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python <file>`.
